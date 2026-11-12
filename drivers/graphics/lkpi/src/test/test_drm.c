/*
 * A KMS-only test DRM driver on a fake PCI function, to drive drm core and
 * the device-node API (lkpi_dev.h) without a GPU: one primary plane, one
 * CRTC, one virtual encoder and connector, no GEM.
 *
 * It probes the way i915 does: lkpi_pci_add_function -> vgapci -> "drmn"
 * -> LinuxKPI pci_driver probe -> drm_dev_register -> dri/card0.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/slab.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_edid.h>
#include <drm/drm_mode_config.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_plane.h>
#include <drm/drm_crtc.h>
#include <drm/drm_encoder.h>
#include <drm/drm_connector.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_vblank.h>
#include <drm/drm_atomic.h>
#include <linux/shmem_fs.h>
#include <linux/mm.h>
#include <uapi/drm/drm.h>
#include <uapi/drm/drm_mode.h>

#include "lkpi_host.h"
#include "../kern/lkpi_kern.h"
#include "../kern/lkpi_dev.h"

extern int failures;
extern bool verbose;

#define CHECK(cond, ...) do {						\
	if (!(cond)) {							\
		printf("lkpi-test: FAIL %s:%d: ", __func__, __LINE__);	\
		printf(__VA_ARGS__);					\
		printf("\n");						\
		failures++;						\
	}								\
} while (0)

/* Linux ioctl encoding, as the scheme receives it. */
#define STEP(s) do { if (verbose) printf("lkpi-test:   step %s\n", s); } while (0)
#define L_IOWR(nr, type) ((3u << 30) | ((unsigned)sizeof(type) << 16) | ('d' << 8) | (nr))

/* ---- the fake PCI function ---- */

#define T_VENDOR 0x1234
#define T_DEVICE 0x1111

static struct t_pci {
	struct lkpi_host_pci ops;
	uint8_t cfg[256];
} t_pci;

static unsigned int
t_pci_read(struct lkpi_host_pci *h, int reg, int width)
{
	struct t_pci *p = (struct t_pci *)h;
	unsigned int v = 0;
	int i;

	for (i = width - 1; i >= 0; i--)
		v = v << 8 | (reg + i < 256 ? p->cfg[reg + i] : 0xff);
	return v;
}

static void
t_pci_write(struct lkpi_host_pci *h, int reg, unsigned int val, int width)
{
	struct t_pci *p = (struct t_pci *)h;
	int i;

	for (i = 0; i < width && reg + i < 256; i++)
		p->cfg[reg + i] = (uint8_t)(val >> (8 * i));
}

/* ---- KMS objects ---- */

struct t_dev {
	struct drm_device *drm;
	struct drm_plane plane;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
};

static const uint32_t t_formats[] = { DRM_FORMAT_XRGB8888 };

/* ---- GEM: shmem-backed dumb buffers, mapped by faulting pages in ---- */

struct t_bo {
	struct drm_gem_object base;
	struct page **pages;		/* wired shmem pages, filled by faults */
};

static int t_bo_count;

static void
t_bo_free(struct drm_gem_object *obj)
{
	struct t_bo *bo = container_of(obj, struct t_bo, base);
	size_t i;

	for (i = 0; i < obj->size >> PAGE_SHIFT; i++)
		if (bo->pages[i] != NULL)
			put_page(bo->pages[i]);
	kvfree(bo->pages);
	drm_gem_object_release(obj);
	kfree(bo);
	t_bo_count--;
}

static vm_fault_t
t_bo_fault(struct vm_fault *vmf)
{
	struct vm_area_struct *vma = vmf->vma;
	struct drm_gem_object *obj = vma->vm_private_data;
	struct t_bo *bo = container_of(obj, struct t_bo, base);
	unsigned long addr = (unsigned long)vmf->virtual_address;
	pgoff_t i = (addr - vma->vm_start) >> PAGE_SHIFT;
	vm_fault_t r;

	if (i >= obj->size >> PAGE_SHIFT)
		return VM_FAULT_SIGBUS;
	if (bo->pages[i] == NULL) {
		struct page *pg = shmem_read_mapping_page(obj->filp->f_shmem, i);

		if (IS_ERR(pg))
			return VM_FAULT_SIGBUS;
		bo->pages[i] = pg;
	}
	VM_OBJECT_WLOCK(vma->vm_obj);
	r = lkpi_vmf_insert_pfn_prot_locked(vma, addr, page_to_pfn(bo->pages[i]), vma->vm_page_prot);
	VM_OBJECT_WUNLOCK(vma->vm_obj);
	return r;
}

static const struct vm_operations_struct t_bo_vm_ops = {
	.open = drm_gem_vm_open,
	.close = drm_gem_vm_close,
	.fault = t_bo_fault,
};

static const struct drm_gem_object_funcs t_bo_funcs = {
	.free = t_bo_free,
	.vm_ops = &t_bo_vm_ops,
};

static int
t_dumb_create(struct drm_file *file, struct drm_device *dev, struct drm_mode_create_dumb *args)
{
	struct t_bo *bo;
	int error;

	args->pitch = roundup(args->width * DIV_ROUND_UP(args->bpp, 8), 64);
	args->size = round_page((u64)args->pitch * args->height);
	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (bo == NULL)
		return -ENOMEM;
	bo->base.funcs = &t_bo_funcs;
	if ((error = drm_gem_object_init(dev, &bo->base, args->size)) != 0) {
		kfree(bo);
		return error;
	}
	bo->pages = kvcalloc(args->size >> PAGE_SHIFT, sizeof(*bo->pages), GFP_KERNEL);
	t_bo_count++;
	error = drm_gem_handle_create(file, &bo->base, &args->handle);
	drm_gem_object_put(&bo->base);	/* the handle holds it now */
	return error;
}

/* drm-kmod's trimmed drm_gem_framebuffer_helper.c has no drm_gem_fb_create. */
static const struct drm_framebuffer_funcs t_fb_funcs = {
	.destroy = drm_gem_fb_destroy,
	.create_handle = drm_gem_fb_create_handle,
};

static struct drm_framebuffer *
t_fb_create(struct drm_device *dev, struct drm_file *file, const struct drm_mode_fb_cmd2 *cmd)
{
	struct drm_framebuffer *fb = kzalloc(sizeof(*fb), GFP_KERNEL);
	int error;

	if (fb == NULL)
		return ERR_PTR(-ENOMEM);
	error = drm_gem_fb_init_with_funcs(dev, fb, file, cmd, &t_fb_funcs);
	if (error != 0) {
		kfree(fb);
		return ERR_PTR(error);
	}
	return fb;
}

/* Planes and CRTCs: no hardware; a commit completes at once. */
static int
t_plane_atomic_check(struct drm_plane *plane, struct drm_atomic_state *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *cs;

	if (ps->crtc == NULL)
		return 0;
	cs = drm_atomic_get_new_crtc_state(state, ps->crtc);
	return drm_atomic_helper_check_plane_state(ps, cs, DRM_PLANE_NO_SCALING, DRM_PLANE_NO_SCALING,
	    false, true);
}

static void
t_plane_atomic_update(struct drm_plane *plane, struct drm_atomic_state *state)
{
	(void)plane;
	(void)state;
}

static const struct drm_plane_helper_funcs t_plane_helper = {
	.atomic_check = t_plane_atomic_check,
	.atomic_update = t_plane_atomic_update,
};

static void
t_crtc_atomic_flush(struct drm_crtc *crtc, struct drm_atomic_state *state)
{
	struct drm_pending_vblank_event *e = crtc->state->event;

	(void)state;
	if (e == NULL)
		return;
	crtc->state->event = NULL;
	spin_lock_irq(&crtc->dev->event_lock);
	drm_crtc_send_vblank_event(crtc, e);
	spin_unlock_irq(&crtc->dev->event_lock);
}

static const struct drm_crtc_helper_funcs t_crtc_helper = {
	.atomic_flush = t_crtc_atomic_flush,
};

static const struct drm_plane_funcs t_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static const struct drm_crtc_funcs t_crtc_funcs = {
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.destroy = drm_crtc_cleanup,
	.reset = drm_atomic_helper_crtc_reset,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
};

static const struct drm_encoder_funcs t_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static int
t_get_modes(struct drm_connector *c)
{
	int n = drm_add_modes_noedid(c, 1920, 1200);

	drm_set_preferred_mode(c, 1024, 768);
	return n;
}

static const struct drm_connector_helper_funcs t_connector_helper = {
	.get_modes = t_get_modes,
};

static const struct drm_connector_funcs t_connector_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs t_mode_config_funcs = {
	.fb_create = t_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

static const struct file_operations t_fops = {
	.owner = THIS_MODULE,
	.open = drm_open,
	.release = drm_release,
	.unlocked_ioctl = drm_ioctl,
	.poll = drm_poll,
	.read = drm_read,
	.llseek = noop_llseek,
	.mmap = drm_gem_mmap,
	.fop_flags = FOP_UNSIGNED_OFFSET,
};

static const struct drm_driver t_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_ATOMIC | DRIVER_GEM,
	.dumb_create = t_dumb_create,
	.fops = &t_fops,
	.name = "lkpitest",
	.desc = "LinuxKPI backend test",
	.major = 1,
	.minor = 0,
};

static struct t_dev *t_dev;
static int t_probe_error = 1;

static int
t_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct drm_device *drm;
	struct t_dev *t;
	int error;

	(void)id;
	STEP("probe");
	t = kzalloc(sizeof(*t), GFP_KERNEL);
	if (t == NULL)
		return -ENOMEM;
	drm = drm_dev_alloc(&t_driver, &pdev->dev);
	if (IS_ERR(drm)) {
		kfree(t);
		return PTR_ERR(drm);
	}
	t->drm = drm;
	STEP("dev_alloc done");
	if ((error = drmm_mode_config_init(drm)) != 0)
		goto fail;
	drm->mode_config.min_width = 64;
	drm->mode_config.min_height = 64;
	drm->mode_config.max_width = 4096;
	drm->mode_config.max_height = 4096;
	drm->mode_config.funcs = &t_mode_config_funcs;

	error = drm_universal_plane_init(drm, &t->plane, 1, &t_plane_funcs, t_formats, ARRAY_SIZE(t_formats),
	    NULL, DRM_PLANE_TYPE_PRIMARY, NULL);
	if (error == 0) {
		drm_plane_helper_add(&t->plane, &t_plane_helper);
		error = drm_crtc_init_with_planes(drm, &t->crtc, &t->plane, NULL, &t_crtc_funcs, NULL);
		if (error == 0)
			drm_crtc_helper_add(&t->crtc, &t_crtc_helper);
	}
	if (error == 0)
		error = drm_encoder_init(drm, &t->encoder, &t_encoder_funcs, DRM_MODE_ENCODER_VIRTUAL, NULL);
	if (error != 0)
		goto fail;
	t->encoder.possible_crtcs = drm_crtc_mask(&t->crtc);
	error = drm_connector_init(drm, &t->connector, &t_connector_funcs, DRM_MODE_CONNECTOR_VIRTUAL);
	if (error != 0)
		goto fail;
	drm_connector_helper_add(&t->connector, &t_connector_helper);
	if ((error = drm_connector_attach_encoder(&t->connector, &t->encoder)) != 0)
		goto fail;
	STEP("objects done");
	drm_mode_config_reset(drm);
	STEP("reset done");
	if ((error = drm_dev_register(drm, 0)) != 0)
		goto fail;
	STEP("registered");
	pci_set_drvdata(pdev, t);
	t_dev = t;
	return 0;
fail:
	drm_dev_put(drm);
	kfree(t);
	return error;
}

static void
t_remove(struct pci_dev *pdev)
{
	struct t_dev *t = pci_get_drvdata(pdev);

	drm_dev_unregister(t->drm);
	drm_dev_put(t->drm);
	kfree(t);
}

static const struct pci_device_id t_ids[] = {
	{ PCI_DEVICE(T_VENDOR, T_DEVICE) },
	{ }
};

static struct pci_driver t_pci_driver = {
	.name = "drmn",
	.id_table = t_ids,
	.probe = t_probe,
	.remove = t_remove,
};

/* ---- the test ---- */

/* A dumb buffer, mapped through lkpi_dev_mmap, scanned out, then flipped. */
static volatile int t_notified;

static void
t_notify(void *cookie)
{
	(void)cookie;
	t_notified = 1;
}

static void
test_scanout(struct lkpi_dev_file *f, uint32_t crtc_id, uint32_t conn_id, struct drm_mode_modeinfo *mode)
{
	struct drm_mode_create_dumb cd = { .width = mode->hdisplay, .height = mode->vdisplay, .bpp = 32 };
	struct drm_mode_map_dumb md = { 0 };
	struct drm_mode_destroy_dumb dd = { 0 };
	struct drm_mode_fb_cmd fb = { 0 };
	struct drm_mode_crtc sc = { 0 };
	struct drm_mode_crtc_page_flip pf = { 0 };
	struct drm_event_vblank ev;
	uint32_t *px, *px2;
	unsigned int fb_id;
	long long t0;
	unsigned long i, n;
	long r;
	void *va, *va2;

	r = lkpi_dev_ioctl(f, L_IOWR(0xb2, struct drm_mode_create_dumb), &cd);
	CHECK(r == 0 && cd.handle != 0, "CREATE_DUMB: %ld", r);
	if (r != 0)
		return;
	md.handle = cd.handle;
	r = lkpi_dev_ioctl(f, L_IOWR(0xb3, struct drm_mode_map_dumb), &md);
	CHECK(r == 0 && md.offset != 0, "MAP_DUMB: %ld", r);
	if (verbose)
		printf("lkpi-test:   dumb %ux%u pitch %u size %llu, mmap offset %#llx\n", cd.width, cd.height,
		    cd.pitch, (unsigned long long)cd.size, (unsigned long long)md.offset);

	r = lkpi_dev_mmap(f, md.offset, cd.size, 3, &va);
	CHECK(r == 0, "lkpi_dev_mmap: %ld", r);
	if (r != 0)
		goto destroy;
	px = va;
	n = cd.size / 4;
	for (i = 0; i < n; i++)
		px[i] = (uint32_t)(i * 2654435761u);
	/* A second mapping of the same object is the same memory. */
	r = lkpi_dev_mmap(f, md.offset, cd.size, 1, &va2);
	CHECK(r == 0, "second lkpi_dev_mmap: %ld", r);
	if (r == 0) {
		px2 = va2;
		CHECK(px2[12345] == (uint32_t)(12345 * 2654435761u) && px2[n - 1] == px[n - 1],
		    "second mapping sees other data");
		CHECK(lkpi_dev_munmap(f, va2) == 0, "munmap of the second mapping");
	}

	fb.width = cd.width;
	fb.height = cd.height;
	fb.pitch = cd.pitch;
	fb.bpp = 32;
	fb.depth = 24;
	fb.handle = cd.handle;
	r = lkpi_dev_ioctl(f, L_IOWR(0xae, struct drm_mode_fb_cmd), &fb);
	CHECK(r == 0 && fb.fb_id != 0, "ADDFB: %ld", r);
	if (r != 0)
		goto unmap;

	sc.crtc_id = crtc_id;
	sc.fb_id = fb.fb_id;
	sc.set_connectors_ptr = (uintptr_t)&conn_id;
	sc.count_connectors = 1;
	sc.mode = *mode;
	sc.mode_valid = 1;
	r = lkpi_dev_ioctl(f, L_IOWR(0xa2, struct drm_mode_crtc), &sc);
	CHECK(r == 0, "SETCRTC %s: %ld", mode->name, r);

	/* Flip to the same fb with an event; it must arrive through notify + read. */
	t_notified = 0;
	lkpi_dev_set_notify(f, t_notify, NULL);
	CHECK((lkpi_dev_poll(f) & LKPI_POLLIN) == 0, "readable before the flip");
	pf.crtc_id = crtc_id;
	pf.fb_id = fb.fb_id;
	pf.flags = DRM_MODE_PAGE_FLIP_EVENT;
	pf.user_data = 0x1234abcd;
	r = lkpi_dev_ioctl(f, L_IOWR(0xb0, struct drm_mode_crtc_page_flip), &pf);
	CHECK(r == 0, "PAGE_FLIP: %ld", r);
	t0 = lkpi_host_monotonic_ns();
	while (!t_notified && lkpi_host_monotonic_ns() - t0 < 1000000000LL)
		lkpi_host_sleep_ns(1000000);
	CHECK(t_notified, "no notify for the flip event");
	CHECK(lkpi_dev_poll(f) & LKPI_POLLIN, "poll not readable after the flip");
	r = lkpi_dev_read(f, &ev, sizeof(ev));
	CHECK(r == sizeof(ev) && ev.base.type == DRM_EVENT_FLIP_COMPLETE && ev.user_data == 0x1234abcd,
	    "flip event: read %ld, type %u, user_data %#llx", r, ev.base.type, (unsigned long long)ev.user_data);
	lkpi_dev_set_notify(f, NULL, NULL);

	/* Off again, then drop the fb. */
	memset(&sc, 0, sizeof(sc));
	sc.crtc_id = crtc_id;
	r = lkpi_dev_ioctl(f, L_IOWR(0xa2, struct drm_mode_crtc), &sc);
	CHECK(r == 0, "SETCRTC off: %ld", r);
	fb_id = fb.fb_id;
	r = lkpi_dev_ioctl(f, L_IOWR(0xaf, unsigned int), &fb_id);
	CHECK(r == 0, "RMFB: %ld", r);
unmap:
	CHECK(lkpi_dev_munmap(f, va) == 0, "munmap");
destroy:
	dd.handle = cd.handle;
	r = lkpi_dev_ioctl(f, L_IOWR(0xb4, struct drm_mode_destroy_dumb), &dd);
	CHECK(r == 0, "DESTROY_DUMB: %ld", r);
	CHECK(t_bo_count == 0, "%d buffer objects left", t_bo_count);
}

static bool
node_exists(const char *name)
{
	static char names[16384];
	unsigned long n = lkpi_dev_list(names, sizeof(names)), i;

	for (i = 0; i < n && i < sizeof(names); i += strlen(names + i) + 1)
		if (strcmp(names + i, name) == 0)
			return true;
	return false;
}

static void
test_ioctls(struct lkpi_dev_file *f)
{
	char name[32] = "", date[32] = "", desc[64] = "";
	struct drm_version v = {
		.name_len = sizeof(name) - 1, .name = name,
		.date_len = sizeof(date) - 1, .date = date,
		.desc_len = sizeof(desc) - 1, .desc = desc,
	};
	uint32_t crtcs[4], conns[4], encs[4], fbs[4];
	struct drm_mode_card_res res = {
		.fb_id_ptr = (uintptr_t)fbs, .count_fbs = 4,
		.crtc_id_ptr = (uintptr_t)crtcs, .count_crtcs = 4,
		.connector_id_ptr = (uintptr_t)conns, .count_connectors = 4,
		.encoder_id_ptr = (uintptr_t)encs, .count_encoders = 4,
	};
	struct drm_mode_modeinfo modes[64];
	uint32_t cencs[4];
	struct drm_mode_get_connector gc;
	struct drm_get_cap cap = { .capability = DRM_CAP_DUMB_BUFFER };
	char buf[256];
	long r;

	r = lkpi_dev_ioctl(f, L_IOWR(0x00, struct drm_version), &v);
	CHECK(r == 0, "DRM_IOCTL_VERSION: %ld", r);
	if (verbose)
		printf("lkpi-test:   driver %s %d.%d (%s)\n", name, v.version_major, v.version_minor, desc);
	CHECK(strcmp(name, "lkpitest") == 0, "driver name '%s'", name);

	r = lkpi_dev_ioctl(f, L_IOWR(0x0c, struct drm_get_cap), &cap);
	CHECK(r == 0 && cap.value == 1, "GET_CAP(DUMB_BUFFER): %ld, value %llu", r,
	    (unsigned long long)cap.value);

	r = lkpi_dev_ioctl(f, L_IOWR(0xa0, struct drm_mode_card_res), &res);
	CHECK(r == 0, "MODE_GETRESOURCES: %ld", r);
	CHECK(res.count_crtcs == 1 && res.count_connectors == 1 && res.count_encoders == 1,
	    "resources: %u crtcs, %u connectors, %u encoders", res.count_crtcs, res.count_connectors,
	    res.count_encoders);
	if (r != 0 || res.count_connectors != 1)
		return;

	/* As libdrm: count first (count_modes == 0 makes drm probe), then fetch. */
	memset(&gc, 0, sizeof(gc));
	gc.connector_id = conns[0];
	r = lkpi_dev_ioctl(f, L_IOWR(0xa7, struct drm_mode_get_connector), &gc);
	CHECK(r == 0, "MODE_GETCONNECTOR (probe): %ld", r);
	CHECK(gc.count_modes > 0 && gc.count_modes <= ARRAY_SIZE(modes), "probe found %u modes", gc.count_modes);
	memset(&gc, 0, sizeof(gc));
	gc.connector_id = conns[0];
	gc.modes_ptr = (uintptr_t)modes;
	gc.count_modes = ARRAY_SIZE(modes);
	gc.encoders_ptr = (uintptr_t)cencs;
	gc.count_encoders = ARRAY_SIZE(cencs);
	r = lkpi_dev_ioctl(f, L_IOWR(0xa7, struct drm_mode_get_connector), &gc);
	CHECK(r == 0, "MODE_GETCONNECTOR: %ld", r);
	if (verbose)
		printf("lkpi-test:   connector %u: status %u, %u modes, first %s\n", gc.connector_id,
		    gc.connection, gc.count_modes, gc.count_modes ? modes[0].name : "-");
	CHECK(gc.count_modes > 0, "connector has no modes");
	CHECK(gc.count_encoders == 1 && cencs[0] == encs[0], "connector encoders %u", gc.count_encoders);

	if (gc.count_modes > 0)
		test_scanout(f, crtcs[0], conns[0], &modes[0]);

	/* No events queued: a non-blocking read must not block. */
	r = lkpi_dev_read(f, buf, sizeof(buf));
	CHECK(r == -EAGAIN, "read with no events: %ld", r);
	CHECK((lkpi_dev_poll(f) & LKPI_POLLIN) == 0, "poll says readable with no events");
}

void test_drm(void);
bool test_drm_attached(void);

bool
test_drm_attached(void)
{
	return t_dev != NULL;
}

void
test_drm(void)
{
	struct lkpi_dev_file *f;
	device_t dev;
	int r;

	if (t_probe_error == 1) {
		r = linux_pci_register_drm_driver(&t_pci_driver);
		CHECK(r == 0, "register test pci driver: %d", r);
		t_pci.ops.read = t_pci_read;
		t_pci.ops.write = t_pci_write;
		t_pci.cfg[0x00] = T_VENDOR & 0xff;
		t_pci.cfg[0x01] = T_VENDOR >> 8;
		t_pci.cfg[0x02] = T_DEVICE & 0xff;
		t_pci.cfg[0x03] = T_DEVICE >> 8;
		t_pci.cfg[0x0b] = 0x03;		/* display controller */
		STEP("add function");
		dev = lkpi_pci_add_function(t_pci.cfg, 0, 0, 2, 0, &t_pci.ops);
		t_probe_error = t_dev != NULL ? 0 : -1;
		CHECK(dev != NULL && t_dev != NULL, "test driver did not attach");
	}
	if (t_dev == NULL)
		return;
	CHECK(node_exists("dri/card0"), "dri/card0 missing");
	STEP("open");
	r = lkpi_dev_open("dri/card0", LKPI_O_RDWR | LKPI_O_NONBLOCK, &f);
	CHECK(r == 0, "open dri/card0: %d", r);
	if (r != 0)
		return;
	test_ioctls(f);
	lkpi_dev_close(f);
}
