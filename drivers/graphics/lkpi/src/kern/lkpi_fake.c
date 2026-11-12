/*
 * A fake GPU for running the backend without hardware: a KMS-only DRM
 * driver ("lkpitest") on a fake PCI function (1234:1111). One primary
 * plane, CRTC, virtual encoder and connector (modes up to 1920x1200,
 * 1024x768 preferred); shmem-backed GEM dumb buffers mapped by faulting
 * pages in; commits complete at once and send their vblank events.
 *
 * It probes the way i915 does: lkpi_pci_add_function -> vgapci -> "drmn"
 * -> LinuxKPI pci_driver probe -> drm_dev_register -> dri/card0.
 * Used by lkpi-test and by i915d --fake (the scheme without a GPU).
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
#include "lkpi_kern.h"
#include "lkpi_fake.h"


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

int lkpi_fake_bo_count;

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
	lkpi_fake_bo_count--;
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
	lkpi_fake_bo_count++;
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

static int
t_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct drm_device *drm;
	struct t_dev *t;
	int error;

	(void)id;
	t = kzalloc(sizeof(*t), GFP_KERNEL);
	if (t == NULL)
		return -ENOMEM;
	drm = drm_dev_alloc(&t_driver, &pdev->dev);
	if (IS_ERR(drm)) {
		kfree(t);
		return PTR_ERR(drm);
	}
	t->drm = drm;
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
	drm_mode_config_reset(drm);
	if ((error = drm_dev_register(drm, 0)) != 0)
		goto fail;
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

/* ---- attach ---- */

bool
lkpi_fake_gpu_attached(void)
{
	return (t_dev != NULL);
}

int
lkpi_fake_gpu_attach(void)
{
	static bool registered;
	int r;

	if (t_dev != NULL)
		return (0);
	if (!registered) {
		if ((r = linux_pci_register_drm_driver(&t_pci_driver)) != 0)
			return (r);
		registered = true;
	}
	t_pci.ops.read = t_pci_read;
	t_pci.ops.write = t_pci_write;
	t_pci.cfg[0x00] = T_VENDOR & 0xff;
	t_pci.cfg[0x01] = T_VENDOR >> 8;
	t_pci.cfg[0x02] = T_DEVICE & 0xff;
	t_pci.cfg[0x03] = T_DEVICE >> 8;
	t_pci.cfg[0x0b] = 0x03;		/* display controller */
	lkpi_pci_add_function(t_pci.cfg, 0, 0, 2, 0, &t_pci.ops);
	return (t_dev != NULL ? 0 : -ENXIO);
}
