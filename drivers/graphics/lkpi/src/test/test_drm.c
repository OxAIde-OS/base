/*
 * DRM through the device-node API (lkpi_dev.h), on the fake GPU
 * (src/kern/lkpi_fake.c): ioctls, dumb buffers, mmap, modeset, flips.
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
#include "../kern/lkpi_fake.h"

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
#define L_IOWR(nr, type) ((3u << 30) | ((unsigned)sizeof(type) << 16) | ('d' << 8) | (nr))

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
	CHECK(lkpi_fake_bo_count == 0, "%d buffer objects left", lkpi_fake_bo_count);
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
	return lkpi_fake_gpu_attached();
}

void
test_drm(void)
{
	struct lkpi_dev_file *f;
	int r;

	if (!lkpi_fake_gpu_attached()) {
		r = lkpi_fake_gpu_attach();
		CHECK(r == 0, "fake GPU did not attach: %d", r);
	}
	if (!lkpi_fake_gpu_attached())
		return;
	CHECK(node_exists("dri/card0"), "dri/card0 missing");
	r = lkpi_dev_open("dri/card0", LKPI_O_RDWR | LKPI_O_NONBLOCK, &f);
	CHECK(r == 0, "open dri/card0: %d", r);
	if (r != 0)
		return;
	test_ioctls(f);
	lkpi_dev_close(f);
}
