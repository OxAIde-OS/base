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
	.fop_flags = FOP_UNSIGNED_OFFSET,
};

static const struct drm_driver t_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_ATOMIC,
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
	if (error == 0)
		error = drm_crtc_init_with_planes(drm, &t->crtc, &t->plane, NULL, &t_crtc_funcs, NULL);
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
	CHECK(r == 0 && cap.value == 0, "GET_CAP(DUMB_BUFFER): %ld, value %llu", r,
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
