/*
 * Small kernel services: firmware(9) from files, i2c adapters with a
 * bit-banging fallback, Intel stolen memory, and the facilities Redox
 * doesn't have (debugfs, writeback connectors, HDCP, vt, backlight
 * devices), which do nothing.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/i2c-algo-bit.h>
#include <linux/debugfs.h>
#include <sys/firmware.h>
#include <dev/agp/agp_i810.h>
#include <dev/backlight/backlight.h>
#include <drm/drm_writeback.h>
#include <drm/display/drm_hdcp_helper.h>

#include "lkpi_host.h"
#include "lkpi_kern.h"

/* ---- firmware(9): /usr/lib/firmware/<name> ---- */

#define FIRMWARE_DIR "/usr/lib/firmware/"

extern char *getenv(const char *);
extern int *__errno_location(void);

struct fw_image {
	struct firmware fw;
	void *buf;
	int refs;
	struct fw_image *next;
};
static struct mtx fw_mtx;
MTX_SYSINIT(lkpi_fw, &fw_mtx, "lkpi firmware", MTX_DEF);
static struct fw_image *fw_list;

const struct firmware *
firmware_get_flags(const char *name, uint32_t flags)
{
	struct fw_image *im;
	unsigned long size;
	char path[256];
	void *buf;

	mtx_lock(&fw_mtx);
	for (im = fw_list; im != NULL; im = im->next) {
		if (strcmp(im->fw.name, name) == 0) {
			im->refs++;
			mtx_unlock(&fw_mtx);
			return (&im->fw);
		}
	}
	mtx_unlock(&fw_mtx);

	if (strstr(name, "..") != NULL || name[0] == '/')
		return (NULL);
	snprintf(path, sizeof(path), FIRMWARE_DIR "%s", name);
	buf = lkpi_host_read_file(path, &size);
	if (buf == NULL && getenv("NVDRM_DEBUG") != NULL) {
		/*
		 * Diagnose the first-start ENOENT flake. A probed version
		 * suffix fails legitimately, so this reports only under
		 * NVDRM_DEBUG, with errno, and retries once to tell a
		 * transient failure from a missing file.
		 */
		int e = *__errno_location();

		printf("lkpi: firmware open %s failed errno=%d\n", path, e);
		lkpi_host_sleep_ns(300000000LL);
		buf = lkpi_host_read_file(path, &size);
		printf("lkpi: firmware retry %s -> %s\n", path,
		    buf != NULL ? "OK (transient)" : "still missing");
	}
	if (buf == NULL) {
		if ((flags & FIRMWARE_GET_NOWARN) == 0)
			printf("lkpi: firmware %s not found\n", path);
		return (NULL);
	}
	im = kzalloc(sizeof(*im), GFP_KERNEL);
	im->fw.name = kstrdup(name, GFP_KERNEL);
	im->fw.data = buf;
	im->fw.datasize = size;
	im->buf = buf;
	im->refs = 1;
	mtx_lock(&fw_mtx);
	im->next = fw_list;
	fw_list = im;
	mtx_unlock(&fw_mtx);
	return (&im->fw);
}

const struct firmware *
firmware_get(const char *name)
{
	return (firmware_get_flags(name, 0));
}

void
firmware_put(const struct firmware *fp, int flags)
{
	struct fw_image **pp, *im = NULL;

	(void)flags;
	mtx_lock(&fw_mtx);
	for (pp = &fw_list; *pp != NULL; pp = &(*pp)->next) {
		if (&(*pp)->fw == fp) {
			if (--(*pp)->refs == 0) {
				im = *pp;
				*pp = im->next;
			}
			break;
		}
	}
	mtx_unlock(&fw_mtx);
	if (im != NULL) {
		lkpi_host_free(im->buf);
		kfree(im->fw.name);
		kfree(im);
	}
}

/* ---- i2c ---- */

int
lkpi_i2c_add_adapter(struct i2c_adapter *adapter)
{
	(void)adapter;	/* drivers call i2c_transfer on their adapters directly */
	return (0);
}

int
lkpi_i2c_del_adapter(struct i2c_adapter *adapter)
{
	(void)adapter;
	return (0);
}

/*
 * Standard-mode i2c by bit-banging an adapter's algo_data lines (the
 * fallback i915 uses when GMBUS fails).
 */
struct bb {
	struct i2c_algo_bit_data *d;
	int half;		/* half a bit time, us */
};

static void
bb_delay(struct bb *b)
{
	udelay(b->half);
}

static int
bb_scl_high(struct bb *b)
{
	int i;

	b->d->setscl(b->d->data, 1);
	if (b->d->getscl == NULL) {
		bb_delay(b);
		return (0);
	}
	for (i = 0; i < 1000; i++) {	/* clock stretching, up to ~1 ms+ */
		if (b->d->getscl(b->d->data))
			return (0);
		udelay(1);
	}
	return (-ETIMEDOUT);
}

static void
bb_start(struct bb *b)
{
	b->d->setsda(b->d->data, 1);
	bb_scl_high(b);
	b->d->setsda(b->d->data, 0);
	bb_delay(b);
	b->d->setscl(b->d->data, 0);
	bb_delay(b);
}

static void
bb_stop(struct bb *b)
{
	b->d->setsda(b->d->data, 0);
	bb_delay(b);
	bb_scl_high(b);
	b->d->setsda(b->d->data, 1);
	bb_delay(b);
}

/* Returns 0 on ACK, 1 on NACK, <0 on bus error. */
static int
bb_write_byte(struct bb *b, uint8_t v)
{
	int i, ack;

	for (i = 7; i >= 0; i--) {
		b->d->setsda(b->d->data, (v >> i) & 1);
		bb_delay(b);
		if (bb_scl_high(b) != 0)
			return (-ETIMEDOUT);
		bb_delay(b);
		b->d->setscl(b->d->data, 0);
	}
	b->d->setsda(b->d->data, 1);
	bb_delay(b);
	if (bb_scl_high(b) != 0)
		return (-ETIMEDOUT);
	ack = !b->d->getsda(b->d->data);
	bb_delay(b);
	b->d->setscl(b->d->data, 0);
	bb_delay(b);
	return (ack ? 0 : 1);
}

static int
bb_read_byte(struct bb *b, bool ack)
{
	int i, v = 0;

	b->d->setsda(b->d->data, 1);
	for (i = 0; i < 8; i++) {
		bb_delay(b);
		if (bb_scl_high(b) != 0)
			return (-ETIMEDOUT);
		v = v << 1 | (b->d->getsda(b->d->data) ? 1 : 0);
		bb_delay(b);
		b->d->setscl(b->d->data, 0);
	}
	b->d->setsda(b->d->data, ack ? 0 : 1);
	bb_delay(b);
	if (bb_scl_high(b) != 0)
		return (-ETIMEDOUT);
	bb_delay(b);
	b->d->setscl(b->d->data, 0);
	b->d->setsda(b->d->data, 1);
	return (v);
}

int
lkpi_i2cbb_transfer(struct i2c_adapter *adapter, struct i2c_msg *msgs, int nmsgs)
{
	struct bb b = { .d = adapter->algo_data };
	int i, j, r = 0;

	if (b.d == NULL)
		return (-EOPNOTSUPP);
	b.half = b.d->udelay > 0 ? (b.d->udelay + 1) / 2 : 5;
	if (b.d->pre_xfer != NULL && (r = b.d->pre_xfer(adapter)) < 0)
		return (r);
	for (i = 0; i < nmsgs && r >= 0; i++) {
		struct i2c_msg *m = &msgs[i];
		bool rd = (m->flags & I2C_M_RD) != 0;

		if (i == 0 || (m->flags & I2C_M_NOSTART) == 0) {
			bb_start(&b);	/* a repeated start after the first message */
			r = bb_write_byte(&b, (uint8_t)(m->addr << 1 | (rd ? 1 : 0)));
			if (r != 0) {
				r = r > 0 ? -ENXIO : r;
				break;
			}
		}
		for (j = 0; j < m->len && r >= 0; j++) {
			if (rd) {
				r = bb_read_byte(&b, j + 1 < m->len);
				if (r >= 0)
					m->buf[j] = (uint8_t)r;
			} else {
				r = bb_write_byte(&b, m->buf[j]);
				if (r > 0)
					r = -EIO;
			}
		}
	}
	bb_stop(&b);
	if (b.d->post_xfer != NULL)
		b.d->post_xfer(adapter);
	return (r < 0 ? r : nmsgs);
}

/* ---- Intel stolen memory: kern_bus.c (lkpi_intel_stolen_probe) ---- */

/* Pre-gen6 GTT (agp_i810): the SP3 is gen7.5; nothing older is supported. */
struct intel_gtt *
intel_gtt_get(void)
{
	panic("lkpi: pre-gen6 Intel graphics (intel_gtt) is not supported");
}

int
intel_gtt_chipset_flush(void)
{
	panic("lkpi: pre-gen6 Intel graphics (intel_gtt) is not supported");
}

void
intel_gtt_clear_range(unsigned int first_entry, unsigned int num_entries)
{
	(void)first_entry;
	(void)num_entries;
	panic("lkpi: pre-gen6 Intel graphics (intel_gtt) is not supported");
}

void
intel_gtt_install_pte(unsigned int index, vm_paddr_t addr, unsigned int flags)
{
	(void)index;
	(void)addr;
	(void)flags;
	panic("lkpi: pre-gen6 Intel graphics (intel_gtt) is not supported");
}

uint32_t
intel_gtt_read_pte(unsigned int entry)
{
	(void)entry;
	panic("lkpi: pre-gen6 Intel graphics (intel_gtt) is not supported");
}

/* ---- facilities Redox doesn't have: no-ops ---- */

struct dentry *
debugfs_create_dir(const char *name, struct dentry *parent)
{
	(void)name;
	(void)parent;
	return (NULL);
}

struct dentry *
debugfs_create_file(const char *name, umode_t mode, struct dentry *parent, void *data,
    const struct file_operations *fops)
{
	(void)name;
	(void)mode;
	(void)parent;
	(void)data;
	(void)fops;
	return (NULL);
}

struct dentry *
debugfs_create_file_unsafe(const char *name, umode_t mode, struct dentry *parent, void *data,
    const struct file_operations *fops)
{
	return (debugfs_create_file(name, mode, parent, data, fops));
}

void
debugfs_create_bool(const char *name, umode_t mode, struct dentry *parent, bool *value)
{
	(void)name;
	(void)mode;
	(void)parent;
	(void)value;
}

void
debugfs_create_atomic_t(const char *name, umode_t mode, struct dentry *parent, atomic_t *value)
{
	(void)name;
	(void)mode;
	(void)parent;
	(void)value;
}

void
debugfs_remove(struct dentry *dentry)
{
	(void)dentry;
}

struct intel_gt;
struct intel_gt_debugfs_file;
void intel_gt_debugfs_register(struct intel_gt *gt);
void intel_gt_debugfs_register_files(struct dentry *root, const struct intel_gt_debugfs_file *files,
    unsigned long count, void *data);

void
intel_gt_debugfs_register(struct intel_gt *gt)
{
	(void)gt;
}

void
intel_gt_debugfs_register_files(struct dentry *root, const struct intel_gt_debugfs_file *files,
    unsigned long count, void *data)
{
	(void)root;
	(void)files;
	(void)count;
	(void)data;
}

/* No writeback connectors are ever created, so these are never reached with one. */
struct dma_fence *drm_writeback_get_out_fence(struct drm_writeback_connector *connector);
void drm_writeback_cleanup_job(struct drm_writeback_job *job);

struct dma_fence *
drm_writeback_get_out_fence(struct drm_writeback_connector *connector)
{
	(void)connector;
	return (NULL);
}

void
drm_writeback_cleanup_job(struct drm_writeback_job *job)
{
	(void)job;
}

int
drm_writeback_prepare_job(struct drm_writeback_job *job)
{
	(void)job;
	return (0);
}

int
drm_writeback_set_fb(struct drm_connector_state *cs, struct drm_framebuffer *fb)
{
	(void)cs;
	(void)fb;
	return (-EINVAL);
}

/* HDCP (drm_hdcp_helper.c is GPL-only): no content protection property. */
int
drm_hdcp_check_ksvs_revoked(struct drm_device *dev, u8 *ksvs, u32 ksv_count)
{
	(void)dev;
	(void)ksvs;
	(void)ksv_count;
	return (0);
}

int
drm_connector_attach_content_protection_property(struct drm_connector *connector, bool hdcp_content_type)
{
	(void)connector;
	(void)hdcp_content_type;
	return (0);
}

void
drm_hdcp_update_content_protection(struct drm_connector *connector, u64 val)
{
	(void)connector;
	(void)val;
}

/* FreeBSD vt(4) and backlight(9): the Redox display stack owns those. */
void vt_freeze_main_vd(unsigned long base, unsigned long size);
void vt_unfreeze_main_vd(void);

void
vt_freeze_main_vd(unsigned long base, unsigned long size)
{
	(void)base;
	(void)size;
}

void
vt_unfreeze_main_vd(void)
{
}

/*
 * backlight(9): remember the panel backlight LinuxKPI registers for a
 * driver (i915's intel_backlight), so the daemon can set it through the
 * device's own backlight methods (lkpi_backlight_get/set below), which go
 * through the driver and keep its state consistent.
 */
static device_t lkpi_bl_dev;
kobjop_t lkpi_kobj_find(device_t dev, const char *name);
int lkpi_backlight_get(void);
int lkpi_backlight_set(int percent);

struct cdev *
backlight_register(const char *name, device_t dev)
{
	printf("lkpi: backlight %s registered\n", name);
	lkpi_bl_dev = dev;
	return (NULL);
}

int
backlight_destroy(struct cdev *dev)
{
	(void)dev;
	lkpi_bl_dev = NULL;
	return (0);
}

typedef int backlight_status_t(device_t, struct backlight_props *);

/* Brightness in percent, or a negative errno. */
int
lkpi_backlight_get(void)
{
	struct backlight_props props = { 0 };
	backlight_status_t *f;

	if (lkpi_bl_dev == NULL ||
	    (f = (backlight_status_t *)lkpi_kobj_find(lkpi_bl_dev, "backlight_get_status")) == NULL)
		return (-ENODEV);
	if (f(lkpi_bl_dev, &props) != 0)
		return (-EIO);
	return ((int)props.brightness);
}

int
lkpi_backlight_set(int percent)
{
	struct backlight_props props = { 0 };
	backlight_status_t *f;

	if (lkpi_bl_dev == NULL ||
	    (f = (backlight_status_t *)lkpi_kobj_find(lkpi_bl_dev, "backlight_update_status")) == NULL)
		return (-ENODEV);
	props.brightness = percent < 0 ? 0 : percent > 100 ? 100 : (uint32_t)percent;
	return (-f(lkpi_bl_dev, &props));
}

int
rtp_to_pri(struct rtprio *rtp, struct thread *td)
{
	(void)rtp;
	(void)td;
	return (0);	/* one scheduling class for driver threads */
}
