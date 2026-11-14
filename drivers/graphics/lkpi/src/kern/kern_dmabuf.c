/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * dma-buf core for LinuxKPI on Redox.
 *
 * Follows drm-kmod's drivers/dma-buf/dma-buf.c (Copyright (c) 2016 Matt Macy,
 * BSD-2-Clause), moved from FreeBSD's struct fileops/finstall onto this
 * host's driver fd table (kern_cdev.c). A dma-buf is a struct file in that
 * table; i915d hands the fd out as a handle of its render scheme, so a
 * client gets an ordinary Redox fd it can pass to other processes, and
 * closing it closes the table entry.
 *
 * Covered: export, fd, get/put (PRIME between clients of the same driver,
 * where the importer finds its own object and takes a reference). Device
 * attachments, CPU mapping of a dma-buf fd and its sync_file ioctls return
 * errors for now instead of aborting the daemon.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/fs.h>
#include <linux/file.h>
#include <linux/err.h>
#include <linux/refcount.h>
#include <linux/dma-buf.h>
#include <linux/dma-resv.h>

#include "lkpi_kern.h"

/* FreeBSD struct file (the driver fd table), not linux_file. */
#undef file
#include "lkpi_fileops.h"

#define DTYPE_DMABUF 100

/* A dma-buf with its own reference count and, if the exporter gave none,
 * its own reservation object. */
struct lkpi_dmabuf {
	struct dma_buf db;
	refcount_t ref;
	bool own_resv;
	struct dma_resv resv;
};

#define to_ldb(d) container_of(d, struct lkpi_dmabuf, db)

static int dma_buf_fo_close(struct file *fp, struct thread *td);

static const struct fileops dma_buf_fileops = {
	.fo_close = dma_buf_fo_close,
};

static void
dma_buf_release(struct lkpi_dmabuf *l)
{
	struct dma_buf *db = &l->db;

	if (db->ops->release != NULL)
		db->ops->release(db);
	if (l->own_resv)
		dma_resv_fini(&l->resv);
	kfree(l);
}

/* The fd table's reference: closing the fd puts it. */
static int
dma_buf_fo_close(struct file *fp, struct thread *td)
{
	(void)td;
	dma_buf_put(fp->f_data);
	return (0);
}

struct dma_buf *
dma_buf_export(const struct dma_buf_export_info *exp_info)
{
	const struct dma_buf_ops *ops = exp_info->ops;
	struct lkpi_dmabuf *l;

	if (ops == NULL || ops->map_dma_buf == NULL || ops->unmap_dma_buf == NULL ||
	    ops->release == NULL || (ops->pin == NULL) != (ops->unpin == NULL))
		return (ERR_PTR(-EINVAL));
	l = kzalloc(sizeof(*l), GFP_KERNEL);
	if (l == NULL)
		return (ERR_PTR(-ENOMEM));
	refcount_set(&l->ref, 1);
	l->db.priv = exp_info->priv;
	l->db.ops = ops;
	l->db.size = exp_info->size;
	l->db.exp_name = exp_info->exp_name;
	l->db.owner = exp_info->owner;
	l->db.redox_fd = -1;
	INIT_LIST_HEAD(&l->db.attachments);
	if (exp_info->resv != NULL) {
		l->db.resv = exp_info->resv;
	} else {
		dma_resv_init(&l->resv);
		l->own_resv = true;
		l->db.resv = &l->resv;
	}
	return (&l->db);
}

/* Install the dma-buf in the fd table; the table takes over the caller's
 * reference (as fd_install does on Linux). */
int
dma_buf_fd(struct dma_buf *db, int flags)
{
	struct file *fp;
	int err, fd;

	(void)flags;	/* close-on-exec belongs to the client's Redox fd */
	if (db == NULL)
		return (-EINVAL);
	err = falloc(NULL, &fp, &fd, 0);
	if (err != 0)
		return (-err);
	finit(fp, 0, DTYPE_DMABUF, db, &dma_buf_fileops);
	db->redox_fd = fd;
	/* falloc returned the table's reference and ours; keep the table's. */
	fp->f_count = 1;
	return (fd);
}

struct dma_buf *
dma_buf_get(int fd)
{
	struct file *fp;
	struct dma_buf *db;
	int err;

	err = fget_unlocked(NULL, fd, NULL, &fp);
	if (err != 0)
		return (ERR_PTR(-err));
	if (fp->f_ops != &dma_buf_fileops) {
		fdrop(fp, NULL);
		return (ERR_PTR(-EINVAL));
	}
	db = fp->f_data;
	get_dma_buf(db);
	fdrop(fp, NULL);
	return (db);
}

/* The size of the dma-buf behind a driver fd, or a negative errno. */
long
lkpi_dmabuf_size(int fd)
{
	struct dma_buf *db = dma_buf_get(fd);
	long size;

	if (IS_ERR(db))
		return (PTR_ERR(db));
	size = (long)db->size;
	dma_buf_put(db);
	return (size);
}

void
get_dma_buf(struct dma_buf *db)
{
	refcount_inc(&to_ldb(db)->ref);
}

void
dma_buf_put(struct dma_buf *db)
{
	if (db != NULL && refcount_dec_and_test(&to_ldb(db)->ref))
		dma_buf_release(to_ldb(db));
}

/* ---- not needed for sharing between clients of one driver yet ---- */

struct dma_buf_attachment *
dma_buf_dynamic_attach(struct dma_buf *db, struct device *dev,
    const struct dma_buf_attach_ops *importer_ops, void *importer_priv)
{
	(void)db; (void)dev; (void)importer_ops; (void)importer_priv;
	return (ERR_PTR(-EOPNOTSUPP));
}

struct dma_buf_attachment *
dma_buf_attach(struct dma_buf *db, struct device *dev)
{
	return (dma_buf_dynamic_attach(db, dev, NULL, NULL));
}

void
dma_buf_detach(struct dma_buf *db, struct dma_buf_attachment *dba)
{
	(void)db; (void)dba;
}

int
dma_buf_pin(struct dma_buf_attachment *dba)
{
	(void)dba;
	return (-EOPNOTSUPP);
}

void
dma_buf_unpin(struct dma_buf_attachment *dba)
{
	(void)dba;
}

struct sg_table *
dma_buf_map_attachment(struct dma_buf_attachment *dba, enum dma_data_direction dir)
{
	(void)dba; (void)dir;
	return (ERR_PTR(-EOPNOTSUPP));
}

struct sg_table *
dma_buf_map_attachment_unlocked(struct dma_buf_attachment *dba, enum dma_data_direction dir)
{
	return (dma_buf_map_attachment(dba, dir));
}

void
dma_buf_unmap_attachment(struct dma_buf_attachment *dba, struct sg_table *sgt,
    enum dma_data_direction dir)
{
	(void)dba; (void)sgt; (void)dir;
}

void
dma_buf_unmap_attachment_unlocked(struct dma_buf_attachment *dba, struct sg_table *sgt,
    enum dma_data_direction dir)
{
	(void)dba; (void)sgt; (void)dir;
}

void
dma_buf_move_notify(struct dma_buf *db)
{
	(void)db;
}

int
dma_buf_begin_cpu_access(struct dma_buf *db, enum dma_data_direction dir)
{
	return (db->ops->begin_cpu_access != NULL ? db->ops->begin_cpu_access(db, dir) : 0);
}

int
dma_buf_end_cpu_access(struct dma_buf *db, enum dma_data_direction dir)
{
	return (db->ops->end_cpu_access != NULL ? db->ops->end_cpu_access(db, dir) : 0);
}

int
dma_buf_mmap(struct dma_buf *db, struct vm_area_struct *vma, unsigned long pgoff)
{
	(void)db; (void)vma; (void)pgoff;
	return (-EOPNOTSUPP);
}

int
dma_buf_vmap(struct dma_buf *db, struct iosys_map *map)
{
	return (db->ops->vmap != NULL ? db->ops->vmap(db, map) : -EOPNOTSUPP);
}

void
dma_buf_vunmap(struct dma_buf *db, struct iosys_map *map)
{
	if (db->ops->vunmap != NULL)
		db->ops->vunmap(db, map);
}

int
dma_buf_vmap_unlocked(struct dma_buf *db, struct iosys_map *map)
{
	return (dma_buf_vmap(db, map));
}

void
dma_buf_vunmap_unlocked(struct dma_buf *db, struct iosys_map *map)
{
	dma_buf_vunmap(db, map);
}
