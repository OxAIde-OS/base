/*
 * Device nodes, Linux files and user copies for the DRM scheme.
 *
 * This replaces the cdev/VFS half of LinuxKPI's linux_compat.c, which sits
 * on FreeBSD's devfs and file table. Here:
 *
 * - register_chrdev() and make_dev_alias() put struct cdevs in a registry
 *   that the scheme opens by name (lkpi_dev_open, see lkpi_dev.h).
 * - An open node is a struct linux_file driven through its
 *   file_operations, as linux_dev_fdopen()/linux_file_*() do on FreeBSD.
 * - A small fd table stands in for the process file table, for the fds
 *   the driver creates itself (dma-buf, sync_file, syncobj). The scheme
 *   turns those into handles.
 * - Driver and scheme share one address space, so "user" copies are
 *   memcpy: the scheme rebuilds each ioctl argument with its pointers
 *   aimed at its own buffers.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/fs.h>
#include <linux/file.h>
#include <linux/poll.h>
#include <linux/cdev.h>
#include <linux/kobject.h>
#include <linux/wait.h>
#include <linux/uaccess.h>
#include <linux/sched.h>
#include <linux/rcupdate.h>
#include <linux/mm.h>
#include <sys/uio.h>
#include <sys/ioccom.h>

#include "lkpi_kern.h"
#include "lkpi_dev.h"

/* From here on "cdev" and "file" are FreeBSD's, as in linux_compat.c. */
#undef cdev
#undef file
#include "lkpi_fileops.h"

/* ---- the registry ---- */

static struct mtx cdev_mtx;
MTX_SYSINIT(lkpi_cdev, &cdev_mtx, "lkpi cdev", MTX_DEF);
static struct cdev *cdev_list;

static struct cdev *
cdev_lookup_locked(const char *name)
{
	struct cdev *c;

	for (c = cdev_list; c != NULL; c = c->si_next)
		if (strcmp(c->si_name, name) == 0)
			return (c);
	return (NULL);
}

static int
cdev_insert(struct cdev *c, bool checkname)
{
	mtx_lock(&cdev_mtx);
	if (cdev_lookup_locked(c->si_name) != NULL) {
		mtx_unlock(&cdev_mtx);
		if (checkname)
			return (EEXIST);
		panic("lkpi: duplicate device node %s", c->si_name);
	}
	c->si_next = cdev_list;
	cdev_list = c;
	mtx_unlock(&cdev_mtx);
	return (0);
}

static void
cdev_remove(struct cdev *c)
{
	struct cdev **pp;

	mtx_lock(&cdev_mtx);
	for (pp = &cdev_list; *pp != NULL; pp = &(*pp)->si_next) {
		if (*pp == c) {
			*pp = c->si_next;
			break;
		}
	}
	mtx_unlock(&cdev_mtx);
}

static struct cdev *
cdev_new(struct linux_cdev *ldev, uid_t uid, gid_t gid, int mode, const char *fmt, va_list ap)
{
	struct cdev *c;

	c = kzalloc(sizeof(*c), GFP_KERNEL);
	if (c == NULL)
		return (NULL);
	vsnprintf(c->si_name, sizeof(c->si_name), fmt, ap);
	c->si_drv1 = ldev;
	c->si_rdev = ldev != NULL ? ldev->dev : 0;
	c->si_uid = uid;
	c->si_gid = gid;
	c->si_mode = mode;
	c->si_vnode.v_rdev = c;
	return (c);
}

static struct cdev *
cdev_new_f(struct linux_cdev *ldev, uid_t uid, gid_t gid, int mode, const char *fmt, ...)
{
	struct cdev *c;
	va_list ap;

	va_start(ap, fmt);
	c = cdev_new(ldev, uid, gid, mode, fmt, ap);
	va_end(ap);
	return (c);
}

void
destroy_dev(struct cdev *c)
{
	struct cdev *a, *next;

	if (c == NULL)
		return;
	cdev_remove(c);
	/* Aliases go with their target, as devfs does. */
	mtx_lock(&cdev_mtx);
	for (a = cdev_list; a != NULL; a = next) {
		next = a->si_next;
		if (a->si_parent == c) {
			a->si_parent = NULL;	/* orphaned: open fails */
			a->si_drv1 = NULL;
		}
	}
	mtx_unlock(&cdev_mtx);
	kfree(c);
}

int
make_dev_alias_p(int flags, struct cdev **cdev, struct cdev *old, const char *fmt, ...)
{
	struct cdev *c;
	va_list ap;
	int error;

	va_start(ap, fmt);
	c = cdev_new(old->si_drv1, old->si_uid, old->si_gid, old->si_mode, fmt, ap);
	va_end(ap);
	if (c == NULL)
		return (ENOMEM);
	c->si_parent = old;
	c->si_rdev = old->si_rdev;
	error = cdev_insert(c, (flags & MAKEDEV_CHECKNAME) != 0);
	if (error != 0) {
		kfree(c);
		return (error);
	}
	*cdev = c;
	return (0);
}

const char *
devtoname(struct cdev *c)
{
	return (c->si_name);
}

dev_t
dev2udev(struct cdev *c)
{
	return (c == NULL ? (dev_t)-1 : c->si_rdev);
}

/* ---- register_chrdev ---- */

/*
 * The linux_cdev of a registered minor. Freed when the minor is
 * unregistered and no open file holds it (refs).
 */
static void
ldev_deref(struct linux_cdev *ldev)
{
	if (refcount_release(&ldev->refs))
		kfree(ldev);
}

static void
ldev_release(struct kobject *kobj)
{
	struct linux_cdev *ldev = container_of(kobj, struct linux_cdev, kobj);

	if (ldev->cdev != NULL) {
		destroy_dev(ldev->cdev);
		ldev->cdev = NULL;
	}
	ldev_deref(ldev);
}

static const struct kobj_type ldev_ktype = {
	.release = ldev_release,
};

static int
register_one(unsigned int major, unsigned int minor, const char *name, const struct file_operations *fops,
    uid_t uid, gid_t gid, int mode, bool numbered)
{
	struct linux_cdev *ldev;
	struct cdev *c;
	int error;

	ldev = kzalloc(sizeof(*ldev), GFP_KERNEL);
	if (ldev == NULL)
		return (-ENOMEM);
	kobject_init(&ldev->kobj, &ldev_ktype);
	ldev->refs = 1;
	ldev->ops = fops;
	ldev->dev = MKDEV(major, minor);
	kobject_set_name(&ldev->kobj, "%s", name);
	c = numbered ? cdev_new_f(ldev, uid, gid, mode, "%s/%u", name, minor) :
	    cdev_new_f(ldev, uid, gid, mode, "%s", name);
	if (c == NULL) {
		kobject_put(&ldev->kobj);
		return (-ENOMEM);
	}
	error = cdev_insert(c, true);
	if (error != 0) {
		kfree(c);
		kobject_put(&ldev->kobj);
		return (-error);
	}
	ldev->cdev = c;
	return (0);
}

int
__register_chrdev(unsigned int major, unsigned int baseminor, unsigned int count, const char *name,
    const struct file_operations *fops)
{
	unsigned int i;
	int ret;

	/* Linux names all minors after the driver; numbered keeps them apart. */
	for (i = baseminor; i < baseminor + count; i++)
		if ((ret = register_one(major, i, name, fops, 0, 0, 0700, count > 1)) != 0)
			return (ret);
	return (0);
}

int
__register_chrdev_p(unsigned int major, unsigned int baseminor, unsigned int count, const char *name,
    const struct file_operations *fops, uid_t uid, gid_t gid, int mode)
{
	unsigned int i;
	int ret;

	for (i = baseminor; i < baseminor + count; i++)
		if ((ret = register_one(major, i, name, fops, uid, gid, mode, true)) != 0)
			return (ret);
	return (0);
}

struct linux_cdev *
linux_find_cdev(const char *name, unsigned major, unsigned minor)
{
	struct linux_cdev *ldev, *found = NULL;
	struct cdev *c;
	dev_t dev = MKDEV(major, minor);

	mtx_lock(&cdev_mtx);
	for (c = cdev_list; c != NULL; c = c->si_next) {
		ldev = c->si_drv1;
		if (c->si_parent == NULL && ldev != NULL && ldev->dev == dev &&
		    strcmp(kobject_name(&ldev->kobj), name) == 0) {
			found = ldev;
			break;
		}
	}
	mtx_unlock(&cdev_mtx);
	return (found);
}

void
__unregister_chrdev(unsigned int major, unsigned int baseminor, unsigned int count, const char *name)
{
	struct linux_cdev *ldev;
	unsigned int i;

	for (i = baseminor; i < baseminor + count; i++)
		if ((ldev = linux_find_cdev(name, major, i)) != NULL)
			kobject_put(&ldev->kobj);
}

unsigned int
linux_iminor(struct inode *inode)
{
	struct linux_cdev *ldev;

	if (inode == NULL || inode->v_rdev == NULL)
		return (-1U);
	ldev = inode->v_rdev->si_drv1;
	return (ldev == NULL ? -1U : MINOR(ldev->dev));
}

void
devctl_notify(const char *system, const char *subsystem, const char *type, const char *data);

static void (*hotplug_hook)(const char *, const char *, const char *, const char *);

void
lkpi_dev_set_hotplug_hook(void (*hook)(const char *, const char *, const char *, const char *))
{
	hotplug_hook = hook;
}

void
devctl_notify(const char *system, const char *subsystem, const char *type, const char *data)
{
	void (*hook)(const char *, const char *, const char *, const char *) = hotplug_hook;

	if (hook != NULL)
		hook(system, subsystem, type, data);
}

/* ---- Linux files ---- */

struct linux_file *
linux_file_alloc(void)
{
	struct linux_file *filp;

	filp = kzalloc(sizeof(*filp), GFP_KERNEL);
	if (filp == NULL)
		return (NULL);
	filp->f_count = 1;
	spin_lock_init(&filp->f_kqlock);
	return (filp);
}

static void poll_dequeue(struct linux_file *filp);

/* The last reference to a file opened through a cdev or alloc_file(). */
static void
linux_file_destroy(struct linux_file *filp)
{
	poll_dequeue(filp);
	if (filp->f_op != NULL && filp->f_op->release != NULL)
		filp->f_op->release(filp->f_vnode, filp);
	if (filp->f_shmem != NULL)
		vm_object_deallocate(filp->f_shmem);
	if (filp->f_cdev != NULL)
		ldev_deref(filp->f_cdev);
	kfree_rcu(filp, rcu);
}

void
linux_file_free(struct linux_file *filp)
{
	if (filp->_file == NULL)
		linux_file_destroy(filp);
	else
		fdrop(filp->_file, curthread);	/* linuxfileops.fo_close frees it */
}

static int
linux_get_file_ref(struct linux_file *f)
{
	return (refcount_acquire_if_not_zero(f->_file == NULL ? &f->f_count : &f->_file->f_count));
}

struct linux_file *
get_file_active(struct linux_file **fp)
{
	struct linux_file *f;

	rcu_read_lock();
	f = READ_ONCE(*fp);
	if (f != NULL && !linux_get_file_ref(f))
		f = NULL;
	rcu_read_unlock();
	return (f);
}

void
vma_set_file(struct vm_area_struct *vma, struct linux_file *file)
{
	struct linux_file *old;

	get_file(file);
	old = vma->vm_file;
	vma->vm_file = file;
	if (old != NULL)
		fput(old);
}

/* ---- poll ----
 *
 * One wait-queue entry per file, as in LinuxKPI: the first poll_wait() on
 * a file hooks it onto that queue for the life of the file. A wakeup fires
 * the scheme's notify hook if poll armed it.
 */

struct lkpi_dev_map;
struct lkpi_dev_file {
	struct linux_file *filp;
	void (*notify)(void *);
	void *cookie;
	atomic_t armed;
	struct lkpi_dev_map *maps;	/* kern_vm.c: client mappings */
};

struct linux_file *lkpi_dev_filp(struct lkpi_dev_file *f);
struct lkpi_dev_map **lkpi_dev_maps(struct lkpi_dev_file *f);
void lkpi_dev_unmap_all(struct lkpi_dev_file *f);

struct linux_file *
lkpi_dev_filp(struct lkpi_dev_file *f)
{
	return (f->filp);
}

struct lkpi_dev_map **
lkpi_dev_maps(struct lkpi_dev_file *f)
{
	return (&f->maps);
}

static int
poll_wake_fn(wait_queue_t *wq, unsigned int mode, int flags, void *key)
{
	struct linux_file *filp = container_of(wq, struct linux_file, f_wait_queue.wq);

	(void)mode;
	(void)flags;
	(void)key;
	linux_poll_wakeup(filp);
	return (1);
}

void
linux_poll_wait(struct linux_file *filp, wait_queue_head_t *wqh, poll_table *p)
{
	(void)p;
	if (atomic_cmpxchg(&filp->f_wait_queue.state, LINUX_FWQ_STATE_INIT, LINUX_FWQ_STATE_QUEUED) !=
	    LINUX_FWQ_STATE_INIT)
		return;
	filp->f_wait_queue.wqh = wqh;
	filp->f_wait_queue.wq.flags = 0;
	filp->f_wait_queue.wq.private = NULL;
	filp->f_wait_queue.wq.func = poll_wake_fn;
	add_wait_queue(wqh, &filp->f_wait_queue.wq);
}

static void
poll_dequeue(struct linux_file *filp)
{
	if (atomic_xchg(&filp->f_wait_queue.state, LINUX_FWQ_STATE_INIT) == LINUX_FWQ_STATE_QUEUED)
		remove_wait_queue(filp->f_wait_queue.wqh, &filp->f_wait_queue.wq);
}

void
linux_poll_wakeup(struct linux_file *filp)
{
	struct lkpi_dev_file *df;

	if (filp == NULL)
		return;
	/* f_sigio is free on Redox (no SIGIO): it carries the scheme handle. */
	df = (struct lkpi_dev_file *)filp->f_sigio;
	if (df != NULL && df->notify != NULL && atomic_cmpxchg(&df->armed, 1, 0) == 1)
		df->notify(df->cookie);
}

/* ---- the fd table (driver-created fds: dma-buf, sync_file, syncobj) ---- */

static int
linux_fo_close(struct file *fp, struct thread *td)
{
	struct linux_file *filp = fp->f_data;

	(void)td;
	filp->_file = NULL;
	linux_file_destroy(filp);
	return (0);
}

const struct fileops linuxfileops = {
	.fo_close = linux_fo_close,
};

#define LKPI_NFD 1024
static struct mtx fd_mtx;
MTX_SYSINIT(lkpi_fd, &fd_mtx, "lkpi fd", MTX_DEF);
static struct file *fd_table[LKPI_NFD];

int
falloc(struct thread *td, struct file **resultfp, int *resultfd, int flags)
{
	struct file *fp;
	int fd;

	(void)td;
	(void)flags;
	fp = kzalloc(sizeof(*fp), GFP_KERNEL);
	if (fp == NULL)
		return (ENOMEM);
	fp->f_count = 2;	/* the table's and the caller's */
	mtx_lock(&fd_mtx);
	for (fd = 0; fd < LKPI_NFD && fd_table[fd] != NULL; fd++)
		;
	if (fd == LKPI_NFD) {
		mtx_unlock(&fd_mtx);
		kfree(fp);
		return (EMFILE);
	}
	fd_table[fd] = fp;
	mtx_unlock(&fd_mtx);
	*resultfp = fp;
	if (resultfd != NULL)
		*resultfd = fd;
	return (0);
}

int
fget_unlocked(struct thread *td, int fd, cap_rights_t *needrightsp, struct file **fpp)
{
	struct file *fp;

	(void)td;
	(void)needrightsp;
	if (fd < 0 || fd >= LKPI_NFD)
		return (EBADF);
	mtx_lock(&fd_mtx);
	fp = fd_table[fd];
	if (fp != NULL)
		refcount_acquire(&fp->f_count);
	mtx_unlock(&fd_mtx);
	if (fp == NULL)
		return (EBADF);
	*fpp = fp;
	return (0);
}

void
finit(struct file *fp, u_int flag, short type, void *data, const struct fileops *ops)
{
	fp->f_flag = flag;
	fp->f_type = type;
	fp->f_data = data;
	fp->f_ops = __DECONST(struct fileops *, ops);
}

void
fdrop(struct file *fp, struct thread *td)
{
	if (!refcount_release(&fp->f_count))
		return;
	if (fp->f_ops != NULL && fp->f_ops->fo_close != NULL)
		fp->f_ops->fo_close(fp, td);
	kfree(fp);
}

void
fdclose(struct thread *td, struct file *fp, int fd)
{
	mtx_lock(&fd_mtx);
	if (fd >= 0 && fd < LKPI_NFD && fd_table[fd] == fp)
		fd_table[fd] = NULL;
	else
		fp = NULL;
	mtx_unlock(&fd_mtx);
	if (fp != NULL)
		fdrop(fp, td);
}

/*
 * Close a driver-created fd (a dma-buf, sync_file or syncobj fd returned by
 * PRIME_HANDLE_TO_FD / SYNCOBJ_HANDLE_TO_FD): the scheme hands these out as
 * handles of its own and closes them when the client's fd goes away.
 */
int
lkpi_fd_close(int fd)
{
	struct file *fp;

	if (fd < 0 || fd >= LKPI_NFD)
		return (-EBADF);
	mtx_lock(&fd_mtx);
	fp = fd_table[fd];
	mtx_unlock(&fd_mtx);
	if (fp == NULL)
		return (-EBADF);
	fdclose(NULL, fp, fd);
	return (0);
}

cap_rights_t cap_no_rights;

/* No eventfds on Redox yet: DRM_IOCTL_SYNCOBJ_EVENTFD fails with EBADF. */
struct eventfd *
eventfd_get(struct file *fp)
{
	(void)fp;
	return (NULL);
}

void
eventfd_put(struct eventfd *efd)
{
	(void)efd;
}

void
eventfd_signal(struct eventfd *efd)
{
	(void)efd;
}

/* ---- user copies: one address space ---- */

int
copyin(const void *uaddr, void *kaddr, size_t len)
{
	if (uaddr == NULL && len != 0)
		return (EFAULT);
	memcpy(kaddr, uaddr, len);
	return (0);
}

int
copyout(const void *kaddr, void *uaddr, size_t len)
{
	if (uaddr == NULL && len != 0)
		return (EFAULT);
	memcpy(uaddr, kaddr, len);
	return (0);
}

int
copyinstr(const void *uaddr, void *kaddr, size_t len, size_t *done)
{
	const char *s = uaddr;
	char *d = kaddr;
	size_t i;

	if (s == NULL)
		return (EFAULT);
	for (i = 0; i < len; i++) {
		d[i] = s[i];
		if (s[i] == '\0') {
			if (done != NULL)
				*done = i + 1;
			return (0);
		}
	}
	if (done != NULL)
		*done = len;
	return (ENAMETOOLONG);
}

int
linux_copyin(const void *uaddr, void *kaddr, size_t len)
{
	return (-copyin(uaddr, kaddr, len));
}

int
linux_copyout(const void *kaddr, void *uaddr, size_t len)
{
	return (-copyout(kaddr, uaddr, len));
}

int
linux_access_ok(const void *uaddr, size_t len)
{
	uintptr_t s = (uintptr_t)uaddr, e = s + len;

	return (s == e || (s != 0 && e > s));
}

int
uiomove(void *cp, int n, struct uio *uio)
{
	char *p = cp;

	while (n > 0 && uio->uio_resid > 0) {
		struct iovec *iov = uio->uio_iov;
		size_t cnt;

		if (uio->uio_iovcnt <= 0)
			return (EFAULT);
		cnt = iov->iov_len;
		if (cnt == 0) {
			uio->uio_iov++;
			uio->uio_iovcnt--;
			continue;
		}
		if (cnt > (size_t)n)
			cnt = n;
		if (uio->uio_rw == UIO_READ)
			memcpy(iov->iov_base, p, cnt);
		else
			memcpy(p, iov->iov_base, cnt);
		iov->iov_base = (char *)iov->iov_base + cnt;
		iov->iov_len -= cnt;
		uio->uio_resid -= cnt;
		uio->uio_offset += cnt;
		p += cnt;
		n -= cnt;
	}
	return (0);
}

/* ---- the scheme-facing API (lkpi_dev.h) ---- */

unsigned long
lkpi_dev_list(char *buf, unsigned long len)
{
	unsigned long need = 0, l;
	struct cdev *c;

	mtx_lock(&cdev_mtx);
	for (c = cdev_list; c != NULL; c = c->si_next) {
		l = strlen(c->si_name) + 1;
		if (need + l <= len)
			memcpy(buf + need, c->si_name, l);
		need += l;
	}
	mtx_unlock(&cdev_mtx);
	return (need);
}

static void
dev_enter(void)
{
	/* Drivers look at current (pid, comm, credentials). */
	linux_set_current(curthread);
}

int
lkpi_dev_open(const char *name, int flags, struct lkpi_dev_file **out)
{
	struct lkpi_dev_file *df;
	struct linux_cdev *ldev;
	struct linux_file *filp;
	struct cdev *c;
	int error;

	dev_enter();
	mtx_lock(&cdev_mtx);
	c = cdev_lookup_locked(name);
	if (c != NULL && c->si_parent != NULL)
		c = c->si_parent;
	ldev = c != NULL ? c->si_drv1 : NULL;
	if (ldev == NULL) {
		mtx_unlock(&cdev_mtx);
		return (-ENOENT);
	}
	refcount_acquire(&ldev->refs);
	mtx_unlock(&cdev_mtx);

	df = kzalloc(sizeof(*df), GFP_KERNEL);
	filp = linux_file_alloc();
	if (df == NULL || filp == NULL) {
		kfree(df);
		kfree(filp);
		ldev_deref(ldev);
		return (-ENOMEM);
	}
	filp->f_dentry = &filp->f_dentry_store;
	filp->f_op = ldev->ops;
	filp->f_flags = flags & (LKPI_O_NONBLOCK | O_ACCMODE);
	filp->f_mode = (flags & O_ACCMODE) == O_RDONLY ? FMODE_READ :
	    (flags & O_ACCMODE) == O_WRONLY ? FMODE_WRITE : FMODE_READ | FMODE_WRITE;
	filp->f_vnode = &c->si_vnode;
	filp->f_cdev = ldev;
	filp->f_sigio = (struct sigio *)df;
	df->filp = filp;
	if (filp->f_op->open != NULL) {
		error = filp->f_op->open(filp->f_vnode, filp);
		if (error != 0) {
			ldev_deref(ldev);
			kfree(filp);
			kfree(df);
			return (error < 0 ? error : -error);
		}
	}
	*out = df;
	return (0);
}

void
lkpi_dev_close(struct lkpi_dev_file *df)
{
	struct linux_file *filp = df->filp;

	dev_enter();
	df->notify = NULL;
	lkpi_dev_unmap_all(df);
	poll_dequeue(filp);
	filp->f_sigio = NULL;
	fput(filp);
	kfree(df);
}

/* Linux _IOC(dir, type, nr, size) -> FreeBSD's encoding, which the vendor code is built with. */
static u_long
linux_to_bsd_cmd(unsigned int lcmd)
{
	unsigned int dir = lcmd >> 30, size = (lcmd >> 16) & 0x3fff;
	u_long cmd = lcmd & 0xffff;

	if (dir == 0)
		return (cmd | IOC_VOID);
	if (dir & 1)		/* _IOC_WRITE: user -> kernel */
		cmd |= IOC_IN;
	if (dir & 2)		/* _IOC_READ: kernel -> user */
		cmd |= IOC_OUT;
	return (cmd | ((u_long)(size & IOCPARM_MASK) << 16));
}

long
lkpi_dev_ioctl(struct lkpi_dev_file *df, unsigned int linux_cmd, void *arg)
{
	struct linux_file *filp = df->filp;

	if (((linux_cmd >> 16) & 0x3fff) > IOCPARM_MAX)
		return (-EINVAL);
	dev_enter();
	if (filp->f_op->unlocked_ioctl == NULL)
		return (-ENOTTY);
	return (filp->f_op->unlocked_ioctl(filp, linux_to_bsd_cmd(linux_cmd), (unsigned long)arg));
}

long
lkpi_dev_read(struct lkpi_dev_file *df, void *buf, unsigned long len)
{
	struct linux_file *filp = df->filp;
	loff_t off = 0;

	dev_enter();
	if (filp->f_op->read == NULL)
		return (-EINVAL);
	return (filp->f_op->read(filp, buf, len, &off));
}

long
lkpi_dev_write(struct lkpi_dev_file *df, const void *buf, unsigned long len)
{
	struct linux_file *filp = df->filp;
	loff_t off = 0;

	dev_enter();
	if (filp->f_op->write == NULL)
		return (-EINVAL);
	return (filp->f_op->write(filp, buf, len, &off));
}

unsigned int
lkpi_dev_poll(struct lkpi_dev_file *df)
{
	struct linux_file *filp = df->filp;
	static poll_table pt;
	unsigned int mask, r = 0;

	dev_enter();
	if (filp->f_op->poll == NULL)
		return (LKPI_POLLIN | LKPI_POLLOUT);
	/* Arm before polling, so a wakeup in between is not lost. */
	atomic_set(&df->armed, 1);
	mask = filp->f_op->poll(filp, &pt);
	if (mask & (POLLIN | POLLRDNORM))
		r |= LKPI_POLLIN;
	if (mask & (POLLOUT | POLLWRNORM))
		r |= LKPI_POLLOUT;
	if (mask & POLLERR)
		r |= LKPI_POLLERR;
	if (mask & POLLHUP)
		r |= LKPI_POLLHUP;
	if (r != 0)
		atomic_set(&df->armed, 0);
	return (r);
}

void
lkpi_dev_set_notify(struct lkpi_dev_file *df, void (*notify)(void *), void *cookie)
{
	df->cookie = cookie;
	df->notify = notify;
}
