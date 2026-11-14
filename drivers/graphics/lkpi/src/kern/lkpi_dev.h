/*
 * Device-node API for the DRM scheme: open a node LinuxKPI registered
 * (register_chrdev + make_dev_alias, e.g. "dri/card0"), then drive it
 * through its Linux file_operations. Plain C types only, so the scheme side
 * (Rust or the test) can use it without the compat headers.
 *
 * Errors are negative errno values. Every call may block in the driver;
 * the scheme makes reads non-blocking by opening with LKPI_O_NONBLOCK and
 * learns about readiness through the notify hook.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#ifndef LKPI_DEV_H
#define LKPI_DEV_H

#define LKPI_O_RDONLY	0x0000
#define LKPI_O_WRONLY	0x0001
#define LKPI_O_RDWR	0x0002
#define LKPI_O_NONBLOCK	0x0004

#define LKPI_POLLIN	0x0001
#define LKPI_POLLOUT	0x0004
#define LKPI_POLLERR	0x0008
#define LKPI_POLLHUP	0x0010

struct lkpi_dev_file;

/* Names of the registered nodes, NUL-separated; returns the bytes needed. */
unsigned long lkpi_dev_list(char *buf, unsigned long len);

/* Open the node called name. flags: LKPI_O_*. */
int lkpi_dev_open(const char *name, int flags, struct lkpi_dev_file **out);
/* Drop the opener's reference; release() runs when the last one goes. */
void lkpi_dev_close(struct lkpi_dev_file *f);

/*
 * ioctl with a Linux-encoded command (_IOC(dir, type, nr, size) as in the
 * Linux uapi headers). arg points at the argument struct in this process;
 * any user pointers inside it must point into this process too.
 */
long lkpi_dev_ioctl(struct lkpi_dev_file *f, unsigned int linux_cmd, void *arg);
long lkpi_dev_read(struct lkpi_dev_file *f, void *buf, unsigned long len);
long lkpi_dev_write(struct lkpi_dev_file *f, const void *buf, unsigned long len);

/*
 * Map [offset, offset + size) of the file (a DRM mmap offset) for a
 * client: runs the driver's mmap and faults every page in, then returns
 * one range of this process in *va, which the scheme hands to the kernel
 * (mmap_prep). The mapping keeps the driver object alive until
 * lkpi_dev_munmap(va) or close. -ENOTSUP: the pages are neither one
 * object's range nor a contiguous device range.
 * prot: 1 read, 2 write.
 */
int lkpi_dev_mmap(struct lkpi_dev_file *f, unsigned long long offset, unsigned long size, int prot,
    void **va);
int lkpi_dev_munmap(struct lkpi_dev_file *f, void *va);

/* Close a driver-created fd (dma-buf, sync_file, syncobj); -EBADF if none. */
int lkpi_fd_close(int fd);

/* The size of the dma-buf behind a driver fd, or a negative errno. */
long lkpi_dmabuf_size(int fd);

/*
 * Current readiness (LKPI_POLL*). Also arms the notify hook: the next wakeup
 * on the queue the driver polls calls notify(cookie) once; poll again to
 * re-arm. notify runs on a driver thread with locks held: only post a
 * message from it.
 */
unsigned int lkpi_dev_poll(struct lkpi_dev_file *f);
void lkpi_dev_set_notify(struct lkpi_dev_file *f, void (*notify)(void *cookie), void *cookie);

/*
 * Connector hotplug (drm_sysfs -> devctl_notify("DRM", "CONNECTOR",
 * "HOTPLUG", ...)). Runs on a driver thread, possibly under driver locks:
 * only post a message from it.
 */
void lkpi_dev_set_hotplug_hook(void (*hook)(const char *system, const char *subsystem,
    const char *type, const char *data));

#endif
