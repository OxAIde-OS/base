/* SPDX-License-Identifier: MIT */
/* <sys/uio.h>: scatter/gather I/O descriptors (sbuf_uionew, uiomove). */
#ifndef _REDOX_SYS_UIO_H_
#define _REDOX_SYS_UIO_H_
#include <redox/misc.h>
/* struct iovec is in redox/base.h. */
enum uio_rw { UIO_READ, UIO_WRITE };
enum uio_seg { UIO_USERSPACE, UIO_SYSSPACE, UIO_NOCOPY };
struct uio {
	struct iovec *uio_iov;
	int uio_iovcnt;
	off_t uio_offset;
	ssize_t uio_resid;
	enum uio_seg uio_segflg;
	enum uio_rw uio_rw;
	struct thread *uio_td;
};
int uiomove(void *cp, int n, struct uio *uio);
#endif
