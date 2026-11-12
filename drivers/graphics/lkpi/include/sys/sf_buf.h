/* SPDX-License-Identifier: MIT */
/*
 * sf_buf(9) for the Redox LinuxKPI backend. Every page we own has a
 * permanent mapping (PMAP_HAS_DMAP), so an sf_buf is just the page and
 * kva is PHYS_TO_DMAP of it. LinuxKPI only uses it from kmap paths.
 */
#ifndef _REDOX_SYS_SF_BUF_H_
#define _REDOX_SYS_SF_BUF_H_

#include <redox/vm.h>

#define SFB_CATCH      1
#define SFB_NOWAIT     4
#define SFB_CPUPRIVATE 8

struct sf_buf;

static inline struct sf_buf *
sf_buf_alloc(struct vm_page *m, int flags)
{
	(void)flags;
	return ((struct sf_buf *)m);
}

static inline void
sf_buf_free(struct sf_buf *sf)
{
	(void)sf;
}

static inline vm_offset_t
sf_buf_kva(struct sf_buf *sf)
{
	return (PHYS_TO_DMAP(VM_PAGE_TO_PHYS((struct vm_page *)sf)));
}

static inline struct vm_page *
sf_buf_page(struct sf_buf *sf)
{
	return ((struct vm_page *)sf);
}

#endif
