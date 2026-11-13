/*
 * busdma(9) and physically contiguous memory.
 *
 * Redox gives a driver no IOMMU mapping of its own: a bus address is the
 * physical address. Every tag maps 1:1, a map is one segment, and syncs
 * are compiler/CPU fences (x86 DMA is cache coherent). Contiguous memory
 * comes from the memory scheme (lkpi_host_dma_alloc) and is checked
 * against the caller's address window, alignment and boundary.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <redox/kern.h>
#include <redox/misc.h>
#include <redox/bus.h>
#include <redox/vm.h>

#include "lkpi_host.h"
#include "lkpi_kern.h"

/* ---- contiguous memory ---- */

#define CPAGE 4096UL

/* Live contiguous allocations, so frees and vtophys need no syscall. */
struct contig {
	void *va;
	vm_paddr_t pa;
	u_long size;
	struct contig *next;
};
static struct mtx contig_mtx;
MTX_SYSINIT(lkpi_contig, &contig_mtx, "lkpi contig", MTX_DEF);
static struct contig *contig_list;

static bool
contig_fits(vm_paddr_t pa, u_long size, vm_paddr_t low, vm_paddr_t high, u_long align, vm_paddr_t boundary)
{
	if (pa < low || pa + size - 1 > high)
		return false;
	if (align > 1 && (pa & (align - 1)) != 0)
		return false;
	if (boundary != 0 && (pa & ~(boundary - 1)) != ((pa + size - 1) & ~(boundary - 1)))
		return false;
	return true;
}

/*
 * One allocation meeting the constraints. Alignment beyond a page is met by
 * over-allocating and keeping the aligned part (the rest stays mapped
 * until the block is freed, recorded as one block).
 */
static void *
contig_alloc(u_long size, int flags, vm_paddr_t low, vm_paddr_t high, u_long align, vm_paddr_t boundary)
{
	unsigned long long pa;
	struct contig *c;
	u_long extra, off;
	void *va;
	int tries;

	size = roundup2(size, CPAGE);
	if (size == 0)
		return NULL;
	if (align < CPAGE)
		align = CPAGE;
	extra = align > CPAGE ? align - CPAGE : 0;
	for (tries = 0; tries < 4; tries++) {
		va = lkpi_host_dma_alloc(size + extra, &pa);
		if (va == NULL)
			return NULL;
		off = (u_long)(roundup2(pa, align) - pa);
		if (contig_fits(pa + off, size, low, high, align, boundary))
			break;
		lkpi_host_dma_free(va, size + extra);
		va = NULL;
	}
	if (va == NULL) {
		printf("lkpi: no contiguous memory of %lu bytes in [%#jx, %#jx] align %#lx boundary %#jx\n",
		    size, (uintmax_t)low, (uintmax_t)high, align, (uintmax_t)boundary);
		return NULL;
	}
	c = lkpi_bsd_malloc(sizeof(*c), M_WAITOK);
	c->va = va;
	c->pa = pa;
	c->size = size + extra;
	mtx_lock(&contig_mtx);
	c->next = contig_list;
	contig_list = c;
	mtx_unlock(&contig_mtx);
	(void)flags;		/* always zeroed, always waits */
	return (char *)va + off;
}

static void
contig_free(void *p)
{
	struct contig **pp, *c = NULL;

	if (p == NULL)
		return;
	mtx_lock(&contig_mtx);
	for (pp = &contig_list; *pp != NULL; pp = &(*pp)->next) {
		if ((char *)p >= (char *)(*pp)->va && (char *)p < (char *)(*pp)->va + (*pp)->size) {
			c = *pp;
			*pp = c->next;
			break;
		}
	}
	mtx_unlock(&contig_mtx);
	if (c == NULL)
		panic("lkpi: contigfree of %p, not a contiguous block", p);
	lkpi_host_dma_free(c->va, c->size);
	lkpi_bsd_free(c);
}

/* For the VM layer's contiguous page runs (kern_vm.c). */
void *
lkpi_contig_alloc(u_long size, vm_paddr_t low, vm_paddr_t high, u_long align, vm_paddr_t boundary,
    vm_paddr_t *pa)
{
	void *va = contig_alloc(size, 0, low, high, align, boundary);

	if (va != NULL)
		*pa = vtophys(va);
	return va;
}

void
lkpi_contig_free(void *va)
{
	contig_free(va);
}

/*
 * Whether p is inside a contiguous block, and how many bytes from p to its
 * end. LinuxKPI's kmalloc takes anything over a page from contigmalloc and
 * kfree hands it to free(9), which on FreeBSD accepts both.
 */
bool
lkpi_contig_owned(const void *p, size_t *usable)
{
	struct contig *c;
	bool found = false;

	mtx_lock(&contig_mtx);
	for (c = contig_list; c != NULL; c = c->next) {
		if ((const char *)p >= (char *)c->va && (const char *)p < (char *)c->va + c->size) {
			if (usable != NULL)
				*usable = (size_t)((char *)c->va + c->size - (const char *)p);
			found = true;
			break;
		}
	}
	mtx_unlock(&contig_mtx);
	return found;
}

void *
lkpi_bsd_contigmalloc(u_long size, int flags, vm_paddr_t low, vm_paddr_t high, u_long align, vm_paddr_t boundary)
{
	return contig_alloc(size, flags, low, high, align, boundary);
}

void
lkpi_bsd_contigfree(void *p, u_long size)
{
	(void)size;
	contig_free(p);
}

void *
contigmalloc_domainset(unsigned long size, struct malloc_type *type, struct domainset *ds, int flags,
    vm_paddr_t low, vm_paddr_t high, unsigned long alignment, vm_paddr_t boundary)
{
	(void)type;
	(void)ds;
	return contig_alloc(size, flags, low, high, alignment, boundary);
}

void *
kmem_alloc_contig(vm_size_t size, int flags, vm_paddr_t low, vm_paddr_t high, u_long alignment,
    vm_paddr_t boundary, vm_memattr_t memattr)
{
	(void)memattr;		/* write-back; the GPU snoops on LLC parts */
	return contig_alloc(size, flags, low, high, alignment, boundary);
}

void
kmem_free(void *addr, vm_size_t size)
{
	(void)size;
	contig_free(addr);
}

vm_paddr_t
vtophys(const volatile void *va)
{
	const char *p = (const char *)(uintptr_t)va;
	struct contig *c;
	vm_paddr_t pa = 0;

	mtx_lock(&contig_mtx);
	for (c = contig_list; c != NULL; c = c->next) {
		if (p >= (char *)c->va && p < (char *)c->va + c->size) {
			pa = c->pa + (vm_paddr_t)(p - (char *)c->va);
			break;
		}
	}
	mtx_unlock(&contig_mtx);
	if (c == NULL) {
		unsigned long long hp = lkpi_host_virt_to_phys(p);

		pa = hp == ~0ULL ? 0 : (vm_paddr_t)hp;
	}
	return pa;
}

/* ---- busdma ---- */

struct bus_dma_tag {
	bus_size_t alignment;
	bus_addr_t boundary;
	bus_addr_t lowaddr;	/* highest address the device reaches */
	bus_size_t maxsize;
	int nsegments;
	bus_size_t maxsegsz;
};

struct bus_dmamap {
	bus_dma_segment_t seg;
	void *mem;		/* bus_dmamem_alloc memory */
};

bus_dma_tag_t
bus_get_dma_tag(device_t dev)
{
	(void)dev;
	return NULL;		/* no parent restrictions */
}

int
bus_dma_tag_create(bus_dma_tag_t parent, bus_size_t alignment, bus_addr_t boundary, bus_addr_t lowaddr,
    bus_addr_t highaddr, bus_dma_filter_t *filtfunc, void *filtfuncarg, bus_size_t maxsize, int nsegments,
    bus_size_t maxsegsz, int flags, bus_dma_lock_t *lockfunc, void *lockfuncarg, bus_dma_tag_t *dmat)
{
	struct bus_dma_tag *t;

	(void)highaddr;
	(void)filtfunc;
	(void)filtfuncarg;
	(void)flags;
	(void)lockfunc;
	(void)lockfuncarg;
	t = lkpi_bsd_malloc(sizeof(*t), M_WAITOK | M_ZERO);
	t->alignment = alignment != 0 ? alignment : 1;
	t->boundary = boundary;
	t->lowaddr = lowaddr;
	t->maxsize = maxsize;
	t->nsegments = nsegments;
	t->maxsegsz = maxsegsz;
	if (parent != NULL) {
		t->lowaddr = MIN(t->lowaddr, parent->lowaddr);
		t->alignment = MAX(t->alignment, parent->alignment);
		if (parent->boundary != 0)
			t->boundary = t->boundary == 0 ? parent->boundary : MIN(t->boundary, parent->boundary);
	}
	*dmat = t;
	return 0;
}

int
bus_dma_tag_destroy(bus_dma_tag_t dmat)
{
	lkpi_bsd_free(dmat);
	return 0;
}

int
bus_dma_tag_set_domain(bus_dma_tag_t dmat, int domain)
{
	(void)dmat;
	(void)domain;
	return 0;
}

static bus_addr_t
tag_lowaddr(bus_dma_tag_t t)
{
	return t != NULL ? t->lowaddr : BUS_SPACE_MAXADDR;
}

/* Identity-mapped when the device reaches the whole buffer. */
bool
bus_dma_id_mapped(bus_dma_tag_t dmat, vm_paddr_t buf, bus_size_t buflen)
{
	return buflen == 0 || buf + buflen - 1 <= tag_lowaddr(dmat);
}

int
bus_dmamap_create(bus_dma_tag_t dmat, int flags, bus_dmamap_t *mapp)
{
	(void)dmat;
	(void)flags;
	*mapp = lkpi_bsd_malloc(sizeof(**mapp), M_WAITOK | M_ZERO);
	return 0;
}

int
bus_dmamap_destroy(bus_dma_tag_t dmat, bus_dmamap_t map)
{
	(void)dmat;
	lkpi_bsd_free(map);
	return 0;
}

int
bus_dmamap_load_phys(bus_dma_tag_t dmat, bus_dmamap_t map, vm_paddr_t paddr, bus_size_t buflen, int flags,
    bus_dma_segment_t *segs, int *segp)
{
	(void)flags;
	if (!bus_dma_id_mapped(dmat, paddr, buflen)) {
		/* No bounce buffers: the caller must allocate below lowaddr. */
		printf("lkpi: DMA to %#jx+%#jx is beyond the device's reach %#jx\n", (uintmax_t)paddr,
		    (uintmax_t)buflen, (uintmax_t)tag_lowaddr(dmat));
		return EFBIG;
	}
	map->seg.ds_addr = paddr;
	map->seg.ds_len = buflen;
	if (segs != NULL)
		segs[0] = map->seg;
	if (segp != NULL)
		*segp = 0;	/* index of the last segment */
	return 0;
}

int
bus_dmamap_load(bus_dma_tag_t dmat, bus_dmamap_t map, void *buf, bus_size_t buflen,
    bus_dmamap_callback_t *callback, void *callback_arg, int flags)
{
	bus_dma_segment_t seg;
	int error, nseg;

	/* Only contiguous memory is loadable by virtual address. */
	error = bus_dmamap_load_phys(dmat, map, vtophys(buf), buflen, flags, &seg, &nseg);
	if (callback != NULL)
		callback(callback_arg, &seg, error == 0 ? 1 : 0, error);
	return error;
}

void
bus_dmamap_unload(bus_dma_tag_t dmat, bus_dmamap_t map)
{
	(void)dmat;
	map->seg.ds_addr = 0;
	map->seg.ds_len = 0;
}

void
bus_dmamap_sync(bus_dma_tag_t dmat, bus_dmamap_t map, bus_dmasync_op_t op)
{
	(void)dmat;
	(void)map;
	(void)op;
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
}

int
bus_dmamem_alloc(bus_dma_tag_t dmat, void **vaddr, int flags, bus_dmamap_t *mapp)
{
	bus_size_t size = dmat != NULL ? dmat->maxsize : CPAGE;
	void *p;

	p = contig_alloc(size, flags, 0, tag_lowaddr(dmat), dmat != NULL ? dmat->alignment : 1,
	    dmat != NULL ? dmat->boundary : 0);
	if (p == NULL)
		return ENOMEM;
	bus_dmamap_create(dmat, 0, mapp);
	(*mapp)->mem = p;
	*vaddr = p;
	return 0;
}

void
bus_dmamem_free(bus_dma_tag_t dmat, void *vaddr, bus_dmamap_t map)
{
	contig_free(vaddr);
	bus_dmamap_destroy(dmat, map);
}
