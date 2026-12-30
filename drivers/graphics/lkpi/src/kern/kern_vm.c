/*
 * The VM layer: pages, shmem objects, the "direct map", vmap and the
 * Redox mmap path.
 *
 * Redox lets a driver map RAM only as memory it allocated itself (the
 * kernel refuses to physmap allocator frames), so there is no direct map.
 * Instead every page carries its own mapping (vm_page.lkpi_virt):
 *
 * - Unmanaged pages (alloc_pages, vm_page_alloc_noobj*) are carved from
 *   physically contiguous chunks; a chunk's vm_pages are one array, so
 *   LinuxKPI's "page + i" walks work.
 * - A shmem object (vm_pager_allocate(OBJT_SWAP), behind GEM objects)
 *   reserves address space for its whole size; page i is mapped at
 *   base + i * PAGE_SIZE when first grabbed. So an object's pages are
 *   virtually contiguous, which is what vmap() and client mmaps need.
 * - PHYS_TO_VM_PAGE / PHYS_TO_DMAP look pages up in a pfn hash.
 *
 * A client mmap (lkpi_dev_mmap) runs the driver's mmap and fault handlers
 * for every page up front, records the pfns, and hands the scheme one
 * address range: the object's own range for RAM pages, or a physmap for a
 * contiguous device range (GTT aperture, stolen memory).
 *
 * LinuxKPI's vmf_insert_pfn, remap_pfn_range, io_mapping_map_user, vmap,
 * vmap_pfn and vunmap (linux_page.c) assume a FreeBSD pmap; build.sh
 * weakens them (overrides.txt) and the versions here take over.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/mm.h>
#include <linux/fs.h>
#include <linux/file.h>
#include <linux/io-mapping.h>
#include <linux/vmalloc.h>
#include <linux/sched.h>
#include <linux/rwsem.h>

#include "lkpi_host.h"
#include "lkpi_kern.h"
#include "lkpi_dev.h"

#undef file

/* Linux's PAGE_MASK (~(PAGE_SIZE-1)) is in effect here; be explicit. */
#define PG_OFF ((vm_paddr_t)PAGE_SIZE - 1)

/* ---- the pfn index ---- */

#define PHASH_BITS 16
static struct vm_page **phash;		/* chained through lkpi_hnext */
static struct mtx phash_mtx;
MTX_SYSINIT(lkpi_phash, &phash_mtx, "lkpi pfn hash", MTX_SPIN);

static u_long
phash_idx(vm_paddr_t pa)
{
	return ((pa >> PAGE_SHIFT) * 0x9e3779b97f4a7c15ULL) >> (64 - PHASH_BITS);
}

static void
phash_insert(vm_page_t m)
{
	u_long i = phash_idx(m->phys_addr);

	mtx_lock_spin(&phash_mtx);
	if (phash == NULL)
		phash = lkpi_bsd_malloc(sizeof(*phash) << PHASH_BITS, M_WAITOK | M_ZERO);
	m->lkpi_hnext = phash[i];
	phash[i] = m;
	mtx_unlock_spin(&phash_mtx);
}

static void
phash_remove(vm_page_t m)
{
	struct vm_page **pp;

	mtx_lock_spin(&phash_mtx);
	for (pp = &phash[phash_idx(m->phys_addr)]; *pp != NULL; pp = &(*pp)->lkpi_hnext) {
		if (*pp == m) {
			*pp = m->lkpi_hnext;
			break;
		}
	}
	mtx_unlock_spin(&phash_mtx);
}

vm_page_t
PHYS_TO_VM_PAGE(vm_paddr_t pa)
{
	vm_page_t m = NULL;

	pa &= ~PG_OFF;
	mtx_lock_spin(&phash_mtx);
	if (phash != NULL)
		for (m = phash[phash_idx(pa)]; m != NULL; m = m->lkpi_hnext)
			if (m->phys_addr == pa)
				break;
	mtx_unlock_spin(&phash_mtx);
	return (m);
}

bool
lkpi_phys_in_dmap(vm_paddr_t pa)
{
	return (PHYS_TO_VM_PAGE(pa) != NULL);
}

void *
lkpi_phys_to_dmap(vm_paddr_t pa)
{
	vm_page_t m = PHYS_TO_VM_PAGE(pa);

	if (m == NULL || m->lkpi_virt == NULL)
		panic("lkpi: PHYS_TO_DMAP(%#jx): not a page this driver owns", (uintmax_t)pa);
	return ((char *)m->lkpi_virt + (pa & PG_OFF));
}

vm_paddr_t
lkpi_dmap_to_phys(vm_offset_t va)
{
	return (vtophys((void *)va));
}

/* ---- unmanaged pages: chunks ---- */

/*
 * A physically contiguous run of pages with one vm_page array. Pool chunks
 * feed single pages and keep their memory; contiguous allocations get a
 * chunk of their own, freed when its last page is.
 */
struct pchunk {
	void *va;
	vm_paddr_t pa;
	u_long npages;
	u_long live;
	bool pool;
	struct vm_page pages[];
};

#define POOL_CHUNK_PAGES 64
static struct mtx pool_mtx;
MTX_SYSINIT(lkpi_pool, &pool_mtx, "lkpi page pool", MTX_DEF);
static TAILQ_HEAD(, vm_page) pool_free = TAILQ_HEAD_INITIALIZER(pool_free);

static struct pchunk *
pchunk_new(u_long npages, void *va, vm_paddr_t pa, bool pool)
{
	struct pchunk *c;
	u_long i;

	c = lkpi_bsd_malloc(sizeof(*c) + npages * sizeof(struct vm_page), M_WAITOK | M_ZERO);
	c->va = va;
	c->pa = pa;
	c->npages = npages;
	c->pool = pool;
	for (i = 0; i < npages; i++) {
		vm_page_t m = &c->pages[i];

		m->phys_addr = pa + ptoa(i);
		m->lkpi_virt = (char *)va + ptoa(i);
		m->oflags = VPO_UNMANAGED;
		m->md.pat_mode = VM_MEMATTR_DEFAULT;
		m->lkpi_private = NULL;
		m->lkpi_chunk = c;	/* owning chunk */
		phash_insert(m);
	}
	return (c);
}

static struct pchunk *
page_chunk(vm_page_t m)
{
	return (m->lkpi_chunk);
}

static void
page_reset(vm_page_t m, int req)
{
	m->object = NULL;
	m->pindex = 0;
	m->ref_count = (req & VM_ALLOC_WIRED) ? 1 : 0;
	m->busy_lock = 0;
	m->flags = 0;
	m->valid = VM_PAGE_BITS_ALL;
	m->dirty = 0;
	m->md.pat_mode = VM_MEMATTR_DEFAULT;
	m->lkpi_private = NULL;
	/* Pool pages are handed out zeroed whether asked or not. */
	memset(m->lkpi_virt, 0, PAGE_SIZE);
}

vm_page_t
vm_page_alloc_noobj(int req)
{
	unsigned long long pa;
	struct pchunk *c;
	vm_page_t m;
	void *va;
	u_long i;

	mtx_lock(&pool_mtx);
	m = TAILQ_FIRST(&pool_free);
	if (m == NULL) {
		mtx_unlock(&pool_mtx);
		va = lkpi_host_dma_alloc(ptoa(POOL_CHUNK_PAGES), &pa);
		if (va == NULL)
			return (NULL);
		c = pchunk_new(POOL_CHUNK_PAGES, va, pa, true);
		mtx_lock(&pool_mtx);
		for (i = 0; i < POOL_CHUNK_PAGES; i++)
			TAILQ_INSERT_TAIL(&pool_free, &c->pages[i], listq);
		m = TAILQ_FIRST(&pool_free);
	}
	TAILQ_REMOVE(&pool_free, m, listq);
	page_chunk(m)->live++;
	mtx_unlock(&pool_mtx);
	page_reset(m, req);
	return (m);
}

vm_page_t
vm_page_alloc_noobj_contig(int req, u_long npages, vm_paddr_t low, vm_paddr_t high, u_long alignment,
    vm_paddr_t boundary, vm_memattr_t memattr)
{
	vm_paddr_t pa;
	struct pchunk *c;
	void *va;
	u_long i;

	va = lkpi_contig_alloc(ptoa(npages), low, high, MAX(alignment, PAGE_SIZE), boundary, &pa);
	if (va == NULL)
		return (NULL);
	c = pchunk_new(npages, va, pa, false);
	c->live = npages;
	for (i = 0; i < npages; i++) {
		page_reset(&c->pages[i], req);
		c->pages[i].md.pat_mode = memattr;
	}
	return (&c->pages[0]);
}

vm_page_t
vm_page_alloc_noobj_contig_domain(int domain, int req, u_long npages, vm_paddr_t low, vm_paddr_t high,
    u_long alignment, vm_paddr_t boundary, vm_memattr_t memattr)
{
	(void)domain;
	return (vm_page_alloc_noobj_contig(req, npages, low, high, alignment, boundary, memattr));
}

int
vm_page_reclaim_contig(int req, u_long npages, vm_paddr_t low, vm_paddr_t high, u_long alignment,
    vm_paddr_t boundary)
{
	(void)req;
	(void)npages;
	(void)low;
	(void)high;
	(void)alignment;
	(void)boundary;
	return (ENOMEM);	/* nothing to reclaim: the caller gives up */
}

static void obj_page_free(vm_page_t m);

void
vm_page_free(vm_page_t m)
{
	struct pchunk *c;
	u_long i;

	if (m->flags & PG_FICTITIOUS)
		return;
	if ((m->oflags & VPO_UNMANAGED) == 0) {
		obj_page_free(m);
		return;
	}
	c = page_chunk(m);
	if (c->pool) {
		mtx_lock(&pool_mtx);
		c->live--;
		TAILQ_INSERT_HEAD(&pool_free, m, listq);
		mtx_unlock(&pool_mtx);
		return;
	}
	if (--c->live != 0)
		return;
	for (i = 0; i < c->npages; i++)
		phash_remove(&c->pages[i]);
	lkpi_contig_free(c->va);
	lkpi_bsd_free(c);
}

/* ---- page state ---- */

void
vm_page_wire(vm_page_t m)
{
	atomic_add_int(&m->ref_count, 1);
}

bool
vm_page_unwire_noq(vm_page_t m)
{
	if (m->ref_count == 0)
		panic("lkpi: unwire of an unwired page");
	return (atomic_fetchadd_int(&m->ref_count, -1) == 1);
}

void
vm_page_unwire(vm_page_t m, int queue)
{
	(void)queue;
	vm_page_unwire_noq(m);	/* a managed page stays in its object */
}

int
vm_page_tryxbusy(vm_page_t m)
{
	return (atomic_cmpset_int(&m->busy_lock, 0, 1));
}

bool
vm_page_busy_acquire(vm_page_t m, int allocflags)
{
	while (!vm_page_tryxbusy(m)) {
		if (allocflags & (VM_ALLOC_NOWAIT | VM_ALLOC_WAITFAIL))
			return (false);
		pause("vmpba", 1);
	}
	return (true);
}

void
vm_page_xunbusy(vm_page_t m)
{
	atomic_store_rel_int(&m->busy_lock, 0);
}

void
vm_page_dirty(vm_page_t m)
{
	m->dirty = VM_PAGE_BITS_ALL;
}

void
vm_page_valid(vm_page_t m)
{
	m->valid = VM_PAGE_BITS_ALL;
}

void
vm_page_reference(vm_page_t m)
{
	(void)m;
}

void
vm_pager_page_unswapped(vm_page_t m)
{
	(void)m;
}

bool
pmap_page_is_mapped(vm_page_t m)
{
	(void)m;
	return (false);
}

void
pmap_page_set_memattr(vm_page_t m, vm_memattr_t ma)
{
	/* Recorded only: Redox maps our RAM write-back (fine on LLC parts). */
	m->md.pat_mode = ma;
}

void
pmap_copy_page(vm_page_t src, vm_page_t dst)
{
	memcpy(dst->lkpi_virt, src->lkpi_virt, PAGE_SIZE);
}

void
pmap_zero_page(vm_page_t m)
{
	memset(m->lkpi_virt, 0, PAGE_SIZE);
}

void
pmap_invalidate_cache(void)
{
	/* No wbinvd in user mode; DMA is coherent, keep ordering. */
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
}

void
vm_page_initfake(vm_page_t m, vm_paddr_t paddr, vm_memattr_t memattr)
{
	memset(m, 0, sizeof(*m));
	m->phys_addr = paddr;
	m->flags = PG_FICTITIOUS;
	m->oflags = VPO_UNMANAGED;
	m->md.pat_mode = memattr;
	m->ref_count = 1;
}

int
vm_phys_fictitious_reg_range(vm_paddr_t start, vm_paddr_t end, vm_memattr_t memattr)
{
	/* Device ranges need no vm_pages: our fault path records pfns. */
	(void)start;
	(void)end;
	(void)memattr;
	return (0);
}

void
vm_phys_fictitious_unreg_range(vm_paddr_t start, vm_paddr_t end)
{
	(void)start;
	(void)end;
}

/* ---- objects ---- */

struct objpriv {
	struct mtx lock;
	char *base;			/* reserved range, size pages */
	vm_page_t *pages;		/* by pindex */
	vm_paddr_t *pfns;		/* mapping objects: pfn per pindex (0 = none) */
};

static struct vm_object kernel_object_store;
vm_object_t kernel_object = &kernel_object_store;
vm_offset_t lkpi_kva_min = 0;
vm_offset_t lkpi_kva_max = ~(vm_offset_t)0;
struct proc *pageproc;

static struct objpriv *
op(vm_object_t o)
{
	return (o->lkpi_priv);
}

void
lkpi_vm_object_lock(vm_object_t o)
{
	if (o != NULL && o->lkpi_priv != NULL)
		mtx_lock(&op(o)->lock);
}

void
lkpi_vm_object_unlock(vm_object_t o)
{
	if (o != NULL && o->lkpi_priv != NULL)
		mtx_unlock(&op(o)->lock);
}

static vm_object_t
obj_new(objtype_t type, vm_pindex_t npages)
{
	vm_object_t o;
	struct objpriv *p;

	o = lkpi_bsd_malloc(sizeof(*o), M_WAITOK | M_ZERO);
	p = lkpi_bsd_malloc(sizeof(*p), M_WAITOK | M_ZERO);
	mtx_init(&p->lock, "lkpi vm object", NULL, MTX_DEF | MTX_RECURSE);
	o->type = type;
	o->size = npages;
	o->ref_count = 1;
	o->memattr = VM_MEMATTR_DEFAULT;
	o->lkpi_priv = p;
	return (o);
}

vm_object_t
vm_pager_allocate(objtype_t type, void *handle, vm_ooffset_t size, vm_prot_t prot, vm_ooffset_t off,
    struct ucred *cred)
{
	vm_pindex_t npages = OFF_TO_IDX(round_page(size + off));
	vm_object_t o;

	(void)prot;
	(void)cred;
	if (type != OBJT_SWAP && type != OBJT_DEFAULT) {
		printf("lkpi: vm_pager_allocate type %d is not supported\n", type);
		return (NULL);
	}
	o = obj_new(type, npages);
	o->handle = handle;
	op(o)->pages = lkpi_bsd_malloc(MAX(npages, 1) * sizeof(vm_page_t), M_WAITOK | M_ZERO);
	op(o)->base = lkpi_host_reserve(ptoa(MAX(npages, 1)));
	if (op(o)->base == NULL) {
		lkpi_bsd_free(op(o)->pages);
		mtx_destroy(&op(o)->lock);
		lkpi_bsd_free(op(o));
		lkpi_bsd_free(o);
		return (NULL);
	}
	return (o);
}

void
vm_object_reference(vm_object_t o)
{
	if (o != NULL)
		atomic_add_int(&o->ref_count, 1);
}

static void obj_drop_page(vm_object_t o, vm_pindex_t i);

void
vm_object_deallocate(vm_object_t o)
{
	struct objpriv *p;
	vm_pindex_t i;

	if (o == NULL || o == kernel_object)
		return;
	if (atomic_fetchadd_int(&o->ref_count, -1) != 1)
		return;
	p = op(o);
	if (p->pages != NULL) {
		mtx_lock(&p->lock);
		for (i = 0; i < o->size; i++)
			if (p->pages[i] != NULL)
				obj_drop_page(o, i);
		mtx_unlock(&p->lock);
		lkpi_host_unreserve(p->base, ptoa(MAX(o->size, 1)));
		lkpi_bsd_free(p->pages);
	}
	lkpi_bsd_free(p->pfns);
	mtx_destroy(&p->lock);
	lkpi_bsd_free(p);
	lkpi_bsd_free(o);
}

int
vm_object_set_memattr(vm_object_t o, vm_memattr_t memattr)
{
	o->memattr = memattr;
	return (KERN_SUCCESS);
}

/* A page of a shmem object: mapped at its fixed place in the object range. */
static vm_page_t
obj_page_create(vm_object_t o, vm_pindex_t i)
{
	struct objpriv *p = op(o);
	unsigned long long pa;
	vm_page_t m;
	char *va = p->base + ptoa(i);

	pa = lkpi_host_map_zeroed_fixed(va, PAGE_SIZE);
	if (pa == ~0ULL)
		return (NULL);
	m = lkpi_bsd_malloc(sizeof(*m), M_WAITOK | M_ZERO);
	m->phys_addr = pa;
	m->lkpi_virt = va;
	m->object = o;
	m->pindex = i;
	m->valid = VM_PAGE_BITS_ALL;
	m->md.pat_mode = o->memattr;
	p->pages[i] = m;
	o->resident_page_count++;
	phash_insert(m);
	return (m);
}

static void
obj_drop_page(vm_object_t o, vm_pindex_t i)
{
	struct objpriv *p = op(o);
	vm_page_t m = p->pages[i];

	p->pages[i] = NULL;
	o->resident_page_count--;
	phash_remove(m);
	lkpi_host_release_fixed(m->lkpi_virt, PAGE_SIZE);
	lkpi_bsd_free(m);
}

static void
obj_page_free(vm_page_t m)
{
	vm_object_t o = m->object;

	if (o == NULL) {
		lkpi_bsd_free(m);
		return;
	}
	lkpi_vm_object_lock(o);
	if (op(o)->pages[m->pindex] == m)
		obj_drop_page(o, m->pindex);
	lkpi_vm_object_unlock(o);
}

static void
grab_flags(vm_page_t m, int allocflags)
{
	if (allocflags & VM_ALLOC_WIRED)
		vm_page_wire(m);
	if ((allocflags & (VM_ALLOC_NOBUSY | VM_ALLOC_SBUSY)) == 0)
		vm_page_busy_acquire(m, 0);
}

int
vm_page_grab_valid(vm_page_t *mp, vm_object_t o, vm_pindex_t pindex, int allocflags)
{
	struct objpriv *p = op(o);
	vm_page_t m;

	*mp = NULL;
	if (p->pages == NULL || pindex >= o->size)
		return (VM_PAGER_FAIL);
	m = p->pages[pindex];
	if (m == NULL) {
		if (allocflags & VM_ALLOC_NOCREAT)
			return (VM_PAGER_FAIL);
		m = obj_page_create(o, pindex);
		if (m == NULL)
			return (VM_PAGER_ERROR);
	}
	grab_flags(m, allocflags);
	*mp = m;
	return (VM_PAGER_OK);
}

void
vm_object_page_remove(vm_object_t o, vm_pindex_t start, vm_pindex_t end, int options)
{
	struct objpriv *p = op(o);
	vm_pindex_t i;

	if (p->pages == NULL)
		return;
	if (end == 0 || end > o->size)
		end = o->size;
	for (i = start; i < end; i++) {
		vm_page_t m = p->pages[i];

		if (m == NULL || m->ref_count != 0)
			continue;	/* wired pages stay, as in FreeBSD */
		if ((options & OBJPR_CLEANONLY) && m->dirty)
			continue;
		obj_drop_page(o, i);
	}
}

void
vm_page_remove(vm_page_t m)
{
	(void)m;	/* pages never change objects here (see the fault path) */
}

/* Iterators over an object's pages (pctrie_iter is 4 opaque words). */
struct objiter {
	vm_object_t o;
	vm_pindex_t next;
	void *unused[2];
};
_Static_assert(sizeof(struct objiter) <= sizeof(struct pctrie_iter), "pctrie_iter too small");

void
vm_page_iter_init(struct pctrie_iter *it, vm_object_t o)
{
	struct objiter *oi = (struct objiter *)it;

	oi->o = o;
	oi->next = 0;
}

void
pctrie_iter_reset(struct pctrie_iter *it)
{
	((struct objiter *)it)->next = 0;
}

vm_page_t
vm_radix_iter_lookup_ge(struct pctrie_iter *it, vm_pindex_t index)
{
	struct objiter *oi = (struct objiter *)it;
	struct objpriv *p = op(oi->o);
	vm_pindex_t i;

	if (p->pages == NULL)
		return (NULL);
	for (i = index; i < oi->o->size; i++) {
		if (p->pages[i] != NULL) {
			oi->next = i + 1;
			return (p->pages[i]);
		}
	}
	oi->next = oi->o->size;
	return (NULL);
}

vm_page_t
vm_radix_iter_step(struct pctrie_iter *it)
{
	return (vm_radix_iter_lookup_ge(it, ((struct objiter *)it)->next));
}

vm_page_t
vm_page_grab_iter(vm_object_t o, vm_pindex_t pindex, int allocflags, struct pctrie_iter *it)
{
	vm_page_t m;

	(void)it;
	return (vm_page_grab_valid(&m, o, pindex, allocflags) == VM_PAGER_OK ? m : NULL);
}

int
vm_page_iter_insert(vm_page_t m, vm_object_t o, vm_pindex_t pindex, struct pctrie_iter *it)
{
	(void)m;
	(void)o;
	(void)pindex;
	(void)it;
	return (EINVAL);	/* only reached from linux_page.c's fault path, which is replaced */
}

/* ---- kva, device memory ---- */

void *
kva_alloc(vm_size_t size)
{
	return (lkpi_host_reserve(size));
}

void
kva_free(void *addr, vm_size_t size)
{
	lkpi_host_unreserve(addr, size);
}

void
pmap_qenter(void *va, vm_page_t *m, int count)
{
	(void)va;
	(void)m;
	panic("lkpi: pmap_qenter(%d pages): RAM can't be remapped on Redox (vmap is replaced)", count);
}

void
pmap_qremove(void *va, int count)
{
	(void)va;
	(void)count;
}

static int
memattr_type(vm_memattr_t mode)
{
	switch (mode) {
	case VM_MEMATTR_WRITE_COMBINING:
		return (LKPI_HOST_MEM_WC);
	case VM_MEMATTR_WRITE_BACK:
		return (LKPI_HOST_MEM_WB);
	default:
		return (LKPI_HOST_MEM_UC);
	}
}

void *
pmap_mapdev_attr(vm_paddr_t pa, vm_size_t size, vm_memattr_t mode)
{
	return (lkpi_host_physmap(pa, size, memattr_type(mode)));
}

void *
pmap_mapdev(vm_paddr_t pa, vm_size_t size)
{
	return (pmap_mapdev_attr(pa, size, VM_MEMATTR_UNCACHEABLE));
}

void
pmap_unmapdev(void *va, vm_size_t size)
{
	lkpi_host_physunmap(va, size);
}

/* ---- vmap (replaces linux_page.c's) ---- */

/*
 * vmap of pages that already sit back to back in our address space (all
 * pages of a shmem object, or one contiguous chunk) returns that range; a
 * contiguous device range is physmapped. Scattered RAM pages get a second
 * mapping: a fresh reservation with each run of pages mapped into it from
 * the host's holder address space (lkpi_host_remap).
 */
enum vmap_kind { VMAP_EXISTING, VMAP_PHYSMAP, VMAP_REMAP };
struct vmap_rec {
	void *va;
	vm_size_t size;
	enum vmap_kind kind;
	struct vmap_rec *next;
};
static struct mtx vmap_mtx;
MTX_SYSINIT(lkpi_vmap, &vmap_mtx, "lkpi vmap", MTX_DEF);
static struct vmap_rec *vmap_list;

static void *
vmap_record(void *va, vm_size_t size, enum vmap_kind kind)
{
	struct vmap_rec *r;

	if (va == NULL)
		return (NULL);
	r = lkpi_bsd_malloc(sizeof(*r), M_WAITOK);
	r->va = va;
	r->size = size;
	r->kind = kind;
	mtx_lock(&vmap_mtx);
	r->next = vmap_list;
	vmap_list = r;
	mtx_unlock(&vmap_mtx);
	return (va);
}

static bool
pages_virt_contiguous(struct page **pages, unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++)
		if (pages[i]->lkpi_virt == NULL ||
		    (char *)pages[i]->lkpi_virt != (char *)pages[0]->lkpi_virt + ptoa(i))
			return (false);
	return (true);
}

/* A new contiguous mapping of scattered RAM pages. */
static void *
vmap_remap(struct page **pages, unsigned int count)
{
	unsigned int i, run;
	char *va;

	for (i = 0; i < count; i++)
		if (pages[i]->lkpi_virt == NULL) {
			printf("lkpi: vmap: page %u of %u has no mapping\n", i, count);
			return (NULL);
		}
	va = lkpi_host_reserve(ptoa(count));
	if (va == NULL)
		return (NULL);
	for (i = 0; i < count; i += run) {
		for (run = 1; i + run < count &&
		    (char *)pages[i + run]->lkpi_virt == (char *)pages[i]->lkpi_virt + ptoa(run); run++)
			;
		if (lkpi_host_remap(va + ptoa(i), pages[i]->lkpi_virt, ptoa(run)) != 0) {
			printf("lkpi: vmap: remapping %u pages failed\n", run);
			lkpi_host_unreserve(va, ptoa(count));
			return (NULL);
		}
	}
	return (vmap_record(va, ptoa(count), VMAP_REMAP));
}


void *
vmap(struct page **pages, unsigned int count, unsigned long flags, int prot)
{
	(void)flags;
	(void)prot;
	if (count == 0)
		return (NULL);
	if (pages_virt_contiguous(pages, count))
		return (vmap_record(pages[0]->lkpi_virt, ptoa(count), VMAP_EXISTING));
	return (vmap_remap(pages, count));
}

void *
linuxkpi_vmap_pfn(unsigned long *pfns, unsigned int count, int prot)
{
	unsigned int i;
	vm_page_t m;

	if (count == 0)
		return (NULL);
	if ((m = PHYS_TO_VM_PAGE(ptoa(pfns[0]))) != NULL) {
		struct page **pages;
		void *va;
		bool contiguous = true;

		pages = lkpi_bsd_malloc(sizeof(*pages) * count, M_WAITOK);
		for (i = 0; i < count; i++) {
			pages[i] = PHYS_TO_VM_PAGE(ptoa(pfns[i]));
			if (pages[i] == NULL) {
				lkpi_bsd_free(pages);
				goto unsupported;
			}
			if ((char *)pages[i]->lkpi_virt != (char *)m->lkpi_virt + ptoa(i))
				contiguous = false;
		}
		va = contiguous ? vmap_record(m->lkpi_virt, ptoa(count), VMAP_EXISTING) :
		    vmap_remap(pages, count);
		lkpi_bsd_free(pages);
		return (va);
	}
	for (i = 1; i < count; i++)
		if (pfns[i] != pfns[0] + i)
			goto unsupported;
	return (vmap_record(lkpi_host_physmap(ptoa(pfns[0]), ptoa(count),
	    memattr_type(pgprot2cachemode(prot))), ptoa(count), VMAP_PHYSMAP));
unsupported:
	printf("lkpi: vmap_pfn of %u scattered pfns is not supported\n", count);
	return (NULL);
}

void
vunmap(void *addr)
{
	struct vmap_rec **pp, *r = NULL;

	mtx_lock(&vmap_mtx);
	for (pp = &vmap_list; *pp != NULL; pp = &(*pp)->next) {
		if ((*pp)->va == addr) {
			r = *pp;
			*pp = r->next;
			break;
		}
	}
	mtx_unlock(&vmap_mtx);
	if (r == NULL)
		return;
	if (r->kind == VMAP_PHYSMAP)
		lkpi_host_physunmap(r->va, r->size);
	else if (r->kind == VMAP_REMAP)
		lkpi_host_unreserve(r->va, r->size);
	lkpi_bsd_free(r);
}

/* ---- the fault path (replaces linux_page.c's) ----
 *
 * A mapping's vma->vm_obj is a mapping object whose pfns[] the driver's
 * fault handler fills through vmf_insert_pfn / remap_pfn_range.
 */

vm_fault_t
lkpi_vmf_insert_pfn_prot_locked(struct vm_area_struct *vma, unsigned long addr, unsigned long pfn,
    pgprot_t prot)
{
	vm_object_t o = vma->vm_obj;
	vm_pindex_t i;
	vm_page_t m;

	(void)prot;
	/*
	 * TTM's fault handler clears VPO_UNMANAGED, as FreeBSD then puts the
	 * page in a managed object. Ours records only the frame, so the page
	 * stays the driver's: restore the flag, or it is never freed.
	 */
	m = PHYS_TO_VM_PAGE(ptoa((vm_paddr_t)pfn));
	if (m != NULL && m->object == NULL && m->lkpi_chunk != NULL)
		m->oflags |= VPO_UNMANAGED;
	if (addr < vma->vm_start || addr >= vma->vm_end || o == NULL || op(o)->pfns == NULL)
		return (VM_FAULT_SIGBUS);
	i = OFF_TO_IDX(addr - vma->vm_start);
	if (vma->vm_pfn_count == 0)
		vma->vm_pfn_first = i;
	if (op(o)->pfns[i] == 0) {
		op(o)->pfns[i] = ptoa((vm_paddr_t)pfn) | 1;	/* bit 0: present (pfn 0 is valid) */
		o->resident_page_count++;
	}
	o->memattr = pgprot2cachemode(prot);
	vma->vm_pfn_count++;
	return (VM_FAULT_NOPAGE);
}

int
lkpi_remap_pfn_range(struct vm_area_struct *vma, unsigned long start, unsigned long pfn, unsigned long size,
    pgprot_t prot)
{
	unsigned long a;
	int err = 0;

	VM_OBJECT_WLOCK(vma->vm_obj);
	for (a = start; a < start + size; a += PAGE_SIZE, pfn++) {
		if (lkpi_vmf_insert_pfn_prot_locked(vma, a, pfn, prot) & VM_FAULT_ERROR) {
			err = -EFAULT;
			break;
		}
	}
	VM_OBJECT_WUNLOCK(vma->vm_obj);
	return (err);
}

int
lkpi_io_mapping_map_user(struct io_mapping *iomap, struct vm_area_struct *vma, unsigned long addr,
    unsigned long pfn, unsigned long size)
{
	return (lkpi_remap_pfn_range(vma, addr, pfn, size, cachemode2protval(iomap->attr)));
}

int
zap_vma_ptes(struct vm_area_struct *vma, unsigned long address, unsigned long size)
{
	(void)vma;
	(void)address;
	(void)size;
	return (0);
}

vm_object_t
cdev_pager_lookup(void *handle)
{
	(void)handle;
	return (NULL);	/* client mappings can't be revoked on Redox */
}

void
cdev_mgtdev_pager_free_pages(vm_object_t o)
{
	(void)o;
}

/*
 * Map [offset, offset + size) of an open device file for a client: the
 * driver's mmap, then every page faulted in, then one range of ours.
 * The vma stays open (it holds the GEM object) until lkpi_dev_munmap or
 * close.
 */
struct lkpi_dev_map {
	struct vm_area_struct *vma;
	vm_object_t obj;
	void *va;
	unsigned long size;
	bool physmapped;
	bool remapped;		/* va is a vmap_remap of scattered pages */
	struct lkpi_dev_map *next;
};

struct linux_file *lkpi_dev_filp(struct lkpi_dev_file *f);
struct lkpi_dev_map **lkpi_dev_maps(struct lkpi_dev_file *f);

static void
map_destroy(struct lkpi_dev_map *dm)
{
	struct vm_area_struct *vma = dm->vma;

	if (dm->physmapped)
		lkpi_host_physunmap(dm->va, dm->size);
	if (dm->remapped)
		vunmap(dm->va);
	if (vma->vm_ops != NULL && vma->vm_ops->close != NULL)
		vma->vm_ops->close(vma);
	if (vma->vm_file != NULL)
		fput(vma->vm_file);
	vm_object_deallocate(dm->obj);
	kfree(vma);
	kfree(dm);
}

/*
 * RAM pages that are not virtually contiguous (a TTM buffer is several allocator chunks): remap them into one
 * new range, the way vmap() does, so the client still gets a single mapping.
 */
static int
map_resolve_scattered(struct lkpi_dev_map *dm)
{
	struct objpriv *p = op(dm->obj);
	vm_pindex_t i, n = dm->obj->size;
	struct page **pages;
	void *va;

	pages = lkpi_bsd_malloc(sizeof(*pages) * n, M_WAITOK);
	for (i = 0; i < n; i++) {
		pages[i] = PHYS_TO_VM_PAGE(p->pfns[i] & ~(vm_paddr_t)1);
		if (pages[i] == NULL) {
			lkpi_bsd_free(pages);
			return (-ENOTSUP);
		}
	}
	va = vmap_remap(pages, n);
	lkpi_bsd_free(pages);
	if (va == NULL)
		return (-ENOMEM);
	dm->va = va;
	dm->remapped = true;
	return (0);
}

/* Resolve the recorded pfns to one range in this process. */
static int
map_resolve(struct lkpi_dev_map *dm)
{
	struct objpriv *p = op(dm->obj);
	vm_pindex_t i, n = dm->obj->size;
	vm_paddr_t pa0;
	vm_page_t m0, m;

	for (i = 0; i < n; i++)
		if (p->pfns[i] == 0)
			return (-EFAULT);
	pa0 = p->pfns[0] & ~(vm_paddr_t)1;
	m0 = PHYS_TO_VM_PAGE(pa0);
	if (m0 != NULL) {
		for (i = 1; i < n; i++) {
			m = PHYS_TO_VM_PAGE(p->pfns[i] & ~(vm_paddr_t)1);
			if (m == NULL || (char *)m->lkpi_virt != (char *)m0->lkpi_virt + ptoa(i))
				return (map_resolve_scattered(dm));
		}
		dm->va = m0->lkpi_virt;
		return (0);
	}
	for (i = 1; i < n; i++)
		if ((p->pfns[i] & ~(vm_paddr_t)1) != pa0 + ptoa(i))
			break;
	if (i < n) {
		/* Device memory in several blocks (VRAM behind a BAR). */
		unsigned long long *pages;

		pages = lkpi_bsd_malloc(sizeof(*pages) * n, M_WAITOK);
		for (i = 0; i < n; i++)
			pages[i] = p->pfns[i] & ~(vm_paddr_t)1;
		dm->va = lkpi_host_physmap_pages(pages, n, memattr_type(dm->obj->memattr));
		lkpi_bsd_free(pages);
	} else
		dm->va = lkpi_host_physmap(pa0, ptoa(n), memattr_type(dm->obj->memattr));
	if (dm->va == NULL)
		return (-ENOMEM);
	dm->physmapped = true;
	return (0);
}

int
lkpi_dev_mmap(struct lkpi_dev_file *f, unsigned long long offset, unsigned long size, int prot, void **out)
{
	struct linux_file *filp = lkpi_dev_filp(f);
	struct lkpi_dev_map *dm;
	struct vm_area_struct *vma;
	struct vm_fault vmf;
	vm_pindex_t i, npages;
	int error;

	linux_set_current(curthread);
	if (filp->f_op->mmap == NULL)
		return (-ENODEV);
	if (size == 0 || (offset & PG_OFF) != 0)
		return (-EINVAL);
	size = round_page(size);
	npages = atop(size);

	vma = kzalloc(sizeof(*vma), GFP_KERNEL);
	dm = kzalloc(sizeof(*dm), GFP_KERNEL);
	vma->vm_start = 0;
	vma->vm_end = size;
	vma->vm_pgoff = offset >> PAGE_SHIFT;
	vma->vm_flags = vma->vm_page_prot = (prot & VM_PROT_ALL) | VM_SHARED;
	vma->vm_file = get_file(filp);
	vma->vm_mm = current->mm;
	dm->vma = vma;
	dm->size = size;

	down_write(&vma->vm_mm->mmap_sem);
	error = filp->f_op->mmap(filp, vma);
	up_write(&vma->vm_mm->mmap_sem);
	if (error != 0) {
		fput(vma->vm_file);
		kfree(vma);
		kfree(dm);
		return (error);
	}

	dm->obj = obj_new(OBJT_MGTDEVICE, npages);
	op(dm->obj)->pfns = lkpi_bsd_malloc(npages * sizeof(vm_paddr_t), M_WAITOK | M_ZERO);
	dm->obj->memattr = pgprot2cachemode(vma->vm_page_prot);
	vma->vm_obj = dm->obj;
	vma->vm_pfn_pcount = &vma->vm_pfn_count;

	if (vma->vm_ops == NULL) {
		/* No fault handler: the driver set vm_pfn/vm_len (remap at mmap time). */
		for (i = 0; i < npages; i++)
			op(dm->obj)->pfns[i] = ptoa(vma->vm_pfn + i) | 1;
		error = 0;
	} else {
		for (i = 0, error = 0; i < npages && error == 0; i++) {
			if (op(dm->obj)->pfns[i] != 0)
				continue;	/* a fault inserted several pages */
			memset(&vmf, 0, sizeof(vmf));
			vmf.virtual_address = (void *)(uintptr_t)ptoa(i);
			vmf.flags = (prot & VM_PROT_WRITE) ? FAULT_FLAG_WRITE : 0;
			vmf.vma = vma;
			vma->vm_pfn_count = 0;
			down_write(&vma->vm_mm->mmap_sem);
			error = vma->vm_ops->fault(&vmf);
			up_write(&vma->vm_mm->mmap_sem);
			if (error == VM_FAULT_NOPAGE && op(dm->obj)->pfns[i] != 0)
				error = 0;
			else
				error = (error & VM_FAULT_OOM) ? -ENOMEM : -EFAULT;
		}
	}
	if (error == 0)
		error = map_resolve(dm);
	if (error != 0) {
		map_destroy(dm);
		return (error);
	}
	dm->next = *lkpi_dev_maps(f);
	*lkpi_dev_maps(f) = dm;
	*out = dm->va;
	return (0);
}

/* Drop the mapping that starts at va (from lkpi_dev_mmap); 0 or -ENOENT. */
int
lkpi_dev_munmap(struct lkpi_dev_file *f, void *va)
{
	struct lkpi_dev_map **pp, *dm;

	for (pp = lkpi_dev_maps(f); *pp != NULL; pp = &(*pp)->next) {
		if ((*pp)->va == va) {
			dm = *pp;
			*pp = dm->next;
			linux_set_current(curthread);
			map_destroy(dm);
			return (0);
		}
	}
	return (-ENOENT);
}

void
lkpi_dev_unmap_all(struct lkpi_dev_file *f)
{
	struct lkpi_dev_map *dm;

	while ((dm = *lkpi_dev_maps(f)) != NULL) {
		*lkpi_dev_maps(f) = dm->next;
		map_destroy(dm);
	}
}

/* ---- client memory (userptr): not reachable from a Redox driver ---- */

int
vm_fault_quick_hold_pages(vm_map_t map, vm_offset_t addr, vm_size_t len, vm_prot_t prot, vm_page_t *ma,
    int max_count)
{
	(void)map;
	(void)addr;
	(void)len;
	(void)prot;
	(void)ma;
	(void)max_count;
	return (-1);
}

bool
vm_map_range_valid(vm_map_t map, vm_offset_t start, vm_offset_t end)
{
	(void)map;
	(void)start;
	(void)end;
	return (false);
}

vm_page_t
pmap_extract_and_hold(pmap_t pmap, vm_offset_t va, vm_prot_t prot)
{
	(void)pmap;
	(void)va;
	(void)prot;
	return (NULL);
}

int
vm_map_find(vm_map_t map, vm_object_t object, vm_ooffset_t offset, vm_offset_t *addr, vm_size_t length,
    vm_offset_t max_addr, int find_space, vm_prot_t prot, vm_prot_t max, int cow)
{
	(void)map;
	(void)object;
	(void)offset;
	(void)addr;
	(void)length;
	(void)max_addr;
	(void)find_space;
	(void)prot;
	(void)max;
	(void)cow;
	return (KERN_NO_SPACE);	/* legacy I915_GEM_MMAP: clients use MMAP_OFFSET */
}

int
vm_mmap_to_errno(int rv)
{
	switch (rv) {
	case KERN_SUCCESS:
		return (0);
	case KERN_INVALID_ADDRESS:
	case KERN_NO_SPACE:
		return (ENOMEM);
	case KERN_PROTECTION_FAILURE:
		return (EACCES);
	default:
		return (EINVAL);
	}
}

int
vm_fault_disable_pagefaults(void)
{
	return (0);
}

void
vm_fault_enable_pagefaults(int save)
{
	(void)save;
}

int
copyin_nofault(const void *udaddr, void *kaddr, size_t len)
{
	return (copyin(udaddr, kaddr, len));
}

int
copyout_nofault(const void *kaddr, void *udaddr, size_t len)
{
	return (copyout(kaddr, udaddr, len));
}

struct domainset *
lkpi_domainset_rr(void)
{
	return (NULL);
}

struct domainset *
lkpi_domainset_pref(int domain)
{
	(void)domain;
	return (NULL);
}
