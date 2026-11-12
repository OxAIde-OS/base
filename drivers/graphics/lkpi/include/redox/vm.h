/*
 * FreeBSD VM interfaces LinuxKPI uses (<vm/vm.h>, vm_page, pmap), for a
 * Redox userspace driver. Pages come from the backend's page allocator:
 * physically contiguous DMA memory with a permanent mapping, so
 * PHYS_TO_DMAP works for every page we own.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#ifndef _REDOX_LKPI_VM_H_
#define _REDOX_LKPI_VM_H_

#include <redox/misc.h>

#define VM_PROT_NONE ((vm_prot_t)0x00)
#define VM_PROT_READ ((vm_prot_t)0x01)
#define VM_PROT_WRITE ((vm_prot_t)0x02)
#define VM_PROT_EXECUTE ((vm_prot_t)0x04)
#define VM_PROT_COPY ((vm_prot_t)0x08)
#define VM_PROT_ALL (VM_PROT_READ | VM_PROT_WRITE | VM_PROT_EXECUTE)
#define VM_PROT_RW (VM_PROT_READ | VM_PROT_WRITE)
#define VM_PROT_DEFAULT VM_PROT_ALL

/* x86 PAT memory attributes */
#define VM_MEMATTR_UNCACHEABLE 0x00
#define VM_MEMATTR_WRITE_COMBINING 0x01
#define VM_MEMATTR_WRITE_THROUGH 0x04
#define VM_MEMATTR_WRITE_PROTECTED 0x05
#define VM_MEMATTR_WRITE_BACK 0x06
#define VM_MEMATTR_WEAK_UNCACHEABLE 0x07
#define VM_MEMATTR_UNCACHED VM_MEMATTR_WEAK_UNCACHEABLE
#define VM_MEMATTR_DEVICE VM_MEMATTR_UNCACHEABLE
#define VM_MEMATTR_DEFAULT VM_MEMATTR_WRITE_BACK
#define PAT_UNCACHEABLE VM_MEMATTR_UNCACHEABLE
#define PAT_WRITE_COMBINING VM_MEMATTR_WRITE_COMBINING
#define PAT_WRITE_BACK VM_MEMATTR_WRITE_BACK
#define PAT_UNCACHED VM_MEMATTR_WEAK_UNCACHEABLE

struct vm_object;
typedef struct vm_object *vm_object_t;
struct vm_page;
typedef struct vm_page *vm_page_t;
struct vm_map;
typedef struct vm_map *vm_map_t;
struct vmspace;
struct pctrie_iter { void *_opaque[4]; };
typedef int vm_paddr_cmp_dummy;

struct md_page { int pat_mode; };

/* A page of memory owned by this driver. */
struct vm_page {
    vm_paddr_t phys_addr;
    void *lkpi_virt;          /* permanent mapping (our "direct map") */
    vm_object_t object;
    vm_pindex_t pindex;
    volatile u_int ref_count;
    volatile u_int busy_lock;
    uint16_t flags;
    uint8_t oflags;
    uint8_t order;
    uint8_t valid;
    uint8_t dirty;
    struct md_page md;
    void *lkpi_private;       /* Linux page private / LinuxKPI use */
    TAILQ_ENTRY(vm_page) listq;
    union { TAILQ_ENTRY(vm_page) q; struct { void *pv, *nx; } s; } plinks;
};
TAILQ_HEAD(pglist, vm_page);
#define VPO_UNMANAGED 0x04
#define PG_FICTITIOUS 0x01
#define PG_ZERO 0x04
#define PG_MARKER 0x08
#define VM_PAGE_BITS_ALL 0xffu
#define VM_ALLOC_NORMAL 0
#define VM_ALLOC_INTERRUPT 1
#define VM_ALLOC_SYSTEM 2
#define VM_ALLOC_WIRED 0x0020
#define VM_ALLOC_ZERO 0x0040
#define VM_ALLOC_NOWAIT 0x8000
#define VM_ALLOC_WAITOK 0x0008
#define VM_ALLOC_WAITFAIL 0x0010
#define VM_ALLOC_NOBUSY 0x0200
#define VM_ALLOC_NODUMP 0x2000
#define VM_ALLOC_SBUSY 0x4000
#define VM_ALLOC_IGN_SBUSY 0x1000
#define VM_ALLOC_NOCREAT 0x0400
#define VM_ALLOC_NOFREE 0x0100
#define VM_ALLOC_COUNT(x) 0
#define VM_PAGE_TO_PHYS(m) ((m)->phys_addr)
#define VM_OBJECT_WLOCK(o) lkpi_vm_object_lock(o)
#define VM_OBJECT_WUNLOCK(o) lkpi_vm_object_unlock(o)
#define VM_OBJECT_RLOCK(o) lkpi_vm_object_lock(o)
#define VM_OBJECT_RUNLOCK(o) lkpi_vm_object_unlock(o)
#define VM_OBJECT_ASSERT_WLOCKED(o) ((void)0)
#define VM_OBJECT_ASSERT_LOCKED(o) ((void)0)
#define VM_OBJECT_WOWNED(o) 1
void lkpi_vm_object_lock(vm_object_t o);
void lkpi_vm_object_unlock(vm_object_t o);
#define vm_page_assert_xbusied(m) ((void)0)
#define vm_page_assert_locked(m) ((void)0)
#define vm_page_lock(m) ((void)0)
#define vm_page_unlock(m) ((void)0)

vm_page_t PHYS_TO_VM_PAGE(vm_paddr_t pa);
vm_paddr_t vtophys(const volatile void *va);
#define pmap_kextract(va) vtophys((const void *)(uintptr_t)(va))
#define PMAP_HAS_DMAP 1
void *lkpi_phys_to_dmap(vm_paddr_t pa);
#define PHYS_TO_DMAP(pa) ((vm_offset_t)lkpi_phys_to_dmap(pa))
vm_paddr_t lkpi_dmap_to_phys(vm_offset_t va);
#define DMAP_TO_PHYS(va) lkpi_dmap_to_phys(va)

vm_page_t vm_page_alloc_noobj(int req);
vm_page_t vm_page_alloc_noobj_contig(int req, u_long npages, vm_paddr_t low, vm_paddr_t high,
    u_long alignment, vm_paddr_t boundary, vm_memattr_t memattr);
vm_page_t vm_page_alloc_noobj_contig_domain(int domain, int req, u_long npages, vm_paddr_t low,
    vm_paddr_t high, u_long alignment, vm_paddr_t boundary, vm_memattr_t memattr);
void vm_page_free(vm_page_t m);
void vm_page_wire(vm_page_t m);
bool vm_page_unwire_noq(vm_page_t m);
void vm_page_unwire(vm_page_t m, int queue);
int vm_page_tryxbusy(vm_page_t m);
void vm_page_xunbusy(vm_page_t m);
bool vm_page_busy_acquire(vm_page_t m, int allocflags);
void vm_page_dirty(vm_page_t m);
void vm_page_valid(vm_page_t m);
void vm_page_reference(vm_page_t m);
void vm_page_remove(vm_page_t m);
int vm_page_reclaim_contig(int req, u_long npages, vm_paddr_t low, vm_paddr_t high, u_long alignment, vm_paddr_t boundary);
vm_page_t vm_page_getfake(vm_paddr_t paddr, vm_memattr_t memattr);
void vm_page_initfake(vm_page_t m, vm_paddr_t paddr, vm_memattr_t memattr);
void vm_page_updatefake(vm_page_t m, vm_paddr_t paddr, vm_memattr_t memattr);
#define PQ_NONE 255
#define PQ_ACTIVE 1
#define PQ_INACTIVE 0

void pmap_qenter(vm_offset_t va, vm_page_t *m, int count);
void pmap_qremove(vm_offset_t va, int count);
vm_offset_t kva_alloc(vm_size_t size);
void kva_free(vm_offset_t addr, vm_size_t size);
void *pmap_mapdev(vm_paddr_t pa, vm_size_t size);
void *pmap_mapdev_attr(vm_paddr_t pa, vm_size_t size, vm_memattr_t mode);
void pmap_unmapdev(void *va, vm_size_t size);
int pmap_change_attr(vm_offset_t va, vm_size_t size, int mode);
void pmap_page_set_memattr(vm_page_t m, vm_memattr_t ma);
void pmap_copy_page(vm_page_t src, vm_page_t dst);
void pmap_invalidate_cache(void);
void pmap_invalidate_cache_range(vm_offset_t sva, vm_offset_t eva);
void pmap_force_invalidate_cache_range(vm_offset_t sva, vm_offset_t eva);
void pmap_invalidate_cache_pages(vm_page_t *pages, int count);
#define pmap_page_get_memattr(m) ((vm_memattr_t)(m)->md.pat_mode)
void *kmem_malloc(vm_size_t size, int flags);
void kmem_free(void *addr, vm_size_t size);
extern struct vm_map *kernel_map;
extern u_long vm_cnt_v_free_count_dummy;
/*
 * Mapping an object into the calling process (legacy I915_GEM_MMAP). A Redox
 * driver can't map into its client, so the backend's vm_map_find fails and
 * clients use the fmap-based MMAP_OFFSET path instead.
 */
struct vm_map { vm_size_t size; };
struct vmspace { struct vm_map vm_map; };
#define KERN_SUCCESS 0
#define KERN_INVALID_ADDRESS 1
#define KERN_PROTECTION_FAILURE 2
#define KERN_NO_SPACE 3
#define KERN_INVALID_ARGUMENT 4
#define KERN_FAILURE 5
#define KERN_RESOURCE_SHORTAGE 6
#define VMFS_NO_SPACE 0
#define VMFS_ANY_SPACE 1
#define VMFS_OPTIMAL_SPACE 2
#define MAP_INHERIT_SHARE 0x00000000
int vm_map_find(vm_map_t map, vm_object_t object, vm_ooffset_t offset, vm_offset_t *addr,
    vm_size_t length, vm_offset_t max_addr, int find_space, vm_prot_t prot, vm_prot_t max, int cow);
int vm_mmap_to_errno(int rv);
int vm_object_set_memattr(vm_object_t object, vm_memattr_t memattr);
vm_page_t vm_page_find_least(vm_object_t object, vm_pindex_t pindex);
vm_page_t vm_page_next(vm_page_t m);
#define vm_cnt_dummy 0
#define vm_free_count() (1024 * 1024UL)
#define vm_wait(obj) pause("vmwait", 1)

#endif
