/*
 * malloc(9), uma(9), counter(9) and the pctrie(9) map for LinuxKPI on Redox.
 *
 * Zones do no caching: every uma_zalloc is a heap allocation and runs
 * uminit + ctor, every uma_zfree runs dtor + fini. That is enough for
 * LinuxKPI's kmem_cache (SLAB_TYPESAFE_BY_RCU frees go through call_rcu).
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <sys/counter.h>
#include <sys/pctrie.h>
#include <redox/kern.h>
#include <redox/misc.h>
#include <redox/vm.h>

#include "lkpi_host.h"
#include "lkpi_kern.h"

_Static_assert(M_NOWAIT == LKPI_M_NOWAIT && M_ZERO == LKPI_M_ZERO, "malloc flags");

/* ---- malloc(9) ---- */

void *
lkpi_bsd_malloc(size_t size, int flags)
{
	void *p = lkpi_host_alloc(size, 16, flags);

	if (p == NULL && (flags & M_NOWAIT) == 0)
		panic("malloc(%zu, M_WAITOK) failed", size);
	return p;
}

void *
lkpi_bsd_malloc_aligned(size_t size, size_t align, int flags)
{
	void *p = lkpi_host_alloc(size, align, flags);

	if (p == NULL && (flags & M_NOWAIT) == 0)
		panic("malloc_aligned(%zu, %zu) failed", size, align);
	return p;
}

void *
lkpi_bsd_realloc(void *p, size_t size, int flags)
{
	size_t old;
	void *n;

	if (p != NULL && lkpi_contig_owned(p, &old)) {
		/* A contigmalloc block (kmalloc > PAGE_SIZE): move it to the heap. */
		n = lkpi_host_alloc(size, 16, flags);
		if (n != NULL) {
			memcpy(n, p, MIN(old, size));
			lkpi_contig_free(p);
		}
	} else {
		n = lkpi_host_realloc(p, size, flags);
	}

	if (n == NULL && (flags & M_NOWAIT) == 0)
		panic("realloc(%zu, M_WAITOK) failed", size);
	return n;
}

void
lkpi_bsd_free(void *p)
{
	if (p != NULL && lkpi_contig_owned(p, NULL))
		lkpi_contig_free(p);	/* free(9) of a contigmalloc block */
	else
		lkpi_host_free(p);
}

size_t
lkpi_bsd_malloc_usable_size(const void *p)
{
	size_t n;

	if (p != NULL && lkpi_contig_owned(p, &n))
		return n;
	return lkpi_host_usable_size(p);
}

char *
lkpi_bsd_strdup(const char *s, int flags)
{
	size_t n = strlen(s) + 1;
	char *d = lkpi_bsd_malloc(n, flags);

	if (d != NULL)
		memcpy(d, s, n);
	return d;
}

char *
lkpi_bsd_strndup(const char *s, size_t max, int flags)
{
	size_t n = strnlen(s, max);
	char *d = lkpi_bsd_malloc(n + 1, flags);

	if (d != NULL) {
		memcpy(d, s, n);
		d[n] = '\0';
	}
	return d;
}

/* Not a slab address: nothing here is carved from UMA slabs. */
struct uma_slab *
vtoslab(vm_offset_t va)
{
	(void)va;
	return NULL;
}

/* ---- uma(9) ---- */

struct uma_zone {
	const char *name;
	size_t size;
	size_t align;
	uma_ctor ctor;
	uma_dtor dtor;
	uma_init init;
	uma_fini fini;
	uint32_t flags;
	/* uma_zcache_create */
	int (*import)(void *, void **, int, int, int);
	void (*release)(void *, void **, int);
	void *arg;
};

uma_zone_t
uma_zcreate(const char *name, size_t size, uma_ctor ctor, uma_dtor dtor, uma_init uminit, uma_fini fini,
    int align, uint32_t flags)
{
	uma_zone_t z = lkpi_bsd_malloc(sizeof(*z), M_WAITOK | M_ZERO);

	z->name = name;
	z->size = size;
	z->align = (size_t)align + 1;	/* UMA_ALIGN_* are masks */
	z->ctor = ctor;
	z->dtor = dtor;
	z->init = uminit;
	z->fini = fini;
	z->flags = flags;
	return z;
}

uma_zone_t
uma_zcache_create(const char *name, int size, uma_ctor ctor, uma_dtor dtor, uma_init zinit, uma_fini zfini,
    int (*zimport)(void *, void **, int, int, int), void (*zrelease)(void *, void **, int), void *arg,
    int flags)
{
	uma_zone_t z = uma_zcreate(name, size < 0 ? 0 : (size_t)size, ctor, dtor, zinit, zfini, 0, (uint32_t)flags);

	z->import = zimport;
	z->release = zrelease;
	z->arg = arg;
	return z;
}

void
uma_zdestroy(uma_zone_t z)
{
	lkpi_bsd_free(z);
}

void *
uma_zalloc_arg(uma_zone_t z, void *arg, int flags)
{
	void *item;

	if (z->import != NULL) {
		if (z->import(z->arg, &item, 1, -1, flags) != 1)
			return NULL;
	} else {
		item = lkpi_host_alloc(z->size, z->align, flags & M_ZERO);
		if (item == NULL) {
			if ((flags & M_NOWAIT) == 0)
				panic("uma_zalloc(%s) failed", z->name);
			return NULL;
		}
		if (z->init != NULL && z->init(item, (int)z->size, flags) != 0) {
			lkpi_host_free(item);
			return NULL;
		}
	}
	if ((flags & M_ZERO) && z->import != NULL)
		memset(item, 0, z->size);
	if (z->ctor != NULL && z->ctor(item, (int)z->size, arg, flags) != 0) {
		uma_zfree_arg(z, item, (void *)-1);	/* undo without dtor */
		return NULL;
	}
	return item;
}

void
uma_zfree_arg(uma_zone_t z, void *item, void *arg)
{
	if (item == NULL)
		return;
	if (z->dtor != NULL && arg != (void *)-1)
		z->dtor(item, (int)z->size, arg);
	if (z->release != NULL) {
		z->release(z->arg, &item, 1);
		return;
	}
	if (z->fini != NULL)
		z->fini(item, (int)z->size);
	lkpi_host_free(item);
}

int
uma_zone_reserve(uma_zone_t z, int nitems)
{
	(void)z;
	(void)nitems;
	return 0;
}

void
uma_prealloc(uma_zone_t z, int itemcnt)
{
	(void)z;
	(void)itemcnt;
}

int
uma_zone_set_max(uma_zone_t z, int nitems)
{
	(void)z;
	return nitems;
}

/* ---- counter(9) ---- */

counter_u64_t
counter_u64_alloc(int flags)
{
	return lkpi_bsd_malloc(sizeof(uint64_t), flags | M_ZERO);
}

void
counter_u64_free(counter_u64_t c)
{
	lkpi_bsd_free(c);
}

/* ---- pctrie(9): a sorted array of key pointers ---- */

struct ptmap {
	size_t n, cap;
	uint64_t **v;		/* sorted by *v[i] */
};

static size_t
pt_search(const struct ptmap *m, uint64_t key, bool *found)
{
	size_t lo = 0, hi = m->n;

	while (lo < hi) {
		size_t mid = (lo + hi) / 2;

		if (*m->v[mid] < key)
			lo = mid + 1;
		else
			hi = mid;
	}
	*found = lo < m->n && *m->v[lo] == key;
	return lo;
}

int
lkpi_pctrie_insert(struct pctrie *pt, uint64_t *val)
{
	struct ptmap *m = pt->pt_root;
	bool found;
	size_t i;

	if (m == NULL) {
		m = lkpi_bsd_malloc(sizeof(*m), M_NOWAIT | M_ZERO);
		if (m == NULL)
			return ENOMEM;
		pt->pt_root = m;
	}
	i = pt_search(m, *val, &found);
	if (found)
		panic("pctrie: duplicate key %#jx", (uintmax_t)*val);
	if (m->n == m->cap) {
		size_t cap = m->cap ? m->cap * 2 : 16;
		uint64_t **v = lkpi_bsd_realloc(m->v, cap * sizeof(*v), M_NOWAIT);

		if (v == NULL)
			return ENOMEM;
		m->v = v;
		m->cap = cap;
	}
	memmove(&m->v[i + 1], &m->v[i], (m->n - i) * sizeof(*m->v));
	m->v[i] = val;
	m->n++;
	return 0;
}

uint64_t *
lkpi_pctrie_lookup(struct pctrie *pt, uint64_t key)
{
	struct ptmap *m = pt->pt_root;
	bool found;
	size_t i;

	if (m == NULL)
		return NULL;
	i = pt_search(m, key, &found);
	return found ? m->v[i] : NULL;
}

void
lkpi_pctrie_remove(struct pctrie *pt, uint64_t key)
{
	struct ptmap *m = pt->pt_root;
	bool found;
	size_t i;

	if (m == NULL)
		return;
	i = pt_search(m, key, &found);
	if (!found)
		return;
	memmove(&m->v[i], &m->v[i + 1], (m->n - i - 1) * sizeof(*m->v));
	if (--m->n == 0)
		lkpi_pctrie_reclaim(pt);	/* pctrie_is_empty() checks pt_root */
}

void
lkpi_pctrie_reclaim(struct pctrie *pt)
{
	struct ptmap *m = pt->pt_root;

	if (m == NULL)
		return;
	lkpi_bsd_free(m->v);
	lkpi_bsd_free(m);
	pt->pt_root = NULL;
}

size_t
pctrie_node_size(void)
{
	return 16;
}

int
pctrie_zone_init(void *mem, int size, int flags)
{
	(void)mem;
	(void)size;
	(void)flags;
	return 0;
}
