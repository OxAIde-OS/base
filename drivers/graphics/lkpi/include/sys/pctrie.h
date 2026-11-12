/* SPDX-License-Identifier: MIT */
/*
 * pctrie(9): a map from uint64_t keys to objects that embed their key.
 * LinuxKPI tracks DMA mappings with it. Here the generated functions call a
 * backend map (any ordered or hashed map will do); the node allocator
 * arguments are accepted and unused.
 */
#ifndef _REDOX_SYS_PCTRIE_H_
#define _REDOX_SYS_PCTRIE_H_
#include <redox/base.h>

struct pctrie { void *pt_root; };

static inline void pctrie_init(struct pctrie *ptree) { ptree->pt_root = NULL; }
static inline bool pctrie_is_empty(struct pctrie *ptree) { return ptree->pt_root == NULL; }
size_t pctrie_node_size(void);
int pctrie_zone_init(void *mem, int size, int flags);

/* Backend map; values are pointers to the uint64_t key inside the object. */
int lkpi_pctrie_insert(struct pctrie *ptree, uint64_t *val);
uint64_t *lkpi_pctrie_lookup(struct pctrie *ptree, uint64_t key);
void lkpi_pctrie_remove(struct pctrie *ptree, uint64_t key);
void lkpi_pctrie_reclaim(struct pctrie *ptree);

#define PCTRIE_DEFINE(name, type, field, allocfn, freefn)			\
static inline __unused int							\
name##_PCTRIE_INSERT(struct pctrie *ptree, struct type *ptr)			\
{										\
	return (lkpi_pctrie_insert(ptree, &ptr->field));			\
}										\
static inline __unused struct type *						\
name##_PCTRIE_LOOKUP(struct pctrie *ptree, uint64_t key)			\
{										\
	uint64_t *v = lkpi_pctrie_lookup(ptree, key);				\
	return (v == NULL ? NULL : __containerof(v, struct type, field));	\
}										\
static inline __unused void							\
name##_PCTRIE_REMOVE(struct pctrie *ptree, uint64_t key)			\
{										\
	lkpi_pctrie_remove(ptree, key);						\
}										\
static inline __unused void							\
name##_PCTRIE_RECLAIM(struct pctrie *ptree)					\
{										\
	lkpi_pctrie_reclaim(ptree);						\
}										\
static inline __unused void *name##_PCTRIE_UNUSED_ALLOC(struct pctrie *p)	\
{ return (allocfn(p)); }							\
static inline __unused void name##_PCTRIE_UNUSED_FREE(struct pctrie *p, void *n) \
{ freefn(p, n); }

#endif
