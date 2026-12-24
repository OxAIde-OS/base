/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Minimal stand-in for the part of Linux's maple tree that nouveau_uvmm.c uses (MA_STATE, mas_walk,
 * mas_store_gfp, mas_erase, mas_find, mas_for_each, mtree_empty, mt_init_flags, __mt_destroy).
 * A sorted list of non-overlapping [start, last] ranges; nouveau holds its own mutex around every use and
 * keeps few regions, so linear search is enough. Not a general maple tree.
 */
#ifndef _REDOX_MAPLE_TREE_H_
#define _REDOX_MAPLE_TREE_H_
#include <linux/types.h>
#include <linux/list.h>
#include <linux/slab.h>
#include <linux/gfp.h>

#define MT_FLAGS_LOCK_EXTERN 0x300

struct mt_range {
	struct list_head link;
	unsigned long start, last;
	void *entry;
};

struct maple_tree {
	struct list_head ranges;	/* sorted by start */
	bool inited;
};

struct ma_state {
	struct maple_tree *tree;
	unsigned long index, last;
	unsigned long next;		/* where mas_find continues */
	bool active;
};

#define MA_STATE(name, mt, first, end) \
	struct ma_state name = { .tree = (mt), .index = (first), .last = (end) }

static inline void
mt_init_flags(struct maple_tree *mt, unsigned int flags)
{
	INIT_LIST_HEAD(&mt->ranges);
	mt->inited = true;
}
#define mt_set_external_lock(mt, lock) do { } while (0)

static inline bool
mtree_empty(const struct maple_tree *mt)
{
	return list_empty(&mt->ranges);
}

static inline void
__mt_destroy(struct maple_tree *mt)
{
	struct mt_range *r, *n;

	list_for_each_entry_safe(r, n, &mt->ranges, link) {
		list_del(&r->link);
		kfree(r);
	}
}

/* The entry that contains mas->index; sets index/last to its range. If none, to the gap around index. */
static inline void *
mas_walk(struct ma_state *mas)
{
	struct mt_range *r;
	unsigned long gap_start = 0;

	list_for_each_entry(r, &mas->tree->ranges, link) {
		if (mas->index >= r->start && mas->index <= r->last) {
			mas->index = r->start;
			mas->last = r->last;
			return r->entry;
		}
		if (r->start > mas->index) {
			mas->index = gap_start;
			mas->last = r->start - 1;
			return NULL;
		}
		gap_start = r->last + 1;
	}
	mas->index = gap_start;
	mas->last = ULONG_MAX;
	return NULL;
}

/* Store entry over [index, last]; the caller has checked that the range is free. */
static inline int
mas_store_gfp(struct ma_state *mas, void *entry, gfp_t gfp)
{
	struct mt_range *r, *n;
	struct list_head *pos = &mas->tree->ranges;

	n = kmalloc(sizeof(*n), gfp);
	if (!n)
		return -ENOMEM;
	n->start = mas->index;
	n->last = mas->last;
	n->entry = entry;
	list_for_each_entry(r, &mas->tree->ranges, link) {
		if (r->start > n->start) {
			pos = &r->link;
			break;
		}
	}
	list_add_tail(&n->link, pos);
	return 0;
}

/* Erase the entry that contains mas->index. */
static inline void *
mas_erase(struct ma_state *mas)
{
	struct mt_range *r;
	void *e;

	list_for_each_entry(r, &mas->tree->ranges, link) {
		if (mas->index >= r->start && mas->index <= r->last) {
			e = r->entry;
			mas->index = r->start;
			mas->last = r->last;
			list_del(&r->link);
			kfree(r);
			return e;
		}
	}
	return NULL;
}

/* First entry that ends at or after the search position and starts at or before max. */
static inline void *
mas_find(struct ma_state *mas, unsigned long max)
{
	struct mt_range *r;
	unsigned long from = mas->active ? mas->next : mas->index;

	mas->active = true;
	list_for_each_entry(r, &mas->tree->ranges, link) {
		if (r->last < from)
			continue;
		if (r->start > max)
			return NULL;
		mas->index = r->start;
		mas->last = r->last;
		mas->next = r->last + 1;
		return r->entry;
	}
	return NULL;
}

#define mas_for_each(mas, entry, max) \
	while (((entry) = mas_find((mas), (max))) != NULL)

#endif
