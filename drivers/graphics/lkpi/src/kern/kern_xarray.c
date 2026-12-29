/*
 * xa_for_each must skip reserved (NULL) entries, not stop at them.
 *
 * LinuxKPI's xarray keeps a stored NULL (xa_alloc(..., NULL, ...), the
 * reservation i915 makes for a proto context) as the placeholder 0x1 in its
 * radix tree. Its __xa_next returns that entry as NULL, and xa_for_each ends
 * at the first NULL, so every entry after a reserved index is never visited.
 * i915_gem_context_close() walks context_xa this way at file close: after a
 * client that left a context reserved, the later contexts were never closed
 * and leaked with their engines, page tables and objects.
 *
 * Replacement for __xa_next and xa_next (see overrides.txt): continue the
 * search past placeholders, as Linux does.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <linux/xarray.h>
#include <linux/radix-tree.h>

#define	LKPI_XA_NULL_VALUE	((void *)0x1)

void *
__xa_next(struct xarray *xa, unsigned long *pindex, bool not_first)
{
	struct radix_tree_iter iter = { .index = *pindex };
	void **ppslot;

	if (not_first && ++iter.index == 0)
		return (NULL);
	for (;;) {
		void *v;

		if (!radix_tree_iter_find(&xa->xa_head, &iter, &ppslot, 0))
			return (NULL);
		v = *ppslot;
		if (v != LKPI_XA_NULL_VALUE) {
			*pindex = iter.index;
			return (v);
		}
		if (++iter.index == 0)
			return (NULL);
	}
}

void *
xa_next(struct xarray *xa, unsigned long *pindex, bool not_first)
{
	void *retval;

	xa_lock(xa);
	retval = __xa_next(xa, pindex, not_first);
	xa_unlock(xa);

	return (retval);
}
