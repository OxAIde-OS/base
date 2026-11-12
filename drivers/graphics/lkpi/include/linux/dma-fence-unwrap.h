/* SPDX-License-Identifier: MIT */
/*
 * <linux/dma-fence-unwrap.h> for Redox: walking the leaf fences inside
 * dma_fence_chain / dma_fence_array containers, and merging fences into one.
 * Interface only; the Redox backend implements the functions.
 */
#ifndef _REDOX_LINUX_DMA_FENCE_UNWRAP_H_
#define _REDOX_LINUX_DMA_FENCE_UNWRAP_H_

#include <linux/kernel.h>
#include <linux/dma-fence.h>

struct dma_fence_unwrap {
	struct dma_fence *chain;	/* current chain node */
	struct dma_fence *array;	/* current array, if any */
	unsigned int index;		/* position inside array */
};

struct dma_fence *dma_fence_unwrap_first(struct dma_fence *head,
					 struct dma_fence_unwrap *cursor);
struct dma_fence *dma_fence_unwrap_next(struct dma_fence_unwrap *cursor);

#define dma_fence_unwrap_for_each(fence, cursor, head)			\
	for ((fence) = dma_fence_unwrap_first((head), (cursor)); (fence);	\
	     (fence) = dma_fence_unwrap_next(cursor))

/* Merge num fences (each possibly a container) into one unsignalled fence. */
struct dma_fence *__dma_fence_unwrap_merge(unsigned int num_fences,
					   struct dma_fence **fences,
					   struct dma_fence_unwrap *cursors);

#define dma_fence_unwrap_merge(...) ({					\
	struct dma_fence *__redox_f[] = { __VA_ARGS__ };		\
	struct dma_fence_unwrap __redox_c[ARRAY_SIZE(__redox_f)];	\
	__dma_fence_unwrap_merge(ARRAY_SIZE(__redox_f), __redox_f, __redox_c); \
})

#endif
