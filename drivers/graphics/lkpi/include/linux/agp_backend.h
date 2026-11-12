/* SPDX-License-Identifier: MIT */
/*
 * Adds the AGP memory-type flags i915's GMCH GTT (pre-Gen6) passes to
 * intel_gmch_gtt_insert_*; they only select cached vs. uncached PTEs.
 */
#include_next <linux/agp_backend.h>
#ifndef _REDOX_LINUX_AGP_BACKEND_WRAP_
#define _REDOX_LINUX_AGP_BACKEND_WRAP_
#define AGP_USER_TYPES (1 << 16)
#define AGP_USER_MEMORY (AGP_USER_TYPES)
#define AGP_USER_CACHED_MEMORY (AGP_USER_TYPES + 1)
#endif
