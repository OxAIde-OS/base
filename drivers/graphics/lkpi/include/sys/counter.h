/* SPDX-License-Identifier: MIT */
/* counter(9): statistics counters. One atomic 64-bit value on Redox. */
#ifndef _REDOX_SYS_COUNTER_H_
#define _REDOX_SYS_COUNTER_H_
#include <redox/base.h>
typedef uint64_t *counter_u64_t;
counter_u64_t counter_u64_alloc(int flags);
void counter_u64_free(counter_u64_t c);
#define counter_u64_add(c, inc) ((void)__atomic_fetch_add((c), (inc), __ATOMIC_RELAXED))
#define counter_u64_fetch(c) __atomic_load_n((c), __ATOMIC_RELAXED)
#define counter_u64_zero(c) __atomic_store_n((c), 0, __ATOMIC_RELAXED)
#endif
