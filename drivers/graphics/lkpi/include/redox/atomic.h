/*
 * FreeBSD atomic(9) on GCC/Clang __atomic builtins.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#ifndef _REDOX_LKPI_ATOMIC_H_
#define _REDOX_LKPI_ATOMIC_H_

#include <redox/base.h>

#define _RLK_ATOMIC_ORDERED(NAME, TYPE, SUF, ORD)                                       \
static inline void atomic_add##SUF##_##NAME(volatile TYPE *p, TYPE v)                     \
{ __atomic_fetch_add(p, v, ORD); }                                                      \
static inline void atomic_subtract##SUF##_##NAME(volatile TYPE *p, TYPE v)                \
{ __atomic_fetch_sub(p, v, ORD); }                                                      \
static inline void atomic_set##SUF##_##NAME(volatile TYPE *p, TYPE v)                     \
{ __atomic_fetch_or(p, v, ORD); }                                                       \
static inline void atomic_clear##SUF##_##NAME(volatile TYPE *p, TYPE v)                   \
{ __atomic_fetch_and(p, ~v, ORD); }                                                     \
static inline int atomic_cmpset##SUF##_##NAME(volatile TYPE *p, TYPE e, TYPE n)           \
{ return __atomic_compare_exchange_n(p, &e, n, 0, ORD, __ATOMIC_RELAXED); }             \
static inline int atomic_fcmpset##SUF##_##NAME(volatile TYPE *p, TYPE *e, TYPE n)         \
{ return __atomic_compare_exchange_n(p, e, n, 0, ORD, __ATOMIC_RELAXED); }

#define _RLK_ATOMIC(NAME, TYPE)                                                         \
_RLK_ATOMIC_ORDERED(NAME, TYPE, , __ATOMIC_SEQ_CST)                                     \
_RLK_ATOMIC_ORDERED(NAME, TYPE, _acq, __ATOMIC_ACQUIRE)                                 \
_RLK_ATOMIC_ORDERED(NAME, TYPE, _rel, __ATOMIC_RELEASE)                                 \
static inline TYPE atomic_load_##NAME(const volatile TYPE *p)                                 \
{ return __atomic_load_n(p, __ATOMIC_RELAXED); }                                        \
static inline TYPE atomic_load_acq_##NAME(const volatile TYPE *p)                             \
{ return __atomic_load_n(p, __ATOMIC_ACQUIRE); }                                        \
static inline void atomic_store_##NAME(volatile TYPE *p, TYPE v)                        \
{ __atomic_store_n(p, v, __ATOMIC_RELAXED); }                                           \
static inline void atomic_store_rel_##NAME(volatile TYPE *p, TYPE v)                    \
{ __atomic_store_n(p, v, __ATOMIC_RELEASE); }                                           \
static inline TYPE atomic_fetchadd_##NAME(volatile TYPE *p, TYPE v)                     \
{ return __atomic_fetch_add(p, v, __ATOMIC_SEQ_CST); }                                  \
static inline TYPE atomic_swap_##NAME(volatile TYPE *p, TYPE v)                         \
{ return __atomic_exchange_n(p, v, __ATOMIC_SEQ_CST); }                                 \
static inline TYPE atomic_readandclear_##NAME(volatile TYPE *p)                         \
{ return __atomic_exchange_n(p, 0, __ATOMIC_SEQ_CST); }                                 \
static inline int atomic_testandset_##NAME(volatile TYPE *p, u_int b)                   \
{ TYPE m = (TYPE)1 << (b % (sizeof(TYPE) * 8));                                         \
  return (__atomic_fetch_or(p, m, __ATOMIC_SEQ_CST) & m) != 0; }                        \
static inline int atomic_testandclear_##NAME(volatile TYPE *p, u_int b)                 \
{ TYPE m = (TYPE)1 << (b % (sizeof(TYPE) * 8));                                         \
  return (__atomic_fetch_and(p, ~m, __ATOMIC_SEQ_CST) & m) != 0; }

_RLK_ATOMIC(char, u_char)
_RLK_ATOMIC(short, u_short)
_RLK_ATOMIC(int, u_int)
_RLK_ATOMIC(long, u_long)
_RLK_ATOMIC(8, uint8_t)
_RLK_ATOMIC(16, uint16_t)
_RLK_ATOMIC(32, uint32_t)
_RLK_ATOMIC(64, uint64_t)
_RLK_ATOMIC(ptr, uintptr_t)

/* FreeBSD's _ptr variants take any pointer-sized lvalue. */
#define atomic_load_ptr(p) __atomic_load_n((p), __ATOMIC_RELAXED)
#define atomic_load_acq_ptr(p) __atomic_load_n((p), __ATOMIC_ACQUIRE)
#define atomic_store_ptr(p, v) __atomic_store_n((p), (v), __ATOMIC_RELAXED)
#define atomic_store_rel_ptr(p, v) __atomic_store_n((p), (v), __ATOMIC_RELEASE)

#define atomic_thread_fence_acq() __atomic_thread_fence(__ATOMIC_ACQUIRE)
#define atomic_thread_fence_rel() __atomic_thread_fence(__ATOMIC_RELEASE)
#define atomic_thread_fence_acq_rel() __atomic_thread_fence(__ATOMIC_ACQ_REL)
#define atomic_thread_fence_seq_cst() __atomic_thread_fence(__ATOMIC_SEQ_CST)
#define atomic_interrupt_fence() __compiler_membar()

#define mb() __atomic_thread_fence(__ATOMIC_SEQ_CST)
#define rmb() __atomic_thread_fence(__ATOMIC_ACQUIRE)
#define wmb() __atomic_thread_fence(__ATOMIC_RELEASE)

#endif
