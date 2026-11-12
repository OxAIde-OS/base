/* SPDX-License-Identifier: MIT */
/*
 * Wraps LinuxKPI's linux/kernel.h for GCC. LinuxKPI defines __is_constexpr
 * as __builtin_constant_p, which clang folds to an integer constant
 * expression but GCC does not, so i915's REG_BIT() (a BUILD_BUG_ON_ZERO
 * bit-field) fails with a non-constant argument. Use the null-pointer-
 * constant form, which is an ICE under both compilers.
 */
#include_next <linux/kernel.h>

#ifndef _REDOX_LINUX_KERNEL_H_WRAP_
#define _REDOX_LINUX_KERNEL_H_WRAP_
#undef __is_constexpr
#define __is_constexpr(x) \
	(sizeof(int) == sizeof(*(8 ? ((void *)((long)(x) * 0l)) : (int *)8)))
#endif
