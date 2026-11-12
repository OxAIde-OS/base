/* SPDX-License-Identifier: MIT */
/*
 * <sys/stdarg.h>: the va_* macros from the compiler builtins. LinuxKPI's
 * <stdarg.h> just includes this file, so GCC's own stdarg.h is never reached.
 */
#ifndef _REDOX_SYS_STDARG_H_
#define _REDOX_SYS_STDARG_H_
#include <redox/base.h>
#ifndef va_start
#define va_start(ap, last) __builtin_va_start(ap, last)
#define va_end(ap) __builtin_va_end(ap)
#define va_arg(ap, type) __builtin_va_arg(ap, type)
#define va_copy(dst, src) __builtin_va_copy(dst, src)
#define __va_copy(dst, src) __builtin_va_copy(dst, src)
#endif
#endif
