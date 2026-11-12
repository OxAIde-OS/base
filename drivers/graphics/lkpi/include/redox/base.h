/*
 * FreeBSD kernel environment for LinuxKPI in a Redox userspace driver:
 * compiler macros, basic types and <sys/param.h> constants.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 *
 * Written for Redox from the FreeBSD kernel interfaces documented in
 * section 9 of the FreeBSD manual; no FreeBSD kernel code is copied here.
 */
#ifndef _REDOX_LKPI_BASE_H_
#define _REDOX_LKPI_BASE_H_

#include <stddef.h>
#include <stdint.h>
#include <stdarg.h>
#ifndef _VA_LIST_DEFINED
typedef __builtin_va_list va_list;
#define _VA_LIST_DEFINED
#endif
/*
 * FreeBSD's kernel makes bool a typedef, not stdbool.h's macro: LinuxKPI pastes
 * the type name (LINUXKPI_PARAM_##type), which a macro would expand first.
 */
#define __bool_true_false_are_defined 1
typedef _Bool bool;
#define true 1
#define false 0
#include <limits.h>

/* <sys/cdefs.h> */
#define __BEGIN_DECLS
#define __END_DECLS
#define __FBSDID(s)
#define __packed __attribute__((__packed__))
#define __aligned(x) __attribute__((__aligned__(x)))
#define __section(x) __attribute__((__section__(x)))
#define __unused __attribute__((__unused__))
#define __used __attribute__((__used__))
#define __diagused __attribute__((__unused__))
#define __maybe_unused __attribute__((__unused__))
#define __nosanitizeaddress
#define __nosanitizememory
#define __nosanitizethread
#define __nodebug
#define __no_lock_analysis
#define __lock_annotate(x)
#define __lockable
#define __locks_exclusive(...)
#define __locks_shared(...)
#define __trylocks_exclusive(...)
#define __trylocks_shared(...)
#define __unlocks(...)
#define __asserts_exclusive(...)
#define __asserts_shared(...)
#define __requires_exclusive(...)
#define __requires_shared(...)
#define __requires_unlocked(...)
#define __guarded_by(x)
#define __pt_guarded_by(x)
#define __dead2 __attribute__((__noreturn__))
#define __pure2 __attribute__((__const__))
#define __pure __attribute__((__pure__))
#define __weak_symbol __attribute__((__weak__))
#define __always_inline __attribute__((__always_inline__))
#define __noinline __attribute__((__noinline__))
#define __result_use_check __attribute__((__warn_unused_result__))
#define __malloc_like __attribute__((__malloc__))
#define __alloc_size(x) __attribute__((__alloc_size__(x)))
#define __alloc_size2(n, x) __attribute__((__alloc_size__(n, x)))
#define __alloc_align(x)
#define __printflike(f, a) __attribute__((__format__(__printf__, f, a)))
#define __printf0like(f, a)
#define __scanflike(f, a) __attribute__((__format__(__scanf__, f, a)))
#define __format_arg(f) __attribute__((__format_arg__(f)))
#define __nonnull(x) __attribute__((__nonnull__(x)))
#define __nonnull_all __attribute__((__nonnull__))
#define __returns_twice __attribute__((__returns_twice__))
#define __hidden __attribute__((__visibility__("hidden")))
#define __exported __attribute__((__visibility__("default")))
#define __predict_true(e) __builtin_expect(!!(e), 1)
#define __predict_false(e) __builtin_expect(!!(e), 0)
#define __unreachable() __builtin_unreachable()
#define __restrict restrict
#define __CONCAT1(x, y) x##y
#define __CONCAT(x, y) __CONCAT1(x, y)
#define __STRING(x) #x
#define __XSTRING(x) __STRING(x)
#define __offsetof(t, m) __builtin_offsetof(t, m)
#define __containerof(p, t, m) ((t *)(void *)((char *)(p) - __builtin_offsetof(t, m)))
#define __DECONST(type, var) ((type)(uintptr_t)(const void *)(var))
#define __DEVOLATILE(type, var) ((type)(uintptr_t)(volatile void *)(var))
#define __DEQUALIFY(type, var) ((type)(uintptr_t)(const volatile void *)(var))
#define __nitems(x) (sizeof((x)) / sizeof((x)[0]))
#define __bitcount32(x) __builtin_popcount(x)
#define __bitcount64(x) __builtin_popcountll(x)
#define __bitcountl(x) __builtin_popcountl(x)
#define __bitcount(x) __builtin_popcount(x)
/*
 * Integer-constant-expression bit counts (LinuxKPI's HWEIGHT* without
 * GCC 14's __builtin_popcountg, used in array sizes at file scope).
 */
#define __const_bitcount8(x) \
	((((x) >> 0) & 1) + (((x) >> 1) & 1) + (((x) >> 2) & 1) + (((x) >> 3) & 1) + \
	 (((x) >> 4) & 1) + (((x) >> 5) & 1) + (((x) >> 6) & 1) + (((x) >> 7) & 1))
#define __const_bitcount16(x) (__const_bitcount8((x) & 0xff) + __const_bitcount8(((x) >> 8) & 0xff))
#define __const_bitcount32(x) (__const_bitcount16((x) & 0xffff) + __const_bitcount16(((x) >> 16) & 0xffff))
#define __const_bitcount64(x) \
	(__const_bitcount32((x) & 0xffffffffULL) + __const_bitcount32(((x) >> 32) & 0xffffffffULL))
#define __builtin_is_aligned(x, a) ((((uintptr_t)(x)) & ((a) - 1)) == 0)
#define __read_mostly
#define __read_frequently
#define __exclusive_cache_line __aligned(64)
#define __GNUCLIKE_ASM 3
#define __GNUCLIKE_BUILTIN_CONSTANT_P 1
#define __GNUC_PREREQ__(ma, mi) (__GNUC__ > (ma) || (__GNUC__ == (ma) && __GNUC_MINOR__ >= (mi)))
#define __CC_SUPPORTS___INLINE 1
#define __LP64__ 1
#define __sym_compat(a, b, c)
#define __weak_reference(sym, alias)
#define __strong_reference(sym, alias)
#define __compiler_membar() __asm__ __volatile__("" ::: "memory")
#define __ISO_C_VISIBLE 2011
#define __POSIX_VISIBLE 200809
#define __XSI_VISIBLE 700
#define __BSD_VISIBLE 1

/* <sys/_types.h> */
typedef int8_t __int8_t;
typedef int16_t __int16_t;
typedef int32_t __int32_t;
typedef int64_t __int64_t;
typedef uint8_t __uint8_t;
typedef uint16_t __uint16_t;
typedef uint32_t __uint32_t;
typedef uint64_t __uint64_t;
typedef intptr_t __intptr_t;
typedef uintptr_t __uintptr_t;
typedef intmax_t __intmax_t;
typedef uintmax_t __uintmax_t;
/* GCC's stddef.h defines __size_t as an empty guard macro. */
#undef __size_t
typedef size_t __size_t;
typedef long __ssize_t;
typedef long __off_t;
typedef ptrdiff_t __ptrdiff_t;
typedef long __register_t;
typedef unsigned long __u_register_t;
typedef uint64_t __vm_paddr_t;
typedef uintptr_t __vm_offset_t;
typedef uintptr_t __vm_size_t;
typedef int __ct_rune_t;
typedef uint32_t __uint_fast32_t;
typedef uint64_t __uint_fast64_t;
typedef int64_t __sbintime_t;
typedef long __time_t;
typedef int __clockid_t;
typedef __builtin_va_list __va_list;
typedef uint64_t __dev_t;
typedef int __lwpid_t;
typedef int __pid_t;

/* Basic types (<sys/types.h>) */
typedef unsigned char u_char;
typedef unsigned short u_short;
typedef unsigned int u_int;
typedef unsigned long u_long;
typedef unsigned int uint;
typedef unsigned short ushort;
typedef uint8_t u_int8_t;
typedef uint16_t u_int16_t;
typedef uint32_t u_int32_t;
typedef uint64_t u_int64_t;
typedef uint64_t u_quad_t;
typedef int64_t quad_t;
typedef long ssize_t;
typedef long off_t;
typedef long register_t;
typedef unsigned long u_register_t;
typedef int64_t sbintime_t;
typedef long time_t;
typedef int pid_t;
typedef int lwpid_t;
typedef uint32_t uid_t;
typedef uint32_t gid_t;
typedef uint64_t dev_t;
typedef uint16_t mode_t;
typedef uint64_t ino_t;
typedef uint32_t fflags_t;
typedef char *caddr_t;
typedef const char *c_caddr_t;
typedef uintptr_t vm_offset_t;
typedef uint64_t vm_paddr_t;
typedef uintptr_t vm_size_t;
typedef uint64_t vm_pindex_t;
typedef int64_t vm_ooffset_t;
typedef uint8_t vm_prot_t;
typedef int vm_memattr_t;
typedef uint64_t bus_addr_t;
typedef uint64_t bus_size_t;
typedef uint64_t bus_space_tag_t;
typedef uint64_t bus_space_handle_t;
typedef int64_t intmax_t_compat;
typedef uint32_t in_addr_t;
typedef uint16_t in_port_t;
typedef uint8_t sa_family_t;
typedef uint32_t socklen_t;
typedef int boolean_t;
typedef unsigned long cpuwhich_t;
typedef int accmode_t;
typedef long suseconds_t;
typedef uint32_t useconds_t;
typedef int clockid_t;
typedef uint32_t fixpt_t;
typedef int64_t daddr_t;
typedef uint64_t rlim_t;
typedef int ksiginfo_t_dummy;
typedef uint64_t kvaddr_t;

struct timespec { time_t tv_sec; long tv_nsec; };
struct timeval { time_t tv_sec; suseconds_t tv_usec; };
struct bintime { time_t sec; uint64_t frac; };
struct iovec { void *iov_base; size_t iov_len; };

/* Opaque FreeBSD kernel objects LinuxKPI only passes around. */
typedef struct _device *device_t;
typedef struct devclass *devclass_t;
struct thread;
struct proc;
struct ucred;
struct file;
struct vnode;
struct uio;
struct mount;
struct cdev;
struct knote;
struct selinfo;
struct sysctl_req;
struct sysctl_oid;
struct sysctl_ctx_list { void *first; };
struct sbuf;
struct malloc_type { const char *ks_shortdesc; };
struct lock_object { const char *lo_name; unsigned lo_flags; unsigned lo_data; void *lo_witness; };

/* <sys/param.h> */
#define PAGE_SHIFT 12
#define PAGE_SIZE (1 << PAGE_SHIFT)
#define PAGE_MASK (PAGE_SIZE - 1)
#define PAGE_SIZE_4K PAGE_SIZE
#define NPTEPG (PAGE_SIZE / 8)
#define MAXCPU 64
#define MAXMEMDOM 1
#define MAXPATHLEN 1024
#define MAXCOMLEN 19
#define NBBY 8
#define NBPG PAGE_SIZE
#define CACHE_LINE_SIZE 64
#define CACHE_LINE_SHIFT 6
#define DEV_BSIZE 512
#define MAXPHYS (1024 * 1024)
#define MAXBSIZE 65536
#define IOSIZE_MAX SSIZE_MAX
#ifndef SSIZE_MAX
#define SSIZE_MAX LONG_MAX
#endif
#define OFF_MAX LONG_MAX
#define QUAD_MAX LLONG_MAX
#define UQUAD_MAX ULLONG_MAX
#define howmany(x, y) (((x) + ((y) - 1)) / (y))
#define __howmany(x, y) howmany(x, y)
#define __constexpr_cond(e) (__builtin_constant_p((e)) && (e))
#define nitems(x) __nitems(x)
#define rounddown(x, y) (((x) / (y)) * (y))
#define rounddown2(x, y) ((x) & ~((y) - 1))
#define roundup(x, y) ((((x) + ((y) - 1)) / (y)) * (y))
#define roundup2(x, y) (((x) + ((y) - 1)) & (~((__typeof(x))(y) - 1)))
#define powerof2(x) ((((x) - 1) & (x)) == 0)
#define MIN(a, b) (((a) < (b)) ? (a) : (b))
#define MAX(a, b) (((a) > (b)) ? (a) : (b))
#define trunc_page(x) ((x) & ~PAGE_MASK)
#define round_page(x) (((x) + PAGE_MASK) & ~PAGE_MASK)
#define atop(x) ((x) >> PAGE_SHIFT)
#define ptoa(x) ((x) << PAGE_SHIFT)
#define isset(a, i) (((const unsigned char *)(a))[(i) / NBBY] & (1 << ((i) % NBBY)))
#define isclr(a, i) (!isset(a, i))
#define setbit(a, i) (((unsigned char *)(a))[(i) / NBBY] |= 1 << ((i) % NBBY))
#define clrbit(a, i) (((unsigned char *)(a))[(i) / NBBY] &= ~(1 << ((i) % NBBY)))
#define PRIBIO 16
#define PZERO 22
#define PWAIT 32
#define PSOCK 40
#define PCATCH 0x100
#define PDROP 0x200
#define PVM 4
#define PRI_MIN_KERN 48
#define BYTE_ORDER 1234
#define LITTLE_ENDIAN 1234
#define BIG_ENDIAN 4321
#define _BYTE_ORDER BYTE_ORDER
#define _LITTLE_ENDIAN LITTLE_ENDIAN
#define _BIG_ENDIAN BIG_ENDIAN

#endif
