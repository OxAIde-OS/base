/* x86 CPU feature words (<machine/md_var.h>, <machine/specialreg.h>), filled by the backend from CPUID. SPDX-License-Identifier: MIT */
#ifndef _REDOX_LKPI_CPU_H_
#define _REDOX_LKPI_CPU_H_
#include <redox/kern.h>
extern u_int cpu_feature;          /* CPUID.1:EDX */
extern u_int cpu_feature2;         /* CPUID.1:ECX */
extern u_int cpu_stdext_feature;   /* CPUID.7.0:EBX */
extern u_int cpu_stdext_feature2;  /* CPUID.7.0:ECX */
extern u_int cpu_high, cpu_exthigh, cpu_id, cpu_procinfo;
extern char cpu_vendor[];
extern u_int cpu_vendor_id;
extern u_int cpu_clflush_line_size;
/* CPU vendor ids (PCI vendor numbers) and CPUID.1:EAX fields. */
#define CPU_VENDOR_AMD 0x1022
#define CPU_VENDOR_HYGON 0x1d94
#define CPU_VENDOR_IDT 0x111d
#define CPU_VENDOR_CENTAUR CPU_VENDOR_IDT
#define CPU_VENDOR_INTEL 0x8086
#define CPU_VENDOR_NSC 0x100b
#define CPU_VENDOR_RISE 0xdead2bad
#define CPU_VENDOR_SIS 0x1039
#define CPU_VENDOR_TRANSMETA 0x1279
#define CPU_VENDOR_UMC 0xbb8
#define CPU_VENDOR_CYRIX 0x1078
#define CPUID_STEPPING 0x0000000f
#define CPUID_MODEL 0x000000f0
#define CPUID_FAMILY 0x00000f00
#define CPUID_EXT_MODEL 0x000f0000
#define CPUID_EXT_FAMILY 0x0ff00000
#define CPUID_TO_MODEL(id) ((((id) & CPUID_MODEL) >> 4) | (((id) & CPUID_EXT_MODEL) >> 12))
#define CPUID_TO_FAMILY(id) ((((id) & CPUID_FAMILY) >> 8) + (((id) & CPUID_EXT_FAMILY) >> 20))
#define CPUID_TO_STEPPING(id) ((id) & CPUID_STEPPING)
#define CPUID_FPU 0x00000001
#define CPUID_TSC 0x00000010
#define CPUID_MSR 0x00000020
#define CPUID_PAT 0x00010000
#define CPUID_CLFSH 0x00080000
#define CPUID_SSE 0x02000000
#define CPUID_SSE2 0x04000000
#define CPUID2_SSE3 0x00000001
#define CPUID2_SSSE3 0x00000200
#define CPUID2_SSE41 0x00080000
#define CPUID2_SSE42 0x00100000
#define CPUID2_AVX 0x10000000
#define CPUID2_HV 0x80000000
#define CPUID_STDEXT_AVX2 0x00000020
#define CPUID_STDEXT_CLFLUSHOPT 0x00800000
#define CPUID_STDEXT_CLWB 0x01000000
#define CPU_VENDOR_INTEL 0x8086
#define CPU_VENDOR_AMD 0x1022
static inline void clflush(u_long addr) { __asm__ __volatile__("clflush %0" : : "m"(*(volatile char *)addr)); }
static inline void clflushopt(u_long addr) { __asm__ __volatile__(".byte 0x66; clflush %0" : : "m"(*(volatile char *)addr)); }
static inline void mfence(void) { __asm__ __volatile__("mfence" ::: "memory"); }
static inline void lfence(void) { __asm__ __volatile__("lfence" ::: "memory"); }
static inline void sfence(void) { __asm__ __volatile__("sfence" ::: "memory"); }
static inline void wbinvd(void) { /* privileged; the backend asks the kernel instead */ }
static inline uint64_t rdtsc(void) { return __builtin_ia32_rdtsc(); }
static inline void do_cpuid(u_int ax, u_int *p) { __asm__ __volatile__("cpuid" : "=a"(p[0]), "=b"(p[1]), "=c"(p[2]), "=d"(p[3]) : "0"(ax), "2"(0)); }
static inline void cpuid_count(u_int ax, u_int cx, u_int *p) { __asm__ __volatile__("cpuid" : "=a"(p[0]), "=b"(p[1]), "=c"(p[2]), "=d"(p[3]) : "0"(ax), "c"(cx)); }
static inline void ia32_pause(void) { __builtin_ia32_pause(); }
#define fpu_kern_enter(td, ctx, flags) 0
#define fpu_kern_leave(td, ctx) 0
#define fpu_kern_alloc_ctx(flags) ((void *)1)
#define fpu_kern_free_ctx(ctx) ((void)0)
#define FPU_KERN_NORMAL 0
#define FPU_KERN_NOCTX 4
#define FPU_KERN_KTHR 2
#define is_fpu_kern_thread(f) 1
#endif
