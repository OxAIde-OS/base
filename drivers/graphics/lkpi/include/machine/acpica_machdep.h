/* SPDX-License-Identifier: MIT */
/*
 * <machine/acpica_machdep.h>: the x86 platform hooks ACPICA's headers
 * expect. Only ACPICA's types and prototypes are used here (no ACPICA code
 * is compiled in); the Redox backend forwards i915's ACPI calls (_DSM,
 * OpRegion lookup, backlight) to acpid.
 */
#ifndef _REDOX_MACHINE_ACPICA_MACHDEP_H_
#define _REDOX_MACHINE_ACPICA_MACHDEP_H_
#include <redox/base.h>

#define ACPI_SYSTEM_XFACE
#define ACPI_EXTERNAL_XFACE
#define ACPI_INTERNAL_XFACE
#define ACPI_INTERNAL_VAR_XFACE
#define ACPI_ASM_MACROS
#define BREAKPOINT3
<<<<<<< ours
#define ACPI_DISABLE_IRQS() __asm__ volatile("cli")
#define ACPI_ENABLE_IRQS() __asm__ volatile("sti")
#define ACPI_FLUSH_CPU_CACHE() __asm__ volatile("wbinvd")
=======
#if defined(__x86_64__)
#define ACPI_DISABLE_IRQS() __asm__ volatile("cli")
#define ACPI_ENABLE_IRQS() __asm__ volatile("sti")
#define ACPI_FLUSH_CPU_CACHE() __asm__ volatile("wbinvd")
#else
#define ACPI_DISABLE_IRQS()
#define ACPI_ENABLE_IRQS()
#define ACPI_FLUSH_CPU_CACHE() __asm__ volatile("dsb sy" ::: "memory")
#endif
>>>>>>> theirs

int acpi_acquire_global_lock(volatile uint32_t *lock);
int acpi_release_global_lock(volatile uint32_t *lock);
#define ACPI_ACQUIRE_GLOBAL_LOCK(GLptr, Acq) \
	((Acq) = acpi_acquire_global_lock(&((ACPI_TABLE_FACS *)(GLptr))->GlobalLock))
#define ACPI_RELEASE_GLOBAL_LOCK(GLptr, Acq) \
	((Acq) = acpi_release_global_lock(&((ACPI_TABLE_FACS *)(GLptr))->GlobalLock))

#endif
