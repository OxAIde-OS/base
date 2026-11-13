/*
 * Internal interfaces between the kernel-side backend files.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#ifndef LKPI_KERN_H
#define LKPI_KERN_H

struct lock_object;
struct thread;

/* kern_main.c */
void lkpi_init(void);		/* run once: threads, callouts, taskqueues, SYSINITs */
void lkpi_fini(void);		/* SYSUNINITs in reverse order */
extern int lkpi_trace_sysinit;
long long lkpi_sbt_to_mono_ns(sbintime_t sbt);	/* sbinuptime() -> host monotonic ns */

/* kern_thread.c */
void lkpi_thread_init(void);

/* kern_bus.c */
void lkpi_bus_init(void);
device_t lkpi_pci_add_function(const uint8_t *cfg, uint32_t domain, uint8_t bus, uint8_t slot, uint8_t func,
    void *host);

/* kern_busdma.c: physically contiguous, zeroed, mapped memory */
void *lkpi_contig_alloc(u_long size, vm_paddr_t low, vm_paddr_t high, u_long align, vm_paddr_t boundary,
    vm_paddr_t *pa);
void lkpi_contig_free(void *va);
bool lkpi_contig_owned(const void *p, size_t *usable);

/* kern_misc.c */
void lkpi_intel_stolen_probe(device_t dev);

/* kern_callout.c, kern_taskqueue.c */
void lkpi_callout_init(void);
void lkpi_taskqueue_init(void);

/*
 * kern_sync.c: lock classes, so _sleep() and callouts can drop and retake
 * any interlock. lo_flags bits 0-3 hold the class.
 */
#define LKPI_LC_MASK 0x0f
#define LKPI_LC_MTX 1
#define LKPI_LC_SX 2
#define LKPI_LC_RW 3
#define LKPI_LO_INITIALIZED 0x10000
/* Returns how it was held (for lkpi_lock_retake): 1 exclusive, 2 shared. */
int lkpi_lock_drop(struct lock_object *lo);
void lkpi_lock_retake(struct lock_object *lo, int how);

#endif
