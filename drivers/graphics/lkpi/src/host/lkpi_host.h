/*
 * The boundary between the two halves of the backend.
 *
 * The src/kern files are built like the vendor code: freestanding, against our
 * FreeBSD-kernel compat headers; the src/host files are built against relibc. Each
 * side includes this header and nothing of the other's, so it may only use
 * plain C types.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#ifndef LKPI_HOST_H
#define LKPI_HOST_H

/*
 * A monitor: a mutex plus a condition variable in caller-provided storage
 * (struct lkpi_lock_storage, 64 bytes). All-zero storage is a valid,
 * unlocked monitor, so statically allocated locks need no init call.
 */
#define LKPI_HOST_MON_SIZE 64
void lkpi_host_mon_lock(void *mon);
int lkpi_host_mon_trylock(void *mon);		/* 1 if acquired */
void lkpi_host_mon_unlock(void *mon);
/*
 * Wait for a signal with the monitor locked. deadline_ns is an absolute
 * lkpi_host_monotonic_ns() value, or -1 for no timeout. Returns 1 if the
 * deadline passed, else 0 (which may be spurious: callers re-check).
 */
int lkpi_host_mon_wait(void *mon, long long deadline_ns);
void lkpi_host_mon_signal(void *mon);
void lkpi_host_mon_broadcast(void *mon);

/* Clocks, in nanoseconds. */
long long lkpi_host_monotonic_ns(void);
long long lkpi_host_realtime_ns(void);
void lkpi_host_sleep_ns(long long ns);
void lkpi_host_yield(void);

/* Threads. Returns 0 or an errno value. */
int lkpi_host_thread_create(void (*fn)(void *), void *arg);
void lkpi_host_thread_exit(void) __attribute__((noreturn));
int lkpi_host_ncpus(void);

/* Output, randomness, environment, fatal exit. */
void lkpi_host_write(const char *s, unsigned long len);
void lkpi_host_random(void *buf, unsigned long len);
const char *lkpi_host_getenv(const char *name);
unsigned long lkpi_host_total_pages(void);
void lkpi_host_abort(void) __attribute__((noreturn));

/*
 * PCI functions and MMIO. h is the handle the daemon passed to
 * lkpi_pci_add_function(): a struct lkpi_host_pci, whose callbacks reach
 * the function (pcid for real hardware, a fake for lkpi-test). A NULL
 * callback reads as all ones / fails with ENXIO.
 */
struct lkpi_host_pci {
	unsigned int (*read)(struct lkpi_host_pci *h, int reg, int width);
	void (*write)(struct lkpi_host_pci *h, int reg, unsigned int val, int width);
	/* Memory BAR at config offset rid (0x10..0x24): physical base, size. */
	int (*bar)(struct lkpi_host_pci *h, int rid, unsigned long long *base, unsigned long long *size);
	/* Enable MSI with up to count vectors; returns how many (>= 1) or -errno. */
	int (*msi_alloc)(struct lkpi_host_pci *h, int count);
	void (*msi_release)(struct lkpi_host_pci *h);
	/*
	 * Deliver vector idx: call fire(arg) on a host thread for every
	 * interrupt (the host acks/unmasks after fire returns). 0 or -errno.
	 */
	int (*irq_start)(struct lkpi_host_pci *h, int idx, void (*fire)(void *arg), void *arg);
};
unsigned int lkpi_host_pci_read(void *h, int reg, int width);
void lkpi_host_pci_write(void *h, int reg, unsigned int val, int width);
int lkpi_host_pci_bar(void *h, int rid, unsigned long long *base, unsigned long long *size);
int lkpi_host_pci_msi_alloc(void *h, int count);
void lkpi_host_pci_msi_release(void *h);
int lkpi_host_pci_irq_start(void *h, int idx, void (*fire)(void *arg), void *arg);
/*
 * Map device memory (BARs, stolen memory; never RAM, which the kernel
 * refuses). type: LKPI_HOST_MEM_*. Returns NULL on failure.
 */
#define LKPI_HOST_MEM_UC 0
#define LKPI_HOST_MEM_WC 1
#define LKPI_HOST_MEM_WB 2
void *lkpi_host_physmap(unsigned long long phys, unsigned long long size, int type);
void *lkpi_host_physmap_pages(const unsigned long long *pages, unsigned long long n, int type);
void lkpi_host_physunmap(void *va, unsigned long long size);

/*
 * DMA memory: pinned, physically contiguous, zeroed, write-back pages from
 * the memory scheme (as drivers/common's Dma). size is rounded up to whole
 * pages. Returns NULL on failure.
 */
void *lkpi_host_dma_alloc(unsigned long size, unsigned long long *phys);
void lkpi_host_dma_free(void *va, unsigned long size);
/* Physical address behind va (a mapped page of this process), or ~0ULL. */
unsigned long long lkpi_host_virt_to_phys(const void *va);

/*
 * Address-space reservations, for objects whose pages are filled in one
 * at a time at fixed addresses (GEM/shmem objects). reserve returns an
 * inaccessible range; map_zeroed_fixed backs [va, va+size) with pinned,
 * physically contiguous zeroed memory and returns its physical address
 * (~0ULL on failure); release_fixed returns a range to the reservation;
 * unreserve drops the whole range.
 */
void *lkpi_host_reserve(unsigned long size);
unsigned long long lkpi_host_map_zeroed_fixed(void *va, unsigned long size);
void lkpi_host_release_fixed(void *va, unsigned long size);
void lkpi_host_unreserve(void *va, unsigned long size);
/* Map RAM mapped at src (holder-backed) a second time at dst, inside a reservation. */
int lkpi_host_remap(void *dst, const void *src, unsigned long size);

/* Whole file into a lkpi_host_alloc() buffer (free with lkpi_host_free), or NULL. */
void *lkpi_host_read_file(const char *path, unsigned long *size);

/* Heap (the kernel side's malloc(9) sits on this). LKPI_M_* match M_*. */
#define LKPI_M_NOWAIT 0x0001
#define LKPI_M_ZERO 0x0100
void *lkpi_host_alloc(unsigned long size, unsigned long align, int flags);
void *lkpi_host_realloc(void *p, unsigned long size, int flags);
void lkpi_host_free(void *p);
unsigned long lkpi_host_usable_size(const void *p);

#endif
