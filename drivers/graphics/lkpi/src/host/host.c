/*
 * Host half of the LinuxKPI backend: monitors, clocks, threads, heap and
 * output on relibc. See lkpi_host.h.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#define _GNU_SOURCE
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/random.h>
#include <sys/statvfs.h>
#include <time.h>
#include <unistd.h>

#include "lkpi_host.h"

/* ---- monitors ---- */

struct mon {
	pthread_mutex_t m;
	pthread_cond_t c;
};
_Static_assert(sizeof(struct mon) <= LKPI_HOST_MON_SIZE, "monitor storage too small");

/*
 * relibc's PTHREAD_MUTEX_INITIALIZER / PTHREAD_COND_INITIALIZER are all
 * zero, so zeroed storage is a ready monitor. Check that once.
 */
__attribute__((constructor)) static void
mon_check_zero_init(void)
{
	/* Kernel-style code prints with printf; keep it if we crash. */
	setvbuf(stdout, NULL, _IONBF, 0);
	static const pthread_mutex_t mi = PTHREAD_MUTEX_INITIALIZER;
	static const pthread_cond_t ci = PTHREAD_COND_INITIALIZER;
	static const char zero[sizeof(struct mon)];

	if (memcmp(&mi, zero, sizeof(mi)) != 0 || memcmp(&ci, zero, sizeof(ci)) != 0) {
		static const char msg[] = "lkpi: relibc pthread initializers are not zero\n";
		lkpi_host_write(msg, sizeof(msg) - 1);
		abort();
	}
}

/*
 * Blocked-thread dump (a debugging aid for hangs): a thread that blocks in
 * a monitor records where, as a frame-pointer backtrace. Creating
 * /tmp/lkpi-dump makes the watchdog print every blocked thread once (and
 * delete the file); symbolize the addresses with addr2line.
 */
#define BT_DEPTH 14
struct blockinfo {
	struct blockinfo *next;
	unsigned long tid;
	const void *mon;
	int how;		/* 0 running, 1 lock, 2 wait */
	long long since;
	void *bt[BT_DEPTH];
};
static struct blockinfo *_Atomic blockinfos;
static __thread struct blockinfo *my_bi;
static unsigned long next_tid;

static void
bt_capture(void **bt)
{
	void **fp = __builtin_frame_address(0);
	int i;

	for (i = 0; i < BT_DEPTH; i++) {
		void **next;

		if (fp == NULL || ((uintptr_t)fp & 7) != 0) {
			bt[i] = NULL;
			continue;
		}
		bt[i] = fp[1];
		next = fp[0];
		if (next <= fp || (uintptr_t)next - (uintptr_t)fp > (4UL << 20))
			fp = NULL;
		else
			fp = next;
	}
}

static void
block_enter(const void *mon, int how)
{
	struct blockinfo *bi = my_bi;

	if (bi == NULL) {
		bi = calloc(1, sizeof(*bi));
		if (bi == NULL)
			return;
		bi->tid = __atomic_add_fetch(&next_tid, 1, __ATOMIC_RELAXED);
		bi->next = atomic_load(&blockinfos);
		while (!atomic_compare_exchange_weak(&blockinfos, &bi->next, bi))
			;
		my_bi = bi;
	}
	bt_capture(bi->bt);
	bi->mon = mon;
	bi->since = lkpi_host_monotonic_ns();
	__atomic_store_n(&bi->how, how, __ATOMIC_RELEASE);
}

static void
block_leave(void)
{
	if (my_bi != NULL)
		__atomic_store_n(&my_bi->how, 0, __ATOMIC_RELEASE);
}

static void *
dump_watchdog(void *arg)
{
	(void)arg;
	for (;;) {
		struct blockinfo *bi;
		long long now;

		sleep(2);
		if (access("/tmp/lkpi-dump", F_OK) != 0)
			continue;
		unlink("/tmp/lkpi-dump");
		now = lkpi_host_monotonic_ns();
		fprintf(stderr, "lkpi-dump: blocked threads\n");
		for (bi = atomic_load(&blockinfos); bi != NULL; bi = bi->next) {
			int how = __atomic_load_n(&bi->how, __ATOMIC_ACQUIRE), i;

			if (how == 0)
				continue;
			fprintf(stderr, "lkpi-dump: t%lu %s mon %p for %lld ms:", bi->tid, how == 1 ? "lock" : how == 2 ? "wait" : how == 3 ? "sleep" : how == 4 ? "pci-config" : "holder-mtx",
			    bi->mon, (now - bi->since) / 1000000);
			for (i = 0; i < BT_DEPTH && bi->bt[i] != NULL; i++)
				fprintf(stderr, " %p", bi->bt[i]);
			fprintf(stderr, "\n");
		}
		fprintf(stderr, "lkpi-dump: end\n");
	}
	return NULL;
}

__attribute__((constructor)) static void
dump_watchdog_start(void)
{
	pthread_t t;

	if (pthread_create(&t, NULL, dump_watchdog, NULL) == 0)
		pthread_detach(t);
}

void
lkpi_host_mon_lock(void *p)
{
	if (pthread_mutex_trylock(&((struct mon *)p)->m) == 0)
		return;
	block_enter(p, 1);
	pthread_mutex_lock(&((struct mon *)p)->m);
	block_leave();
}

int
lkpi_host_mon_trylock(void *p)
{
	return pthread_mutex_trylock(&((struct mon *)p)->m) == 0;
}

void
lkpi_host_mon_unlock(void *p)
{
	pthread_mutex_unlock(&((struct mon *)p)->m);
}

int
lkpi_host_mon_wait(void *p, long long deadline_ns)
{
	struct mon *mon = p;
	struct timespec ts;

	if (deadline_ns < 0) {
		block_enter(p, 2);
		pthread_cond_wait(&mon->c, &mon->m);
		block_leave();
		return 0;
	}
	if (lkpi_host_monotonic_ns() >= deadline_ns)
		return 1;
	ts.tv_sec = deadline_ns / 1000000000LL;
	ts.tv_nsec = deadline_ns % 1000000000LL;
	block_enter(p, 2);
	if (pthread_cond_clockwait(&mon->c, &mon->m, CLOCK_MONOTONIC, &ts) == ETIMEDOUT) {
		block_leave();
		return 1;
	}
	block_leave();
	return lkpi_host_monotonic_ns() >= deadline_ns;
}

void
lkpi_host_mon_signal(void *p)
{
	pthread_cond_signal(&((struct mon *)p)->c);
}

void
lkpi_host_mon_broadcast(void *p)
{
	pthread_cond_broadcast(&((struct mon *)p)->c);
}

/* ---- clocks ---- */

static long long
clock_ns(clockid_t id)
{
	struct timespec ts;

	clock_gettime(id, &ts);
	return (long long)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

long long
lkpi_host_monotonic_ns(void)
{
	return clock_ns(CLOCK_MONOTONIC);
}

long long
lkpi_host_realtime_ns(void)
{
	return clock_ns(CLOCK_REALTIME);
}

extern void lkpi_time_tick(void);

void
lkpi_host_sleep_ns(long long ns)
{
	struct timespec ts;

	if (ns <= 0)
		return;
	/*
	 * Short sleeps (usleep_range and friends in polling loops) yield until
	 * the deadline instead of calling nanosleep: on the SP3 a 10 us
	 * nanosleep once never returned (a lost kernel wakeup; see
	 * SP3-GPU-HANDOFF.md), hanging a connector probe and the whole display.
	 */
	if (ns < 2000000) {
		long long end = lkpi_host_monotonic_ns() + ns;
		/*
		 * A thread that lives in these yield loops burns a whole CPU (the SP3's i915d showed
		 * one thread at 100% from login on, old-tracker#5). Report the first thread that
		 * does thousands of short sleeps in 2 s, once per thread, with a backtrace.
		 */
		{
			static __thread long long win_start;
			static __thread unsigned long win_count;
			static __thread int reported;

			if (!reported) {
				if (end - win_start > 2000000000LL) {
					win_start = end;
					win_count = 0;
				}
				if (++win_count == 3000) {
					void *bt[BT_DEPTH];
					int i;

					reported = 1;
					bt_capture(bt);
					fprintf(stderr, "lkpi: SPIN: thread %lu did %lu short sleeps (<2 ms, last %lld ns) in 2 s; base %p; bt:",
					    (unsigned long)pthread_self(), win_count, ns, (void *)&lkpi_host_sleep_ns);
					for (i = 0; i < BT_DEPTH && bt[i] != NULL; i++)
						fprintf(stderr, " %p", bt[i]);
					fprintf(stderr, "\n");
				}
			}
		}

		while (lkpi_host_monotonic_ns() < end) {
			lkpi_time_tick();
			sched_yield();
		}
		return;
	}
	ts.tv_sec = ns / 1000000000LL;
	ts.tv_nsec = ns % 1000000000LL;
	block_enter(NULL, 3);	/* shows up in the dump: polling loops sleep here */
	{
		unsigned long eintr = 0;

		while (nanosleep(&ts, &ts) != 0 && errno == EINTR) {
			/*
			 * A signal that stays pending turns this into a spin (one
			 * candidate for the "nanosleep never returned" hang on the
			 * SP3, A2). Say so once, with the pending set.
			 */
			if (++eintr == 10000) {
				sigset_t pend;
				char sigs[128] = "";
				int n = 0;

				sigpending(&pend);
				for (int sig = 1; sig < 32 && n < (int)sizeof(sigs) - 4; sig++)
					if (sigismember(&pend, sig))
						n += snprintf(sigs + n, sizeof(sigs) - n, " %d", sig);
				fprintf(stderr, "lkpi: nanosleep returned EINTR 10000 times in a row; pending:%s\n",
				    sigs[0] ? sigs : " none");
			}
		}
	}
	block_leave();
}

void
lkpi_host_yield(void)
{
	sched_yield();
}

/* ---- threads ---- */

struct start {
	void (*fn)(void *);
	void *arg;
};

static void *
thread_start(void *p)
{
	struct start s = *(struct start *)p;

	free(p);
	s.fn(s.arg);
	return NULL;
}

int
lkpi_host_thread_create(void (*fn)(void *), void *arg)
{
	pthread_t t;
	pthread_attr_t attr;
	struct start *s;
	int error;

	s = malloc(sizeof(*s));
	if (s == NULL)
		return ENOMEM;
	s->fn = fn;
	s->arg = arg;
	pthread_attr_init(&attr);
	pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
	/* Kernel code expects roomy stacks (FreeBSD kstack pages are small, but
	 * Linux-derived code nests deeply under GCC -O2). */
	pthread_attr_setstacksize(&attr, 1024 * 1024);
	error = pthread_create(&t, &attr, thread_start, s);
	pthread_attr_destroy(&attr);
	if (error != 0)
		free(s);
	return error;
}

void
lkpi_host_thread_exit(void)
{
	pthread_exit(NULL);
}

int
lkpi_host_ncpus(void)
{
	long n = sysconf(_SC_NPROCESSORS_ONLN);

	return n > 0 ? (int)n : 1;
}

/* ---- output, randomness, environment ---- */

void
lkpi_host_write(const char *s, unsigned long len)
{
	while (len > 0) {
		ssize_t n = write(STDERR_FILENO, s, len);

		if (n <= 0)
			return;
		s += n;
		len -= (unsigned long)n;
	}
}

void
lkpi_host_random(void *buf, unsigned long len)
{
	unsigned char *p = buf;

	while (len > 0) {
		ssize_t n = getrandom(p, len, 0);

		if (n <= 0) {
			/* No entropy source: not fatal for a graphics driver. */
			uint64_t x = (uint64_t)lkpi_host_monotonic_ns() * 0x9e3779b97f4a7c15ULL;
			while (len > 0) {
				x ^= x << 13; x ^= x >> 7; x ^= x << 17;
				*p++ = (unsigned char)x;
				len--;
			}
			return;
		}
		p += n;
		len -= (unsigned long)n;
	}
}

const char *
lkpi_host_getenv(const char *name)
{
	return getenv(name);
}

/* Total RAM in 4 KiB pages, from the memory scheme (as `free` reads it). */
unsigned long
lkpi_host_total_pages(void)
{
	struct statvfs st;

	if (statvfs("/scheme/memory", &st) != 0 || st.f_bsize == 0)
		return 0;
	return (unsigned long)(((unsigned long long)st.f_blocks * st.f_bsize) / 4096);
}

void
lkpi_host_abort(void)
{
	abort();
}

/* ---- files ---- */

void *
lkpi_host_read_file(const char *path, unsigned long *size)
{
	FILE *f = fopen(path, "rb");
	unsigned char *buf = NULL;
	unsigned long len = 0, cap = 0;
	size_t n;

	if (f == NULL)
		return NULL;
	for (;;) {
		if (len == cap) {
			unsigned char *nb;

			cap = cap ? cap * 2 : 65536;
			nb = lkpi_host_realloc(buf, cap, 0);
			if (nb == NULL) {
				lkpi_host_free(buf);
				fclose(f);
				return NULL;
			}
			buf = nb;
		}
		n = fread(buf + len, 1, cap - len, f);
		if (n == 0)
			break;
		len += n;
	}
	fclose(f);
	*size = len;
	return buf;
}

/* ---- heap ----
 *
 * Every block carries a 16-byte header just below the returned pointer:
 * the raw malloc pointer and the requested size, so aligned blocks can be
 * freed and realloc'd and usable_size works.
 */

struct hdr {
	void *raw;
	unsigned long size;
};
_Static_assert(sizeof(struct hdr) == 16, "header must keep 16-byte alignment");

void *
lkpi_host_alloc(unsigned long size, unsigned long align, int flags)
{
	unsigned char *raw, *p;
	struct hdr *h;

	if (align < 16)
		align = 16;
	if ((align & (align - 1)) != 0)
		return NULL;
	raw = malloc(size + align + sizeof(struct hdr));
	if (raw == NULL)
		return NULL;
	p = (unsigned char *)(((uintptr_t)raw + sizeof(struct hdr) + align - 1) & ~(uintptr_t)(align - 1));
	h = (struct hdr *)p - 1;
	h->raw = raw;
	h->size = size;
	if (flags & LKPI_M_ZERO)
		memset(p, 0, size);
	return p;
}

void
lkpi_host_free(void *p)
{
	if (p != NULL)
		free(((struct hdr *)p - 1)->raw);
}

unsigned long
lkpi_host_usable_size(const void *p)
{
	return p == NULL ? 0 : ((const struct hdr *)p - 1)->size;
}

void *
lkpi_host_realloc(void *p, unsigned long size, int flags)
{
	unsigned long old;
	void *n;

	if (p == NULL)
		return lkpi_host_alloc(size, 16, flags);
	old = lkpi_host_usable_size(p);
	n = lkpi_host_alloc(size, 16, flags & ~LKPI_M_ZERO);
	if (n == NULL)
		return NULL;
	memcpy(n, p, old < size ? old : size);
	if ((flags & LKPI_M_ZERO) && size > old)
		memset((char *)n + old, 0, size - old);
	lkpi_host_free(p);
	return n;
}

/* ---- PCI and MMIO (physmap comes with the pcid hookup) ---- */

unsigned int
lkpi_host_pci_read(void *p, int reg, int width)
{
	struct lkpi_host_pci *h = p;

	if (h == NULL || h->read == NULL)
		return width == 1 ? 0xffu : width == 2 ? 0xffffu : 0xffffffffu;
	block_enter(h, 4);
	unsigned int v = h->read(h, reg, width);
	block_leave();
	return v;
}

void
lkpi_host_pci_write(void *p, int reg, unsigned int val, int width)
{
	struct lkpi_host_pci *h = p;

	if (h != NULL && h->write != NULL) {
		block_enter(h, 4);
		h->write(h, reg, val, width);
		block_leave();
	}
}

int
lkpi_host_pci_bar(void *p, int rid, unsigned long long *base, unsigned long long *size)
{
	struct lkpi_host_pci *h = p;

	*base = 0;
	*size = 0;
	if (h == NULL || h->bar == NULL)
		return ENXIO;
	return h->bar(h, rid, base, size);
}

int
lkpi_host_pci_msi_alloc(void *p, int count)
{
	struct lkpi_host_pci *h = p;

	if (h == NULL || h->msi_alloc == NULL)
		return -ENXIO;
	return h->msi_alloc(h, count);
}

void
lkpi_host_pci_msi_release(void *p)
{
	struct lkpi_host_pci *h = p;

	if (h != NULL && h->msi_release != NULL)
		h->msi_release(h);
}

int
lkpi_host_pci_irq_start(void *p, int idx, void (*fire)(void *arg), void *arg)
{
	struct lkpi_host_pci *h = p;

	if (h == NULL || h->irq_start == NULL)
		return -ENXIO;
	return h->irq_start(h, idx, fire, arg);
}

/* ---- DMA memory ---- */

/* relibc's raw Redox calls (libredox ABI). */
extern size_t redox_sys_call_v0(size_t fd, uint8_t *payload, size_t payload_len, size_t flags,
    const uint64_t *metadata, size_t metadata_len);
#define REDOX_CALL_READ (1UL << 10)
#define REDOX_ERR(r) ((r) > (size_t)-4096)
#define HOST_PAGE 4096UL

static int translation_fd = -1;
static pthread_once_t translation_once = PTHREAD_ONCE_INIT;

static void
translation_open(void)
{
	translation_fd = open("/scheme/memory/translation", O_RDONLY | O_CLOEXEC);
}

unsigned long long
lkpi_host_virt_to_phys(const void *va)
{
	uint64_t buf = (uint64_t)(uintptr_t)va & ~(HOST_PAGE - 1);
	size_t r;

	pthread_once(&translation_once, translation_open);
	if (translation_fd < 0)
		return ~0ULL;
	r = redox_sys_call_v0((size_t)translation_fd, (uint8_t *)&buf, sizeof(buf), REDOX_CALL_READ, NULL, 0);
	if (REDOX_ERR(r))
		return ~0ULL;
	return buf + ((uintptr_t)va & (HOST_PAGE - 1));
}

/*
 * RAM for the backend lives in a holder: a second, empty address space
 * owned by this process (dup(addrspace, "empty")). Every allocation is made
 * in the holder at the same virtual address it gets here, and mapped here by
 * borrowing it from the holder. Redox never lets a process map RAM by
 * physical address, and a process can't borrow from its own address space,
 * but it can borrow from the holder as often as it likes: that is how vmap()
 * gives scattered pages a second, contiguous mapping (lkpi_host_remap).
 */
extern size_t redox_dup_v1(size_t fd, const uint8_t *buf, size_t len);
extern size_t redox_cur_thrfd_v0(void);

#define RX_PROT_WRITE		0x00020000UL
#define RX_PROT_READ		0x00040000UL
#define RX_MAP_PRIVATE		0x0002UL
#define RX_MAP_FIXED_NOREPLACE	0x000CUL
#define RX_ADDRSPACE_OP_MMAP	0UL
#define RX_ADDRSPACE_OP_MUNMAP	1UL

static int holder_fd = -1;
static int zeroed_fd = -1;
static pthread_once_t holder_once = PTHREAD_ONCE_INIT;

/*
 * The kernel locks the holder, then this address space, to borrow; and this
 * address space, then the holder, to unmap a borrowed range. Two threads
 * doing one each deadlock the kernel (it hung the SP3), so every holder
 * operation and every unmap of holder-backed memory takes this mutex.
 */
static pthread_mutex_t holder_mtx = PTHREAD_MUTEX_INITIALIZER;

/* Audit (#68/#5): holder alloc/free operation counts (approximate live figures: a whole-object
 * unreserve frees many page-sized ranges in one operation). A stale range shows up as an EEXIST. */
static unsigned long holder_live_ranges, holder_live_bytes, holder_total_allocs, holder_total_frees;

static void
holder_lock(void)
{
	if (pthread_mutex_trylock(&holder_mtx) == 0)
		return;
	block_enter(&holder_mtx, 5);
	pthread_mutex_lock(&holder_mtx);
	block_leave();
}

static void
holder_open(void)
{
	size_t as, h;

	zeroed_fd = open("/scheme/memory/zeroed@wb?phys_contiguous", O_RDONLY | O_CLOEXEC);
	as = redox_dup_v1(redox_cur_thrfd_v0(), (const uint8_t *)"addrspace", 9);
	if (REDOX_ERR(as))
		return;
	h = redox_dup_v1(as, (const uint8_t *)"empty", 5);
	close((int)as);
	if (!REDOX_ERR(h))
		holder_fd = (int)h;
}

static int
holder_ready(void)
{
	pthread_once(&holder_once, holder_open);
	return holder_fd >= 0 && zeroed_fd >= 0;
}

/* Physically contiguous, zeroed RAM at [va, va + size) in the holder. */
static int
holder_alloc(void *va, unsigned long size)
{
	uint64_t op[6] = {
		RX_ADDRSPACE_OP_MMAP, (uint64_t)zeroed_fd, 0, (uint64_t)(uintptr_t)va, size,
		RX_PROT_READ | RX_PROT_WRITE | RX_MAP_PRIVATE | RX_MAP_FIXED_NOREPLACE,
	};
	ssize_t r;

	holder_lock();
	r = write(holder_fd, op, sizeof(op));
	if (r == (ssize_t)(uintptr_t)va) {
		holder_live_ranges++;
		holder_live_bytes += size;
		holder_total_allocs++;
	}
	pthread_mutex_unlock(&holder_mtx);
	if (r != (ssize_t)(uintptr_t)va) {
		fprintf(stderr, "lkpi: holder alloc of %lu bytes at %p failed (%zd, errno %d); live %lu ranges %lu KiB, %lu allocs %lu frees\n",
		    size, va, r, errno, holder_live_ranges, holder_live_bytes / 1024, holder_total_allocs,
		    holder_total_frees);
		return -1;
	}
	if ((holder_total_allocs & 0x3ff) == 0)
		fprintf(stderr, "lkpi: holder audit: live %lu ranges %lu KiB, %lu allocs %lu frees\n", holder_live_ranges,
		    holder_live_bytes / 1024, holder_total_allocs, holder_total_frees);
	return 0;
}

static void
holder_free(void *va, unsigned long size)
{
	uint64_t op[3] = { RX_ADDRSPACE_OP_MUNMAP, (uint64_t)(uintptr_t)va, size };

	ssize_t r;

	holder_lock();
	r = write(holder_fd, op, sizeof(op));
	if (r >= 0 && holder_live_ranges > 0) {
		holder_live_ranges--;
		holder_live_bytes = holder_live_bytes >= size ? holder_live_bytes - size : 0;
		holder_total_frees++;
	}
	pthread_mutex_unlock(&holder_mtx);
	if (r < 0)
		fprintf(stderr, "lkpi: holder free of %lu bytes at %p failed (errno %d)\n", size, va, errno);
}

/* Map the holder's [hva, hva + size) here at dst, replacing what is there. */
static int
holder_map(void *dst, const void *hva, unsigned long size)
{
	void *p;

	holder_lock();
	p = mmap(dst, size, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_FIXED, holder_fd,
	    (off_t)(uintptr_t)hva);
	pthread_mutex_unlock(&holder_mtx);
	if (p != dst) {
		fprintf(stderr, "lkpi: holder map of %lu bytes at %p from %p failed (errno %d)\n", size, dst,
		    hva, errno);
		return -1;
	}
	return 0;
}

/* munmap of a range that may hold borrowed (holder-backed) pages. */
static void
local_unmap(void *va, unsigned long size)
{
	holder_lock();
	munmap(va, size);
	pthread_mutex_unlock(&holder_mtx);
}

void *
lkpi_host_dma_alloc(unsigned long size, unsigned long long *phys)
{
	void *va;

	size = (size + HOST_PAGE - 1) & ~(HOST_PAGE - 1);
	if (size == 0 || !holder_ready())
		return NULL;
	va = lkpi_host_reserve(size);
	if (va == NULL)
		return NULL;
	if (holder_alloc(va, size) != 0) {
		/*
		 * va is a fresh local reservation, so nothing live can own a holder mapping there: an
		 * EEXIST means a stale range leaked by an earlier path (#68/#5). Free it and retry once
		 * instead of failing (the cursor BO alloc failed this way and Orbital lost its cursor).
		 */
		fprintf(stderr, "lkpi: stale holder range at %p (%lu bytes): freeing it and retrying\n", va, size);
		holder_free(va, size);
		if (holder_alloc(va, size) != 0) {
			munmap(va, size);
			return NULL;
		}
	}
	if (holder_map(va, va, size) != 0 || (*phys = lkpi_host_virt_to_phys(va)) == ~0ULL) {
		local_unmap(va, size);
		holder_free(va, size);
		return NULL;
	}
	return va;
}

void
lkpi_host_dma_free(void *va, unsigned long size)
{
	if (va == NULL)
		return;
	size = (size + HOST_PAGE - 1) & ~(HOST_PAGE - 1);
	local_unmap(va, size);
	holder_free(va, size);
}

int
lkpi_host_remap(void *dst, const void *src, unsigned long size)
{
	if (!holder_ready())
		return -1;
	return holder_map(dst, src, (size + HOST_PAGE - 1) & ~(HOST_PAGE - 1));
}

void *
lkpi_host_reserve(unsigned long size)
{
	void *va;

	size = (size + HOST_PAGE - 1) & ~(HOST_PAGE - 1);
	va = mmap(NULL, size, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	return va == MAP_FAILED ? NULL : va;
}

unsigned long long
lkpi_host_map_zeroed_fixed(void *va, unsigned long size)
{
	unsigned long long pa;

	if (!holder_ready() || holder_alloc(va, size) != 0)
		return ~0ULL;
	if (holder_map(va, va, size) != 0 || (pa = lkpi_host_virt_to_phys(va)) == ~0ULL) {
		lkpi_host_release_fixed(va, size);
		return ~0ULL;
	}
	return pa;
}

void
lkpi_host_release_fixed(void *va, unsigned long size)
{
	/* Back to inaccessible, but still reserved: nothing else may land here. */
	holder_lock();
	(void)mmap(va, size, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0);
	pthread_mutex_unlock(&holder_mtx);
	holder_free(va, size);
}

void
lkpi_host_unreserve(void *va, unsigned long size)
{
	size = (size + HOST_PAGE - 1) & ~(HOST_PAGE - 1);
	local_unmap(va, size);
	/*
	 * A reservation can still have pages from lkpi_host_map_zeroed_fixed
	 * (a shmem object freed whole): free their holder side too, or a later
	 * allocation reusing these addresses fails in the holder.
	 */
	if (holder_ready())
		holder_free(va, size);
}

void *
lkpi_host_physmap(unsigned long long phys, unsigned long long size, int type)
{
	static const char *const path[] = {
		[LKPI_HOST_MEM_UC] = "/scheme/memory/physical@uc",
		[LKPI_HOST_MEM_WC] = "/scheme/memory/physical@wc",
		[LKPI_HOST_MEM_WB] = "/scheme/memory/physical@wb",
	};
	unsigned long long off = phys & (HOST_PAGE - 1);
	void *va;
	int fd;

	if (type < 0 || type > LKPI_HOST_MEM_WB || phys == 0)
		return NULL;
	size = (size + off + HOST_PAGE - 1) & ~(HOST_PAGE - 1);
	fd = open(path[type], O_RDWR | O_CLOEXEC);
	if (fd < 0)
		return NULL;
	va = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)(phys - off));
	close(fd);
	return va == MAP_FAILED ? NULL : (char *)va + off;
}

/*
 * Move a mapping onto dst, replacing what is there. The kernel ignores the
 * address when it maps physical memory, so MAP_FIXED can't place a device
 * page; relibc has no mremap(), and here syscall() is lkpi's own stub. So call
 * the kernel directly. From redox_syscall: SYS_MREMAP, and
 * MremapFlags::FIXED_REPLACE with the protection in MapFlags' position.
 */
static int
move_mapping(void *from, void *dst, unsigned long size)
{
	const unsigned long nr = 155;
	const unsigned long flags = 3 | (unsigned long)(PROT_READ | PROT_WRITE) << 16;
	unsigned long ret;
#if defined(__x86_64__)
	register unsigned long r10 __asm__("r10") = size;
	register unsigned long r8 __asm__("r8") = flags;

	__asm__ volatile("syscall" : "=a"(ret)
	    : "a"(nr), "D"(from), "S"(size), "d"(dst), "r"(r10), "r"(r8)
	    : "rcx", "r11", "memory");
#elif defined(__aarch64__)
	register unsigned long x8 __asm__("x8") = nr;
	register unsigned long x0 __asm__("x0") = (unsigned long)from;
	register unsigned long x1 __asm__("x1") = size;
	register unsigned long x2 __asm__("x2") = (unsigned long)dst;
	register unsigned long x3 __asm__("x3") = size;
	register unsigned long x4 __asm__("x4") = flags;

	__asm__ volatile("svc 0" : "+r"(x0)
	    : "r"(x8), "r"(x1), "r"(x2), "r"(x3), "r"(x4) : "memory");
	ret = x0;
#else
	ret = 0;	/* not ported: fails below */
#endif
	return ret == (unsigned long)dst ? 0 : -1;
}

/*
 * Map n device pages that are not physically contiguous (a VRAM buffer in
 * several blocks) into one range: reserve it, then map each contiguous run and
 * move it into place. pages[] holds page-aligned addresses. Unmap with
 * lkpi_host_physunmap().
 */
void *
lkpi_host_physmap_pages(const unsigned long long *pages, unsigned long long n, int type)
{
	unsigned long long i, j;
	unsigned long len;
	char *base, *run;

	if (n == 0)
		return NULL;
	base = mmap(NULL, n * HOST_PAGE, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	if (base == MAP_FAILED)
		return NULL;
	for (i = 0; i < n; i = j) {
		for (j = i + 1; j < n && pages[j] == pages[i] + (j - i) * HOST_PAGE; j++)
			;
		len = (j - i) * HOST_PAGE;
		run = lkpi_host_physmap(pages[i], len, type);
		if (run == NULL || move_mapping(run, base + i * HOST_PAGE, len) != 0) {
			if (run != NULL)
				munmap(run, len);
			munmap(base, n * HOST_PAGE);
			return NULL;
		}
	}
	return base;
}

void
lkpi_host_physunmap(void *va, unsigned long long size)
{
	uintptr_t off = (uintptr_t)va & (HOST_PAGE - 1);

	if (va != NULL)
		munmap((char *)va - off, (size + off + HOST_PAGE - 1) & ~(HOST_PAGE - 1));
}
