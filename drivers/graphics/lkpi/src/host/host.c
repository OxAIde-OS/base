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
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/random.h>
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

void
lkpi_host_mon_lock(void *p)
{
	pthread_mutex_lock(&((struct mon *)p)->m);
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
		pthread_cond_wait(&mon->c, &mon->m);
		return 0;
	}
	if (lkpi_host_monotonic_ns() >= deadline_ns)
		return 1;
	ts.tv_sec = deadline_ns / 1000000000LL;
	ts.tv_nsec = deadline_ns % 1000000000LL;
	if (pthread_cond_clockwait(&mon->c, &mon->m, CLOCK_MONOTONIC, &ts) == ETIMEDOUT)
		return 1;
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

void
lkpi_host_sleep_ns(long long ns)
{
	struct timespec ts;

	if (ns <= 0)
		return;
	ts.tv_sec = ns / 1000000000LL;
	ts.tv_nsec = ns % 1000000000LL;
	while (nanosleep(&ts, &ts) != 0 && errno == EINTR)
		;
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
	return h->read(h, reg, width);
}

void
lkpi_host_pci_write(void *p, int reg, unsigned int val, int width)
{
	struct lkpi_host_pci *h = p;

	if (h != NULL && h->write != NULL)
		h->write(h, reg, val, width);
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

	pthread_mutex_lock(&holder_mtx);
	r = write(holder_fd, op, sizeof(op));
	pthread_mutex_unlock(&holder_mtx);
	return r == (ssize_t)(uintptr_t)va ? 0 : -1;
}

static void
holder_free(void *va, unsigned long size)
{
	uint64_t op[3] = { RX_ADDRSPACE_OP_MUNMAP, (uint64_t)(uintptr_t)va, size };

	pthread_mutex_lock(&holder_mtx);
	(void)write(holder_fd, op, sizeof(op));
	pthread_mutex_unlock(&holder_mtx);
}

/* Map the holder's [hva, hva + size) here at dst, replacing what is there. */
static int
holder_map(void *dst, const void *hva, unsigned long size)
{
	void *p;

	pthread_mutex_lock(&holder_mtx);
	p = mmap(dst, size, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_FIXED, holder_fd,
	    (off_t)(uintptr_t)hva);
	pthread_mutex_unlock(&holder_mtx);
	return p == dst ? 0 : -1;
}

/* munmap of a range that may hold borrowed (holder-backed) pages. */
static void
local_unmap(void *va, unsigned long size)
{
	pthread_mutex_lock(&holder_mtx);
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
		munmap(va, size);
		return NULL;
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
	pthread_mutex_lock(&holder_mtx);
	(void)mmap(va, size, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0);
	pthread_mutex_unlock(&holder_mtx);
	holder_free(va, size);
}

void
lkpi_host_unreserve(void *va, unsigned long size)
{
	local_unmap(va, (size + HOST_PAGE - 1) & ~(HOST_PAGE - 1));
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

void
lkpi_host_physunmap(void *va, unsigned long long size)
{
	uintptr_t off = (uintptr_t)va & (HOST_PAGE - 1);

	if (va != NULL)
		munmap((char *)va - off, (size + off + HOST_PAGE - 1) & ~(HOST_PAGE - 1));
}
