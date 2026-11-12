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

/* ---- PCI and MMIO (pcid hookup comes with the hardware phase) ---- */

unsigned int
lkpi_host_pci_read(void *h, int reg, int width)
{
	(void)h;
	(void)reg;
	return width == 1 ? 0xffu : width == 2 ? 0xffffu : 0xffffffffu;
}

void
lkpi_host_pci_write(void *h, int reg, unsigned int val, int width)
{
	(void)h;
	(void)reg;
	(void)val;
	(void)width;
}

int
lkpi_host_pci_bar(void *h, int rid, unsigned long long *base, unsigned long long *size)
{
	(void)h;
	(void)rid;
	*base = 0;
	*size = 0;
	return ENXIO;
}

void *
lkpi_host_physmap(unsigned long long phys, unsigned long long size, int write_combining)
{
	(void)phys;
	(void)size;
	(void)write_combining;
	return NULL;
}

void
lkpi_host_physunmap(void *va, unsigned long long size)
{
	(void)va;
	(void)size;
}
