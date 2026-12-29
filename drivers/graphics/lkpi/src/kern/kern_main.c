/*
 * Core FreeBSD kernel services for LinuxKPI on Redox: globals, panic and
 * logging, kvprintf, time and jiffies, SYSINIT ordering, modules, the
 * environment, and small libkern pieces.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <sys/cpuset.h>
#include <redox/kern.h>
#include <redox/misc.h>
#include <redox/bus.h>
#include <redox/cpu.h>

#include "lkpi_host.h"
#include "lkpi_kern.h"

/* ---- globals ---- */

int hz = 1000;
int cold = 1;
struct sysctl_oid lkpi_sysctl_node;	/* every SYSCTL_ADD_* (redox/misc.h) */
int bootverbose;
int mp_ncpus = 1;
int mp_maxid;
int mp_ncores = 1;
int maxcpus = MAXCPU;
u_long physmem;
volatile int lkpi_panicking;
const char *panicstr;
char osrelease[] = "16.0-REDOX-LKPI";
cpuset_t all_cpus;
volatile time_t time_second;
volatile time_t time_uptime;
unsigned long jiffies;
uint64_t tsc_freq;

MALLOC_DEFINE(M_DEVBUF, "devbuf", "device driver memory");
MALLOC_DEFINE(M_TEMP, "temp", "misc temporary data buffers");

/* ---- output, panic ---- */

static void
emit(const char *prefix, const char *fmt, __va_list ap)
{
	char buf[1024];
	size_t n = 0;
	int r;

	if (prefix != NULL)
		n = strlcpy(buf, prefix, sizeof(buf));
	r = vsnprintf(buf + n, sizeof(buf) - n, fmt, ap);
	if (r > 0)
		n += (size_t)r < sizeof(buf) - n ? (size_t)r : sizeof(buf) - n - 1;
	lkpi_host_write(buf, n);
}

void
vpanic(const char *fmt, __va_list ap)
{
	static char msg[512];
	__va_list aq;

	va_copy(aq, ap);
	vsnprintf(msg, sizeof(msg), fmt, aq);
	va_end(aq);
	lkpi_panicking = 1;
	panicstr = msg;
	lkpi_host_write("lkpi: panic: ", 13);
	lkpi_host_write(msg, strlen(msg));
	lkpi_host_write("\n", 1);
	lkpi_host_abort();
}

void
panic(const char *fmt, ...)
{
	__va_list ap;

	va_start(ap, fmt);
	vpanic(fmt, ap);
}

void
vlog(int level, const char *fmt, __va_list ap)
{
	(void)level;
	emit(NULL, fmt, ap);
}

void
log(int level, const char *fmt, ...)
{
	__va_list ap;

	va_start(ap, fmt);
	vlog(level, fmt, ap);
	va_end(ap);
}

int
uprintf(const char *fmt, ...)
{
	__va_list ap;

	va_start(ap, fmt);
	emit(NULL, fmt, ap);
	va_end(ap);
	return 0;
}

/*
 * kvprintf(9): format with libc, then feed the characters to func (or
 * into the buffer at arg when func is NULL, as subr_prf.c does).
 */
int
kvprintf(const char *fmt, void (*func)(int, void *), void *arg, int radix, __va_list ap)
{
	char small[256], *buf = small;
	__va_list aq;
	int n, i;

	(void)radix;
	va_copy(aq, ap);
	n = vsnprintf(small, sizeof(small), fmt, aq);
	va_end(aq);
	if (n < 0)
		return n;
	if ((size_t)n >= sizeof(small)) {
		buf = lkpi_host_alloc((unsigned long)n + 1, 16, 0);
		if (buf == NULL)
			return -1;
		va_copy(aq, ap);
		vsnprintf(buf, (size_t)n + 1, fmt, aq);
		va_end(aq);
	}
	if (func == NULL) {
		memcpy(arg, buf, (size_t)n + 1);
	} else {
		for (i = 0; i < n; i++)
			func((unsigned char)buf[i], arg);
	}
	if (buf != small)
		lkpi_host_free(buf);
	return n;
}

/* ---- time ---- */

static long long boot_ns;

static void
time_update(long long now)
{
	unsigned long j = (unsigned long)((now - boot_ns) / (1000000000LL / hz));

	/* Only move forward; several threads may race here. */
	if ((long)(j - __atomic_load_n(&jiffies, __ATOMIC_RELAXED)) > 0)
		__atomic_store_n(&jiffies, j, __ATOMIC_RELAXED);
	time_uptime = (time_t)((now - boot_ns) / 1000000000LL);
	time_second = (time_t)(lkpi_host_realtime_ns() / 1000000000LL);
}

/*
 * Move jiffies to now. The hardclock thread does this every 4 ms, but if its nanosleep is ever
 * lost (the A2 hang) jiffies freezes, and a Linux `do { usleep_range(); } while (time_before(
 * jiffies, expires))` loop then never ends: i915d's connector probe (intel_digital_port_connected
 * _locked) spun at 100% CPU for minutes (old-tracker#5). The short-sleep loops in the host
 * backend call this, so jiffies advances whenever a thread polls.
 */
void
lkpi_time_tick(void)
{
	time_update(lkpi_host_monotonic_ns());
}

int
lkpi_ticks(void)
{
	time_update(lkpi_host_monotonic_ns());
	return (int)__atomic_load_n(&jiffies, __ATOMIC_RELAXED);
}

sbintime_t
sbinuptime(void)
{
	long long now = lkpi_host_monotonic_ns();

	time_update(now);
	return nstosbt(now - boot_ns);
}

sbintime_t
getsbinuptime(void)
{
	return sbinuptime();
}

long long
lkpi_sbt_to_mono_ns(sbintime_t sbt)
{
	return boot_ns + sbttons(sbt);
}

void
nanouptime(struct timespec *ts)
{
	long long ns = lkpi_host_monotonic_ns() - boot_ns;

	ts->tv_sec = ns / 1000000000LL;
	ts->tv_nsec = ns % 1000000000LL;
}

void
getnanouptime(struct timespec *ts)
{
	nanouptime(ts);
}

void
nanotime(struct timespec *ts)
{
	long long ns = lkpi_host_realtime_ns();

	ts->tv_sec = ns / 1000000000LL;
	ts->tv_nsec = ns % 1000000000LL;
}

void
getnanotime(struct timespec *ts)
{
	nanotime(ts);
}

void
microtime(struct timeval *tv)
{
	struct timespec ts;

	nanotime(&ts);
	tv->tv_sec = ts.tv_sec;
	tv->tv_usec = ts.tv_nsec / 1000;
}

void
getmicrotime(struct timeval *tv)
{
	microtime(tv);
}

void
microuptime(struct timeval *tv)
{
	struct timespec ts;

	nanouptime(&ts);
	tv->tv_sec = ts.tv_sec;
	tv->tv_usec = ts.tv_nsec / 1000;
}

void
getmicrouptime(struct timeval *tv)
{
	microuptime(tv);
}

void
binuptime(struct bintime *bt)
{
	sbintime_t s = sbinuptime();

	bt->sec = s >> 32;
	bt->frac = (uint64_t)(s & 0xffffffff) << 32;
}

void
timevaladd(struct timeval *t1, const struct timeval *t2)
{
	t1->tv_sec += t2->tv_sec;
	t1->tv_usec += t2->tv_usec;
	if (t1->tv_usec >= 1000000) {
		t1->tv_sec++;
		t1->tv_usec -= 1000000;
	}
}

/* ppsratecheck(9): allow at most maxpps events per second. */
int
ppsratecheck(struct timeval *lasttime, int *curpps, int maxpps)
{
	int now = lkpi_ticks();
	int last = (int)lasttime->tv_sec;

	if (lasttime->tv_sec == 0 && lasttime->tv_usec == 0) {
		lasttime->tv_sec = now;
		lasttime->tv_usec = 1;
		*curpps = 1;
		return maxpps != 0;
	}
	if (now - last >= hz) {
		lasttime->tv_sec = now;
		*curpps = 1;
		return maxpps != 0;
	}
	(*curpps)++;
	return maxpps < 0 || *curpps <= maxpps;
}

void
DELAY(int usec)
{
	long long end;

	if (usec <= 0)
		return;
	if (usec >= 1000) {
		lkpi_host_sleep_ns((long long)usec * 1000);
		return;
	}
	end = lkpi_host_monotonic_ns() + (long long)usec * 1000;
	while (lkpi_host_monotonic_ns() < end)
		cpu_spinwait();
}

/* The hardclock: keeps jiffies moving for code that reads it directly. */
static void
hardclock_thread(void *arg)
{
	(void)arg;
	for (;;) {
		lkpi_host_sleep_ns(4000000);
		time_update(lkpi_host_monotonic_ns());
	}
}

/* ---- SYSINIT ---- */

struct si_ent {
	const struct sysinit *si;
	int seq;
};
static struct si_ent *si_tab[2];
static int si_cnt[2], si_cap[2];

void
lkpi_sysinit_register(const struct sysinit *si, int uninit)
{
	int u = uninit != 0;

	if (si_cnt[u] == si_cap[u]) {
		si_cap[u] = si_cap[u] ? si_cap[u] * 2 : 64;
		si_tab[u] = lkpi_host_realloc(si_tab[u], (unsigned long)si_cap[u] * sizeof(*si_tab[u]), 0);
		if (si_tab[u] == NULL)
			panic("sysinit table");
	}
	si_tab[u][si_cnt[u]].si = si;
	si_tab[u][si_cnt[u]].seq = si_cnt[u];
	si_cnt[u]++;
}

static int
si_cmp(const void *a, const void *b)
{
	const struct si_ent *x = a, *y = b;

	if (x->si->subsystem != y->si->subsystem)
		return x->si->subsystem < y->si->subsystem ? -1 : 1;
	if (x->si->order != y->si->order)
		return x->si->order < y->si->order ? -1 : 1;
	return x->seq - y->seq;	/* stable */
}

static unsigned long si_max = ~0UL;	/* LKPI_SYSINIT_MAX: run subsystems below this only */

static void
si_run(int u, int reverse)
{
	int i, n = si_cnt[u];

	qsort(si_tab[u], (size_t)n, sizeof(*si_tab[u]), si_cmp);
	for (i = 0; i < n; i++) {
		const struct sysinit *si = si_tab[u][reverse ? n - 1 - i : i].si;

		if ((unsigned long)si->subsystem >= si_max)
			continue;
		if (lkpi_trace_sysinit)
			printf("lkpi: sysinit %#x.%#x %p\n", si->subsystem, si->order, (void *)si->func);
		si->func(si->udata);
	}
}

int lkpi_trace_sysinit;

/* ---- modules (DECLARE_MODULE / DEV_MODULE) ---- */

/* Loaded modules, for lkpi_fini(). Loads run in sequence from SYSINITs. */
static const moduledata_t *lkpi_modules[64];
static int lkpi_nmodules;

void
lkpi_module_load(const void *data)
{
	const moduledata_t *md = data;
	int error;

	if (md->evhand == NULL)
		return;
	error = md->evhand(NULL, MOD_LOAD, md->priv);
	if (error != 0) {
		printf("lkpi: module %s: load error %d\n", md->name, error);
		return;
	}
	if (lkpi_nmodules == (int)nitems(lkpi_modules))
		panic("lkpi: too many modules");
	lkpi_modules[lkpi_nmodules++] = md;
}

/*
 * MOD_UNLOAD, newest first: a driver's module_exit detaches its devices, so
 * it has to run while the cores it uses are still up (before the SYSUNINITs).
 */
static void
lkpi_modules_unload(void)
{
	while (lkpi_nmodules > 0) {
		const moduledata_t *md = lkpi_modules[--lkpi_nmodules];
		int error = md->evhand(NULL, MOD_UNLOAD, md->priv);

		if (error != 0 && error != EOPNOTSUPP)
			printf("lkpi: module %s: unload error %d\n",
			    md->name, error);
	}
}

/* ---- environment ---- */

char *
kern_getenv(const char *name)
{
	const char *v = lkpi_host_getenv(name);

	return v == NULL ? NULL : lkpi_bsd_strdup(v, M_WAITOK);
}

void
freeenv(char *env)
{
	lkpi_host_free(env);
}

int
testenv(const char *name)
{
	return lkpi_host_getenv(name) != NULL;
}

/* ---- libkern ---- */

quad_t
strtoq(const char *s, char **end, int base)
{
	return strtoll(s, end, base);
}

u_quad_t
strtouq(const char *s, char **end, int base)
{
	return strtoull(s, end, base);
}

void
arc4random_buf(void *buf, size_t len)
{
	lkpi_host_random(buf, len);
}

uint32_t
arc4random(void)
{
	uint32_t v;

	lkpi_host_random(&v, sizeof(v));
	return v;
}

uint32_t
arc4random_uniform(uint32_t upper)
{
	uint32_t min, r;

	if (upper < 2)
		return 0;
	min = -upper % upper;	/* 2**32 % upper, without bias */
	do
		r = arc4random();
	while (r < min);
	return r % upper;
}

/* ---- CPU identification (CPUID) ---- */

u_int cpu_feature, cpu_feature2, cpu_stdext_feature, cpu_stdext_feature2;
u_int cpu_high, cpu_exthigh, cpu_id, cpu_procinfo, cpu_vendor_id, cpu_clflush_line_size = 64;

static void
cpu_identify(void)
{
	u_int a, b, c, d;

	__asm__ volatile("cpuid" : "=a"(a), "=b"(b), "=c"(c), "=d"(d) : "a"(0), "c"(0));
	cpu_high = a;
	if (b == 0x756e6547 && d == 0x49656e69 && c == 0x6c65746e)	/* GenuineIntel */
		cpu_vendor_id = CPU_VENDOR_INTEL;
	else if (b == 0x68747541)					/* AuthenticAMD */
		cpu_vendor_id = CPU_VENDOR_AMD;
	__asm__ volatile("cpuid" : "=a"(a), "=b"(b), "=c"(c), "=d"(d) : "a"(1), "c"(0));
	cpu_id = a;
	cpu_procinfo = b;
	cpu_feature2 = c;
	cpu_feature = d;
	if (d & CPUID_CLFSH)
		cpu_clflush_line_size = ((b >> 8) & 0xff) * 8;
	if (cpu_high >= 7) {
		__asm__ volatile("cpuid" : "=a"(a), "=b"(b), "=c"(c), "=d"(d) : "a"(7), "c"(0));
		cpu_stdext_feature = b;
		cpu_stdext_feature2 = c;
	}
	__asm__ volatile("cpuid" : "=a"(a), "=b"(b), "=c"(c), "=d"(d) : "a"(0x80000000), "c"(0));
	cpu_exthigh = a;
}

/* ---- bring-up ---- */

void
lkpi_init(void)
{
	static int done;
	int i;

	if (done++)
		return;
	boot_ns = lkpi_host_monotonic_ns();
	time_update(boot_ns);
	cpu_identify();
	/*
	 * One logical CPU: critical_enter() is a no-op here, so per-CPU data
	 * (DPCPU) must not be shared by threads that think they own a CPU.
	 */
	/* totalram_pages(): i915 sizes its system memory region from it. */
	physmem = lkpi_host_total_pages();
	if (physmem == 0) {
		printf("lkpi: total RAM unknown; assuming 4 GiB\n");
		physmem = (4UL << 30) / PAGE_SIZE;
	}
	mp_ncpus = 1;
	mp_maxid = 0;
	CPU_ZERO(&all_cpus);
	for (i = 0; i < mp_ncpus; i++)
		CPU_SET(i, &all_cpus);
	if (lkpi_host_getenv("LKPI_TRACE_SYSINIT") != NULL)
		lkpi_trace_sysinit = 1;
	if (lkpi_host_getenv("LKPI_SYSINIT_MAX") != NULL)
		si_max = strtoul(lkpi_host_getenv("LKPI_SYSINIT_MAX"), NULL, 0);
	/* drm.debug: a DRM_UT_* bitmask (0x1ff: everything but vblank noise). */
	if (lkpi_host_getenv("LKPI_DRM_DEBUG") != NULL) {
		extern unsigned long __drm_debug;

		__drm_debug = strtoul(lkpi_host_getenv("LKPI_DRM_DEBUG"), NULL, 0);
	}
	lkpi_thread_init();
	lkpi_bus_init();
	lkpi_callout_init();
	lkpi_taskqueue_init();
	if (lkpi_host_thread_create(hardclock_thread, NULL) != 0)
		panic("hardclock thread");
	si_run(0, 0);
	cold = 0;
}

void
lkpi_fini(void)
{
	lkpi_modules_unload();
	si_run(1, 1);
}
