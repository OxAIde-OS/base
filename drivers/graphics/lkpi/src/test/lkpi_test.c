/*
 * lkpi-test: bring up the LinuxKPI backend without a GPU and check the
 * primitives through LinuxKPI's own Linux APIs.
 *
 *   lkpi-test            init (all SYSINITs, so drm + i915 module init too),
 *                        then the self-tests, then exit 0
 *   lkpi-test --stress N repeat the timing tests N times (lost-wakeup hunt)
 *
 * Set LKPI_TRACE_SYSINIT=1 to print each SYSINIT as it runs.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/timer.h>
#include <linux/workqueue.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/wait.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/rcupdate.h>
#include <linux/slab.h>
#include <linux/kthread.h>
#include <linux/gfp.h>
#include <linux/mm.h>
#include <linux/vmalloc.h>

#include "lkpi_host.h"
#include "../kern/lkpi_kern.h"
#include "../kern/lkpi_dev.h"

void exit(int) __dead2;

int failures;
bool verbose;
void test_drm(void);
bool test_drm_attached(void);

#define CHECK(cond, ...) do {						\
	if (!(cond)) {							\
		printf("lkpi-test: FAIL %s:%d: ", __func__, __LINE__);	\
		printf(__VA_ARGS__);					\
		printf("\n");						\
		failures++;						\
	}								\
} while (0)

static long long
ms_since(long long t0)
{
	return (lkpi_host_monotonic_ns() - t0) / 1000000;
}

/* timer_list -> callout */
static struct timer_list t_timer;
static struct completion t_timer_done;

static void
t_timer_fn(struct timer_list *t)
{
	(void)t;
	complete(&t_timer_done);
}

static void
test_timer(void)
{
	long long t0 = lkpi_host_monotonic_ns(), ms;
	unsigned long left;

	init_completion(&t_timer_done);
	timer_setup(&t_timer, t_timer_fn, 0);
	mod_timer(&t_timer, jiffies + msecs_to_jiffies(50));
	left = wait_for_completion_timeout(&t_timer_done, msecs_to_jiffies(2000));
	ms = ms_since(t0);
	CHECK(left != 0, "timer never fired");
	CHECK(ms >= 45 && ms < 500, "timer fired after %lld ms, wanted ~50", ms);
	timer_delete_sync(&t_timer);
}

/* work_struct -> taskqueue */
static struct work_struct t_work;
static int t_work_ran;

static void
t_work_fn(struct work_struct *w)
{
	(void)w;
	t_work_ran++;
}

static void
test_work(void)
{
	INIT_WORK(&t_work, t_work_fn);
	schedule_work(&t_work);
	flush_work(&t_work);
	CHECK(t_work_ran == 1, "work ran %d times", t_work_ran);
}

/* delayed_work -> timeout task */
static struct delayed_work t_dwork;
static struct completion t_dwork_done;

static void
t_dwork_fn(struct work_struct *w)
{
	(void)w;
	complete(&t_dwork_done);
}

static void
test_delayed_work(void)
{
	long long t0 = lkpi_host_monotonic_ns(), ms;

	init_completion(&t_dwork_done);
	INIT_DELAYED_WORK(&t_dwork, t_dwork_fn);
	schedule_delayed_work(&t_dwork, msecs_to_jiffies(30));
	CHECK(wait_for_completion_timeout(&t_dwork_done, msecs_to_jiffies(2000)) != 0, "delayed work never ran");
	ms = ms_since(t0);
	CHECK(ms >= 25 && ms < 500, "delayed work ran after %lld ms, wanted ~30", ms);
}

/* wait_event_timeout: a timeout with no wakeup, then a wakeup from a kthread */
static DECLARE_WAIT_QUEUE_HEAD(t_wq);
static int t_flag;

static int
t_waker(void *arg)
{
	(void)arg;
	msleep(20);
	t_flag = 1;
	wake_up(&t_wq);
	return 0;
}

static void
test_wait_event(void)
{
	long long t0 = lkpi_host_monotonic_ns(), ms;
	long r;

	r = wait_event_timeout(t_wq, t_flag, msecs_to_jiffies(40));
	ms = ms_since(t0);
	if (verbose)
		printf("lkpi-test:   timeout leg done (%lld ms)\n", ms);
	CHECK(r == 0, "wait_event_timeout returned %ld without a wakeup", r);
	CHECK(ms >= 35 && ms < 500, "timeout took %lld ms, wanted ~40", ms);

	t0 = lkpi_host_monotonic_ns();
	kthread_run(t_waker, NULL, "lkpi-waker");
	if (verbose)
		printf("lkpi-test:   waker started\n");
	r = wait_event_timeout(t_wq, t_flag, msecs_to_jiffies(2000));
	ms = ms_since(t0);
	CHECK(r > 0, "wakeup lost (waited %lld ms)", ms);
	CHECK(ms < 500, "wakeup took %lld ms, wanted ~20", ms);
}

/* mutex and spinlock under contention from workers */
static DEFINE_MUTEX(t_mutex);
static DEFINE_SPINLOCK(t_spin);
static long t_counter, t_counter2;
static struct work_struct t_cwork[4];

static void
t_contend(struct work_struct *w)
{
	int i;

	(void)w;
	for (i = 0; i < 20000; i++) {
		mutex_lock(&t_mutex);
		t_counter++;
		mutex_unlock(&t_mutex);
		spin_lock(&t_spin);
		t_counter2++;
		spin_unlock(&t_spin);
	}
}

static void
test_locks(void)
{
	struct workqueue_struct *wq = alloc_workqueue("lkpi-test", WQ_UNBOUND, 4);
	int i;

	CHECK(wq != NULL, "alloc_workqueue failed");
	if (wq == NULL)
		return;
	for (i = 0; i < 4; i++) {
		INIT_WORK(&t_cwork[i], t_contend);
		queue_work(wq, &t_cwork[i]);
	}
	flush_workqueue(wq);
	destroy_workqueue(wq);
	CHECK(t_counter == 80000, "mutex counter %ld, wanted 80000", t_counter);
	CHECK(t_counter2 == 80000, "spinlock counter %ld, wanted 80000", t_counter2);
	CHECK(mutex_trylock(&t_mutex) == 1, "trylock on a free mutex failed");
	CHECK(mutex_is_locked(&t_mutex), "mutex_is_locked false while held");
	mutex_unlock(&t_mutex);
	CHECK(!mutex_is_locked(&t_mutex), "mutex_is_locked true after unlock");
}

/* RCU */
struct t_rcu_obj {
	struct rcu_head rcu;
	int v;
};

static void
test_rcu(void)
{
	struct t_rcu_obj *o = kzalloc(sizeof(*o), GFP_KERNEL);

	CHECK(o != NULL, "kzalloc failed");
	rcu_read_lock();
	rcu_read_unlock();
	synchronize_rcu();
	kfree_rcu(o, rcu);
	rcu_barrier();
}

/* Device nodes: drm's module init registers "drm/<minor>"; with no GPU
 * there is no minor behind them, so open must fail with ENODEV. */
static void
test_dev(void)
{
	static char names[16384];
	unsigned long n = lkpi_dev_list(names, sizeof(names)), i;
	struct lkpi_dev_file *f;
	int nodes = 0, drm0 = 0, r;

	CHECK(n <= sizeof(names), "node list too long (%lu)", n);
	for (i = 0; i < n && i < sizeof(names); i += strlen(names + i) + 1) {
		nodes++;
		if (strcmp(names + i, "drm/0") == 0)
			drm0 = 1;
	}
	if (verbose)
		printf("lkpi-test:   %d device nodes\n", nodes);
	CHECK(drm0, "drm/0 not registered");
	r = lkpi_dev_open("drm/0", LKPI_O_RDWR, &f);
	if (test_drm_attached())	/* minor 0 is the test driver's card0 */
		CHECK(r == 0, "open drm/0 returned %d with a DRM device attached", r);
	else
		CHECK(r == -ENODEV, "open drm/0 returned %d, wanted -ENODEV", r);
	if (r == 0)
		lkpi_dev_close(f);
	r = lkpi_dev_open("nonexistent", LKPI_O_RDWR, &f);
	CHECK(r == -ENOENT, "open of a missing node returned %d", r);
}

/*
 * vmap of scattered pages: the host maps them a second time, back to back
 * (from its holder address space). Writes through either mapping must show
 * in the other. Four threads at once, allocating and freeing meanwhile:
 * holder borrows and unmaps racing each other once deadlocked the kernel.
 */
#define T_VMAP_PAGES 8
#define T_VMAP_THREADS 4
static struct completion t_vmap_done[T_VMAP_THREADS];
static volatile int t_vmap_bad;

static void
t_vmap_once(int tag)
{
	struct page *pages[T_VMAP_PAGES], *spare;
	unsigned int i, j;
	char *va;

	for (i = 0; i < T_VMAP_PAGES; i++) {
		/* Reverse order and a gap: never contiguous in our address space. */
		pages[T_VMAP_PAGES - 1 - i] = alloc_page(GFP_KERNEL | __GFP_ZERO);
		if (pages[T_VMAP_PAGES - 1 - i] == NULL) {
			t_vmap_bad++;
			return;
		}
	}
	spare = alloc_page(GFP_KERNEL);
	va = vmap(pages, T_VMAP_PAGES, VM_MAP, PAGE_KERNEL);
	if (va == NULL) {
		t_vmap_bad++;
	} else {
		for (i = 0; i < T_VMAP_PAGES; i++)
			memset(va + i * PAGE_SIZE, tag + i, PAGE_SIZE);
		for (i = 0; i < T_VMAP_PAGES; i++) {
			unsigned char *p = page_address(pages[i]);

			for (j = 0; j < PAGE_SIZE; j += 512)
				if (p[j] != (unsigned char)(tag + i))
					t_vmap_bad++;
			p[0] = 0x5a;
			if ((unsigned char)va[i * PAGE_SIZE] != 0x5a)
				t_vmap_bad++;
		}
		vunmap(va);
	}
	if (spare != NULL)
		__free_page(spare);
	for (i = 0; i < T_VMAP_PAGES; i++)
		__free_page(pages[i]);
}

static int
t_vmap_thread(void *arg)
{
	int id = (int)(uintptr_t)arg, k;

	for (k = 0; k < 50; k++)
		t_vmap_once(id * 16 + k);
	complete(&t_vmap_done[id]);
	return 0;
}

static void
test_vmap(void)
{
	int i;

	t_vmap_bad = 0;
	t_vmap_once(1);
	CHECK(t_vmap_bad == 0, "single vmap: %d mismatches", t_vmap_bad);
	t_vmap_bad = 0;
	for (i = 0; i < T_VMAP_THREADS; i++) {
		init_completion(&t_vmap_done[i]);
		kthread_run(t_vmap_thread, (void *)(uintptr_t)i, "t_vmap%d", i);
	}
	for (i = 0; i < T_VMAP_THREADS; i++)
		CHECK(wait_for_completion_timeout(&t_vmap_done[i], msecs_to_jiffies(30000)) != 0,
		    "vmap thread %d stuck", i);
	CHECK(t_vmap_bad == 0, "concurrent vmap: %d mismatches", t_vmap_bad);
}

<<<<<<< ours
=======
/* Cache maintenance and barrier instructions of the architecture (DC CIVAC and DSB on aarch64). */
static void
test_cache(void)
{
	static char buf[512] __attribute__((aligned(64)));
	uint64_t t0, t1;
	int i;

	for (i = 0; i < (int)sizeof(buf); i++)
		buf[i] = (char)i;
	for (i = 0; i < (int)sizeof(buf); i += 64)
		clflush((u_long)&buf[i]);
	mfence();
	sfence();
	lfence();
	for (i = 0; i < (int)sizeof(buf); i++)
		CHECK(buf[i] == (char)i, "byte %d changed by the cache flush", i);
	t0 = rdtsc();
	for (i = 0; i < 1000; i++)
		cpu_spinwait();
	t1 = rdtsc();
	CHECK(t1 > t0, "timestamp counter did not advance");
}

>>>>>>> theirs
#define RUN(t) do { if (verbose) printf("lkpi-test: %s\n", #t); t(); } while (0)

static void
run_tests(void)
{
	RUN(test_timer);
	RUN(test_work);
	RUN(test_delayed_work);
	RUN(test_wait_event);
	t_flag = 0;
	RUN(test_locks);
	RUN(test_rcu);
<<<<<<< ours
=======
	RUN(test_cache);
>>>>>>> theirs
	RUN(test_vmap);
	RUN(test_dev);
	RUN(test_drm);
}

int
main(int argc, char **argv)
{
	long long t0 = lkpi_host_monotonic_ns();
	int i, n = 1;

	if (argc == 3 && strcmp(argv[1], "--stress") == 0)
		n = (int)strtol(argv[2], NULL, 10);
	printf("lkpi-test: init\n");
	lkpi_init();
	printf("lkpi-test: init done in %lld ms\n", ms_since(t0));
	verbose = n == 1;
	for (i = 0; i < n; i++) {
		t_work_ran = 0;
		t_counter = t_counter2 = 0;
		run_tests();
		if (n > 1 && (i + 1) % 10 == 0)
			printf("lkpi-test: %d/%d rounds, %d failures\n", i + 1, n, failures);
	}
	printf("lkpi-test: %s (%d failures)\n", failures ? "FAILED" : "ok", failures);
	exit(failures ? 1 : 0);
}
