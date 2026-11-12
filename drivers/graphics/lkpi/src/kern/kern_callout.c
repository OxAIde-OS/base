/*
 * callout(9) on one timer thread.
 *
 * Pending callouts are kept in an array (a few dozen at most for one GPU);
 * the thread sleeps on a host monitor until the earliest deadline. Rules
 * kept from FreeBSD:
 * - A callout with a lock (callout_init_mtx and friends) runs with that
 *   lock held, and callout_stop() called under the lock also cancels a run
 *   that was already picked but has not started.
 * - callout_drain() waits until a running handler returns.
 * - Return values: callout_reset/stop return 1 if a pending run was
 *   cancelled.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <redox/kern.h>
#include <redox/misc.h>

#include "lkpi_host.h"
#include "lkpi_kern.h"

static struct lkpi_lock_storage co_mon;
static struct callout **pend;
static int npend, cappend;

static struct callout *cur;		/* picked or running */
static int cur_started;			/* handler entered */
static int cur_cancelled;		/* stopped/reset after pick, before start */
static void (*cur_drain)(void *);	/* callout_async_drain callback */
static struct thread *co_td;

#define M ((void *)&co_mon)

static long long
deadline_ns(const struct callout *c)
{
	return lkpi_sbt_to_mono_ns(c->c_time);
}

static int
pend_find(struct callout *c)
{
	int i;

	for (i = 0; i < npend; i++)
		if (pend[i] == c)
			return i;
	return -1;
}

static int
pend_remove(struct callout *c)
{
	int i = pend_find(c);

	if (i < 0)
		return 0;
	pend[i] = pend[--npend];
	c->c_iflags &= ~CALLOUT_PENDING;
	return 1;
}

static void
pend_add(struct callout *c)
{
	if (npend == cappend) {
		cappend = cappend ? cappend * 2 : 32;
		pend = lkpi_host_realloc(pend, (unsigned long)cappend * sizeof(*pend), 0);
		if (pend == NULL)
			panic("callout table");
	}
	pend[npend++] = c;
	c->c_iflags |= CALLOUT_PENDING;
}

static void
callout_thread(void *arg)
{
	(void)arg;
	co_td = curthread;
	lkpi_host_mon_lock(M);
	for (;;) {
		long long now = lkpi_host_monotonic_ns(), next = -1;
		struct callout *c = NULL;
		void (*fn)(void *);
		void *fa;
		struct lock_object *lo;
		int how = 0, i;

		for (i = 0; i < npend; i++) {
			long long d = deadline_ns(pend[i]);

			if (d <= now) {
				c = pend[i];
				break;
			}
			if (next < 0 || d < next)
				next = d;
		}
		if (c == NULL) {
			lkpi_host_mon_wait(M, next);
			continue;
		}
		pend_remove(c);
		cur = c;
		cur_started = 0;
		cur_cancelled = 0;
		fn = c->c_func;
		fa = c->c_arg;
		lo = (struct lock_object *)c->c_mtx;
		lkpi_host_mon_unlock(M);

		if (lo != NULL)
			lkpi_lock_retake(lo, (c->c_flags & CALLOUT_SHAREDLOCK) ? 2 : 1);
		lkpi_host_mon_lock(M);
		if (cur_cancelled) {
			lkpi_host_mon_unlock(M);
			if (lo != NULL)
				how = lkpi_lock_drop(lo);
		} else {
			cur_started = 1;
			lkpi_host_mon_unlock(M);
			fn(fa);
			if (lo != NULL && (c->c_flags & CALLOUT_RETURNUNLOCKED) == 0)
				how = lkpi_lock_drop(lo);
		}
		(void)how;
		lkpi_host_mon_lock(M);
		if (cur_drain != NULL) {
			void (*d)(void *) = cur_drain;

			cur_drain = NULL;
			cur = NULL;
			lkpi_host_mon_unlock(M);
			d(fa);
			lkpi_host_mon_lock(M);
		}
		cur = NULL;
		lkpi_host_mon_broadcast(M);
	}
}

void
lkpi_callout_init(void)
{
	if (kthread_add(callout_thread, NULL, NULL, NULL, 0, 0, "callout") != 0)
		panic("callout thread");
}

void
callout_init(struct callout *c, int mpsafe)
{
	(void)mpsafe;
	memset(c, 0, sizeof(*c));
	c->c_cpu = -1;
}

void
_callout_init_lock(struct callout *c, struct lock_object *lock, int flags)
{
	callout_init(c, 1);
	c->c_mtx = (struct mtx *)lock;
	c->c_flags = flags & (CALLOUT_RETURNUNLOCKED | CALLOUT_SHAREDLOCK);
}

/* Cancel a pending or picked-but-not-started run. Monitor held. */
static int
cancel_locked(struct callout *c)
{
	if (pend_remove(c))
		return 1;
	if (cur == c && !cur_started && !cur_cancelled) {
		cur_cancelled = 1;
		return 1;
	}
	return 0;
}

int
callout_reset_sbt_on(struct callout *c, sbintime_t sbt, sbintime_t prec, void (*func)(void *), void *arg, int cpu,
    int flags)
{
	int cancelled;

	(void)prec;
	lkpi_host_mon_lock(M);
	cancelled = cancel_locked(c);
	c->c_func = func;
	c->c_arg = arg;
	c->c_cpu = cpu;
	c->c_time = (flags & C_ABSOLUTE) ? sbt : sbinuptime() + (sbt > 0 ? sbt : 0);
	c->c_flags |= CALLOUT_ACTIVE;
	pend_add(c);
	lkpi_host_mon_broadcast(M);
	lkpi_host_mon_unlock(M);
	return cancelled;
}

void
callout_schedule_sbt(struct callout *c, sbintime_t sbt, sbintime_t precision, int flags)
{
	callout_reset_sbt_on(c, sbt, precision, c->c_func, c->c_arg, c->c_cpu, flags);
}

int
callout_stop(struct callout *c)
{
	int cancelled;

	lkpi_host_mon_lock(M);
	cancelled = cancel_locked(c);
	c->c_flags &= ~CALLOUT_ACTIVE;
	lkpi_host_mon_unlock(M);
	return cancelled;
}

int
callout_drain(struct callout *c)
{
	int cancelled;

	lkpi_host_mon_lock(M);
	cancelled = cancel_locked(c);
	c->c_flags &= ~CALLOUT_ACTIVE;
	if (curthread != co_td)
		while (cur == c)
			lkpi_host_mon_wait(M, -1);
	lkpi_host_mon_unlock(M);
	return cancelled;
}

/*
 * Returns 1 if nothing was running (no callback will come), 0 if the
 * handler is running and drain(arg) will be called when it returns.
 */
int
callout_async_drain(struct callout *c, void (*drain)(void *))
{
	int done;

	lkpi_host_mon_lock(M);
	cancel_locked(c);
	c->c_flags &= ~CALLOUT_ACTIVE;
	done = cur != c || cur_cancelled;
	if (!done)
		cur_drain = drain;
	lkpi_host_mon_unlock(M);
	return done;
}

int
callout_pending(struct callout *c)
{
	return (c->c_iflags & CALLOUT_PENDING) != 0;
}

int
callout_active(struct callout *c)
{
	return (c->c_flags & CALLOUT_ACTIVE) != 0;
}

void
callout_deactivate(struct callout *c)
{
	c->c_flags &= ~CALLOUT_ACTIVE;
}
