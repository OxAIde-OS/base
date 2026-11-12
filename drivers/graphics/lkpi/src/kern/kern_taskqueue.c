/*
 * taskqueue(9) and the gtaskqueue(9) subset LinuxKPI's tasklets use.
 *
 * Semantics kept from FreeBSD: a task is queued at most once (re-enqueueing
 * bumps ta_pending, which the handler receives); higher ta_priority runs
 * first; taskqueue_drain waits until the task is neither queued nor running;
 * taskqueue_cancel returns EBUSY if it is running.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <sys/gtaskqueue.h>
#include <redox/kern.h>
#include <redox/misc.h>

#include "lkpi_host.h"
#include "lkpi_kern.h"

#define TQ_MAXTHREADS 8

struct tq_running {
	struct task *task;
	struct thread *td;
};

struct taskqueue {
	char name[32];
	struct mtx mtx;
	struct cv work_cv;	/* new work, or exiting */
	struct cv idle_cv;	/* a task finished */
	STAILQ_HEAD(, task) queue;
	taskqueue_enqueue_fn enqueue;
	void *context;
	struct tq_running running[TQ_MAXTHREADS];
	struct thread *threads[TQ_MAXTHREADS];
	int nthreads;
	int blocked;
	int exiting;
};

struct taskqueue *taskqueue_thread;
struct taskqueue *taskqueue_swi;
struct taskqueue *taskqueue_fast;
struct taskqueue *taskqueue_swi_giant;

static struct taskqueue *
tq_create(const char *name, taskqueue_enqueue_fn enqueue, void *context)
{
	struct taskqueue *q;

	q = lkpi_host_alloc(sizeof(*q), 64, LKPI_M_ZERO);
	if (q == NULL)
		return NULL;
	strlcpy(q->name, name, sizeof(q->name));
	mtx_init(&q->mtx, q->name, NULL, MTX_DEF);
	cv_init(&q->work_cv, "tqwork");
	cv_init(&q->idle_cv, "tqidle");
	STAILQ_INIT(&q->queue);
	q->enqueue = enqueue;
	q->context = context;
	return q;
}

struct taskqueue *
taskqueue_create(const char *name, int mflags, taskqueue_enqueue_fn enqueue, void *context)
{
	(void)mflags;
	return tq_create(name, enqueue, context);
}

struct taskqueue *
taskqueue_create_fast(const char *name, int mflags, taskqueue_enqueue_fn enqueue, void *context)
{
	return taskqueue_create(name, mflags, enqueue, context);
}

/* The enqueue hook of thread-backed queues; wakes a worker. */
void
taskqueue_thread_enqueue(void *context)
{
	(void)context;
}

static bool
tq_is_running(struct taskqueue *q, struct task *t)
{
	int i;

	for (i = 0; i < TQ_MAXTHREADS; i++)
		if (q->running[i].task == t)
			return true;
	return false;
}

static bool
tq_any_running(struct taskqueue *q)
{
	int i;

	for (i = 0; i < TQ_MAXTHREADS; i++)
		if (q->running[i].task != NULL)
			return true;
	return false;
}

static void
tq_worker(void *arg)
{
	struct taskqueue *q = arg;
	struct tq_running *slot = NULL;
	int i;

	mtx_lock(&q->mtx);
	for (i = 0; i < TQ_MAXTHREADS; i++) {
		if (q->threads[i] == NULL) {
			q->threads[i] = curthread;
			slot = &q->running[i];
			break;
		}
	}
	if (slot == NULL)
		panic("taskqueue %s: too many threads", q->name);
	slot->td = curthread;
	for (;;) {
		struct task *t;
		int pending;

		while (!q->exiting && (q->blocked || STAILQ_EMPTY(&q->queue)))
			cv_wait(&q->work_cv, &q->mtx);
		if (q->exiting)
			break;
		t = STAILQ_FIRST(&q->queue);
		STAILQ_REMOVE_HEAD(&q->queue, ta_link);
		pending = t->ta_pending;
		t->ta_pending = 0;
		slot->task = t;
		mtx_unlock(&q->mtx);
		t->ta_func(t->ta_context, pending);
		mtx_lock(&q->mtx);
		slot->task = NULL;
		cv_broadcast(&q->idle_cv);
	}
	q->nthreads--;
	cv_broadcast(&q->idle_cv);
	mtx_unlock(&q->mtx);
	kthread_exit();
}

int
taskqueue_start_threads(struct taskqueue **tqp, int count, int pri, const char *name, ...)
{
	struct taskqueue *q = *tqp;
	char buf[MAXCOMLEN + 1];
	__va_list ap;
	int i, error;

	(void)pri;
	va_start(ap, name);
	vsnprintf(buf, sizeof(buf), name, ap);
	va_end(ap);
	for (i = 0; i < count && q->nthreads < TQ_MAXTHREADS; i++) {
		error = kthread_add(tq_worker, q, NULL, NULL, 0, 0, "%s", buf);
		if (error != 0)
			return error;
		mtx_lock(&q->mtx);
		q->nthreads++;
		mtx_unlock(&q->mtx);
	}
	return 0;
}

void
taskqueue_free(struct taskqueue *q)
{
	mtx_lock(&q->mtx);
	q->exiting = 1;
	cv_broadcast(&q->work_cv);
	while (q->nthreads > 0)
		cv_wait(&q->idle_cv, &q->mtx);
	mtx_unlock(&q->mtx);
	/* Threads may still be leaving tq_worker; give them a moment. */
	pause("tqfree", 1);
	lkpi_host_free(q);
}

static int
tq_enqueue_locked(struct taskqueue *q, struct task *t, int flags)
{
	struct task *prev, *it;

	if (t->ta_pending) {
		if (flags & TASKQUEUE_FAIL_IF_PENDING)
			return EEXIST;
		if (t->ta_pending < USHRT_MAX)
			t->ta_pending++;
		return 0;
	}
	if ((flags & TASKQUEUE_FAIL_IF_CANCELING) && q->exiting)
		return ECANCELED;
	/* Insert after the last task with priority >= ours. */
	prev = NULL;
	STAILQ_FOREACH(it, &q->queue, ta_link) {
		if (it->ta_priority < t->ta_priority)
			break;
		prev = it;
	}
	if (prev == NULL)
		STAILQ_INSERT_HEAD(&q->queue, t, ta_link);
	else
		STAILQ_INSERT_AFTER(&q->queue, prev, t, ta_link);
	t->ta_pending = 1;
	cv_signal(&q->work_cv);
	if (q->enqueue != NULL && q->enqueue != taskqueue_thread_enqueue)
		q->enqueue(q->context);
	return 0;
}

int
taskqueue_enqueue_flags(struct taskqueue *q, struct task *t, int flags)
{
	int error;

	mtx_lock(&q->mtx);
	error = tq_enqueue_locked(q, t, flags);
	mtx_unlock(&q->mtx);
	return error;
}

int
taskqueue_enqueue(struct taskqueue *q, struct task *t)
{
	return taskqueue_enqueue_flags(q, t, 0);
}

static int
tq_cancel_locked(struct taskqueue *q, struct task *t, u_int *pendp)
{
	if (t->ta_pending > 0)
		STAILQ_REMOVE(&q->queue, t, task, ta_link);
	if (pendp != NULL)
		*pendp = t->ta_pending;
	t->ta_pending = 0;
	return tq_is_running(q, t) ? EBUSY : 0;
}

int
taskqueue_cancel(struct taskqueue *q, struct task *t, u_int *pendp)
{
	int error;

	mtx_lock(&q->mtx);
	error = tq_cancel_locked(q, t, pendp);
	mtx_unlock(&q->mtx);
	return error;
}

void
taskqueue_drain(struct taskqueue *q, struct task *t)
{
	mtx_lock(&q->mtx);
	while (t->ta_pending != 0 || tq_is_running(q, t))
		cv_wait(&q->idle_cv, &q->mtx);
	mtx_unlock(&q->mtx);
}

void
taskqueue_drain_all(struct taskqueue *q)
{
	mtx_lock(&q->mtx);
	while (!STAILQ_EMPTY(&q->queue) || tq_any_running(q))
		cv_wait(&q->idle_cv, &q->mtx);
	mtx_unlock(&q->mtx);
}

void
taskqueue_quiesce(struct taskqueue *q)
{
	taskqueue_drain_all(q);
}

int
taskqueue_poll_is_busy(struct taskqueue *q, struct task *t)
{
	int busy;

	mtx_lock(&q->mtx);
	busy = t->ta_pending != 0 || tq_is_running(q, t);
	mtx_unlock(&q->mtx);
	return busy;
}

void
taskqueue_block(struct taskqueue *q)
{
	mtx_lock(&q->mtx);
	q->blocked = 1;
	mtx_unlock(&q->mtx);
}

void
taskqueue_unblock(struct taskqueue *q)
{
	mtx_lock(&q->mtx);
	q->blocked = 0;
	cv_broadcast(&q->work_cv);
	mtx_unlock(&q->mtx);
}

int
taskqueue_member(struct taskqueue *q, struct thread *td)
{
	int i;

	for (i = 0; i < TQ_MAXTHREADS; i++)
		if (q->threads[i] == td)
			return 1;
	return 0;
}

/* ---- timeout tasks: a callout that enqueues the task ---- */

#define TT_ARMED 0x1

static void
tt_fire(void *arg)
{
	struct timeout_task *tt = arg;

	mtx_lock(&tt->q->mtx);
	tt->f &= ~TT_ARMED;
	tq_enqueue_locked(tt->q, &tt->t, 0);
	mtx_unlock(&tt->q->mtx);
}

void
lkpi_timeout_task_init(struct taskqueue *q, struct timeout_task *tt, int prio, task_fn_t *func, void *ctx)
{
	TASK_INIT(&tt->t, prio, func, ctx);
	callout_init(&tt->c, 1);
	tt->q = q;
	tt->f = 0;
}

int
taskqueue_enqueue_timeout_sbt(struct taskqueue *q, struct timeout_task *tt, sbintime_t sbt, sbintime_t pr,
    int flags)
{
	int res;

	(void)q;
	mtx_lock(&tt->q->mtx);
	res = tt->t.ta_pending;
	if (sbt <= 0 && (flags & C_ABSOLUTE) == 0) {
		if (callout_stop(&tt->c) > 0)
			tt->f &= ~TT_ARMED;
		tq_enqueue_locked(tt->q, &tt->t, 0);
	} else {
		if (tt->f & TT_ARMED)
			res++;
		tt->f |= TT_ARMED;
		callout_reset_sbt_on(&tt->c, sbt, pr, tt_fire, tt, -1, flags);
	}
	mtx_unlock(&tt->q->mtx);
	return res;
}

int
taskqueue_enqueue_timeout(struct taskqueue *q, struct timeout_task *tt, int ticks_)
{
	return taskqueue_enqueue_timeout_sbt(q, tt, (sbintime_t)ticks_ * (SBT_1S / hz), 0, C_HARDCLOCK);
}

int
taskqueue_cancel_timeout(struct taskqueue *q, struct timeout_task *tt, u_int *pendp)
{
	u_int pending = 0;
	int error;

	(void)q;
	mtx_lock(&tt->q->mtx);
	if (callout_stop(&tt->c) > 0 || (tt->f & TT_ARMED)) {
		tt->f &= ~TT_ARMED;
		pending = 1;
	}
	error = tq_cancel_locked(tt->q, &tt->t, pendp);
	if (pendp != NULL)
		*pendp += pending;
	mtx_unlock(&tt->q->mtx);
	return error;
}

void
taskqueue_drain_timeout(struct taskqueue *q, struct timeout_task *tt)
{
	(void)q;
	callout_drain(&tt->c);
	mtx_lock(&tt->q->mtx);
	tt->f &= ~TT_ARMED;
	mtx_unlock(&tt->q->mtx);
	taskqueue_drain(tt->q, &tt->t);
}

/* ---- gtaskqueue: one "softirq" group, one worker ---- */

struct taskqgroup {
	struct mtx mtx;
	struct cv cv;
	STAILQ_HEAD(, gtask) queue;
	struct gtask *running;
};
struct taskqgroup *qgroup_softirq;

static void
gtq_worker(void *arg)
{
	struct taskqgroup *g = arg;

	mtx_lock(&g->mtx);
	for (;;) {
		struct gtask *t;

		while (STAILQ_EMPTY(&g->queue))
			cv_wait(&g->cv, &g->mtx);
		t = STAILQ_FIRST(&g->queue);
		STAILQ_REMOVE_HEAD(&g->queue, ta_link);
		t->ta_flags &= ~TASK_ENQUEUED;
		g->running = t;
		mtx_unlock(&g->mtx);
		t->ta_func(t->ta_context);
		mtx_lock(&g->mtx);
		g->running = NULL;
		cv_broadcast(&g->cv);
	}
}

struct taskqgroup *
taskqgroup_create(const char *name, int cnt, int stride)
{
	struct taskqgroup *g;

	(void)cnt;
	(void)stride;
	g = lkpi_host_alloc(sizeof(*g), 64, LKPI_M_ZERO);
	if (g == NULL)
		return NULL;
	mtx_init(&g->mtx, name, NULL, MTX_DEF);
	cv_init(&g->cv, name);
	STAILQ_INIT(&g->queue);
	if (kthread_add(gtq_worker, g, NULL, NULL, 0, 0, "%s", name) != 0)
		panic("taskqgroup %s", name);
	return g;
}

void
taskqgroup_destroy(struct taskqgroup *g)
{
	(void)g;	/* lives as long as the driver */
}

int
taskqgroup_attach_cpu(struct taskqgroup *g, struct grouptask *gt, void *uniq, int cpu, device_t dev,
    struct resource *irq, const char *name)
{
	(void)dev;
	(void)irq;
	gt->gt_taskqueue = g;
	gt->gt_uniq = uniq;
	gt->gt_cpu = (int16_t)cpu;
	if (name != NULL)
		strlcpy(gt->gt_name, name, sizeof(gt->gt_name));
	return 0;
}

void
taskqgroup_detach(struct taskqgroup *g, struct grouptask *gt)
{
	mtx_lock(&g->mtx);
	if (gt->gt_task.ta_flags & TASK_ENQUEUED) {
		STAILQ_REMOVE(&g->queue, &gt->gt_task, gtask, ta_link);
		gt->gt_task.ta_flags &= ~TASK_ENQUEUED;
	}
	while (g->running == &gt->gt_task)
		cv_wait(&g->cv, &g->mtx);
	mtx_unlock(&g->mtx);
	gt->gt_taskqueue = NULL;
}

void
taskqgroup_drain_all(struct taskqgroup *g)
{
	mtx_lock(&g->mtx);
	while (!STAILQ_EMPTY(&g->queue) || g->running != NULL)
		cv_wait(&g->cv, &g->mtx);
	mtx_unlock(&g->mtx);
}

int
grouptaskqueue_enqueue(void *queue, struct gtask *t)
{
	struct taskqgroup *g = queue;

	if (g == NULL)
		return EINVAL;
	mtx_lock(&g->mtx);
	if ((t->ta_flags & TASK_ENQUEUED) == 0) {
		t->ta_flags |= TASK_ENQUEUED;
		STAILQ_INSERT_TAIL(&g->queue, t, ta_link);
		cv_broadcast(&g->cv);
	}
	mtx_unlock(&g->mtx);
	return 0;
}

void
lkpi_taskqueue_init(void)
{
	taskqueue_thread = taskqueue_create("thread", M_WAITOK, taskqueue_thread_enqueue, &taskqueue_thread);
	taskqueue_start_threads(&taskqueue_thread, 1, 0, "taskq");
	/* swi and fast queues: one more worker shared by all three. */
	taskqueue_swi = taskqueue_create("swi", M_WAITOK, taskqueue_thread_enqueue, &taskqueue_swi);
	taskqueue_start_threads(&taskqueue_swi, 1, 0, "swi taskq");
	taskqueue_fast = taskqueue_swi;
	taskqueue_swi_giant = taskqueue_swi;
	qgroup_softirq = taskqgroup_create("softirq", 1, 1);
}
