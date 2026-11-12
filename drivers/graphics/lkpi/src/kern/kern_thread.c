/*
 * Threads and the one process: curthread, kthread(9)/kproc(9), proc
 * lookup, and the scheduler stubs. Every host thread that enters the
 * kernel side gets a struct thread on first use (curthread), so LinuxKPI's
 * `current` works on daemon threads that were not created through it.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <redox/kern.h>
#include <redox/misc.h>

#include "lkpi_host.h"
#include "lkpi_kern.h"

struct proc proc0;
struct thread thread0;
struct proclist allproc = LIST_HEAD_INITIALIZER(allproc);
struct sx allproc_lock;

static struct mtx proc_mtx;	/* PROC_LOCK, for every process (there is one) */
static __thread struct thread *cur_td;
static volatile lwpid_t next_tid = 100000;	/* above PID_MAX: tids, not pids */

int (*lkpi_alloc_current)(struct thread *, int) = linux_alloc_current_noop;

int
linux_alloc_current_noop(struct thread *td, int flags)
{
	(void)td;
	(void)flags;
	return 0;
}

static struct thread *
thread_alloc(const char *name)
{
	struct thread *td;

	td = lkpi_host_alloc(sizeof(*td), 64, LKPI_M_ZERO);
	if (td == NULL)
		panic("lkpi: out of memory for a thread");
	td->td_proc = &proc0;
	td->td_tid = __atomic_fetch_add(&next_tid, 1, __ATOMIC_RELAXED);
	td->td_ucred = proc0.p_ucred;
	strlcpy(td->td_name, name, sizeof(td->td_name));
	return td;
}

/* Separate from thread_alloc: taking proc_mtx needs curthread to exist. */
static void
thread_link(struct thread *td)
{
	mtx_lock(&proc_mtx);
	TAILQ_INSERT_TAIL(&proc0.p_threads, td, td_plist);
	mtx_unlock(&proc_mtx);
}

struct thread *
lkpi_curthread(void)
{
	struct thread *td = cur_td;

	if (__predict_false(td == NULL)) {
		td = thread_alloc("lkpi");
		cur_td = td;
		thread_link(td);
	}
	return td;
}

void
lkpi_thread_init(void)
{
	cur_td = &thread0;
	TAILQ_INIT(&proc0.p_threads);
	proc0.p_pid = 1;
	proc0.p_flag = P_SYSTEM | P_KPROC;
	proc0.p_state = PRS_NORMAL;
	strlcpy(proc0.p_comm, "lkpi", sizeof(proc0.p_comm));
	LIST_INSERT_HEAD(&allproc, &proc0, p_list);
	mtx_init(&proc_mtx, "proc", NULL, MTX_DEF);
	sx_init(&allproc_lock, "allproc");

	/* The thread that runs lkpi_init() is thread0. */
	thread0.td_proc = &proc0;
	thread0.td_tid = __atomic_fetch_add(&next_tid, 1, __ATOMIC_RELAXED);
	strlcpy(thread0.td_name, "lkpi-main", sizeof(thread0.td_name));
	TAILQ_INSERT_TAIL(&proc0.p_threads, &thread0, td_plist);
	cur_td = &thread0;
}

void
lkpi_proc_lock(struct proc *p)
{
	(void)p;
	mtx_lock(&proc_mtx);
}

void
lkpi_proc_unlock(struct proc *p)
{
	(void)p;
	mtx_unlock(&proc_mtx);
}

struct proc *
pfind(pid_t pid)
{
	if (pid != proc0.p_pid)
		return NULL;
	PROC_LOCK(&proc0);
	return &proc0;
}

struct thread *
tdfind(lwpid_t tid, pid_t pid)
{
	struct thread *td;

	if (pid != -1 && pid != proc0.p_pid)
		return NULL;
	PROC_LOCK(&proc0);
	TAILQ_FOREACH(td, &proc0.p_threads, td_plist)
		if (td->td_tid == tid)
			return td;
	PROC_UNLOCK(&proc0);
	return NULL;
}

void
thread_reap_barrier(void)
{
}

/* ---- kthread(9) / kproc(9) ---- */

struct kstart {
	void (*func)(void *);
	void *arg;
	struct thread *td;
	struct lkpi_lock_storage gate;	/* monitor */
	int stopped;			/* RFSTOPPED: wait for sched_add() */
};

static void
kthread_trampoline(void *p)
{
	struct kstart *ksp = p, ks;

	lkpi_host_mon_lock(&ksp->gate);
	while (ksp->stopped)
		lkpi_host_mon_wait(&ksp->gate, -1);
	lkpi_host_mon_unlock(&ksp->gate);
	ks = *ksp;
	ks.td->td_lkpi_start = NULL;
	lkpi_host_free(ksp);
	cur_td = ks.td;
	ks.func(ks.arg);
	kthread_exit();
}

void
lkpi_sched_add(struct thread *td)
{
	struct kstart *ks = td->td_lkpi_start;

	if (ks == NULL)
		return;
	lkpi_host_mon_lock(&ks->gate);
	ks->stopped = 0;
	lkpi_host_mon_broadcast(&ks->gate);
	lkpi_host_mon_unlock(&ks->gate);
}

static int
kthread_start(void (*func)(void *), void *arg, struct thread **tdp, int flags, const char *fmt, __va_list ap)
{
	struct kstart *ks;
	char name[MAXCOMLEN + 1];
	int error;

	vsnprintf(name, sizeof(name), fmt, ap);
	ks = lkpi_host_alloc(sizeof(*ks), 16, LKPI_M_ZERO);
	if (ks == NULL)
		return ENOMEM;
	ks->func = func;
	ks->arg = arg;
	ks->td = thread_alloc(name);
	thread_link(ks->td);
	if (tdp != NULL)
		*tdp = ks->td;
	/* RFSTOPPED threads wait until sched_add() (LinuxKPI sets them up first). */
	ks->stopped = (flags & RFSTOPPED) != 0;
	if (ks->stopped)
		ks->td->td_lkpi_start = ks;
	error = lkpi_host_thread_create(kthread_trampoline, ks);
	if (error != 0)
		lkpi_host_free(ks);
	return error;
}

int
kthread_add(void (*func)(void *), void *arg, struct proc *p, struct thread **newtdp, int flags, int pages,
    const char *fmt, ...)
{
	__va_list ap;
	int error;

	(void)p;
	(void)pages;
	va_start(ap, fmt);
	error = kthread_start(func, arg, newtdp, flags, fmt, ap);
	va_end(ap);
	return error;
}

int
kproc_kthread_add(void (*func)(void *), void *arg, struct proc **procptr, struct thread **tdptr, int flags,
    int pages, const char *procname, const char *fmt, ...)
{
	__va_list ap;
	int error;

	(void)pages;
	(void)procname;
	if (procptr != NULL)
		*procptr = &proc0;
	va_start(ap, fmt);
	error = kthread_start(func, arg, tdptr, flags, fmt, ap);
	va_end(ap);
	return error;
}

int
kproc_create(void (*func)(void *), void *arg, struct proc **newpp, int flags, int pages, const char *fmt, ...)
{
	__va_list ap;
	int error;

	(void)pages;
	if (newpp != NULL)
		*newpp = &proc0;
	va_start(ap, fmt);
	error = kthread_start(func, arg, NULL, flags, fmt, ap);
	va_end(ap);
	return error;
}

void
kthread_exit(void)
{
	struct thread *td = curthread;

	/*
	 * The struct thread stays allocated: LinuxKPI tasks may still point at
	 * it (kthread_stop() reads it after the thread ends). Small leak per
	 * exited kernel thread; revisit with a reaper if it matters.
	 */
	if (td != &thread0) {
		mtx_lock(&proc_mtx);
		TAILQ_REMOVE(&proc0.p_threads, td, td_plist);
		mtx_unlock(&proc_mtx);
	}
	cur_td = NULL;
	lkpi_host_thread_exit();
}

void
kproc_exit(int ecode)
{
	(void)ecode;
	kthread_exit();
}

int
kthread_suspend(struct thread *td, int timo)
{
	(void)td;
	(void)timo;
	return EOPNOTSUPP;
}

void
kthread_suspend_check(void)
{
}

int
kthread_resume(struct thread *td)
{
	(void)td;
	return EOPNOTSUPP;
}

/* ---- scheduler, CPUs ---- */

void
sched_relinquish(struct thread *td)
{
	(void)td;
	lkpi_host_yield();
}

bool
sched_is_bound(struct thread *td)
{
	(void)td;
	return false;
}

int
lkpi_curcpu(void)
{
	return 0;
}

int
lkpi_pcpu_cpuid(void)
{
	return 0;
}

int
lkpi_pcpu_domain(void)
{
	return 0;
}

bool
td_ast_pending(struct thread *td, int ast)
{
	(void)td;
	(void)ast;
	return false;
}

/*
 * Signals: only recorded. Interruptible sleeps check td_siglist when they
 * start; nothing in a Redox driver delivers signals to these threads yet.
 */
void
tdsignal(struct thread *td, int sig)
{
	PROC_LOCK(td->td_proc);
	SIGADDSET(td->td_siglist, sig);
	PROC_UNLOCK(td->td_proc);
}

void
smp_no_rendezvous_barrier(void *arg)
{
	(void)arg;
}

void
smp_rendezvous(void (*setup)(void *), void (*action)(void *), void (*teardown)(void *), void *arg)
{
	if (setup != NULL && setup != smp_no_rendezvous_barrier)
		setup(arg);
	if (action != NULL && action != smp_no_rendezvous_barrier)
		action(arg);
	if (teardown != NULL && teardown != smp_no_rendezvous_barrier)
		teardown(arg);
}
