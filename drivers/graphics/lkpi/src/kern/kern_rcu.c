/*
 * RCU for a userspace driver with one logical CPU.
 *
 * LinuxKPI's linux_rcu.c keeps one ck_epoch record per CPU and relies on
 * sched_pin() and critical_enter() to make begin/end atomic. Here both are
 * no-ops and mp_ncpus is 1, so every thread shares record 0 and updates its
 * counters concurrently; a lost update leaves the record "active" forever and
 * synchronize_rcu (and with it every call_rcu / kfree_rcu callback: GEM
 * objects, requests, contexts) never completes.
 *
 * Replacement for linux_rcu_read_lock/unlock/linux_synchronize_rcu (see
 * overrides.txt): two generations of reader counts under a tiny spinlock. A
 * synchronize flips the generation and waits for the old one to drain, so it
 * waits exactly for the readers that were inside a section when it started.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <linux/kernel.h>
#include <linux/sched.h>
#include <linux/rcupdate.h>
#include <redox/kern.h>

#include "lkpi_host.h"
#include "lkpi_kern.h"

struct rcu_gen {
	volatile int lock;
	volatile int cur;		/* generation new readers join */
	volatile long readers[2];
	volatile int sync_lock;		/* one synchronize at a time */
};

static struct rcu_gen rcu_state[RCU_TYPE_MAX];

static void
rcu_lock(struct rcu_gen *g)
{
	while (__atomic_exchange_n(&g->lock, 1, __ATOMIC_ACQUIRE))
		while (g->lock)
			cpu_spinwait();
}

static void
rcu_unlock(struct rcu_gen *g)
{
	__atomic_store_n(&g->lock, 0, __ATOMIC_RELEASE);
}

void
linux_rcu_read_lock(unsigned type)
{
	struct rcu_gen *g = &rcu_state[type];
	struct task_struct *ts = current;

	if (++ts->rcu_recurse[type] != 1)
		return;
	rcu_lock(g);
	ts->rcu_section[type] = (unsigned)g->cur;
	g->readers[g->cur]++;
	rcu_unlock(g);
}

void
linux_rcu_read_unlock(unsigned type)
{
	struct rcu_gen *g = &rcu_state[type];
	struct task_struct *ts = current;

	if (--ts->rcu_recurse[type] != 0)
		return;
	rcu_lock(g);
	g->readers[ts->rcu_section[type] & 1]--;
	rcu_unlock(g);
}

void
linux_synchronize_rcu(unsigned type)
{
	struct rcu_gen *g = &rcu_state[type];
	int old, spins = 0;

	while (__atomic_exchange_n(&g->sync_lock, 1, __ATOMIC_ACQUIRE))
		lkpi_host_yield();
	rcu_lock(g);
	old = g->cur;
	g->cur = old ^ 1;
	rcu_unlock(g);
	while (__atomic_load_n(&g->readers[old], __ATOMIC_ACQUIRE) > 0) {
		if (++spins < 64)
			lkpi_host_yield();
		else
			lkpi_host_sleep_ns(1000000);
	}
	__atomic_store_n(&g->sync_lock, 0, __ATOMIC_RELEASE);
}

/*
 * SRCU wrappers: the vendor ones tail-call the vendor read-side functions
 * inside linux_rcu.o (no relocation, so overriding linux_rcu_* alone leaves
 * srcu_read_unlock / synchronize_srcu on the old ck_epoch code).
 */
#include <linux/srcu.h>

int
srcu_read_lock(struct srcu_struct *srcu)
{
	(void)srcu;
	linux_rcu_read_lock(RCU_TYPE_SLEEPABLE);
	return 0;
}

void
srcu_read_unlock(struct srcu_struct *srcu, int key)
{
	(void)srcu;
	(void)key;
	linux_rcu_read_unlock(RCU_TYPE_SLEEPABLE);
}

void
synchronize_srcu(struct srcu_struct *srcu)
{
	(void)srcu;
	linux_synchronize_rcu(RCU_TYPE_SLEEPABLE);
}
