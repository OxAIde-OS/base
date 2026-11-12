/*
 * Synchronization for LinuxKPI on Redox: sleepqueue(9), sleep/wakeup,
 * mutex(9), sx(9), rwlock(9), condvar(9), sema(9).
 *
 * Every lock embeds 64 bytes of host monitor storage (lkpi_host.h). Zero
 * storage is a valid unlocked monitor, so locks that are only statically
 * zeroed (MTX_SYSINIT and friends are empty here) still work.
 *
 * - mtx: the host mutex is the lock; mtx_lock holds the owner thread.
 *   Recursion is allowed and counted in lock_object.lo_data.
 * - sx, rw: a reader/writer protocol on the monitor. The lock word follows
 *   FreeBSD's encoding, which LinuxKPI reads directly (SX_OWNER): the owner
 *   thread when held exclusively, SX_LOCK_SHARED | readers << 5 when shared,
 *   SX_LOCK_UNLOCKED (or 0, never initialized) when free. Readers are
 *   preferred; writers can starve under constant read load.
 * - Sleep queues: wait channels hash to 128 buckets. A sleeper's record
 *   lives in TLS; a waker marks it woken under the bucket lock, so a wakeup
 *   can't be lost between "decide to sleep" and "sleep".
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

_Static_assert(sizeof(struct lkpi_lock_storage) == LKPI_HOST_MON_SIZE, "lock storage size");

#define MON(l) ((void *)&(l)->s)

static inline void
set_class(struct lock_object *lo, unsigned cls)
{
	if (__predict_false((lo->lo_flags & LKPI_LC_MASK) == 0))
		__atomic_fetch_or(&lo->lo_flags, cls, __ATOMIC_RELAXED);
}

/* ======================= sleep queues ======================= */

struct sleeper {
	struct sleeper *next;
	const void *wchan;
	int queue;
	int woken;
	long long deadline;	/* host monotonic ns, -1: none */
	struct thread *td;
};

#define SQ_BUCKETS 128
static struct sq_bucket {
	struct lkpi_lock_storage s;
	struct sleeper *head;
} sq[SQ_BUCKETS];

static __thread struct sleeper me;

static inline struct sq_bucket *
bucket(const void *wchan)
{
	uintptr_t a = (uintptr_t)wchan;

	return &sq[((a >> 4) ^ (a >> 12) ^ (a >> 20)) % SQ_BUCKETS];
}

static void
sq_unlink(struct sq_bucket *b, struct sleeper *s)
{
	struct sleeper **pp;

	for (pp = &b->head; *pp != NULL; pp = &(*pp)->next) {
		if (*pp == s) {
			*pp = s->next;
			s->next = NULL;
			return;
		}
	}
}

void
sleepq_lock(const void *wchan)
{
	lkpi_host_mon_lock(MON(bucket(wchan)));
}

void
sleepq_release(const void *wchan)
{
	lkpi_host_mon_unlock(MON(bucket(wchan)));
}

void
sleepq_add(const void *wchan, struct lock_object *lock, const char *wmesg, int flags, int queue)
{
	struct sq_bucket *b = bucket(wchan);
	struct sleeper **pp;

	(void)lock;
	(void)wmesg;
	(void)flags;
	me.wchan = wchan;
	me.queue = queue;
	me.woken = 0;
	me.deadline = -1;
	me.td = curthread;
	me.next = NULL;
	for (pp = &b->head; *pp != NULL; pp = &(*pp)->next)
		;
	*pp = &me;	/* FIFO: sleepq_signal wakes the oldest */
}

void
sleepq_set_timeout(const void *wchan, int timo)
{
	(void)wchan;
	me.deadline = lkpi_host_monotonic_ns() + (long long)timo * (1000000000LL / hz);
}

static void
sq_set_deadline_sbt(sbintime_t sbt, int flags)
{
	if (flags & C_ABSOLUTE)
		me.deadline = lkpi_sbt_to_mono_ns(sbt);
	else
		me.deadline = lkpi_host_monotonic_ns() + sbttons(sbt);
}

static bool
signal_pending(void)
{
	struct thread *td = curthread;
	sigset_t p = td->td_siglist;

	SIGSETOR(p, td->td_proc->p_siglist);
	SIGSETNAND(p, td->td_sigmask);
	return !SIGISEMPTY(p);
}

/* Wait with the bucket locked; returns with it unlocked. */
static int
sq_wait(const void *wchan, bool catch)
{
	struct sq_bucket *b = bucket(wchan);
	int rv = 0;

	if (catch && signal_pending()) {
		sq_unlink(b, &me);
		rv = ERESTART;
		goto out;
	}
	while (!me.woken) {
		if (lkpi_host_mon_wait(MON(b), me.deadline) && !me.woken) {
			sq_unlink(b, &me);
			rv = EWOULDBLOCK;
			break;
		}
	}
out:
	lkpi_host_mon_unlock(MON(b));
	return rv;
}

void
sleepq_wait(const void *wchan, int pri)
{
	(void)pri;
	me.deadline = -1;
	sq_wait(wchan, false);
}

int
sleepq_wait_sig(const void *wchan, int pri)
{
	(void)pri;
	me.deadline = -1;
	return sq_wait(wchan, true);
}

int
sleepq_timedwait(const void *wchan, int pri)
{
	(void)pri;
	return sq_wait(wchan, false);
}

int
sleepq_timedwait_sig(const void *wchan, int pri)
{
	(void)pri;
	return sq_wait(wchan, true);
}

/* Bucket locked by the caller (sleepq_lock), as in FreeBSD. */
int
sleepq_signal(const void *wchan, int flags, int pri, int queue)
{
	struct sq_bucket *b = bucket(wchan);
	struct sleeper *s;

	(void)flags;
	(void)pri;
	for (s = b->head; s != NULL; s = s->next) {
		if (s->wchan == wchan && s->queue == queue) {
			sq_unlink(b, s);
			s->woken = 1;
			lkpi_host_mon_broadcast(MON(b));
			break;
		}
	}
	return 0;
}

int
sleepq_broadcast(const void *wchan, int flags, int pri, int queue)
{
	struct sq_bucket *b = bucket(wchan);
	struct sleeper **pp, *s;
	int n = 0;

	(void)flags;
	(void)pri;
	for (pp = &b->head; (s = *pp) != NULL;) {
		if (s->wchan == wchan && s->queue == queue) {
			*pp = s->next;
			s->next = NULL;
			s->woken = 1;
			n++;
		} else {
			pp = &s->next;
		}
	}
	if (n > 0)
		lkpi_host_mon_broadcast(MON(b));
	return 0;
}

u_int
sleepq_sleepcnt(const void *wchan, int queue)
{
	struct sleeper *s;
	u_int n = 0;

	for (s = bucket(wchan)->head; s != NULL; s = s->next)
		if (s->wchan == wchan && s->queue == queue)
			n++;
	return n;
}

/* ======================= sleep / wakeup ======================= */

int
_sleep(const void *chan, struct lock_object *lock, int pri, const char *wmesg, sbintime_t sbt, sbintime_t pr,
    int flags)
{
	int how = 0, rv;

	(void)pr;
	if (chan == NULL)
		chan = &me;	/* nobody can wake this: a plain timed sleep */
	sleepq_lock(chan);
	sleepq_add(chan, lock, wmesg, SLEEPQ_SLEEP, 0);
	if (sbt != 0)
		sq_set_deadline_sbt(sbt, flags);
	if (lock != NULL)
		how = lkpi_lock_drop(lock);
	rv = sq_wait(chan, (pri & PCATCH) != 0);
	if (lock != NULL && (pri & PDROP) == 0)
		lkpi_lock_retake(lock, how);
	return rv;
}

void
wakeup(const void *chan)
{
	sleepq_lock(chan);
	sleepq_broadcast(chan, SLEEPQ_SLEEP, 0, 0);
	sleepq_release(chan);
}

void
wakeup_one(const void *chan)
{
	sleepq_lock(chan);
	sleepq_signal(chan, SLEEPQ_SLEEP, 0, 0);
	sleepq_release(chan);
}

void
wakeup_any(const void *chan)
{
	wakeup_one(chan);
}

int
pause(const char *wmesg, int timo)
{
	(void)wmesg;
	if (timo < 1)
		timo = 1;
	lkpi_host_sleep_ns((long long)timo * (1000000000LL / hz));
	return EWOULDBLOCK;
}

int
pause_sbt(const char *wmesg, sbintime_t sbt, sbintime_t pr, int flags)
{
	long long ns;

	(void)wmesg;
	(void)pr;
	if (flags & C_ABSOLUTE)
		ns = lkpi_sbt_to_mono_ns(sbt) - lkpi_host_monotonic_ns();
	else
		ns = sbttons(sbt);
	lkpi_host_sleep_ns(ns > 0 ? ns : 1);
	return EWOULDBLOCK;
}

/* ======================= mutex(9) ======================= */

void
mtx_init(struct mtx *m, const char *name, const char *type, int opts)
{
	(void)type;
	memset(m, 0, sizeof(*m));
	m->lock_object.lo_name = name;
	m->lock_object.lo_flags = LKPI_LC_MTX | LKPI_LO_INITIALIZED | ((unsigned)opts << 8);
}

void
mtx_destroy(struct mtx *m)
{
	m->lock_object.lo_flags = 0;
}

void
lkpi_mtx_lock(struct mtx *m)
{
	struct thread *td = curthread;

	if (m->mtx_lock == (uintptr_t)td) {
		m->lock_object.lo_data++;
		return;
	}
	lkpi_host_mon_lock(MON(m));
	set_class(&m->lock_object, LKPI_LC_MTX);
	m->mtx_lock = (uintptr_t)td;
}

int
lkpi_mtx_trylock(struct mtx *m)
{
	struct thread *td = curthread;

	if (m->mtx_lock == (uintptr_t)td) {
		m->lock_object.lo_data++;
		return 1;
	}
	if (!lkpi_host_mon_trylock(MON(m)))
		return 0;
	set_class(&m->lock_object, LKPI_LC_MTX);
	m->mtx_lock = (uintptr_t)td;
	return 1;
}

void
lkpi_mtx_unlock(struct mtx *m)
{
	if (m->lock_object.lo_data > 0) {
		m->lock_object.lo_data--;
		return;
	}
	m->mtx_lock = 0;
	lkpi_host_mon_unlock(MON(m));
}

int
lkpi_mtx_owned(struct mtx *m)
{
	return m->mtx_lock == (uintptr_t)curthread;
}

int
lkpi_mtx_recursed(struct mtx *m)
{
	return m->lock_object.lo_data > 0;
}

/* ======================= sx(9) and rwlock(9) ======================= */

/* struct sx and struct rwlock have the same layout. */
struct xs {
	struct lock_object lock_object;
	struct lkpi_lock_storage s;
	volatile uintptr_t w;
};
_Static_assert(sizeof(struct xs) == sizeof(struct sx), "sx layout");
_Static_assert(sizeof(struct xs) == sizeof(struct rwlock), "rwlock layout");

#define XS_SHIFT 5
#define XS_FREE(w) ((w) == 0 || (w) == SX_LOCK_UNLOCKED)
#define XS_SHARED(w) (((w) & SX_LOCK_SHARED) != 0 && !XS_FREE(w))
#define XS_READERS(w) (XS_SHARED(w) ? (w) >> XS_SHIFT : 0)
#define XS_EXCL(w) (!XS_FREE(w) && ((w) & SX_LOCK_SHARED) == 0)

static void
xs_init(struct xs *x, const char *name, unsigned cls, int opts)
{
	memset(x, 0, sizeof(*x));
	x->lock_object.lo_name = name;
	x->lock_object.lo_flags = cls | LKPI_LO_INITIALIZED | ((unsigned)opts << 8);
	x->w = SX_LOCK_UNLOCKED;
}

static int
xs_xlock(struct xs *x, unsigned cls, bool try)
{
	uintptr_t td = (uintptr_t)curthread;

	lkpi_host_mon_lock(MON(x));
	set_class(&x->lock_object, cls);
	if (x->w == td) {
		x->lock_object.lo_data++;
		lkpi_host_mon_unlock(MON(x));
		return 1;
	}
	while (!XS_FREE(x->w)) {
		if (try) {
			lkpi_host_mon_unlock(MON(x));
			return 0;
		}
		lkpi_host_mon_wait(MON(x), -1);
	}
	x->w = td;
	lkpi_host_mon_unlock(MON(x));
	return 1;
}

static void
xs_xunlock(struct xs *x)
{
	lkpi_host_mon_lock(MON(x));
	if (x->lock_object.lo_data > 0) {
		x->lock_object.lo_data--;
	} else {
		x->w = SX_LOCK_UNLOCKED;
		lkpi_host_mon_broadcast(MON(x));
	}
	lkpi_host_mon_unlock(MON(x));
}

static int
xs_slock(struct xs *x, unsigned cls, bool try)
{
	lkpi_host_mon_lock(MON(x));
	set_class(&x->lock_object, cls);
	while (XS_EXCL(x->w)) {
		if (try) {
			lkpi_host_mon_unlock(MON(x));
			return 0;
		}
		lkpi_host_mon_wait(MON(x), -1);
	}
	x->w = SX_LOCK_SHARED | ((XS_READERS(x->w) + 1) << XS_SHIFT);
	lkpi_host_mon_unlock(MON(x));
	return 1;
}

static void
xs_sunlock(struct xs *x)
{
	uintptr_t n;

	lkpi_host_mon_lock(MON(x));
	n = XS_READERS(x->w);
	if (n <= 1) {
		x->w = SX_LOCK_UNLOCKED;
		lkpi_host_mon_broadcast(MON(x));
	} else {
		x->w = SX_LOCK_SHARED | ((n - 1) << XS_SHIFT);
	}
	lkpi_host_mon_unlock(MON(x));
}

static void
xs_unlock(struct xs *x)
{
	if (x->w == (uintptr_t)curthread)
		xs_xunlock(x);
	else
		xs_sunlock(x);
}

#define XS(p) ((struct xs *)(void *)(p))

void sx_init_flags(struct sx *sx, const char *desc, int opts) { xs_init(XS(sx), desc, LKPI_LC_SX, opts); }
void sx_destroy(struct sx *sx) { sx->lock_object.lo_flags = 0; }
void sx_xlock(struct sx *sx) { xs_xlock(XS(sx), LKPI_LC_SX, false); }
int sx_xlock_sig(struct sx *sx) { xs_xlock(XS(sx), LKPI_LC_SX, false); return 0; }
int sx_try_xlock(struct sx *sx) { return xs_xlock(XS(sx), LKPI_LC_SX, true); }
void sx_xunlock(struct sx *sx) { xs_xunlock(XS(sx)); }
void sx_slock(struct sx *sx) { xs_slock(XS(sx), LKPI_LC_SX, false); }
int sx_slock_sig(struct sx *sx) { xs_slock(XS(sx), LKPI_LC_SX, false); return 0; }
int sx_try_slock(struct sx *sx) { return xs_slock(XS(sx), LKPI_LC_SX, true); }
void sx_sunlock(struct sx *sx) { xs_sunlock(XS(sx)); }
void sx_unlock(struct sx *sx) { xs_unlock(XS(sx)); }
int sx_xlocked(struct sx *sx) { return sx->sx_lock == (uintptr_t)curthread; }
int sx_has_waiters_compat(struct sx *sx) { (void)sx; return 0; }

struct thread *
sx_xholder(struct sx *sx)
{
	uintptr_t w = sx->sx_lock;

	return XS_EXCL(w) ? (struct thread *)w : NULL;
}

void
sx_downgrade(struct sx *sx)
{
	struct xs *x = XS(sx);

	lkpi_host_mon_lock(MON(x));
	x->lock_object.lo_data = 0;
	x->w = SX_LOCK_SHARED | ((uintptr_t)1 << XS_SHIFT);
	lkpi_host_mon_broadcast(MON(x));
	lkpi_host_mon_unlock(MON(x));
}

int
sx_try_upgrade(struct sx *sx)
{
	struct xs *x = XS(sx);
	int ok;

	lkpi_host_mon_lock(MON(x));
	ok = XS_READERS(x->w) == 1;
	if (ok)
		x->w = (uintptr_t)curthread;
	lkpi_host_mon_unlock(MON(x));
	return ok;
}

void rw_init_flags(struct rwlock *rw, const char *name, int opts) { xs_init(XS(rw), name, LKPI_LC_RW, opts); }
void rw_destroy(struct rwlock *rw) { rw->lock_object.lo_flags = 0; }
void rw_wlock(struct rwlock *rw) { xs_xlock(XS(rw), LKPI_LC_RW, false); }
int rw_try_wlock(struct rwlock *rw) { return xs_xlock(XS(rw), LKPI_LC_RW, true); }
void rw_wunlock(struct rwlock *rw) { xs_xunlock(XS(rw)); }
void rw_rlock(struct rwlock *rw) { xs_slock(XS(rw), LKPI_LC_RW, false); }
int rw_try_rlock(struct rwlock *rw) { return xs_slock(XS(rw), LKPI_LC_RW, true); }
void rw_runlock(struct rwlock *rw) { xs_sunlock(XS(rw)); }
void rw_unlock(struct rwlock *rw) { xs_unlock(XS(rw)); }
int rw_wowned(struct rwlock *rw) { return rw->rw_lock == (uintptr_t)curthread; }

/* ======================= dropping any interlock ======================= */

int
lkpi_lock_drop(struct lock_object *lo)
{
	unsigned rec = lo->lo_data;

	switch (lo->lo_flags & LKPI_LC_MASK) {
	case LKPI_LC_MTX:
		lo->lo_data = 0;
		lkpi_mtx_unlock((struct mtx *)lo);
		return 1 | (int)(rec << 8);
	case LKPI_LC_SX:
	case LKPI_LC_RW:
		if (XS(lo)->w == (uintptr_t)curthread) {
			lo->lo_data = 0;
			xs_xunlock(XS(lo));
			return 1 | (int)(rec << 8);
		}
		xs_sunlock(XS(lo));
		return 2;
	default:
		panic("lkpi: sleeping on lock %s of unknown class", lo->lo_name ? lo->lo_name : "?");
	}
}

void
lkpi_lock_retake(struct lock_object *lo, int how)
{
	unsigned cls = lo->lo_flags & LKPI_LC_MASK;

	if (cls == LKPI_LC_MTX) {
		lkpi_mtx_lock((struct mtx *)lo);
	} else if ((how & 0xff) == 1) {
		xs_xlock(XS(lo), cls, false);
	} else {
		xs_slock(XS(lo), cls, false);
		return;
	}
	lo->lo_data = (unsigned)how >> 8;
}

/* ======================= condvar(9) ======================= */

void
cv_init(struct cv *cv, const char *desc)
{
	memset(cv, 0, sizeof(*cv));
	cv->cv_description = desc;
}

void
cv_destroy(struct cv *cv)
{
	(void)cv;
}

static int
cv_sleep(struct cv *cv, struct lock_object *lock, bool catch, long long timo_ns)
{
	int how, rv;

	sleepq_lock(cv);
	cv->cv_waiters++;
	sleepq_add(cv, lock, cv->cv_description, SLEEPQ_CONDVAR, 0);
	if (timo_ns >= 0)
		me.deadline = lkpi_host_monotonic_ns() + timo_ns;
	how = lkpi_lock_drop(lock);
	rv = sq_wait(cv, catch);
	lkpi_lock_retake(lock, how);
	return rv;
}

void
cv_wait(struct cv *cv, struct mtx *m)
{
	cv_sleep(cv, &m->lock_object, false, -1);
}

int
cv_wait_sig(struct cv *cv, struct mtx *m)
{
	return cv_sleep(cv, &m->lock_object, true, -1);
}

int
cv_timedwait(struct cv *cv, struct mtx *m, int timo)
{
	return cv_sleep(cv, &m->lock_object, false, (long long)timo * (1000000000LL / hz));
}

int
cv_timedwait_sig(struct cv *cv, struct mtx *m, int timo)
{
	return cv_sleep(cv, &m->lock_object, true, (long long)timo * (1000000000LL / hz));
}

int
cv_timedwait_sbt(struct cv *cv, struct mtx *m, sbintime_t sbt, sbintime_t pr, int flags)
{
	long long ns;

	(void)pr;
	ns = (flags & C_ABSOLUTE) ? lkpi_sbt_to_mono_ns(sbt) - lkpi_host_monotonic_ns() : sbttons(sbt);
	return cv_sleep(cv, &m->lock_object, false, ns > 0 ? ns : 0);
}

void
cv_signal(struct cv *cv)
{
	sleepq_lock(cv);
	if (cv->cv_waiters > 0) {
		cv->cv_waiters--;
		sleepq_signal(cv, SLEEPQ_CONDVAR, 0, 0);
	}
	sleepq_release(cv);
}

void
cv_broadcast(struct cv *cv)
{
	sleepq_lock(cv);
	if (cv->cv_waiters > 0) {
		cv->cv_waiters = 0;
		sleepq_broadcast(cv, SLEEPQ_CONDVAR, 0, 0);
	}
	sleepq_release(cv);
}

/* ======================= sema(9) ======================= */

void
sema_init(struct sema *sema, int value, const char *description)
{
	memset(sema, 0, sizeof(*sema));
	mtx_init(&sema->sema_mtx, description, "sema backing lock", MTX_DEF);
	cv_init(&sema->sema_cv, description);
	sema->sema_value = value;
}

void
sema_destroy(struct sema *sema)
{
	cv_destroy(&sema->sema_cv);
	mtx_destroy(&sema->sema_mtx);
}

void
sema_post(struct sema *sema)
{
	mtx_lock(&sema->sema_mtx);
	sema->sema_value++;
	if (sema->sema_waiters && sema->sema_value > 0)
		cv_signal(&sema->sema_cv);
	mtx_unlock(&sema->sema_mtx);
}

void
sema_wait(struct sema *sema)
{
	mtx_lock(&sema->sema_mtx);
	while (sema->sema_value == 0) {
		sema->sema_waiters++;
		cv_wait(&sema->sema_cv, &sema->sema_mtx);
		sema->sema_waiters--;
	}
	sema->sema_value--;
	mtx_unlock(&sema->sema_mtx);
}

int
sema_wait_sig(struct sema *sema)
{
	sema_wait(sema);
	return 0;
}

int
sema_timedwait(struct sema *sema, int timo)
{
	int error = 0;

	mtx_lock(&sema->sema_mtx);
	while (sema->sema_value == 0 && error == 0) {
		sema->sema_waiters++;
		error = cv_timedwait(&sema->sema_cv, &sema->sema_mtx, timo);
		sema->sema_waiters--;
	}
	if (sema->sema_value > 0) {
		sema->sema_value--;
		error = 0;
	}
	mtx_unlock(&sema->sema_mtx);
	return error;
}

int
sema_trywait(struct sema *sema)
{
	int ok;

	mtx_lock(&sema->sema_mtx);
	ok = sema->sema_value > 0;
	if (ok)
		sema->sema_value--;
	mtx_unlock(&sema->sema_mtx);
	return ok;
}

int
sema_value(struct sema *sema)
{
	return sema->sema_value;
}
