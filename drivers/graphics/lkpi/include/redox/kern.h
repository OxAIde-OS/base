/*
 * FreeBSD kernel services for LinuxKPI in a Redox userspace driver:
 * <sys/systm.h>, <sys/libkern.h>, malloc(9), locks, sleeping, time,
 * callout(9), taskqueue(9), SYSINIT and friends.
 *
 * Everything here is either inline or a declaration implemented by the
 * Redox backend (src/backend.c, threads and pthread locks in userspace).
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#ifndef _REDOX_LKPI_KERN_H_
#define _REDOX_LKPI_KERN_H_

#include <redox/base.h>
#include <redox/atomic.h>
#include <sys/queue.h>

/* ---- errno values (FreeBSD numbering; LinuxKPI translates) ---- */
#include <redox/errno.h>

/* ---- libc functions the backend links from relibc (same prototypes) ---- */
void *memcpy(void *, const void *, size_t);
void *memmove(void *, const void *, size_t);
void *memset(void *, int, size_t);
int memcmp(const void *, const void *, size_t);
void *memchr(const void *, int, size_t);
size_t strlen(const char *);
size_t strnlen(const char *, size_t);
int strcmp(const char *, const char *);
int strncmp(const char *, const char *, size_t);
int strcasecmp(const char *, const char *);
int strncasecmp(const char *, const char *, size_t);
char *strcpy(char *, const char *);
char *strncpy(char *, const char *, size_t);
char *strcat(char *, const char *);
char *strncat(char *, const char *, size_t);
char *strchr(const char *, int);
char *strrchr(const char *, int);
char *strstr(const char *, const char *);
char *strsep(char **, const char *);
char *strpbrk(const char *, const char *);
size_t strspn(const char *, const char *);
size_t strcspn(const char *, const char *);
size_t strlcpy(char *, const char *, size_t);
size_t strlcat(char *, const char *, size_t);
long strtol(const char *, char **, int);
unsigned long strtoul(const char *, char **, int);
long long strtoll(const char *, char **, int);
unsigned long long strtoull(const char *, char **, int);
int printf(const char *, ...) __printflike(1, 2);
int vprintf(const char *, __va_list) __printflike(1, 0);
int snprintf(char *, size_t, const char *, ...) __printflike(3, 4);
int vsnprintf(char *, size_t, const char *, __va_list) __printflike(3, 0);
int sprintf(char *, const char *, ...) __printflike(2, 3);
int vsprintf(char *, const char *, __va_list) __printflike(2, 0);
int sscanf(const char *, const char *, ...) __scanflike(2, 3);
int vsscanf(const char *, const char *, __va_list);
void qsort(void *, size_t, size_t, int (*)(const void *, const void *));
void *bsearch(const void *, const void *, size_t, size_t, int (*)(const void *, const void *));
char *strdup_libc_unused(const char *);

#define bcopy(s, d, n) memmove((d), (s), (n))
#define bzero(d, n) memset((d), 0, (n))
#define bcmp(a, b, n) memcmp((a), (b), (n))
#define index strchr
#define rindex strrchr
static inline char *strchrnul(const char *s, int c)
{ while (*s && *s != (char)c) s++; return (char *)s; }

/* ---- <sys/libkern.h> ---- */
static inline int imax(int a, int b) { return a > b ? a : b; }
static inline int imin(int a, int b) { return a < b ? a : b; }
static inline long lmax(long a, long b) { return a > b ? a : b; }
static inline long lmin(long a, long b) { return a < b ? a : b; }
static inline u_int max(u_int a, u_int b) { return a > b ? a : b; }
static inline u_int min(u_int a, u_int b) { return a < b ? a : b; }
static inline u_long ulmax(u_long a, u_long b) { return a > b ? a : b; }
static inline u_long ulmin(u_long a, u_long b) { return a < b ? a : b; }
static inline uint64_t qmax(int64_t a, int64_t b) { return a > b ? a : b; }
static inline uint64_t qmin(int64_t a, int64_t b) { return a < b ? a : b; }
static inline int abs(int a) { return a < 0 ? -a : a; }
static inline long labs(long a) { return a < 0 ? -a : a; }
static inline int ffs(int m) { return __builtin_ffs(m); }
static inline int ffsl(long m) { return __builtin_ffsl(m); }
static inline int ffsll(long long m) { return __builtin_ffsll(m); }
static inline int fls(int m) { return m ? 32 - __builtin_clz((u_int)m) : 0; }
static inline int flsl(long m) { return m ? 64 - __builtin_clzl((u_long)m) : 0; }
static inline int flsll(long long m) { return m ? 64 - __builtin_clzll((unsigned long long)m) : 0; }
uint32_t arc4random(void);
void arc4random_buf(void *, size_t);
u_long random(void);
uint32_t crc32(const void *, size_t);
static inline int ilog2_compat_unused(void) { return 0; }

/* ---- <sys/systm.h> ---- */
extern int hz;
extern int cold;
extern int bootverbose;
extern int mp_ncpus;
extern int mp_maxid;
extern int mp_ncores;
extern int maxcpus;
extern u_long physmem;
extern volatile int lkpi_panicking;
#define KERNBASE 0
#define SCHEDULER_STOPPED() 0
#define KERNEL_PANICKED() (lkpi_panicking != 0)
#define dumping 0
#define kdb_active 0
int lkpi_ticks(void);
#define ticks (lkpi_ticks())

void panic(const char *, ...) __dead2 __printflike(1, 2);
/* FreeBSD's printf engine: emits each character through func. */
int kvprintf(const char *fmt, void (*func)(int, void *), void *arg, int radix, __va_list ap);
void vpanic(const char *, __va_list) __dead2 __printflike(1, 0);
int uprintf(const char *, ...) __printflike(1, 2);
void log(int, const char *, ...) __printflike(2, 3);
void vlog(int, const char *, __va_list) __printflike(2, 0);
#define LOG_EMERG 0
#define LOG_ALERT 1
#define LOG_CRIT 2
#define LOG_ERR 3
#define LOG_WARNING 4
#define LOG_NOTICE 5
#define LOG_INFO 6
#define LOG_DEBUG 7

#define KASSERT(exp, msg) do { if (__predict_false(!(exp))) panic msg; } while (0)
#define MPASS(ex) KASSERT((ex), ("Assertion %s failed at %s:%d", #ex, __FILE__, __LINE__))
#define MPASS2(ex, what) KASSERT((ex), ("Assertion %s failed at %s:%d", what, __FILE__, __LINE__))
#define CTASSERT(x) _Static_assert(x, "compile-time assertion failed")
#define VNASSERT(exp, vp, msg) KASSERT(exp, msg)
#define CRITICAL_ASSERT(td)
#define WITNESS_WARN(...)
#define WARN_GIANTOK 0
#define WARN_SLEEPOK 0
#define TSENTER()
#define TSEXIT()

void DELAY(int usec);
int pause(const char *wmesg, int timo);
int pause_sbt(const char *wmesg, sbintime_t sbt, sbintime_t pr, int flags);
#define pause_sig(w, t) pause((w), (t))
int copyin(const void *uaddr, void *kaddr, size_t len);
int copyout(const void *kaddr, void *uaddr, size_t len);
int copyinstr(const void *uaddr, void *kaddr, size_t len, size_t *done);
int fubyte(volatile const void *base);
int subyte(volatile void *base, int byte);

/* Userspace driver: no preemption control, interrupts are threads. */
static inline void critical_enter(void) {}
static inline void critical_exit(void) {}
static inline void spinlock_enter(void) {}
static inline void spinlock_exit(void) {}
<<<<<<< ours
static inline void cpu_spinwait(void) { __builtin_ia32_pause(); }
=======
#if defined(__x86_64__)
static inline void cpu_spinwait(void) { __builtin_ia32_pause(); }
#else
static inline void cpu_spinwait(void) { __asm__ __volatile__("yield" ::: "memory"); }
#endif
>>>>>>> theirs
#define intr_disable() 0
#define intr_restore(x) ((void)(x))
#define curcpu (lkpi_curcpu())
int lkpi_curcpu(void);
#define PCPU_GET(field) (lkpi_pcpu_##field())
#define CPU_FOREACH(i) for ((i) = 0; (i) <= mp_maxid; (i)++)
#define CPU_ABSENT(i) ((i) > mp_maxid)

/* ---- time ---- */
#define SBT_1S ((sbintime_t)1 << 32)
#define SBT_1M (SBT_1S * 60)
#define SBT_1MS (SBT_1S / 1000)
#define SBT_1US (SBT_1S / 1000000)
#define SBT_1NS (SBT_1S / 1000000000)
#define SBT_MAX 0x7fffffffffffffffLL
#define C_HARDCLOCK 0x0100
#define C_ABSOLUTE 0x0200
#define C_DIRECT_EXEC 0x0001
#define C_PREL(x) 0
#define C_PRECALC 0x0400
#define C_CATCH 0x0800
sbintime_t sbinuptime(void);
sbintime_t getsbinuptime(void);
void nanouptime(struct timespec *);
void getnanouptime(struct timespec *);
void nanotime(struct timespec *);
void getnanotime(struct timespec *);
void microtime(struct timeval *);
void getmicrotime(struct timeval *);
void microuptime(struct timeval *);
void getmicrouptime(struct timeval *);
void binuptime(struct bintime *);
extern volatile time_t time_second;
extern volatile time_t time_uptime;
/*
 * Whole seconds are converted separately: ns * 2^30 overflows int64 above
 * ~8.6 s, which made every deadline after 8.6 s of uptime garbage.
 */
static inline sbintime_t nstosbt(int64_t ns)
{ return (sbintime_t)(ns / 1000000000) * SBT_1S + (sbintime_t)(((ns % 1000000000) * (SBT_1S >> 2)) / 250000000); }
static inline sbintime_t ustosbt(int64_t us)
{ return (sbintime_t)(us / 1000000) * SBT_1S + (sbintime_t)(((us % 1000000) * (SBT_1S >> 2)) / 250000); }
static inline sbintime_t mstosbt(int64_t ms)
{ return (sbintime_t)(ms / 1000) * SBT_1S + (sbintime_t)(((ms % 1000) * (SBT_1S >> 2)) / 250); }
static inline int64_t sbttons(sbintime_t s) { return (s >> 32) * 1000000000 + (((s & 0xffffffff) * 1000000000) >> 32); }
static inline int64_t sbttous(sbintime_t s) { return sbttons(s) / 1000; }
static inline int64_t sbttoms(sbintime_t s) { return sbttons(s) / 1000000; }
static inline sbintime_t tstosbt(struct timespec ts) { return ((sbintime_t)ts.tv_sec << 32) + nstosbt(ts.tv_nsec); }
static inline struct timespec sbttots(sbintime_t s)
{ struct timespec t = { s >> 32, (long)sbttons(s & 0xffffffff) }; return t; }
static inline sbintime_t tvtosbt(struct timeval tv) { return ((sbintime_t)tv.tv_sec << 32) + ustosbt(tv.tv_usec); }
static inline struct timeval sbttotv(sbintime_t s)
{ struct timeval t = { s >> 32, (long)sbttous(s & 0xffffffff) }; return t; }
static inline sbintime_t bttosbt(struct bintime b) { return ((sbintime_t)b.sec << 32) + (b.frac >> 32); }
static inline int64_t tvtohz(struct timeval *tv) { return tv->tv_sec * hz + tv->tv_usec * hz / 1000000 + 1; }
#define timespecadd(a, b, r) do { (r)->tv_sec = (a)->tv_sec + (b)->tv_sec; (r)->tv_nsec = (a)->tv_nsec + (b)->tv_nsec; \
    if ((r)->tv_nsec >= 1000000000L) { (r)->tv_sec++; (r)->tv_nsec -= 1000000000L; } } while (0)
#define timespecsub(a, b, r) do { (r)->tv_sec = (a)->tv_sec - (b)->tv_sec; (r)->tv_nsec = (a)->tv_nsec - (b)->tv_nsec; \
    if ((r)->tv_nsec < 0) { (r)->tv_sec--; (r)->tv_nsec += 1000000000L; } } while (0)
#define timespeccmp(a, b, cmp) (((a)->tv_sec == (b)->tv_sec) ? ((a)->tv_nsec cmp (b)->tv_nsec) : ((a)->tv_sec cmp (b)->tv_sec))
#define timevalcmp(a, b, cmp) (((a)->tv_sec == (b)->tv_sec) ? ((a)->tv_usec cmp (b)->tv_usec) : ((a)->tv_sec cmp (b)->tv_sec))

/* ---- malloc(9) / uma(9) ---- */
#define M_NOWAIT 0x0001
#define M_WAITOK 0x0002
#define M_ZERO 0x0100
#define M_NOVM 0x0200
#define M_USE_RESERVE 0x0400
#define M_NODUMP 0x0800
#define M_FIRSTFIT 0x1000
#define M_BESTFIT 0x2000
#define M_EXEC 0x4000
#define M_NEXTFIT 0x8000
#define M_VERSION 2020110501
#define MALLOC_DECLARE(type) extern struct malloc_type type[1]
#define MALLOC_DEFINE(type, shortdesc, longdesc) struct malloc_type type[1] = { { shortdesc } }
MALLOC_DECLARE(M_DEVBUF);
MALLOC_DECLARE(M_TEMP);
void *lkpi_bsd_malloc(size_t size, int flags) __malloc_like;
void *lkpi_bsd_realloc(void *p, size_t size, int flags);
void lkpi_bsd_free(void *p);
size_t lkpi_bsd_malloc_usable_size(const void *p);
void *lkpi_bsd_malloc_aligned(size_t size, size_t align, int flags);
/*
 * Real functions, not function-like macros: drm/i915 call struct members
 * named free/malloc/realloc (obj->funcs->free(obj)), which a macro would
 * capture.
 */
struct domainset;
static inline void *malloc(size_t size, struct malloc_type *type, int flags)
{ (void)type; return lkpi_bsd_malloc(size, flags); }
static inline void *mallocarray(size_t n, size_t size, struct malloc_type *type, int flags)
{ (void)type; return __builtin_mul_overflow(n, size, &size) ? NULL : lkpi_bsd_malloc(size, flags); }
static inline void *malloc_domainset(size_t size, struct malloc_type *type, struct domainset *ds, int flags)
{ (void)type; (void)ds; return lkpi_bsd_malloc(size, flags); }
static inline void *malloc_domainset_aligned(size_t size, size_t align, struct malloc_type *type, struct domainset *ds, int flags)
{ (void)type; (void)ds; return lkpi_bsd_malloc_aligned(size, align, flags); }
static inline void *malloc_aligned(size_t size, size_t align, struct malloc_type *type, int flags)
{ (void)type; return lkpi_bsd_malloc_aligned(size, align, flags); }
static inline void *realloc(void *p, size_t size, struct malloc_type *type, int flags)
{ (void)type; return lkpi_bsd_realloc(p, size, flags); }
static inline void *reallocf(void *p, size_t size, struct malloc_type *type, int flags)
{ (void)type; return lkpi_bsd_realloc(p, size, flags); }
static inline void free(void *p, struct malloc_type *type)
{ (void)type; lkpi_bsd_free(p); }
static inline void zfree(void *p, struct malloc_type *type)
{ (void)type; lkpi_bsd_free(p); }
#define malloc_usable_size(p) lkpi_bsd_malloc_usable_size(p)
#define malloc_size(s) (s)
#define contigmalloc(size, type, flags, lo, hi, align, boundary) \
    lkpi_bsd_contigmalloc((size), (flags), (lo), (hi), (align), (boundary))
#define contigfree(p, size, type) lkpi_bsd_contigfree((p), (size))
void *lkpi_bsd_contigmalloc(u_long size, int flags, vm_paddr_t low, vm_paddr_t high, u_long align, vm_paddr_t boundary);
void lkpi_bsd_contigfree(void *p, u_long size);
char *lkpi_bsd_strdup(const char *s, int flags);
char *lkpi_bsd_strndup(const char *s, size_t n, int flags);
#define strdup(s, type) lkpi_bsd_strdup((s), M_WAITOK)
#define strdup_flags(s, type, flags) lkpi_bsd_strdup((s), (flags))
#define strndup(s, n, type) lkpi_bsd_strndup((s), (n), M_WAITOK)

/* ---- lock(9): mutex, sx, rwlock, condvar, sema, sleep ---- */
/* Storage for the backend's pthread objects; sizes checked in backend.c. */
#define LKPI_LOCK_STORAGE 64
struct lkpi_lock_storage { uint64_t _opaque[LKPI_LOCK_STORAGE / 8]; } __aligned(8);

struct mtx { struct lock_object lock_object; struct lkpi_lock_storage s; volatile uintptr_t mtx_lock; };
struct mtx_padalign { struct lock_object lock_object; struct lkpi_lock_storage s; volatile uintptr_t mtx_lock; } __aligned(CACHE_LINE_SIZE);
struct sx { struct lock_object lock_object; struct lkpi_lock_storage s; volatile uintptr_t sx_lock; };
struct rwlock { struct lock_object lock_object; struct lkpi_lock_storage s; volatile uintptr_t rw_lock; };
struct cv { const char *cv_description; struct lkpi_lock_storage s; int cv_waiters; };
struct sema { struct mtx sema_mtx; struct cv sema_cv; int sema_waiters; int sema_value; };

#define MTX_DEF 0x00000000
#define MTX_SPIN 0x00000001
#define MTX_RECURSE 0x00000004
#define MTX_NOWITNESS 0x00000008
#define MTX_NOPROFILE 0x00000020
#define MTX_NEW 0x00000040
#define MTX_DUPOK 0x00000010
#define MTX_QUIET 0x00040000
#define MA_OWNED 0x01
#define MA_NOTOWNED 0x02
#define MA_RECURSED 0x04
#define MA_NOTRECURSED 0x08
#define SA_LOCKED 0x01
#define SA_SLOCKED 0x02
#define SA_XLOCKED 0x04
#define SA_UNLOCKED 0x08
#define SA_RECURSED 0x10
#define SA_NOTRECURSED 0x20
#define RA_LOCKED 0x01
#define RA_RLOCKED 0x02
#define RA_WLOCKED 0x04
#define RA_UNLOCKED 0x08
#define SX_DUPOK 0x01
#define SX_NOWITNESS 0x02
#define SX_NOPROFILE 0x04
#define SX_RECURSE 0x08
#define SX_QUIET 0x10
#define SX_NOADAPTIVE 0x20
#define SX_NEW 0x40
#define RW_DUPOK 0x01
#define RW_NOPROFILE 0x02
#define RW_NOWITNESS 0x04
#define RW_QUIET 0x08
#define RW_RECURSE 0x10
#define RW_NEW 0x20

void mtx_init(struct mtx *m, const char *name, const char *type, int opts);
void mtx_destroy(struct mtx *m);
void lkpi_mtx_lock(struct mtx *m);
int lkpi_mtx_trylock(struct mtx *m);
void lkpi_mtx_unlock(struct mtx *m);
int lkpi_mtx_owned(struct mtx *m);
int lkpi_mtx_recursed(struct mtx *m);
#define mtx_lock(m) lkpi_mtx_lock((struct mtx *)(m))
#define mtx_lock_spin(m) lkpi_mtx_lock((struct mtx *)(m))
#define mtx_lock_flags(m, f) lkpi_mtx_lock((struct mtx *)(m))
#define mtx_trylock(m) lkpi_mtx_trylock((struct mtx *)(m))
#define mtx_trylock_spin(m) lkpi_mtx_trylock((struct mtx *)(m))
#define mtx_unlock(m) lkpi_mtx_unlock((struct mtx *)(m))
#define mtx_unlock_spin(m) lkpi_mtx_unlock((struct mtx *)(m))
#define mtx_unlock_flags(m, f) lkpi_mtx_unlock((struct mtx *)(m))
#define mtx_owned(m) lkpi_mtx_owned((struct mtx *)(m))
#define mtx_recursed(m) lkpi_mtx_recursed((struct mtx *)(m))
#define mtx_initialized(m) ((m)->lock_object.lo_flags != 0)
#define mtx_name(m) ((m)->lock_object.lo_name)
#define mtx_assert(m, what) ((void)0)
#define MTX_SYSINIT(name, mtx, desc, opts)
#define mtx_sleep(chan, m, pri, wmesg, timo) _sleep((chan), &(m)->lock_object, (pri), (wmesg), (sbintime_t)(timo) * (SBT_1S / hz), 0, C_HARDCLOCK)
#define msleep(chan, m, pri, wmesg, timo) mtx_sleep((chan), (m), (pri), (wmesg), (timo))
#define msleep_spin(chan, m, wmesg, timo) mtx_sleep((chan), (m), 0, (wmesg), (timo))
#define msleep_sbt(chan, m, pri, wmesg, sbt, pr, flags) _sleep((chan), &(m)->lock_object, (pri), (wmesg), (sbt), (pr), (flags))
#define tsleep(chan, pri, wmesg, timo) _sleep((chan), NULL, (pri), (wmesg), (sbintime_t)(timo) * (SBT_1S / hz), 0, C_HARDCLOCK)
#define tsleep_sbt(chan, pri, wmesg, sbt, pr, flags) _sleep((chan), NULL, (pri), (wmesg), (sbt), (pr), (flags))
int _sleep(const void *chan, struct lock_object *lock, int pri, const char *wmesg, sbintime_t sbt, sbintime_t pr, int flags);
void wakeup(const void *chan);
void wakeup_one(const void *chan);
void wakeup_any(const void *chan);

void sx_init_flags(struct sx *sx, const char *desc, int opts);
#define sx_init(sx, desc) sx_init_flags((sx), (desc), 0)
void sx_destroy(struct sx *sx);
void sx_xlock(struct sx *sx);
int sx_xlock_sig(struct sx *sx);
int sx_try_xlock(struct sx *sx);
void sx_xunlock(struct sx *sx);
void sx_slock(struct sx *sx);
int sx_slock_sig(struct sx *sx);
int sx_try_slock(struct sx *sx);
void sx_sunlock(struct sx *sx);
void sx_unlock(struct sx *sx);
int sx_xlocked(struct sx *sx);
void sx_downgrade(struct sx *sx);
int sx_try_upgrade(struct sx *sx);
struct thread *sx_xholder(struct sx *sx);
int sx_has_waiters_compat(struct sx *sx);
#define sx_assert(sx, what) ((void)0)
#define sx_sleep(chan, sx, pri, wmesg, timo) _sleep((chan), &(sx)->lock_object, (pri), (wmesg), (sbintime_t)(timo) * (SBT_1S / hz), 0, C_HARDCLOCK)
#define SX_SYSINIT(name, sxa, desc)
#define SX_SYSINIT_FLAGS(name, sxa, desc, flags)

void rw_init_flags(struct rwlock *rw, const char *name, int opts);
#define rw_init(rw, name) rw_init_flags((rw), (name), 0)
void rw_destroy(struct rwlock *rw);
void rw_wlock(struct rwlock *rw);
int rw_try_wlock(struct rwlock *rw);
void rw_wunlock(struct rwlock *rw);
void rw_rlock(struct rwlock *rw);
int rw_try_rlock(struct rwlock *rw);
void rw_runlock(struct rwlock *rw);
void rw_unlock(struct rwlock *rw);
int rw_wowned(struct rwlock *rw);
#define rw_assert(rw, what) ((void)0)
#define RW_SYSINIT(name, rw, desc)

void cv_init(struct cv *cv, const char *desc);
void cv_destroy(struct cv *cv);
void cv_wait(struct cv *cv, struct mtx *m);
int cv_wait_sig(struct cv *cv, struct mtx *m);
int cv_timedwait(struct cv *cv, struct mtx *m, int timo);
int cv_timedwait_sig(struct cv *cv, struct mtx *m, int timo);
int cv_timedwait_sbt(struct cv *cv, struct mtx *m, sbintime_t sbt, sbintime_t pr, int flags);
void cv_signal(struct cv *cv);
void cv_broadcast(struct cv *cv);
#define cv_broadcastpri(cv, pri) cv_broadcast(cv)

void sema_init(struct sema *sema, int value, const char *description);
void sema_destroy(struct sema *sema);
void sema_post(struct sema *sema);
void sema_wait(struct sema *sema);
int sema_wait_sig(struct sema *sema);
int sema_timedwait(struct sema *sema, int timo);
int sema_trywait(struct sema *sema);
int sema_value(struct sema *sema);

/* ---- threads, scheduling ---- */
struct thread_lkpi_fields;
struct thread;
/* signal(3) sets, FreeBSD layout (signals 1..128). */
typedef struct { uint32_t __bits[4]; } sigset_t;
#define _SIG_IDX(sig) ((sig) - 1)
#define _SIG_WORD(sig) (_SIG_IDX(sig) >> 5)
#define _SIG_BIT(sig) (1U << (_SIG_IDX(sig) & 31))
#define SIGISMEMBER(set, sig) (((set).__bits[_SIG_WORD(sig)] & _SIG_BIT(sig)) != 0)
#define SIGADDSET(set, sig) ((set).__bits[_SIG_WORD(sig)] |= _SIG_BIT(sig))
#define SIGDELSET(set, sig) ((set).__bits[_SIG_WORD(sig)] &= ~_SIG_BIT(sig))
#define SIGEMPTYSET(set) do { int __i; for (__i = 0; __i < 4; __i++) (set).__bits[__i] = 0; } while (0)
#define SIGISEMPTY(set) (((set).__bits[0] | (set).__bits[1] | (set).__bits[2] | (set).__bits[3]) == 0)
#define SIGSETOR(set1, set2) do { int __i; for (__i = 0; __i < 4; __i++) (set1).__bits[__i] |= (set2).__bits[__i]; } while (0)
#define SIGSETNAND(set1, set2) do { int __i; for (__i = 0; __i < 4; __i++) (set1).__bits[__i] &= ~(set2).__bits[__i]; } while (0)
#ifndef SIGKILL
#define SIGINT 2
#define SIGKILL 9
#define SIGTERM 15
#define SIGSTOP 17
#endif
struct proc {
    LIST_ENTRY(proc) p_list;            /* allproc */
    TAILQ_HEAD(, thread) p_threads;
    sigset_t p_siglist;
    pid_t p_pid;
    char p_comm[MAXCOMLEN + 1];
    struct vmspace *p_vmspace;
    struct ucred *p_ucred;
    int p_flag;
    int p_state;
};
struct thread {
    struct proc *td_proc;
    TAILQ_ENTRY(thread) td_plist;
    lwpid_t td_tid;
    void *td_lkpi_task;     /* LinuxKPI's struct task_struct */
    void *td_lkpi_start;    /* backend: start gate of an RFSTOPPED thread */
    int td_pinned;
    int td_priority;
    int td_pflags;
    int td_flags;
    int td_critnest;
    int td_intr_nesting_level;
    int td_owepreempt;
    int td_ast_pending;
    int td_inhibitors;
    void *td_fpop;
    struct { uint64_t sa_dummy; } td_sa;
    sigset_t td_siglist;
    sigset_t td_sigmask;
    char td_name[MAXCOMLEN + 1];
    struct ucred *td_ucred;
    void *td_retval[2];
};
struct thread *lkpi_curthread(void);
#define curthread (lkpi_curthread())
#define curproc (curthread->td_proc)
extern struct proc proc0;
extern struct thread thread0;
#define TDA_SCHED 1
#define TDA_AST 2
#define TDP_NOFAULTING 0x0100
#define TDP_NOSLEEPING 0x0200
#define TDP_ITHREAD 0x00400000
#define PID_MAX 99999
LIST_HEAD(proclist, proc);
extern struct proclist allproc;
#define FOREACH_PROC_IN_SYSTEM(p) LIST_FOREACH((p), &allproc, p_list)
#define FOREACH_THREAD_IN_PROC(p, td) TAILQ_FOREACH((td), &(p)->p_threads, td_plist)
/* Both return with the process locked (PROC_UNLOCK it), or NULL. */
struct proc *pfind(pid_t pid);
struct thread *tdfind(lwpid_t tid, pid_t pid);
struct sx;
extern struct sx allproc_lock;
void thread_reap_barrier(void);
/* Set by linux_current.c at SYSINIT: allocates a thread's task_struct. */
extern int (*lkpi_alloc_current)(struct thread *, int);
int linux_alloc_current_noop(struct thread *, int);
#define TDF_ASTPENDING 0x0800
#define PRI_MAX_KERN 80
#define PI_SWI(x) PRI_MIN_KERN
#define PI_NET PRI_MIN_KERN
#define PI_DISK PRI_MIN_KERN
#define PI_DULL PRI_MIN_KERN
#define PI_AV PRI_MIN_KERN
#define PUSER 120
#define PRI_USER 120
#define RFHIGHPID 0x00040000
#define RFNOWAIT 0x00000040
#define RFPROC 0x00000010
#define RFMEM 0x00000020
#define RFSTOPPED 0x00020000
#define P_KPROC 0x00004
#define P_SYSTEM 0x00200
#define P_WEXIT 0x02000
#define PRS_NORMAL 1
#define TD_IS_RUNNING(td) 1
#define TD_ON_SLEEPQ(td) 0
static inline void sched_pin(void) {}
static inline void sched_unpin(void) {}
void sched_relinquish(struct thread *td);
/* mi_switch(9): yield the CPU (a thread yield on Redox). */
#define SW_VOL 0x0100
#define SW_INVOL 0x0200
#define SWT_RELINQUISH 3
#define mi_switch(flags) sched_relinquish(curthread)
#define kern_yield(prio) sched_relinquish(curthread)
#define maybe_yield() sched_relinquish(curthread)
#define should_yield() 0
#define sched_prio(td, prio) ((void)0)
/* Starts a thread created with RFSTOPPED (no-op for running threads). */
void lkpi_sched_add(struct thread *td);
#define sched_add(td, flags) lkpi_sched_add(td)
#define sched_bind(td, cpu) ((void)0)
#define sched_unbind(td) ((void)0)
#define thread_lock(td) ((void)0)
#define thread_unlock(td) ((void)0)
#define SRQ_BORING 0
void lkpi_proc_lock(struct proc *p);
void lkpi_proc_unlock(struct proc *p);
#define PROC_LOCK(p) lkpi_proc_lock(p)
#define PROC_UNLOCK(p) lkpi_proc_unlock(p)
#define PROC_LOCK_ASSERT(p, w) ((void)0)
#define PHOLD(p) ((void)0)
#define PRELE(p) ((void)0)
#define FIRST_THREAD_IN_PROC(p) (curthread)
int kproc_kthread_add(void (*func)(void *), void *arg, struct proc **procptr, struct thread **tdptr, int flags, int pages, const char *procname, const char *fmt, ...);
int kthread_add(void (*func)(void *), void *arg, struct proc *p, struct thread **newtdp, int flags, int pages, const char *fmt, ...) __printflike(7, 8);
void kthread_exit(void) __dead2;
int kthread_suspend(struct thread *td, int timo);
void kthread_suspend_check(void);
int kthread_resume(struct thread *td);
int kproc_create(void (*func)(void *), void *arg, struct proc **newpp, int flags, int pages, const char *fmt, ...) __printflike(6, 7);
void kproc_exit(int) __dead2;
<<<<<<< ours
#define cpu_ticks() ((uint64_t)__builtin_ia32_rdtsc())
=======
#if defined(__x86_64__)
#define cpu_ticks() ((uint64_t)__builtin_ia32_rdtsc())
#else
#define cpu_ticks() ({ uint64_t _v; __asm__ __volatile__("mrs %0, cntvct_el0" : "=r"(_v)); _v; })
#endif
>>>>>>> theirs

/* ---- callout(9) ---- */
struct callout {
    void (*c_func)(void *);
    void *c_arg;
    struct mtx *c_mtx;
    int c_flags;
    int c_iflags;
    sbintime_t c_time;
    void *c_lkpi_timer;   /* backend timer */
    int c_cpu;
};
#define CALLOUT_RETURNUNLOCKED 0x0010
#define CALLOUT_SHAREDLOCK 0x0020
#define CALLOUT_DIRECT 0x0100
#define CALLOUT_MPSAFE 0x0008
#define CALLOUT_PENDING 0x0004
#define CALLOUT_ACTIVE 0x0002
void callout_init(struct callout *c, int mpsafe);
void _callout_init_lock(struct callout *c, struct lock_object *lock, int flags);
#define callout_init_mtx(c, mtx, flags) _callout_init_lock((c), &(mtx)->lock_object, (flags))
int callout_reset_sbt_on(struct callout *c, sbintime_t sbt, sbintime_t prec, void (*func)(void *), void *arg, int cpu, int flags);
#define callout_reset_sbt(c, sbt, pr, fn, arg, flags) callout_reset_sbt_on((c), (sbt), (pr), (fn), (arg), -1, (flags))
#define callout_reset_on(c, to, fn, arg, cpu) callout_reset_sbt_on((c), (sbintime_t)(to) * (SBT_1S / hz), 0, (fn), (arg), (cpu), C_HARDCLOCK)
#define callout_reset(c, to, fn, arg) callout_reset_on((c), (to), (fn), (arg), -1)
#define callout_schedule(c, to) callout_reset((c), (to), (c)->c_func, (c)->c_arg)
#define callout_schedule_on(c, to, cpu) callout_reset_on((c), (to), (c)->c_func, (c)->c_arg, (cpu))
int callout_stop(struct callout *c);
int callout_drain(struct callout *c);
int callout_async_drain(struct callout *c, void (*drain)(void *));
int callout_pending(struct callout *c);
int callout_active(struct callout *c);
void callout_deactivate(struct callout *c);
#define callout_when(sbt, precision, flags, sbt_res, prec_res) do { *(sbt_res) = (sbt); *(prec_res) = (precision); } while (0)

/* ---- taskqueue(9) ---- */
typedef void task_fn_t(void *context, int pending);
struct task {
    STAILQ_ENTRY(task) ta_link;
    uint16_t ta_pending;
    uint8_t ta_priority;
    uint8_t ta_flags;
    task_fn_t *ta_func;
    void *ta_context;
};
struct timeout_task {
    struct taskqueue *q;
    struct task t;
    struct callout c;
    int f;
};
struct taskqueue;
typedef void (*taskqueue_enqueue_fn)(void *context);
#define TASK_INIT_FLAGS(task, prio, func, ctx, flags) do { (task)->ta_pending = 0; (task)->ta_priority = (prio); \
    (task)->ta_flags = (flags); (task)->ta_func = (func); (task)->ta_context = (ctx); } while (0)
#define TASK_INIT(task, prio, func, ctx) TASK_INIT_FLAGS(task, prio, func, ctx, 0)
#define TASK_INITIALIZER(prio, func, ctx) \
    { .ta_pending = 0, .ta_priority = (prio), .ta_func = (func), .ta_context = (ctx) }
#define TASK_NETWORK 0x1
#define TASKQUEUE_FAST_ENQUEUE 0
#define TIMEOUT_TASK_INIT(q, tt, prio, func, ctx) lkpi_timeout_task_init((q), (tt), (prio), (func), (ctx))
void lkpi_timeout_task_init(struct taskqueue *q, struct timeout_task *tt, int prio, task_fn_t *func, void *ctx);
struct taskqueue *taskqueue_create(const char *name, int mflags, taskqueue_enqueue_fn enqueue, void *context);
struct taskqueue *taskqueue_create_fast(const char *name, int mflags, taskqueue_enqueue_fn enqueue, void *context);
int taskqueue_start_threads(struct taskqueue **tqp, int count, int pri, const char *name, ...) __printflike(4, 5);
void taskqueue_free(struct taskqueue *q);
int taskqueue_enqueue(struct taskqueue *q, struct task *t);
int taskqueue_enqueue_flags(struct taskqueue *q, struct task *t, int flags);
#define TASKQUEUE_FAIL_IF_PENDING (1 << 0)
#define TASKQUEUE_FAIL_IF_CANCELING (1 << 1)
int taskqueue_enqueue_timeout(struct taskqueue *q, struct timeout_task *t, int ticks_);
int taskqueue_enqueue_timeout_sbt(struct taskqueue *q, struct timeout_task *t, sbintime_t sbt, sbintime_t pr, int flags);
int taskqueue_cancel(struct taskqueue *q, struct task *t, u_int *pendp);
int taskqueue_cancel_timeout(struct taskqueue *q, struct timeout_task *t, u_int *pendp);
void taskqueue_drain(struct taskqueue *q, struct task *t);
void taskqueue_drain_timeout(struct taskqueue *q, struct timeout_task *t);
void taskqueue_drain_all(struct taskqueue *q);
void taskqueue_quiesce(struct taskqueue *q);
int taskqueue_poll_is_busy(struct taskqueue *q, struct task *t);
void taskqueue_block(struct taskqueue *q);
void taskqueue_unblock(struct taskqueue *q);
void taskqueue_thread_enqueue(void *context);
int taskqueue_member(struct taskqueue *q, struct thread *td);
extern struct taskqueue *taskqueue_thread;
extern struct taskqueue *taskqueue_swi;
extern struct taskqueue *taskqueue_fast;
extern struct taskqueue *taskqueue_swi_giant;
#define TASKQUEUE_DECLARE(name) extern struct taskqueue *taskqueue_##name
#define TQ_FLAGS_DUMMY 0
#define TASKQUEUE_NUM_FLAGS 0

/* ---- SYSINIT / modules / eventhandler / sysctl: run at load time ---- */
enum sysinit_sub_id { SI_SUB_DUMMY = 0, SI_SUB_LOCK = 0x1B00000, SI_SUB_KLD = 0x2000000, SI_SUB_CPU = 0x2100000,
    SI_SUB_DRIVERS = 0x3100000, SI_SUB_CONFIGURE = 0x3800000, SI_SUB_VFS = 0x4000000, SI_SUB_PROTO_BEGIN = 0x8000000,
    SI_SUB_INIT_IF = 0x3000000, SI_SUB_KICK_SCHEDULER = 0xa000000, SI_SUB_TASKQ = 0x5200000, SI_SUB_SMP = 0xf000000,
    SI_SUB_LAST = 0xfffffff, SI_SUB_TUNABLES = 0x0700000, SI_SUB_INTRINSIC = 0x0800000, SI_SUB_VM = 0x1000000,
    SI_SUB_EXEC = 0x2900000, SI_SUB_SYSCALLS = 0x3000000, SI_SUB_CREATE_INIT = 0x3c00000, SI_SUB_PSEUDO = 0x7000000, SI_SUB_ROOT_CONF = 0xb000000,
    SI_SUB_EVENTHANDLER = 0x1C00000 };
enum sysinit_elem_order { SI_ORDER_FIRST = 0x0000000, SI_ORDER_SECOND = 0x0000001, SI_ORDER_THIRD = 0x0000002,
    SI_ORDER_FOURTH = 0x0000003, SI_ORDER_FIFTH = 0x0000004, SI_ORDER_SIXTH = 0x0000005, SI_ORDER_SEVENTH = 0x0000006,
    SI_ORDER_EIGHTH = 0x0000007, SI_ORDER_MIDDLE = 0x1000000, SI_ORDER_ANY = 0xfffffff, SI_ORDER_LAST = 0xfffffff };
typedef void (*sysinit_cfunc_t)(const void *);
typedef void (*sysinit_nfunc_t)(void *);
struct sysinit { enum sysinit_sub_id subsystem; enum sysinit_elem_order order; sysinit_cfunc_t func; const void *udata; };
void lkpi_sysinit_register(const struct sysinit *si, int uninit);
#define _LKPI_SYSINIT(uniquifier, subsystem, order, fn, ud, un) \
    static struct sysinit uniquifier##_sys_init_##un = { subsystem, order, (sysinit_cfunc_t)(sysinit_nfunc_t)(fn), (ud) }; \
    __attribute__((constructor)) static void uniquifier##_sys_ctor_##un(void) { lkpi_sysinit_register(&uniquifier##_sys_init_##un, un); }
#define SYSINIT(uniquifier, subsystem, order, func, ident) _LKPI_SYSINIT(uniquifier, subsystem, order, func, ident, 0)
#define SYSUNINIT(uniquifier, subsystem, order, func, ident) _LKPI_SYSINIT(uniquifier, subsystem, order, func, ident, 1)
#define C_SYSINIT(u, s, o, f, i) SYSINIT(u, s, o, f, i)
#define C_SYSUNINIT(u, s, o, f, i) SYSUNINIT(u, s, o, f, i)
#define TUNABLE_INT(path, var)
#define TUNABLE_LONG(path, var)
#define TUNABLE_ULONG(path, var)
#define TUNABLE_INT_FETCH(path, var) 0
#define TUNABLE_LONG_FETCH(path, var) 0
#define TUNABLE_ULONG_FETCH(path, var) 0
#define TUNABLE_QUAD_FETCH(path, var) 0
#define TUNABLE_BOOL_FETCH(path, var) 0
#define TUNABLE_STR_FETCH(path, var, size) 0
#define TUNABLE_UINT64_FETCH(path, var) 0
char *kern_getenv(const char *name);
void freeenv(char *env);
int getenv_int(const char *name, int *data);
int getenv_uint(const char *name, unsigned int *data);
int getenv_quad(const char *name, int64_t *data);
int testenv(const char *name);

/* ---- sleepqueue(9): wait channels keyed by address ---- */
#define SLEEPQ_TYPE 0x0ff
#define SLEEPQ_SLEEP 0x00
#define SLEEPQ_CONDVAR 0x01
#define SLEEPQ_PAUSE 0x02
#define SLEEPQ_SX 0x03
#define SLEEPQ_LK 0x04
#define SLEEPQ_INTERRUPTIBLE 0x100
#define SLEEPQ_UNFAIR 0x200
#define SLEEPQ_DROP 0x400
struct lock_object;
void sleepq_lock(const void *wchan);
void sleepq_release(const void *wchan);
void sleepq_add(const void *wchan, struct lock_object *lock, const char *wmesg, int flags, int queue);
void sleepq_set_timeout(const void *wchan, int timo);
void sleepq_wait(const void *wchan, int pri);
int sleepq_wait_sig(const void *wchan, int pri);
int sleepq_timedwait(const void *wchan, int pri);
int sleepq_timedwait_sig(const void *wchan, int pri);
int sleepq_signal(const void *wchan, int flags, int pri, int queue);
int sleepq_broadcast(const void *wchan, int flags, int pri, int queue);
u_int sleepq_sleepcnt(const void *wchan, int queue);

/* ---- DPCPU: per-CPU variables, one slot per CPU ---- */
#define DPCPU_DEFINE(t, n) t lkpi_dpcpu_##n[MAXCPU]
#define DPCPU_DEFINE_STATIC(t, n) static t lkpi_dpcpu_##n[MAXCPU]
#define DPCPU_DECLARE(t, n) extern t lkpi_dpcpu_##n[MAXCPU]
#define DPCPU_ID_PTR(id, n) (&lkpi_dpcpu_##n[(id)])
#define DPCPU_PTR(n) DPCPU_ID_PTR(curcpu, n)
#define DPCPU_GET(n) (*DPCPU_PTR(n))
#define DPCPU_SET(n, v) (*DPCPU_PTR(n) = (v))
#define DPCPU_ID_GET(id, n) (*DPCPU_ID_PTR(id, n))

/* ---- uma(9): fixed-size object zones ---- */
struct uma_zone;
typedef struct uma_zone *uma_zone_t;
typedef int (*uma_ctor)(void *mem, int size, void *arg, int flags);
typedef void (*uma_dtor)(void *mem, int size, void *arg);
typedef int (*uma_init)(void *mem, int size, int flags);
typedef void (*uma_fini)(void *mem, int size);
#define UMA_ALIGN_PTR (sizeof(void *) - 1)
#define UMA_ALIGN_LONG (sizeof(long) - 1)
#define UMA_ALIGN_INT (sizeof(int) - 1)
#define UMA_ALIGN_CHAR (sizeof(char) - 1)
#define UMA_ALIGN_CACHE (64 - 1)
#define UMA_ALIGNOF(type) (_Alignof(type) - 1)
#define UMA_ZONE_ZINIT 0x0002
#define UMA_ZONE_NOFREE 0x0020
#define UMA_ZONE_NODUMP 0x0040
#define UMA_ZONE_PCPU 0x8000
uma_zone_t uma_zcreate(const char *name, size_t size, uma_ctor ctor, uma_dtor dtor,
    uma_init uminit, uma_fini fini, int align, uint32_t flags);
void uma_zdestroy(uma_zone_t zone);
void *uma_zalloc_arg(uma_zone_t zone, void *arg, int flags);
void uma_zfree_arg(uma_zone_t zone, void *item, void *arg);
#define uma_zalloc(zone, flags) uma_zalloc_arg((zone), NULL, (flags))
#define uma_zfree(zone, item) uma_zfree_arg((zone), (item), NULL)
int uma_zone_reserve(uma_zone_t zone, int nitems);
void uma_prealloc(uma_zone_t zone, int itemcnt);
int uma_zone_set_max(uma_zone_t zone, int nitems);

/* ---- libkern extras ---- */
quad_t strtoq(const char *, char **, int);
u_quad_t strtouq(const char *, char **, int);
/*
 * Declared with Linux's comparator type (const thunk): its only caller is
 * LinuxKPI's sort_r(), which passes Linux cmp_r_func_t callbacks.
 */
void qsort_r(void *base, size_t nmemb, size_t size,
    int (*compar)(const void *, const void *, const void *), const void *thunk);
uint32_t arc4random_uniform(uint32_t upper_bound);
#define bitcount16(x) ((uint32_t)__builtin_popcount((uint16_t)(x)))
#define bitcount32(x) ((uint32_t)__builtin_popcount((uint32_t)(x)))
#define bitcount64(x) ((uint64_t)__builtin_popcountll((uint64_t)(x)))
#define bitcountl(x) ((u_long)__builtin_popcountl((u_long)(x)))
#define bitcount(x) ((u_int)__builtin_popcount((u_int)(x)))
#define WOULD_OVERFLOW(nmemb, size) \
    ((size_t)(size) != 0 && (size_t)(nmemb) > SIZE_MAX / (size_t)(size))

/* ---- time helpers ---- */
struct timeval;
int ppsratecheck(struct timeval *lasttime, int *curpps, int maxpps);
void timevaladd(struct timeval *t1, const struct timeval *t2);
void callout_schedule_sbt(struct callout *c, sbintime_t sbt, sbintime_t precision, int flags);

/* ---- KTR tracing: compiled out ---- */
#define KTR_DRM 0
#define CTR0(m, f) ((void)0)
#define CTR1(m, f, a) ((void)0)
#define CTR2(m, f, a, b) ((void)0)
#define CTR3(m, f, a, b, c) ((void)0)
#define CTR4(m, f, a, b, c, d) ((void)0)
#define CTR5(m, f, a, b, c, d, e) ((void)0)
#define CTR6(m, f, a, b, c, d, e, g) ((void)0)
#define CTR(...) ((void)0)

/* ---- smp_rendezvous(9): one logical CPU on Redox, so just call action ---- */
void smp_no_rendezvous_barrier(void *);
void smp_rendezvous(void (*setup)(void *), void (*action)(void *), void (*teardown)(void *), void *arg);

/* ---- threads ---- */
bool td_ast_pending(struct thread *td, int ast);
void tdsignal(struct thread *td, int sig);
bool sched_is_bound(struct thread *td);
#define DROP_GIANT() do { } while (0)
#define PICKUP_GIANT() do { } while (0)
#define THREAD_NO_SLEEPING() (curthread->td_pflags |= TDP_NOSLEEPING)
#define THREAD_SLEEPING_OK() (curthread->td_pflags &= ~TDP_NOSLEEPING)
#define THREAD_CAN_SLEEP() ((curthread->td_pflags & TDP_NOSLEEPING) == 0)
int lkpi_pcpu_cpuid(void);
int lkpi_pcpu_domain(void);
/* sx_lock word: owner thread pointer | flags; SX_LOCK_UNLOCKED when free. */
#define SX_LOCK_SHARED 0x01
#define SX_LOCK_SHARED_WAITERS 0x02
#define SX_LOCK_EXCLUSIVE_WAITERS 0x04
#define SX_LOCK_WRITE_SPINNER 0x08
#define SX_LOCK_RECURSED 0x10
#define SX_LOCK_FLAGMASK 0x1f
#define SX_LOCK_UNLOCKED SX_LOCK_SHARED
#define SX_OWNER(x) ((x) & ~(uintptr_t)SX_LOCK_FLAGMASK)
/* Interrupt thread barrier (synchronize_irq). */
void _intr_drain(int irq);

/* ---- user memory: ioctl buffers come from the scheme request ---- */
int copyin_nofault(const void *udaddr, void *kaddr, size_t len);
int copyout_nofault(const void *kaddr, void *udaddr, size_t len);

#endif
