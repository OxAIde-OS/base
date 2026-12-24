/*
 * Smaller FreeBSD kernel interfaces for LinuxKPI on Redox: refcount(9),
 * seqc, EVENTHANDLER(9), sysctl(9), endian, sbuf(9) declarations.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#ifndef _REDOX_LKPI_MISC_H_
#define _REDOX_LKPI_MISC_H_

#include <redox/kern.h>

/* ---- refcount(9) ---- */
static inline void refcount_init(volatile u_int *c, u_int v) { atomic_store_rel_int(c, v); }
static inline u_int refcount_load(volatile u_int *c) { return atomic_load_int(c); }
static inline u_int refcount_acquire(volatile u_int *c) { return atomic_fetchadd_int(c, 1); }
static inline u_int refcount_acquiren(volatile u_int *c, u_int n) { return atomic_fetchadd_int(c, n); }
static inline bool refcount_acquire_checked(volatile u_int *c) { atomic_add_int(c, 1); return true; }
static inline bool refcount_acquire_if_not_zero(volatile u_int *c)
{
    u_int old = atomic_load_int(c);
    for (;;) {
        if (old == 0)
            return false;
        if (atomic_fcmpset_int(c, &old, old + 1))
            return true;
    }
}
static inline bool refcount_acquire_if_gt(volatile u_int *c, u_int n)
{
    u_int old = atomic_load_int(c);
    for (;;) {
        if (old <= n)
            return false;
        if (atomic_fcmpset_int(c, &old, old + 1))
            return true;
    }
}
static inline bool refcount_releasen(volatile u_int *c, u_int n)
{
    __atomic_thread_fence(__ATOMIC_RELEASE);
    u_int old = atomic_fetchadd_int(c, -n);
    if (old == n) {
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        return true;
    }
    return false;
}
static inline bool refcount_release(volatile u_int *c) { return refcount_releasen(c, 1); }
static inline bool refcount_release_if_gt(volatile u_int *c, u_int n)
{
    u_int old = atomic_load_int(c);
    for (;;) {
        if (old <= n)
            return false;
        if (atomic_fcmpset_rel_int(c, &old, old - 1))
            return true;
    }
}
static inline bool refcount_release_if_not_last(volatile u_int *c) { return refcount_release_if_gt(c, 1); }

/* ---- seqc (sequence counters, <sys/seqc.h>) ---- */
typedef uint32_t seqc_t;
#define SEQC_MOD 1
#define seqc_in_modify(s) (((s) & SEQC_MOD) != 0)
static inline void seqc_write_begin(seqc_t *s) { *s += 1; atomic_thread_fence_rel(); }
static inline void seqc_write_end(seqc_t *s) { atomic_thread_fence_rel(); *s += 1; }
static inline void seqc_sleepable_write_begin(seqc_t *s) { seqc_write_begin(s); }
static inline void seqc_sleepable_write_end(seqc_t *s) { seqc_write_end(s); }
static inline seqc_t seqc_read_any(const seqc_t *s) { seqc_t r = atomic_load_acq_32((volatile uint32_t *)s); return r; }
static inline seqc_t seqc_read_notmodify(const seqc_t *s) { return seqc_read_any(s) & ~SEQC_MOD; }
static inline seqc_t seqc_read(const seqc_t *s)
{
    seqc_t r;
    while (seqc_in_modify(r = seqc_read_any(s)))
        cpu_spinwait();
    return r;
}
static inline bool seqc_consistent_no_fence(const seqc_t *s, seqc_t old) { return *(volatile const seqc_t *)s == old; }
static inline bool seqc_consistent(const seqc_t *s, seqc_t old) { atomic_thread_fence_acq(); return seqc_consistent_no_fence(s, old); }

/* ---- EVENTHANDLER(9): nothing raises these events in a userspace driver ---- */
typedef void *eventhandler_tag;
#define EVENTHANDLER_PRI_FIRST 0
#define EVENTHANDLER_PRI_ANY 10000
#define EVENTHANDLER_PRI_LAST 20000
#define EVENTHANDLER_DECLARE(name, type) struct eventhandler_entry_##name
#define EVENTHANDLER_DEFINE(name, func, arg, priority)
#define EVENTHANDLER_REGISTER(name, func, arg, priority) ((eventhandler_tag)(uintptr_t)1)
#define EVENTHANDLER_DEREGISTER(name, tag) ((void)(tag))
#define EVENTHANDLER_DEREGISTER_NOWAIT(name, tag) ((void)(tag))
#define EVENTHANDLER_INVOKE(name, ...) ((void)0)
#define EVENTHANDLER_DIRECT_DECLARE(name, type)
#define EVENTHANDLER_DIRECT_DEFINE(name)
#define EVENTHANDLER_DIRECT_INVOKE(name, ...) ((void)0)
typedef void (*vm_lowmem_handler_t)(void *, int);
typedef void (*shutdown_fn)(void *, int);
#define SHUTDOWN_PRI_FIRST EVENTHANDLER_PRI_FIRST
#define SHUTDOWN_PRI_DEFAULT EVENTHANDLER_PRI_ANY
#define SHUTDOWN_PRI_LAST EVENTHANDLER_PRI_LAST
#define RB_NOSYNC 0x004
#define RB_HALT 0x008
#define RB_POWEROFF 0x4000
/* Power policy hooks used by the LinuxKPI reboot.h / power_supply.h wrappers. */
static inline void shutdown_nice(int howto) { (void)howto; }
#define POWER_PROFILE_PERFORMANCE 0
static inline int power_profile_get_state(void) { return POWER_PROFILE_PERFORMANCE; }

/* ---- sysctl(9): no sysctl tree; parameters keep their defaults ---- */
struct sysctl_oid;
struct sysctl_oid_list { struct sysctl_oid *slh_first; };
struct sysctl_oid {
    struct sysctl_oid_list oid_children;
    struct sysctl_oid *oid_next;
    int oid_number;
    const char *oid_name;
    void *oid_arg1;
    intmax_t oid_arg2;
};
struct sysctl_req {
    struct thread *td;
    void *oldptr;
    size_t oldlen;
    size_t oldidx;
    const void *newptr;
    size_t newlen;
    size_t newidx;
};
#define SYSCTL_FOREACH(oidp, list) for ((oidp) = (list)->slh_first; (oidp) != NULL; (oidp) = (oidp)->oid_next)
#define CTLTYPE 0xf
#define CTLTYPE_NODE 1
#define CTLTYPE_INT 2
#define CTLTYPE_STRING 3
#define CTLTYPE_S64 4
#define CTLTYPE_OPAQUE 5
#define CTLTYPE_UINT 6
#define CTLTYPE_LONG 7
#define CTLTYPE_ULONG 8
#define CTLTYPE_U64 9
#define CTLTYPE_U8 0xa
#define CTLTYPE_U16 0xb
#define CTLTYPE_S8 0xc
#define CTLTYPE_S16 0xd
#define CTLTYPE_S32 0xe
#define CTLTYPE_U32 0xf
#define CTLFLAG_RD 0x80000000
#define CTLFLAG_WR 0x40000000
#define CTLFLAG_RW (CTLFLAG_RD | CTLFLAG_WR)
#define CTLFLAG_RWTUN (CTLFLAG_RW | CTLFLAG_TUN)
#define CTLFLAG_RDTUN (CTLFLAG_RD | CTLFLAG_TUN)
#define CTLFLAG_TUN 0x00080000
#define CTLFLAG_MPSAFE 0x00040000
#define CTLFLAG_NEEDGIANT 0x00000800
#define CTLFLAG_ANYBODY 0x10000000
#define CTLFLAG_SKIP 0x01000000
#define CTLFLAG_STATS 0x00002000
#define CTLFLAG_NOFETCH 0x00001000
#define CTLFLAG_DYN 0x02000000
#define CTLFLAG_CAPRD 0x00008000
#define CTLFLAG_CAPWR 0x00004000
#define CTLFLAG_CAPRW (CTLFLAG_CAPRD | CTLFLAG_CAPWR)
#define CTLFLAG_VNET 0x00020000
#define CTLFLAG_PRISON 0x04000000
#define CTLFLAG_SECURE 0x08000000
#define CTLFLAG_DORMANT 0x20000000
#define CTLFLAG_RDTUN_VNET CTLFLAG_RDTUN
#define OID_AUTO (-1)
#define SYSCTL_HANDLER_ARGS struct sysctl_oid *oidp, void *arg1, intmax_t arg2, struct sysctl_req *req
#define SYSCTL_DECL(name) extern struct sysctl_oid_list sysctl_##name##_children
#define SYSCTL_CHILDREN(oid) (&(oid)->oid_children)
#define SYSCTL_STATIC_CHILDREN(...) (&lkpi_sysctl_node.oid_children)	/* always empty */
#define SYSCTL_NODE(parent, nbr, name, access, handler, descr) \
    struct sysctl_oid_list sysctl_##parent##_##name##_children
#define SYSCTL_ROOT_NODE(nbr, name, access, handler, descr) struct sysctl_oid_list sysctl_##name##_children
#define SYSCTL_INT(...)
#define SYSCTL_UINT(...)
#define SYSCTL_LONG(...)
#define SYSCTL_ULONG(...)
#define SYSCTL_BOOL(...)
#define SYSCTL_U8(...)
#define SYSCTL_U16(...)
#define SYSCTL_U32(...)
#define SYSCTL_U64(...)
#define SYSCTL_S64(...)
#define SYSCTL_STRING(...)
#define SYSCTL_PROC(...)
#define SYSCTL_OPAQUE(...)
#define SYSCTL_COUNTER_U64(...)
/*
 * No sysctl tree on Redox. Callers (LinuxKPI sysfs, drm) treat a NULL oid
 * as ENOMEM, so every add returns one inert node.
 */
extern struct sysctl_oid lkpi_sysctl_node;
#define SYSCTL_ADD_NODE(...) (&lkpi_sysctl_node)
#define SYSCTL_ADD_ROOT_NODE(...) (&lkpi_sysctl_node)
#define SYSCTL_ADD_INT(...) (&lkpi_sysctl_node)
#define SYSCTL_ADD_UINT(...) (&lkpi_sysctl_node)
#define SYSCTL_ADD_LONG(...) (&lkpi_sysctl_node)
#define SYSCTL_ADD_ULONG(...) (&lkpi_sysctl_node)
#define SYSCTL_ADD_BOOL(...) (&lkpi_sysctl_node)
#define SYSCTL_ADD_U8(...) (&lkpi_sysctl_node)
#define SYSCTL_ADD_U16(...) (&lkpi_sysctl_node)
#define SYSCTL_ADD_U32(...) (&lkpi_sysctl_node)
#define SYSCTL_ADD_U64(...) (&lkpi_sysctl_node)
#define SYSCTL_ADD_S64(...) (&lkpi_sysctl_node)
#define SYSCTL_ADD_STRING(...) (&lkpi_sysctl_node)
#define SYSCTL_ADD_PROC(...) (&lkpi_sysctl_node)
#define SYSCTL_ADD_OPAQUE(...) (&lkpi_sysctl_node)
#define sysctl_ctx_init(ctx) ((void)(ctx))
#define sysctl_ctx_free(ctx) 0
#define sysctl_remove_oid(oid, del, rec) 0
#define sysctl_handle_int(oidp, arg1, arg2, req) 0
#define sysctl_handle_long(oidp, arg1, arg2, req) 0
#define sysctl_handle_string(oidp, arg1, arg2, req) 0
#define sysctl_handle_bool(oidp, arg1, arg2, req) 0
#define sysctl_handle_64(oidp, arg1, arg2, req) 0
#define sysctl_handle_opaque(oidp, arg1, arg2, req) 0
#define SYSCTL_OUT(req, p, l) 0
#define SYSCTL_IN(req, p, l) 0
SYSCTL_DECL(_hw);
SYSCTL_DECL(_debug);
SYSCTL_DECL(_kern);
SYSCTL_DECL(_dev);
SYSCTL_DECL(_compat);
SYSCTL_DECL(_vm);
SYSCTL_DECL(_sys);

/* ---- endian ---- */
#define bswap16(x) __builtin_bswap16(x)
#define bswap32(x) __builtin_bswap32(x)
#define bswap64(x) __builtin_bswap64(x)
#define htole16(x) ((uint16_t)(x))
#define htole32(x) ((uint32_t)(x))
#define htole64(x) ((uint64_t)(x))
#define le16toh(x) ((uint16_t)(x))
#define le32toh(x) ((uint32_t)(x))
#define le64toh(x) ((uint64_t)(x))
#define htobe16(x) bswap16((uint16_t)(x))
#define htobe32(x) bswap32((uint32_t)(x))
#define htobe64(x) bswap64((uint64_t)(x))
#define be16toh(x) bswap16((uint16_t)(x))
#define be32toh(x) bswap32((uint32_t)(x))
#define be64toh(x) bswap64((uint64_t)(x))
#define htons(x) htobe16(x)
#define htonl(x) htobe32(x)
#define ntohs(x) be16toh(x)
#define ntohl(x) be32toh(x)
static inline uint16_t le16dec(const void *p) { const uint8_t *b = p; return b[0] | (b[1] << 8); }
static inline uint32_t le32dec(const void *p) { const uint8_t *b = p; return le16dec(b) | ((uint32_t)le16dec(b + 2) << 16); }
static inline uint64_t le64dec(const void *p) { const uint8_t *b = p; return le32dec(b) | ((uint64_t)le32dec(b + 4) << 32); }
static inline uint16_t be16dec(const void *p) { const uint8_t *b = p; return (b[0] << 8) | b[1]; }
static inline uint32_t be32dec(const void *p) { const uint8_t *b = p; return ((uint32_t)be16dec(b) << 16) | be16dec(b + 2); }
static inline uint64_t be64dec(const void *p) { const uint8_t *b = p; return ((uint64_t)be32dec(b) << 32) | be32dec(b + 4); }
static inline void le16enc(void *p, uint16_t v) { uint8_t *b = p; b[0] = v; b[1] = v >> 8; }
static inline void le32enc(void *p, uint32_t v) { uint8_t *b = p; le16enc(b, v); le16enc(b + 2, v >> 16); }
static inline void le64enc(void *p, uint64_t v) { uint8_t *b = p; le32enc(b, v); le32enc(b + 4, v >> 32); }
static inline void be16enc(void *p, uint16_t v) { uint8_t *b = p; b[0] = v >> 8; b[1] = v; }
static inline void be32enc(void *p, uint32_t v) { uint8_t *b = p; be16enc(b, v >> 16); be16enc(b + 2, v); }
static inline void be64enc(void *p, uint64_t v) { uint8_t *b = p; be32enc(b, v >> 32); be32enc(b + 4, v); }

/* ---- modules: drm-kmod registers through these; the daemon calls init ---- */
typedef enum modeventtype { MOD_LOAD, MOD_UNLOAD, MOD_SHUTDOWN, MOD_QUIESCE } modeventtype_t;
typedef struct module *module_t;
typedef int (*modeventhand_t)(module_t, int, void *);
typedef struct moduledata { const char *name; modeventhand_t evhand; void *priv; } moduledata_t;
#define MODULE_VERSION(module, version)
#define MODULE_DEPEND(module, mdepend, vmin, vpref, vmax)
#define MODULE_PNP_INFO(d, b, unique, t, n)
#define DECLARE_MODULE(name, data, sub, order) \
    SYSINIT(name##module, sub, order, lkpi_module_load, &(data))
void lkpi_module_load(const void *moduledata);
#define DEV_MODULE(name, evh, arg) \
    static moduledata_t name##_mod = { #name, (evh), (arg) }; DECLARE_MODULE(name, name##_mod, SI_SUB_DRIVERS, SI_ORDER_MIDDLE)

/* ---- the few FreeBSD VFS objects LinuxKPI's fs.h touches ---- */
struct knlist { void *kl_list; void *kl_lockarg; };
struct selinfo { struct knlist si_note; void *si_tdlist; void *si_mtx; };
struct vnode { struct cdev *v_rdev; void *v_data; struct mount *v_mount; int v_type; volatile u_int v_usecount; };
struct fileops;
struct file {
    void *f_data;
    struct fileops *f_ops;
    struct vnode *f_vnode;
    struct ucred *f_cred;
    short f_type;
    u_int f_flag;
    volatile u_int f_count;
    off_t f_offset;
};
#define DTYPE_DEV 3
#define DTYPE_VNODE 1
void vref(struct vnode *vp);
void vrele(struct vnode *vp);
void vput(struct vnode *vp);
int vget(struct vnode *vp, int flags);
void selwakeup(struct selinfo *sip);
void selrecord(struct thread *td, struct selinfo *sip);
int falloc(struct thread *td, struct file **resultfp, int *resultfd, int flags);
int falloc_noinstall(struct thread *td, struct file **resultfp);
int finstall(struct thread *td, struct file *fp, int *fd, int flags, void *fcaps);
void seldrain(struct selinfo *sip);
void knote(struct knlist *list, long hint, int lockflags);
#define KNOTE_LOCKED(list, hint) knote(list, hint, 1)
#define KNOTE_UNLOCKED(list, hint) knote(list, hint, 0)
void knlist_init(struct knlist *knl, void *lock, void (*kl_lock)(void *), void (*kl_unlock)(void *),
    void (*kl_assert_lock)(void *, int));
void knlist_destroy(struct knlist *knl);
int fget(struct thread *td, int fd, void *rights, struct file **fpp);
void fdrop(struct file *fp, struct thread *td);
#define fhold(fp) (atomic_fetchadd_int(&(fp)->f_count, 1) + 1)
struct sigio;
void pgsigio(struct sigio **sigiop, int sig, int checkctty);
void funsetown(struct sigio **sigiop);
/* cap_no_rights: declared with fget_unlocked below. */
#define FREAD 0x0001
#define FWRITE 0x0002
#define FNONBLOCK 0x0004
#define O_NONBLOCK 0x0004
#define O_RDONLY 0x0000
#define O_WRONLY 0x0001
#define O_RDWR 0x0002
#define O_ACCMODE 0x0003
#define O_CLOEXEC 0x00100000
#define O_APPEND 0x0008
#define O_CREAT 0x0200
#define O_TRUNC 0x0400
#define O_EXCL 0x0800
#define O_NOCTTY 0x8000
#define O_DIRECTORY 0x00020000
#define LK_SHARED 0x200000
#define LK_EXCLUSIVE 0x080000
#define LK_RETRY 0x000400
/* <sys/stat.h> */
#define S_IFMT 0170000
#define S_IFCHR 0020000
#define S_IFDIR 0040000
#define S_IFREG 0100000
#define S_IRWXU 0000700
#define S_IRUSR 0000400
#define S_IWUSR 0000200
#define S_IXUSR 0000100
#define S_IRWXG 0000070
#define S_IRGRP 0000040
#define S_IWGRP 0000020
#define S_IXGRP 0000010
#define S_IRWXO 0000007
#define S_IROTH 0000004
#define S_IWOTH 0000002
#define S_IXOTH 0000001
#define S_ISCHR(m) (((m) & S_IFMT) == S_IFCHR)
#define S_ISDIR(m) (((m) & S_IFMT) == S_IFDIR)
#define S_ISREG(m) (((m) & S_IFMT) == S_IFREG)
/* <sys/rtprio.h> */
struct rtprio { u_short type; u_short prio; };
#define RTP_PRIO_REALTIME 2
#define RTP_PRIO_NORMAL 3
#define RTP_PRIO_IDLE 4
#define RTP_PRIO_FIFO 10
#define RTP_PRIO_MIN 0
#define RTP_PRIO_MAX 31
int rtp_to_pri(struct rtprio *rtp, struct thread *td);
int rtprio_thread_compat(struct thread *td, struct rtprio *rtp);

/* ---- misc ---- */
#define KTR_DEV 0
/* CTR0..CTR6: redox/kern.h */
#define kdb_backtrace() ((void)0)
#define kdb_enter(why, msg) panic("%s", msg)
#define stack_save(st) ((void)0)
#define priv_check(td, priv) 0
#define PRIV_DRIVER 14
#define PRIV_SCHED_SETPRIORITY 202
#define PRIV_SCHED_SET 204
#define UID_ROOT 0
#define GID_WHEEL 0
#define GID_VIDEO 44
#define OSRELEASELEN 32
extern const char *panicstr;
extern char osrelease[];
/* FreeBSD clock ids (clock_gettime(2)). */
#ifndef CLOCK_REALTIME
#define CLOCK_REALTIME 0
#define CLOCK_MONOTONIC 4
#define CLOCK_UPTIME 5
#define CLOCK_MONOTONIC_RAW 4
#define CLOCK_BOOTTIME CLOCK_UPTIME
#endif

/* make_dev_s(9) */
struct cdevsw;
struct ucred;
struct make_dev_args {
	size_t mda_size;
	int mda_flags;
	struct cdevsw *mda_devsw;
	struct ucred *mda_cr;
	uid_t mda_uid;
	gid_t mda_gid;
	int mda_mode;
	int mda_unit;
	void *mda_si_drv1;
	void *mda_si_drv2;
};
void make_dev_args_init_impl(struct make_dev_args *args, size_t sz);
#define make_dev_args_init(a) make_dev_args_init_impl((a), sizeof(struct make_dev_args))
int make_dev_s(struct make_dev_args *args, struct cdev **cdev, const char *fmt, ...) __printflike(3, 4);
#define MAKEDEV_REF 0x01
#define MAKEDEV_WHTOUT 0x02
#define MAKEDEV_NOWAIT 0x04
#define MAKEDEV_WAITOK 0x08
#define MAKEDEV_ETERNAL 0x10
#define MAKEDEV_CHECKNAME 0x20
int make_dev_alias_p(int flags, struct cdev **cdev, struct cdev *old, const char *fmt, ...)
    __printflike(4, 5);
void destroy_dev(struct cdev *dev);
#define securelevel_gt(cr, level) 0
#define jailed(cred) 0
#define prison0 (*(struct prison *)0)
struct prison;
#define VM_LOWMEM_DUMMY 0
static inline int isspace(int c) { return c == ' ' || (c >= '\t' && c <= '\r'); }
static inline int isdigit(int c) { return c >= '0' && c <= '9'; }
static inline int isxdigit(int c) { return isdigit(c) || ((c | 0x20) >= 'a' && (c | 0x20) <= 'f'); }
static inline int isalpha(int c) { return (c | 0x20) >= 'a' && (c | 0x20) <= 'z'; }
static inline int isalnum(int c) { return isalpha(c) || isdigit(c); }
static inline int isupper(int c) { return c >= 'A' && c <= 'Z'; }
static inline int islower(int c) { return c >= 'a' && c <= 'z'; }
static inline int isprint(int c) { return c >= ' ' && c <= '~'; }
static inline int ispunct(int c) { return isprint(c) && !isalnum(c) && c != ' '; }
static inline int iscntrl(int c) { return (c >= 0 && c < ' ') || c == 0x7f; }
static inline int isascii(int c) { return (c & ~0x7f) == 0; }
static inline int isgraph(int c) { return c > ' ' && c <= '~'; }
static inline int toupper(int c) { return islower(c) ? c - 0x20 : c; }
static inline int tolower(int c) { return isupper(c) ? c + 0x20 : c; }

/* ---- dev_t and devices ---- */
#define major(d) ((int)(((dev_t)(d) >> 32) & 0xffffffff))
#define minor(d) ((int)((dev_t)(d) & 0xffffffff))
#define makedev(M, m) ((dev_t)(((uint64_t)(uint32_t)(M) << 32) | (uint32_t)(m)))
/*
 * A device node. kern_cdev.c keeps them in a registry the DRM scheme opens
 * by name ("drm/0", "dri/card0"); an alias points at its target through
 * si_parent and shares its si_drv1.
 */
struct cdev {
	void *si_drv1;
	void *si_drv2;
	struct cdev *si_parent;
	struct cdev *si_next;
	dev_t si_rdev;
	uid_t si_uid;
	gid_t si_gid;
	int si_mode;
	u_int si_flags;
	struct vnode si_vnode;		/* what Linux open() gets as its inode */
	char si_name[64];
};
const char *devtoname(struct cdev *cdev);
dev_t dev2udev(struct cdev *x);
void devctl_notify(const char *system, const char *subsystem, const char *type, const char *data);

/* ---- sysctl: no tree on Redox ---- */
#define SYSCTL_ADD_OID(...) (&lkpi_sysctl_node)
#define sysctl_remove_name(parent, name, del, recurse) 0

/* ---- file descriptors (the DRM scheme backend implements these) ---- */
struct file;
struct fileops;
struct filecaps;
typedef struct cap_rights { uint64_t cr_rights[2]; } cap_rights_t;
extern cap_rights_t cap_no_rights;
int fget_unlocked(struct thread *td, int fd, cap_rights_t *needrightsp, struct file **fpp);
void finit(struct file *fp, u_int flag, short type, void *data, const struct fileops *ops);
void fdclose(struct thread *td, struct file *fp, int idx);

/* ---- eventfd(2) objects ---- */
struct eventfd;
void eventfd_put(struct eventfd *efd);
struct eventfd *eventfd_get(struct file *fp);

#endif
