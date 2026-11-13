/* primetest: share a GPU buffer and fences between processes, the way a
 * compositor and its clients do. Process A exports a buffer (PRIME) and two
 * syncobjs as fds; a forked child imports them through its own render fd,
 * checks A's CPU write, has the GPU write 0xc0ffee into the shared buffer
 * and waits on the fences; A then reads the GPU's value.
 *   x86_64-unknown-redox-gcc -O2 -o primetest primetest.c
 */
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#define IOWR(nr, size) (0xc0000000u | ((unsigned)(size) << 16) | ('d' << 8) | (nr))
#define IOW(nr, size) (0x40000000u | ((unsigned)(size) << 16) | ('d' << 8) | (nr))
#define DRM_COMMAND_BASE 0x40

struct drm_prime_handle { uint32_t handle, flags; int32_t fd; };
struct drm_syncobj_create { uint32_t handle, flags; };
struct drm_syncobj_handle { uint32_t handle, flags; int32_t fd; uint32_t pad; };
struct drm_syncobj_wait { uint64_t handles; int64_t timeout_nsec; uint32_t count_handles, flags, first_signaled, pad; uint64_t deadline_nsec; };
struct drm_i915_getparam { int32_t param; int32_t pad; int *value; };
struct drm_i915_gem_create { uint64_t size; uint32_t handle, pad; };
struct drm_i915_gem_mmap_offset { uint32_t handle, pad; uint64_t offset, flags, extensions; };
struct drm_i915_gem_relocation_entry { uint32_t target_handle, delta; uint64_t offset, presumed_offset; uint32_t read_domains, write_domain; };
struct drm_i915_gem_exec_object2 { uint32_t handle, relocation_count; uint64_t relocs_ptr, alignment, offset, flags, rsvd1, rsvd2; };
struct drm_i915_gem_execbuffer2 { uint64_t buffers_ptr; uint32_t buffer_count, batch_start_offset, batch_len, DR1, DR4, num_cliprects; uint64_t cliprects_ptr, flags, rsvd1, rsvd2; };
struct drm_i915_gem_wait { uint32_t bo_handle, flags; int64_t timeout_ns; };

#define PRIME_HANDLE_TO_FD IOWR(0x2d, sizeof(struct drm_prime_handle))
#define PRIME_FD_TO_HANDLE IOWR(0x2e, sizeof(struct drm_prime_handle))
#define SYNCOBJ_CREATE IOWR(0xbf, sizeof(struct drm_syncobj_create))
#define SYNCOBJ_HANDLE_TO_FD IOWR(0xc1, sizeof(struct drm_syncobj_handle))
#define SYNCOBJ_FD_TO_HANDLE IOWR(0xc2, sizeof(struct drm_syncobj_handle))
#define SYNCOBJ_WAIT IOWR(0xc3, sizeof(struct drm_syncobj_wait))
#define I915_GETPARAM IOWR(DRM_COMMAND_BASE + 0x06, sizeof(struct drm_i915_getparam))
#define I915_GEM_CREATE IOWR(DRM_COMMAND_BASE + 0x1b, sizeof(struct drm_i915_gem_create))
#define I915_GEM_MMAP_OFFSET IOWR(DRM_COMMAND_BASE + 0x24, sizeof(struct drm_i915_gem_mmap_offset))
#define I915_GEM_EXECBUFFER2 IOW(DRM_COMMAND_BASE + 0x29, sizeof(struct drm_i915_gem_execbuffer2))
#define I915_GEM_WAIT IOWR(DRM_COMMAND_BASE + 0x2c, sizeof(struct drm_i915_gem_wait))

/* DRM_CLOEXEC / DRM_RDWR are O_CLOEXEC / O_RDWR, as Mesa passes them. */
#define DRM_CLOEXEC O_CLOEXEC
#define DRM_RDWR O_RDWR
#define DRM_SYNCOBJ_CREATE_SIGNALED 1

static const char *who = "A";

static int xioctl(int fd, unsigned long req, void *arg, const char *what) {
    int r = ioctl(fd, req, arg);
    if (r != 0) printf("primetest %s: %s failed: %s (errno %d)\n", who, what, strerror(errno), errno);
    return r;
}

static uint32_t *map_bo(int fd, uint32_t handle) {
    struct drm_i915_gem_mmap_offset m = { .handle = handle, .flags = 2 /* WB */ };
    if (xioctl(fd, I915_GEM_MMAP_OFFSET, &m, "GEM_MMAP_OFFSET")) return NULL;
    void *p = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, m.offset);
    return p == MAP_FAILED ? NULL : p;
}

static int gen8_plus(int fd) {
    int chip = 0;
    struct drm_i915_getparam gp = { .param = 4, .value = &chip };
    xioctl(fd, I915_GETPARAM, &gp, "GETPARAM");
    int hi = chip >> 8;
    return !(hi == 0x01 || hi == 0x04 || hi == 0x0a || hi == 0x0c || hi == 0x0d || hi == 0x0f);
}

/* The GPU stores 0xc0ffee at offset 0 of `target`. */
static int gpu_store(int fd, uint32_t target) {
    struct drm_i915_gem_create c = { .size = 4096 };
    if (xioctl(fd, I915_GEM_CREATE, &c, "GEM_CREATE batch")) return -1;
    uint32_t *b = map_bo(fd, c.handle);
    if (!b) return -1;
    int g8 = gen8_plus(fd);
    const uint64_t VA_T = 0x100000, VA_B = 0x200000;
    uint32_t cmds[6] = { (0x20u << 23) | 2, g8 ? (uint32_t)VA_T : 0, 0, 0xc0ffee, 0x0au << 23, 0 };
    memcpy(b, cmds, sizeof cmds);
    struct drm_i915_gem_relocation_entry rel = { .target_handle = target, .offset = 8, .presumed_offset = ~0ull,
                                                 .read_domains = 0x10, .write_domain = 0x10 };
    struct drm_i915_gem_exec_object2 obj[2] = { { .handle = target }, { .handle = c.handle } };
    if (g8) {
        obj[0].offset = VA_T; obj[0].flags = (1 << 4) | (1 << 3) | (1 << 2);
        obj[1].offset = VA_B; obj[1].flags = (1 << 4) | (1 << 3);
    } else {
        obj[1].relocation_count = 1;
        obj[1].relocs_ptr = (uintptr_t)&rel;
    }
    struct drm_i915_gem_execbuffer2 eb = { .buffers_ptr = (uintptr_t)obj, .buffer_count = 2,
                                           .batch_len = sizeof cmds, .flags = 1 };
    if (xioctl(fd, I915_GEM_EXECBUFFER2, &eb, "EXECBUFFER2")) return -1;
    struct drm_i915_gem_wait w = { .bo_handle = target, .timeout_ns = 2000000000 };
    return xioctl(fd, I915_GEM_WAIT, &w, "GEM_WAIT");
}

static int child(int dmafd, int sigfd, int unsigfd) {
    who = "B";
    int fd = open("/dev/dri/renderD128", O_RDWR);
    if (fd < 0) { printf("primetest B: open: %s\n", strerror(errno)); return 1; }
    /* CPU access through the dma-buf fd itself, as a compositor's client
     * drawing into a shared window buffer would. */
    uint32_t *dm = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, dmafd, 0);
    if (dm == MAP_FAILED) { printf("primetest B: mmap of the dma-buf fd: %s\n", strerror(errno)); return 1; }
    printf("primetest B: dma-buf fd mapped, word 1 reads %#x\n", dm[1]);
    if (dm[1] != 0x5ca1ab1e) return 1;
    dm[2] = 0xfeedface;
    struct drm_prime_handle ph = { .fd = dmafd };
    if (xioctl(fd, PRIME_FD_TO_HANDLE, &ph, "PRIME_FD_TO_HANDLE")) return 1;
    uint32_t *m = map_bo(fd, ph.handle);
    if (!m) return 1;
    printf("primetest B: imported buffer as handle %u, word 1 reads %#x (A wrote 0x5ca1ab1e)\n", ph.handle, m[1]);
    if (m[1] != 0x5ca1ab1e) return 1;
    if (gpu_store(fd, ph.handle)) return 1;
    printf("primetest B: GPU wrote into the shared buffer, B reads %#x\n", m[0]);

    struct drm_syncobj_handle sh = { .fd = sigfd };
    if (xioctl(fd, SYNCOBJ_FD_TO_HANDLE, &sh, "SYNCOBJ_FD_TO_HANDLE")) return 1;
    uint32_t h = sh.handle;
    struct drm_syncobj_wait w = { .handles = (uintptr_t)&h, .count_handles = 1, .timeout_nsec = 0 };
    int r1 = ioctl(fd, SYNCOBJ_WAIT, &w);
    struct drm_syncobj_handle uh = { .fd = unsigfd };
    if (xioctl(fd, SYNCOBJ_FD_TO_HANDLE, &uh, "SYNCOBJ_FD_TO_HANDLE (unsignalled)")) return 1;
    h = uh.handle;
    /* WAIT_FOR_SUBMIT (2): an unsubmitted fence waits instead of failing. */
    struct drm_syncobj_wait w2 = { .handles = (uintptr_t)&h, .count_handles = 1, .timeout_nsec = 0, .flags = 2 };
    int r2 = ioctl(fd, SYNCOBJ_WAIT, &w2);
    int e2 = errno;
    printf("primetest B: signalled syncobj wait %d, unsignalled wait %d (errno %d, %s)\n", r1, r2, e2, strerror(e2));
    return (r1 == 0 && r2 != 0) ? 0 : 1;
}

int main(void) {
    int fd = open("/dev/dri/renderD128", O_RDWR);
    if (fd < 0) { printf("primetest A: open: %s\n", strerror(errno)); return 1; }
    struct drm_i915_gem_create c = { .size = 4096 };
    if (xioctl(fd, I915_GEM_CREATE, &c, "GEM_CREATE")) return 1;
    uint32_t *m = map_bo(fd, c.handle);
    if (!m) return 1;
    m[0] = 0xdeadbeef;
    m[1] = 0x5ca1ab1e;

    struct drm_prime_handle ph = { .handle = c.handle, .flags = DRM_CLOEXEC | DRM_RDWR };
    if (xioctl(fd, PRIME_HANDLE_TO_FD, &ph, "PRIME_HANDLE_TO_FD")) return 1;
    struct drm_syncobj_create sc = { .flags = DRM_SYNCOBJ_CREATE_SIGNALED }, uc = { 0 };
    if (xioctl(fd, SYNCOBJ_CREATE, &sc, "SYNCOBJ_CREATE") || xioctl(fd, SYNCOBJ_CREATE, &uc, "SYNCOBJ_CREATE")) return 1;
    struct drm_syncobj_handle sh = { .handle = sc.handle }, uh = { .handle = uc.handle };
    if (xioctl(fd, SYNCOBJ_HANDLE_TO_FD, &sh, "SYNCOBJ_HANDLE_TO_FD") || xioctl(fd, SYNCOBJ_HANDLE_TO_FD, &uh, "SYNCOBJ_HANDLE_TO_FD")) return 1;
    printf("primetest A: exported buffer as fd %d, syncobjs as fds %d %d\n", ph.fd, sh.fd, uh.fd);

    pid_t pid = fork();
    if (pid == 0) _exit(child(ph.fd, sh.fd, uh.fd));
    int status = 0;
    waitpid(pid, &status, 0);
    int ok = WIFEXITED(status) && WEXITSTATUS(status) == 0;
    printf("primetest A: child %s; A reads %#x (GPU) and %#x (B's CPU write through the dma-buf fd)\n",
           ok ? "passed" : "FAILED", m[0], m[2]);
    close(ph.fd);
    close(sh.fd);
    close(uh.fd);
    int pass = ok && m[0] == 0xc0ffee && m[2] == 0xfeedface;
    printf("primetest: %s\n", pass ? "PASS (buffer, CPU mapping and fences shared between processes; GPU and CPU writes seen by both)" : "FAIL");
    return pass ? 0 : 1;
}
