/* rendertest: the i915 store-dword test through relibc's ioctl(), using the
 * Linux i915 uAPI the way libdrm and Mesa do. Talks to i915d's render node
 * (/scheme/gpu.i915/renderD128); relibc marshals the ioctls
 * (gpu-render-ioctl.patch).
 *
 *   x86_64-unknown-redox-gcc -O2 -o rendertest rendertest.c
 */
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define IOWR(nr, size) (0xc0000000u | ((unsigned)(size) << 16) | ('d' << 8) | (nr))
#define IOW(nr, size) (0x40000000u | ((unsigned)(size) << 16) | ('d' << 8) | (nr))
#define DRM_COMMAND_BASE 0x40

struct drm_version {
    int version_major, version_minor, version_patchlevel;
    uint64_t name_len; char *name;
    uint64_t date_len; char *date;
    uint64_t desc_len; char *desc;
};
struct drm_gem_close { uint32_t handle, pad; };
struct drm_i915_getparam { int32_t param; int32_t pad; int *value; };
struct drm_i915_gem_create { uint64_t size; uint32_t handle, pad; };
struct drm_i915_gem_mmap_offset { uint32_t handle, pad; uint64_t offset, flags, extensions; };
struct drm_i915_gem_relocation_entry {
    uint32_t target_handle; uint32_t delta; uint64_t offset; uint64_t presumed_offset;
    uint32_t read_domains, write_domain;
};
struct drm_i915_gem_exec_object2 {
    uint32_t handle, relocation_count; uint64_t relocs_ptr, alignment, offset, flags, rsvd1, rsvd2;
};
struct drm_i915_gem_execbuffer2 {
    uint64_t buffers_ptr; uint32_t buffer_count, batch_start_offset, batch_len, DR1, DR4,
        num_cliprects; uint64_t cliprects_ptr, flags, rsvd1, rsvd2;
};
struct drm_i915_gem_wait { uint32_t bo_handle, flags; int64_t timeout_ns; };

#define DRM_IOCTL_VERSION IOWR(0x00, sizeof(struct drm_version))
#define DRM_IOCTL_GEM_CLOSE IOW(0x09, sizeof(struct drm_gem_close))
#define I915_GETPARAM IOWR(DRM_COMMAND_BASE + 0x06, sizeof(struct drm_i915_getparam))
#define I915_GEM_CREATE IOWR(DRM_COMMAND_BASE + 0x1b, sizeof(struct drm_i915_gem_create))
#define I915_GEM_MMAP_OFFSET IOWR(DRM_COMMAND_BASE + 0x24, sizeof(struct drm_i915_gem_mmap_offset))
#define I915_GEM_EXECBUFFER2 IOW(DRM_COMMAND_BASE + 0x29, sizeof(struct drm_i915_gem_execbuffer2))
#define I915_GEM_WAIT IOWR(DRM_COMMAND_BASE + 0x2c, sizeof(struct drm_i915_gem_wait))

static int fd;

static int xioctl(unsigned long req, void *arg, const char *what) {
    int r = ioctl(fd, req, arg);
    if (r != 0) printf("rendertest: %s failed: %s (errno %d)\n", what, strerror(errno), errno);
    return r;
}

static uint32_t *create_map(uint32_t *handle) {
    struct drm_i915_gem_create c = { .size = 4096 };
    if (xioctl(I915_GEM_CREATE, &c, "GEM_CREATE")) return NULL;
    struct drm_i915_gem_mmap_offset m = { .handle = c.handle, .flags = 2 /* WB */ };
    if (xioctl(I915_GEM_MMAP_OFFSET, &m, "GEM_MMAP_OFFSET")) return NULL;
    void *p = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, m.offset);
    if (p == MAP_FAILED) { printf("rendertest: mmap: %s\n", strerror(errno)); return NULL; }
    *handle = c.handle;
    return p;
}

int main(void) {
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    fd = open("/scheme/gpu.i915/renderD128", O_RDWR);
    if (fd < 0) { printf("rendertest: open: %s\n", strerror(errno)); return 1; }

    char name[32] = {0}, date[32] = {0}, desc[64] = {0};
    struct drm_version v = { .name_len = sizeof name - 1, .name = name, .date_len = sizeof date - 1,
                             .date = date, .desc_len = sizeof desc - 1, .desc = desc };
    if (xioctl(DRM_IOCTL_VERSION, &v, "VERSION") == 0)
        printf("rendertest: driver %s %d.%d.%d (%s, %s)\n", name, v.version_major, v.version_minor,
               v.version_patchlevel, date, desc);

    int chip = 0;
    struct drm_i915_getparam gp = { .param = 4 /* I915_PARAM_CHIPSET_ID */, .value = &chip };
    if (xioctl(I915_GETPARAM, &gp, "GETPARAM")) return 1;
    int hi = chip >> 8;
    int gen8_plus = !(hi == 0x01 || hi == 0x04 || hi == 0x0a || hi == 0x0c || hi == 0x0d || hi == 0x0f);
    printf("rendertest: chip %#06x, %s\n", chip, gen8_plus ? "gen8+ (soft-pin)" : "gen7 (relocation)");

    uint32_t th, bh;
    uint32_t *t = create_map(&th), *b = create_map(&bh);
    if (!t || !b) return 1;
    const uint64_t VA_T = 0x100000, VA_B = 0x200000;
    for (int i = 0; i < 4; i++) t[i] = 0xdeadbeef;
    uint32_t cmds[6] = { (0x20u << 23) | 2, gen8_plus ? (uint32_t)VA_T : 0, 0, 0xc0ffee, 0x0au << 23, 0 };
    memcpy(b, cmds, sizeof cmds);

    struct drm_i915_gem_relocation_entry rel = { .target_handle = th, .offset = 8,
        .presumed_offset = ~0ull, .read_domains = 0x10, .write_domain = 0x10 };
    struct drm_i915_gem_exec_object2 obj[2] = { { .handle = th }, { .handle = bh } };
    if (gen8_plus) {
        obj[0].offset = VA_T; obj[0].flags = (1 << 4) | (1 << 3) | (1 << 2);
        obj[1].offset = VA_B; obj[1].flags = (1 << 4) | (1 << 3);
    } else {
        obj[1].relocation_count = 1;
        obj[1].relocs_ptr = (uintptr_t)&rel;
    }
    struct drm_i915_gem_execbuffer2 eb = { .buffers_ptr = (uintptr_t)obj, .buffer_count = 2,
                                           .batch_len = sizeof cmds, .flags = 1 /* RENDER */ };
    if (xioctl(I915_GEM_EXECBUFFER2, &eb, "EXECBUFFER2")) return 1;
    struct drm_i915_gem_wait w = { .bo_handle = th, .timeout_ns = 2000000000 };
    if (xioctl(I915_GEM_WAIT, &w, "GEM_WAIT")) return 1;
    uint32_t got = t[0];
    clock_gettime(CLOCK_MONOTONIC, &t1);
    /* The caller's pointers must survive the round trip. */
    int ptrs_ok = eb.buffers_ptr == (uintptr_t)obj && obj[1].relocs_ptr == (gen8_plus ? 0 : (uintptr_t)&rel);
    printf("rendertest: object offsets %#llx %#llx%s\n", (unsigned long long)obj[0].offset,
           (unsigned long long)obj[1].offset, ptrs_ok ? "" : ", POINTERS CLOBBERED");
    munmap(t, 4096); munmap(b, 4096);
    struct drm_gem_close gc = { .handle = th }; xioctl(DRM_IOCTL_GEM_CLOSE, &gc, "GEM_CLOSE");
    gc.handle = bh; xioctl(DRM_IOCTL_GEM_CLOSE, &gc, "GEM_CLOSE");
    double ms = (t1.tv_sec - t0.tv_sec) * 1e3 + (t1.tv_nsec - t0.tv_nsec) / 1e6;
    if (got == 0xc0ffee && ptrs_ok) {
        printf("rendertest: PASS, the GPU wrote 0xc0ffee via ioctl() (%.1f ms)\n", ms);
        return 0;
    }
    printf("rendertest: FAIL, read %#x\n", got);
    return 1;
}
