/* scanouttest: a GPU buffer from the render node, handed to the display side
 * as a dma-buf and made a KMS framebuffer, as a GPU compositor does.
 *   x86_64-unknown-redox-gcc -O2 -o scanouttest scanouttest.c -I.../libdrm -ldrm
 *   scanouttest /scheme/display.i915.<...>          import + ADDFB + map check
 *   scanouttest /scheme/display.i915.<...> --show   also scan it out for 5 s
 *                                                    (needs a connected panel)
 * Opens VT 9 of the display scheme so it does not disturb the console.
 */
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <xf86drm.h>
#include <xf86drmMode.h>

#define IOWR(nr, size) (0xc0000000u | ((unsigned)(size) << 16) | ('d' << 8) | (nr))
struct drm_i915_gem_create { uint64_t size; uint32_t handle, pad; };
struct drm_i915_gem_mmap_offset { uint32_t handle, pad; uint64_t offset, flags, extensions; };
struct map_dumb { uint32_t handle, pad; uint64_t offset; };
#define I915_GEM_CREATE IOWR(0x5b, sizeof(struct drm_i915_gem_create))
#define I915_GEM_MMAP_OFFSET IOWR(0x64, sizeof(struct drm_i915_gem_mmap_offset))
#define MODE_MAP_DUMB IOWR(0xb3, sizeof(struct map_dumb))

static uint32_t pattern(uint32_t x, uint32_t y) {
    /* Colour bars by column, a gradient by row. */
    static const uint32_t bars[8] = { 0xffffffff, 0xffffff00, 0xff00ffff, 0xff00ff00,
                                      0xffff00ff, 0xffff0000, 0xff0000ff, 0xff000000 };
    return bars[(x * 8) >> 10 & 7] ^ ((y & 0xff) << 0);
}

int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "usage: scanouttest /scheme/display.i915.<...> [--show]\n"); return 2; }
    int show = argc > 2 && strcmp(argv[2], "--show") == 0;
    char path[256];
    /* SHOW_VT: the VT to draw on (only the active VT reaches the panel). */
        snprintf(path, sizeof path, "%s/%s", argv[1], getenv("SHOW_VT") ? getenv("SHOW_VT") : "9");
    int disp = open(path, O_RDWR);
    if (disp < 0) { printf("scanouttest: %s: %s\n", path, strerror(errno)); return 1; }

    uint32_t w = 1024, h = 768, crtc_id = 0, conn_id = 0;
    drmModeModeInfo mode;
    memset(&mode, 0, sizeof mode);
    if (show) {
        drmModeRes *res = drmModeGetResources(disp);
        if (!res) { printf("scanouttest: no KMS resources\n"); return 1; }
        for (int i = 0; i < res->count_connectors && !conn_id; i++) {
            drmModeConnector *c = drmModeGetConnector(disp, res->connectors[i]);
            if (c && c->connection == DRM_MODE_CONNECTED && c->count_modes > 0) {
                conn_id = c->connector_id;
                mode = c->modes[0];
                drmModeEncoder *e = c->encoder_id ? drmModeGetEncoder(disp, c->encoder_id) : NULL;
                crtc_id = e && e->crtc_id ? e->crtc_id : res->crtcs[0];
            }
        }
        if (!conn_id) { printf("scanouttest: no connected connector\n"); return 1; }
        w = mode.hdisplay;
        h = mode.vdisplay;
    }
    uint32_t pitch = w * 4;

    int rnd = open("/dev/dri/renderD128", O_RDWR);
    if (rnd < 0) { printf("scanouttest: render node: %s\n", strerror(errno)); return 1; }
    struct drm_i915_gem_create gc = { .size = (uint64_t)pitch * h };
    if (ioctl(rnd, I915_GEM_CREATE, &gc)) { printf("scanouttest: GEM_CREATE: %s\n", strerror(errno)); return 1; }
    struct drm_i915_gem_mmap_offset mo = { .handle = gc.handle, .flags = 2 };
    if (ioctl(rnd, I915_GEM_MMAP_OFFSET, &mo)) { printf("scanouttest: MMAP_OFFSET: %s\n", strerror(errno)); return 1; }
    uint32_t *px = mmap(NULL, gc.size, PROT_READ | PROT_WRITE, MAP_SHARED, rnd, mo.offset);
    if (px == MAP_FAILED) { printf("scanouttest: mmap: %s\n", strerror(errno)); return 1; }
    for (uint32_t y = 0; y < h; y++)
        for (uint32_t x = 0; x < w; x++) px[y * w + x] = pattern(x * 1024 / w, y);

    int dmafd = -1;
    if (drmPrimeHandleToFD(rnd, gc.handle, DRM_CLOEXEC | DRM_RDWR, &dmafd)) {
        printf("scanouttest: render PRIME_HANDLE_TO_FD: %s\n", strerror(errno));
        return 1;
    }
    uint32_t dh = 0;
    if (drmPrimeFDToHandle(disp, dmafd, &dh)) {
        printf("scanouttest: display PRIME_FD_TO_HANDLE: %s\n", strerror(errno));
        return 1;
    }
    uint32_t fb = 0;
    if (drmModeAddFB(disp, w, h, 24, 32, pitch, dh, &fb)) {
        printf("scanouttest: ADDFB: %s\n", strerror(errno));
        return 1;
    }
    printf("scanouttest: render buffer %u (%ux%u) -> dma-buf fd %d -> display handle %u -> framebuffer %u\n",
           gc.handle, w, h, dmafd, dh, fb);

    /* The display side's mapping must show the render side's pixels. */
    struct map_dumb md = { .handle = dh };
    if (ioctl(disp, MODE_MAP_DUMB, &md)) { printf("scanouttest: MAP_DUMB: %s\n", strerror(errno)); return 1; }
    uint32_t *dpx = mmap(NULL, gc.size, PROT_READ, MAP_SHARED, disp, md.offset);
    if (dpx == MAP_FAILED) { printf("scanouttest: display mmap: %s\n", strerror(errno)); return 1; }
    uint32_t bad = 0;
    for (uint32_t i = 0; i < w * h; i += 997)
        if (dpx[i] != px[i]) bad++;
    printf("scanouttest: display mapping %s the render buffer (%u mismatches in %u samples)\n",
           bad ? "DIFFERS from" : "matches", bad, w * h / 997);

    int pass = bad == 0;
    if (show && pass) {
        if (drmModeSetCrtc(disp, crtc_id, fb, 0, 0, &conn_id, 1, &mode)) {
            printf("scanouttest: SETCRTC: %s\n", strerror(errno));
            pass = 0;
        } else {
            printf("scanouttest: scanning out the render buffer on crtc %u (colour bars)\n", crtc_id);
            sleep(getenv("SHOW_SECS") ? atoi(getenv("SHOW_SECS")) : 5);
        }
    }
    drmModeRmFB(disp, fb);
    printf("scanouttest: %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}
