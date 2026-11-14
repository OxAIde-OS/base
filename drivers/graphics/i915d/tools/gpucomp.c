/* gpucomp: the GPU-compositor pipeline Orbital will use, end to end.
 * A "window" buffer a CPU app draws into and a "screen" buffer live in GPU
 * memory (render node); both are dma-bufs imported into EGL: the window as
 * a texture, the screen as a framebuffer. GLES composites the window onto
 * the screen; the result is checked through the screen buffer's own CPU
 * mapping, and with --show scanned out through the display scheme.
 *   x86_64-unknown-redox-gcc -O2 -o gpucomp gpucomp.c -lEGL -lGLESv2 -ldrm
 *   gpucomp [/scheme/display.i915.<...> --show]
 */
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES2/gl2.h>
#include <GLES2/gl2ext.h>
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#include <xf86drm.h>
#include <xf86drmMode.h>

#define IOWR(nr, size) (0xc0000000u | ((unsigned)(size) << 16) | ('d' << 8) | (nr))
struct drm_i915_gem_create { uint64_t size; uint32_t handle, pad; };
struct drm_i915_gem_mmap_offset { uint32_t handle, pad; uint64_t offset, flags, extensions; };
#define I915_GEM_CREATE IOWR(0x5b, sizeof(struct drm_i915_gem_create))
#define I915_GEM_MMAP_OFFSET IOWR(0x64, sizeof(struct drm_i915_gem_mmap_offset))
#define FOURCC_AR24 0x34325241 /* DRM_FORMAT_ARGB8888 */

static int rnd;
static PFNEGLCREATEIMAGEKHRPROC create_image;

struct bo { uint32_t handle, w, h, pitch; uint32_t *px; int fd; };

static int bo_new(struct bo *b, uint32_t w, uint32_t h) {
    b->w = w; b->h = h; b->pitch = w * 4;
    /* GPUCOMP_PAD=<bytes>: allocate more than pitch * height (bisecting). */
    const char *pad = getenv("GPUCOMP_PAD");
    struct drm_i915_gem_create c = { .size = (uint64_t)b->pitch * h + (pad ? strtoull(pad, NULL, 0) : 0) };
    if (ioctl(rnd, I915_GEM_CREATE, &c)) return -1;
    b->handle = c.handle;
    struct drm_i915_gem_mmap_offset m = { .handle = c.handle, .flags = 2 };
    if (ioctl(rnd, I915_GEM_MMAP_OFFSET, &m)) return -1;
    b->px = mmap(NULL, c.size, PROT_READ | PROT_WRITE, MAP_SHARED, rnd, m.offset);
    if (b->px == MAP_FAILED) return -1;
    return drmPrimeHandleToFD(rnd, c.handle, DRM_CLOEXEC | DRM_RDWR, &b->fd);
}

static EGLImageKHR bo_image(EGLDisplay dpy, struct bo *b) {
    EGLint a[] = { EGL_WIDTH, (EGLint)b->w, EGL_HEIGHT, (EGLint)b->h, EGL_LINUX_DRM_FOURCC_EXT, FOURCC_AR24,
                   EGL_DMA_BUF_PLANE0_FD_EXT, b->fd, EGL_DMA_BUF_PLANE0_OFFSET_EXT, 0,
                   EGL_DMA_BUF_PLANE0_PITCH_EXT, (EGLint)b->pitch,
                   /* Linear: say so instead of letting the driver ask the
                    * kernel for the tiling (i915 has none to report on Gen12). */
                   EGL_DMA_BUF_PLANE0_MODIFIER_LO_EXT, 0, EGL_DMA_BUF_PLANE0_MODIFIER_HI_EXT, 0,
                   EGL_NONE };
    return create_image(dpy, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT, NULL, a);
}

static GLuint shader(GLenum t, const char *src) {
    GLuint s = glCreateShader(t);
    glShaderSource(s, 1, &src, NULL);
    glCompileShader(s);
    return s;
}

static double now_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1e3 + t.tv_nsec / 1e6;
}

int main(int argc, char **argv) {
    /* --mode clear|tex|full (bisecting): clear only the imported screen;
     * draw the imported window into an internal renderbuffer; or both. */
    const char *modearg = "full";
    if (argc > 2 && strcmp(argv[1], "--mode") == 0) {
        modearg = argv[2];
        argv += 2;
        argc -= 2;
    }
    int m_clear_only = strcmp(modearg, "clear") == 0 || strcmp(modearg, "export") == 0, m_tex_only = strcmp(modearg, "tex") == 0;
    int m_export = strcmp(modearg, "export") == 0;
    /* --mode cpu: no GL; the CPU fills the screen buffer with colour bars,
     * which then goes through the same import and scanout path. */
    int m_cpu = strcmp(modearg, "cpu") == 0;
    const char *display = argc > 1 ? argv[1] : NULL;
    int show = argc > 2 && strcmp(argv[2], "--show") == 0;
    uint32_t sw = 1024, sh = 768, crtc_id = 0, conn_id = 0;
    drmModeModeInfo mode;
    int disp = -1;
    if (display) {
        char path[256];
        /* SHOW_VT: the VT to draw on (only the active VT reaches the panel). */
        snprintf(path, sizeof path, "%s/%s", display, getenv("SHOW_VT") ? getenv("SHOW_VT") : "9");
        disp = open(path, O_RDWR);
        if (disp < 0) { printf("gpucomp: %s: %s\n", path, strerror(errno)); return 1; }
        if (show) {
            drmModeRes *res = drmModeGetResources(disp);
            for (int i = 0; res && i < res->count_connectors && !conn_id; i++) {
                drmModeConnector *c = drmModeGetConnector(disp, res->connectors[i]);
                if (c && c->connection == DRM_MODE_CONNECTED && c->count_modes > 0) {
                    conn_id = c->connector_id;
                    mode = c->modes[0];
                    drmModeEncoder *e = c->encoder_id ? drmModeGetEncoder(disp, c->encoder_id) : NULL;
                    crtc_id = e && e->crtc_id ? e->crtc_id : res->crtcs[0];
                }
            }
            if (!conn_id) { printf("gpucomp: no connected connector\n"); return 1; }
            sw = mode.hdisplay;
            sh = mode.vdisplay;
        }
    }

    rnd = open("/dev/dri/renderD128", O_RDWR);
    if (rnd < 0) { printf("gpucomp: render node: %s\n", strerror(errno)); return 1; }
    struct bo win, scr;
    if (bo_new(&win, 256, 256) || bo_new(&scr, sw, sh)) { printf("gpucomp: buffers: %s\n", strerror(errno)); return 1; }
    /* The "app" draws its window with the CPU: a gradient, half transparent at the bottom. */
    for (uint32_t y = 0; y < win.h; y++)
        for (uint32_t x = 0; x < win.w; x++)
            win.px[y * win.w + x] = (y < 128 ? 0xff000000u : 0x80000000u) | (x << 16) | (y << 8) | 0x40;

    if (m_cpu) {
        static const uint32_t bars[8] = { 0xffffffff, 0xffffff00, 0xff00ffff, 0xff00ff00,
                                          0xffff00ff, 0xffff0000, 0xff0000ff, 0xff000000 };
        for (uint32_t y = 0; y < sh; y++)
            for (uint32_t x = 0; x < sw; x++) scr.px[y * sw + x] = bars[x * 8 / sw];
        printf("gpucomp: cpu mode: screen buffer filled with colour bars by the CPU\n");
        if (show) {
            uint32_t h = 0, fb = 0;
            if (drmPrimeFDToHandle(disp, scr.fd, &h) || drmModeAddFB(disp, sw, sh, 24, 32, scr.pitch, h, &fb) ||
                drmModeSetCrtc(disp, crtc_id, fb, 0, 0, &conn_id, 1, &mode)) {
                printf("gpucomp: scanout: %s\n", strerror(errno));
                return 1;
            }
            printf("gpucomp: colour bars on screen (fb %u, crtc %u)\n", fb, crtc_id);
            sleep(getenv("SHOW_SECS") ? atoi(getenv("SHOW_SECS")) : 5);
            drmModeRmFB(disp, fb);
        }
        return 0;
    }

    PFNEGLGETPLATFORMDISPLAYEXTPROC getdpy = (void *)eglGetProcAddress("eglGetPlatformDisplayEXT");
    EGLDisplay dpy = getdpy(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, NULL);
    if (!eglInitialize(dpy, NULL, NULL)) { printf("gpucomp: eglInitialize %#x\n", eglGetError()); return 1; }
    eglBindAPI(EGL_OPENGL_ES_API);
    EGLint ca[] = { EGL_CONTEXT_CLIENT_VERSION, 2, EGL_NONE };
    EGLContext ctx = eglCreateContext(dpy, EGL_NO_CONFIG_KHR, EGL_NO_CONTEXT, ca);
    eglMakeCurrent(dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, ctx);
    printf("gpucomp: %s\n", glGetString(GL_RENDERER));
    create_image = (void *)eglGetProcAddress("eglCreateImageKHR");
    PFNGLEGLIMAGETARGETTEXTURE2DOESPROC img_tex = (void *)eglGetProcAddress("glEGLImageTargetTexture2DOES");
    PFNGLEGLIMAGETARGETRENDERBUFFERSTORAGEOESPROC img_rb = (void *)eglGetProcAddress("glEGLImageTargetRenderbufferStorageOES");

    EGLImageKHR wimg = bo_image(dpy, &win), simg = bo_image(dpy, &scr);
    if (wimg == EGL_NO_IMAGE_KHR || simg == EGL_NO_IMAGE_KHR) { printf("gpucomp: dma-buf EGLImage: %#x\n", eglGetError()); return 1; }
    GLuint tex, rb, fbo;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    img_tex(GL_TEXTURE_2D, wimg);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glGenRenderbuffers(1, &rb);
    glBindRenderbuffer(GL_RENDERBUFFER, rb);
    if (m_tex_only) {
        glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA4, sw, sh);
    } else if (m_export) {
        /* Mesa's own render target, exported as a dma-buf: external
         * without being imported. */
        glRenderbufferStorage(GL_RENDERBUFFER, 0x8058 /* GL_RGBA8_OES */, sw, sh);
        EGLImageKHR rimg = create_image(dpy, ctx, EGL_GL_RENDERBUFFER_KHR, (EGLClientBuffer)(uintptr_t)rb, NULL);
        PFNEGLEXPORTDMABUFIMAGEMESAPROC exp = (void *)eglGetProcAddress("eglExportDMABUFImageMESA");
        int efd = -1;
        EGLint stride = 0, off = 0;
        EGLBoolean ok = rimg != EGL_NO_IMAGE_KHR && exp && exp(dpy, rimg, &efd, &stride, &off);
        printf("gpucomp: exported Mesa's render target: %s, fd %d, stride %d (%#x)\n", ok ? "ok" : "FAILED", efd, stride, eglGetError());
    } else {
        img_rb(GL_RENDERBUFFER, simg);
    }
    glGenFramebuffers(1, &fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rb);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) { printf("gpucomp: screen FBO incomplete\n"); return 1; }

    GLuint prog = glCreateProgram();
    glAttachShader(prog, shader(GL_VERTEX_SHADER,
        "attribute vec2 p; attribute vec2 t; varying vec2 v; void main() { v = t; gl_Position = vec4(p, 0.0, 1.0); }"));
    /* Buffers hold BGRA in memory (ARGB8888); GL sees them as RGBA with R/B swapped. */
    glAttachShader(prog, shader(GL_FRAGMENT_SHADER,
        "precision mediump float; varying vec2 v; uniform sampler2D s; void main() { gl_FragColor = texture2D(s, v); }"));
    glBindAttribLocation(prog, 0, "p");
    glBindAttribLocation(prog, 1, "t");
    glLinkProgram(prog);
    glUseProgram(prog);
    /* The window at (100, 100) on screen. Rendering into a framebuffer,
     * clip y = -1 is the buffer's first memory row, which scanout shows at
     * the top: so screen row r is clip y 2r/h - 1, no flip needed for the
     * window texture (its row 0 is t = 0). */
    float x0 = 2.0f * 100 / sw - 1, x1 = 2.0f * 356 / sw - 1;
    float y0 = 2.0f * 100 / sh - 1, y1 = 2.0f * 356 / sh - 1;
    GLfloat quad[] = { x0, y0, 0, 0,  x1, y0, 1, 0,  x0, y1, 0, 1,  x1, y1, 1, 1 };
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 16, quad);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 16, quad + 2);
    glEnableVertexAttribArray(0);
    glEnableVertexAttribArray(1);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glViewport(0, 0, sw, sh);

    /* GPUCOMP_ORDER=late: like Orbital, put the screen buffer on the display
     * first, then render frames into it, each followed by DIRTYFB. */
    uint32_t late_fb = 0;
    if (show && getenv("GPUCOMP_ORDER") && strcmp(getenv("GPUCOMP_ORDER"), "late") == 0) {
        uint32_t h = 0;
        if (drmPrimeFDToHandle(disp, scr.fd, &h) || drmModeAddFB(disp, sw, sh, 24, 32, scr.pitch, h, &late_fb) ||
            drmModeSetCrtc(disp, crtc_id, late_fb, 0, 0, &conn_id, 1, &mode)) {
            printf("gpucomp: late scanout: %s\n", strerror(errno));
            return 1;
        }
        printf("gpucomp: late order: screen buffer on the display before rendering (fb %u)\n", late_fb);
    }
    double t0 = now_ms();
    int frames = 100;
    for (int i = 0; i < frames; i++) {
        /* GPUCOMP_BG=r,g,b (0-255): desktop colour, to tell test runs apart. */
        float bg[3] = { 0.25f, 0.25f, 0.25f };
        if (getenv("GPUCOMP_BG")) {
            int r = 64, g = 64, b = 64;
            sscanf(getenv("GPUCOMP_BG"), "%d,%d,%d", &r, &g, &b);
            bg[0] = r / 255.0f; bg[1] = g / 255.0f; bg[2] = b / 255.0f;
        }
        glClearColor(bg[0], bg[1], bg[2], 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        if (!m_clear_only)
            glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
        glFinish();
        if (late_fb) {
            if (getenv("GPUCOMP_CLFLUSH")) {
                for (size_t off = 0; off < (size_t)scr.pitch * sh; off += 64)
                    __builtin_ia32_clflush((char *)scr.px + off);
                __builtin_ia32_mfence();
            }
            drmModeClip clip = { 0, 0, (uint16_t)sw, (uint16_t)sh };
            drmModeDirtyFB(disp, late_fb, &clip, 1);
        }
    }
    double per = (now_ms() - t0) / frames;
    if (late_fb) {
        printf("gpucomp: late order: %d frames rendered and dirtied%s; holding\n", frames,
               getenv("GPUCOMP_CLFLUSH") ? " (with clflush)" : "");
        sleep(getenv("SHOW_SECS") ? atoi(getenv("SHOW_SECS")) : 5);
        drmModeRmFB(disp, late_fb);
        return 0;
    }
    printf("gpucomp: mode %s: %d frames done, glGetError %#x\n", modearg, frames, glGetError());
    if (m_tex_only) {
        uint32_t px[4] = { 0 };
        glReadPixels(120, sh - 1 - 110, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px);
        printf("gpucomp: tex mode readback %#010x\n", px[0]);
        printf("gpucomp: %s\n", "DONE");
        return 0;
    }

    /* Checks through the screen buffer's CPU mapping (GL row 0 is the
     * buffer's first row: no flip needed for an FBO). */
    uint32_t bg = scr.px[10 * sw + 10];
    uint32_t opaque = scr.px[(100 + 10) * sw + 100 + 20];   /* window (20, 10): opaque */
    uint32_t want = win.px[10 * 256 + 20];
    printf("gpucomp: %d composites of %ux%u, %.2f ms each\n", frames, sw, sh, per);
    {
        uint8_t rp[4] = { 0 };
        glReadPixels(100 + 20, 100 + 10, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, rp);
        GLint linked = 0;
        glGetProgramiv(prog, GL_LINK_STATUS, &linked);
        printf("gpucomp: GL reads the window pixel as r%02x g%02x b%02x a%02x (program linked %d)\n",
               rp[0], rp[1], rp[2], rp[3], linked);
    }
    printf("gpucomp: desktop pixel %#010x (grey 0xff404040), window pixel %#010x (the app wrote %#010x)\n", bg, opaque, want);
    int pass = (bg & 0xffffff) == 0x404040 && opaque == want;

    if (show && pass && getenv("GPUCOMP_CLFLUSH")) {
        /* Push the GPU's writes out of the shared cache to RAM, through this
         * process's mapping of the buffer's real pages: the display engine
         * reads RAM and does not snoop the cache. */
        for (size_t off = 0; off < (size_t)scr.pitch * sh; off += 64)
            __builtin_ia32_clflush((char *)scr.px + off);
        __builtin_ia32_mfence();
        printf("gpucomp: flushed the screen buffer from the CPU caches\n");
    }
    if (show && pass) {
        uint32_t h = 0, fb = 0;
        if (drmPrimeFDToHandle(disp, scr.fd, &h) || drmModeAddFB(disp, sw, sh, 24, 32, scr.pitch, h, &fb) ||
            drmModeSetCrtc(disp, crtc_id, fb, 0, 0, &conn_id, 1, &mode)) {
            printf("gpucomp: scanout: %s\n", strerror(errno));
            pass = 0;
        } else {
            printf("gpucomp: on screen (grey desktop, gradient window at 100,100)\n");
            sleep(getenv("SHOW_SECS") ? atoi(getenv("SHOW_SECS")) : 5);
            drmModeRmFB(disp, fb);
        }
    }
    printf("gpucomp: %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}
