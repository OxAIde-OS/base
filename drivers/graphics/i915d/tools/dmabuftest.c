/* dmabuftest (B0 of the dma-buf plan): two processes, the GPU buffer travels as
 * a dma-buf fd over a Unix socket (SCM_RIGHTS), nothing is copied by the CPU.
 *
 *   stage 1  GEM/PRIME only: A creates a buffer, writes it with the CPU, exports
 *            it, sends the fd; B imports it and reads it back.
 *   stage 2  EGL: A renders a known pattern with the GPU into a texture, exports
 *            the EGLImage with EGL_MESA_image_dma_buf_export, sends fd + layout;
 *            B imports it with EGL_EXT_image_dma_buf_import, samples it into its
 *            own FBO and reads the pixels back.
 *
 *   x86_64-unknown-redox-gcc -O2 -o dmabuftest dmabuftest.c -lEGL -lGLESv2
 * Env: DMABUFTEST_STAGE=1 stops after stage 1.
 *      DMABUFTEST_NOFINISH=1 implicit-sync experiment: A queues a long GPU job (thousands of
 *      full-target draws, the last one writes the pattern) and exports/sends the buffer
 *      WITHOUT glFinish (=2: with glFlush, so the job is submitted); B samples at once. Correct pixels = the consumer waited for the
 *      producer (implicit sync); wrong pixels = no implicit sync, an explicit fence is needed.
 */
#define _GNU_SOURCE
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
#include <sys/socket.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define W 64
#define H 64
#define IOWR(nr, size) (0xc0000000u | ((unsigned)(size) << 16) | ('d' << 8) | (nr))
#define DRM_COMMAND_BASE 0x40
struct drm_prime_handle { uint32_t handle, flags; int32_t fd; };
struct drm_i915_gem_create { uint64_t size; uint32_t handle, pad; };
struct drm_i915_gem_mmap_offset { uint32_t handle, pad; uint64_t offset, flags, extensions; };
#define PRIME_HANDLE_TO_FD IOWR(0x2d, sizeof(struct drm_prime_handle))
#define PRIME_FD_TO_HANDLE IOWR(0x2e, sizeof(struct drm_prime_handle))
#define I915_GEM_CREATE IOWR(DRM_COMMAND_BASE + 0x1b, sizeof(struct drm_i915_gem_create))
#define I915_GEM_MMAP_OFFSET IOWR(DRM_COMMAND_BASE + 0x24, sizeof(struct drm_i915_gem_mmap_offset))

static const char *who = "A";
#define SAY(...) do { printf("dmabuftest %s: ", who); printf(__VA_ARGS__); printf("\n"); fflush(stdout); } while (0)

/* One message: payload bytes plus up to one fd. */
static int send_fd(int sock, int fd, const void *buf, size_t len) {
    struct iovec iov = { (void *)buf, len };
    char ctl[CMSG_SPACE(sizeof(int))];
    memset(ctl, 0, sizeof ctl);
    struct msghdr m = { .msg_iov = &iov, .msg_iovlen = 1 };
    if (fd >= 0) {
        m.msg_control = ctl;
        m.msg_controllen = sizeof ctl;
        struct cmsghdr *c = CMSG_FIRSTHDR(&m);
        c->cmsg_level = SOL_SOCKET;
        c->cmsg_type = SCM_RIGHTS;
        c->cmsg_len = CMSG_LEN(sizeof(int));
        memcpy(CMSG_DATA(c), &fd, sizeof(int));
    }
    return sendmsg(sock, &m, 0) == (ssize_t)len ? 0 : -1;
}

static int recv_fd(int sock, int *fd, void *buf, size_t len) {
    struct iovec iov = { buf, len };
    char ctl[CMSG_SPACE(sizeof(int))];
    struct msghdr m = { .msg_iov = &iov, .msg_iovlen = 1, .msg_control = ctl, .msg_controllen = sizeof ctl };
    *fd = -1;
    ssize_t n = recvmsg(sock, &m, 0);
    if (n != (ssize_t)len) return -1;
    for (struct cmsghdr *c = CMSG_FIRSTHDR(&m); c; c = CMSG_NXTHDR(&m, c))
        if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_RIGHTS) memcpy(fd, CMSG_DATA(c), sizeof(int));
    return 0;
}

struct image_msg { int stage_ok; int fourcc, nplanes; EGLint stride, offset; uint64_t modifier; };

static EGLDisplay open_egl(EGLContext *ctxp) {
    PFNEGLGETPLATFORMDISPLAYEXTPROC getdpy = (PFNEGLGETPLATFORMDISPLAYEXTPROC)eglGetProcAddress("eglGetPlatformDisplayEXT");
    EGLDisplay dpy = getdpy ? getdpy(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, NULL) : EGL_NO_DISPLAY;
    EGLint ma, mi;
    if (dpy == EGL_NO_DISPLAY || !eglInitialize(dpy, &ma, &mi)) { SAY("eglInitialize failed %#x", eglGetError()); return EGL_NO_DISPLAY; }
    eglBindAPI(EGL_OPENGL_ES_API);
    EGLint ca[] = { EGL_CONTEXT_CLIENT_VERSION, 2, EGL_NONE };
    EGLContext ctx = eglCreateContext(dpy, EGL_NO_CONFIG_KHR, EGL_NO_CONTEXT, ca);
    if (ctx == EGL_NO_CONTEXT || !eglMakeCurrent(dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, ctx)) { SAY("context failed %#x", eglGetError()); return EGL_NO_DISPLAY; }
    SAY("GL_RENDERER %s", glGetString(GL_RENDERER));
    const char *ex = eglQueryString(dpy, EGL_EXTENSIONS);
    SAY("EGL ext dma_buf_import=%d import_modifiers=%d mesa_export=%d image_base=%d gl_texture_2D=%d",
        !!strstr(ex, "EGL_EXT_image_dma_buf_import"), !!strstr(ex, "EGL_EXT_image_dma_buf_import_modifiers"),
        !!strstr(ex, "EGL_MESA_image_dma_buf_export"), !!strstr(ex, "EGL_KHR_image_base"), !!strstr(ex, "EGL_KHR_gl_texture_2D_image"));
    *ctxp = ctx;
    return dpy;
}

static GLuint shader(GLenum t, const char *s) {
    GLuint h = glCreateShader(t);
    glShaderSource(h, 1, &s, NULL);
    glCompileShader(h);
    return h;
}

static GLuint program(const char *vs, const char *fs) {
    GLuint p = glCreateProgram();
    glAttachShader(p, shader(GL_VERTEX_SHADER, vs));
    glAttachShader(p, shader(GL_FRAGMENT_SHADER, fs));
    glBindAttribLocation(p, 0, "pos");
    glLinkProgram(p);
    return p;
}

static void draw_quad(GLuint prog) {
    static const GLfloat v[] = { -1, -1, 1, -1, -1, 1, 1, 1 };
    glUseProgram(prog);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, v);
    glEnableVertexAttribArray(0);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
}

/* The pattern A renders: red grows with x, green with y, blue 0x40, alpha 0xff. */
static const char *PAT_VS = "attribute vec2 pos; varying vec2 uv; void main(){ uv = pos*0.5+0.5; gl_Position = vec4(pos,0.,1.); }";
static const char *PAT_FS = "precision mediump float; varying vec2 uv; void main(){ gl_FragColor = vec4(uv.x, uv.y, 0.25, 1.0); }";
static const char *COPY_FS = "precision mediump float; varying vec2 uv; uniform sampler2D t; void main(){ gl_FragColor = texture2D(t, uv); }";

static int check_pattern(const uint8_t *px, const char *tag) {
    int bad = 0;
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            const uint8_t *p = px + (y * W + x) * 4;
            int er = (int)((x + 0.5f) / W * 255), eg = (int)((y + 0.5f) / H * 255);
            if (abs(p[0] - er) > 3 || abs(p[1] - eg) > 3 || abs(p[2] - 0x40) > 3 || p[3] != 0xff) {
                if (bad < 4) SAY("%s: pixel (%d,%d) = %02x %02x %02x %02x, expected ~%02x %02x 40 ff", tag, x, y, p[0], p[1], p[2], p[3], er, eg);
                bad++;
            }
        }
    return bad;
}

/* ---- stage 1 ---- */
static int stage1_a(int sock) {
    int fd = open("/dev/dri/renderD128", O_RDWR);
    if (fd < 0) { SAY("stage1: open render node: %s", strerror(errno)); return 1; }
    struct drm_i915_gem_create c = { .size = 4096 };
    if (ioctl(fd, I915_GEM_CREATE, &c)) { SAY("stage1: GEM_CREATE: %s", strerror(errno)); return 1; }
    struct drm_i915_gem_mmap_offset mo = { .handle = c.handle, .flags = 2 };
    if (ioctl(fd, I915_GEM_MMAP_OFFSET, &mo)) { SAY("stage1: MMAP_OFFSET: %s", strerror(errno)); return 1; }
    uint32_t *m = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, mo.offset);
    if (m == MAP_FAILED) { SAY("stage1: mmap: %s", strerror(errno)); return 1; }
    m[0] = 0x1badb002; m[1] = 0x5ca1ab1e;
    struct drm_prime_handle ph = { .handle = c.handle, .flags = O_CLOEXEC | O_RDWR };
    if (ioctl(fd, PRIME_HANDLE_TO_FD, &ph)) { SAY("stage1: PRIME_HANDLE_TO_FD: %s", strerror(errno)); return 1; }
    SAY("stage1: exported fd %d, sending over the socket", ph.fd);
    int tag = 1;
    if (send_fd(sock, ph.fd, &tag, sizeof tag)) { SAY("stage1: sendmsg(SCM_RIGHTS): %s", strerror(errno)); return 1; }
    int ack = 0;
    if (read(sock, &ack, sizeof ack) != sizeof ack || ack != 1) { SAY("stage1: B reported failure"); return 1; }
    SAY("stage1: B read the buffer through the received fd (CPU wrote %#x %#x)", m[0], m[1]);
    close(ph.fd);
    return 0;
}

static int stage1_b(int sock) {
    int fd = open("/dev/dri/renderD128", O_RDWR), dfd, tag, ack = 0;
    if (fd < 0) { SAY("stage1: open: %s", strerror(errno)); write(sock, &ack, sizeof ack); return 1; }
    if (recv_fd(sock, &dfd, &tag, sizeof tag) || dfd < 0) { SAY("stage1: recvmsg gave no fd: %s", strerror(errno)); write(sock, &ack, sizeof ack); return 1; }
    SAY("stage1: received fd %d", dfd);
    struct drm_prime_handle ph = { .fd = dfd };
    if (ioctl(fd, PRIME_FD_TO_HANDLE, &ph)) { SAY("stage1: PRIME_FD_TO_HANDLE: %s", strerror(errno)); write(sock, &ack, sizeof ack); return 1; }
    struct drm_i915_gem_mmap_offset mo = { .handle = ph.handle, .flags = 2 };
    uint32_t *m = ioctl(fd, I915_GEM_MMAP_OFFSET, &mo) ? MAP_FAILED : mmap(NULL, 4096, PROT_READ, MAP_SHARED, fd, mo.offset);
    if (m == MAP_FAILED) { SAY("stage1: map imported: %s", strerror(errno)); write(sock, &ack, sizeof ack); return 1; }
    SAY("stage1: imported handle %u reads %#x %#x", ph.handle, m[0], m[1]);
    ack = (m[0] == 0x1badb002 && m[1] == 0x5ca1ab1e);
    write(sock, &ack, sizeof ack);
    return !ack;
}

/* ---- stage 2 ---- */
static int stage2_a(int sock) {
    EGLContext ctx;
    EGLDisplay dpy = open_egl(&ctx);
    if (dpy == EGL_NO_DISPLAY) return 1;
    PFNEGLCREATEIMAGEKHRPROC create = (void *)eglGetProcAddress("eglCreateImageKHR");
    PFNEGLEXPORTDMABUFIMAGEQUERYMESAPROC query = (void *)eglGetProcAddress("eglExportDMABUFImageQueryMESA");
    PFNEGLEXPORTDMABUFIMAGEMESAPROC export = (void *)eglGetProcAddress("eglExportDMABUFImageMESA");
    if (!create || !query || !export) { SAY("stage2: missing entry points (create=%p query=%p export=%p)", (void *)create, (void *)query, (void *)export); return 1; }
    { int ready = 0; if (read(sock, &ready, sizeof ready) != sizeof ready || ready != 1) { SAY("stage2: B is not ready"); return 1; } }
    GLuint tex, fbo;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, W, H, 0, GL_RGBA, GL_UNSIGNED_BYTE, NULL);
    glGenFramebuffers(1, &fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) { SAY("stage2: FBO incomplete"); return 1; }
    glViewport(0, 0, W, H);
    int nofinish = getenv("DMABUFTEST_NOFINISH") != NULL;
    if (nofinish) {
        /* long job: dependent ALU loop per pixel, repeated; then the real pattern */
        static const char *HEAVY_FS = "precision highp float; varying vec2 uv; uniform float z;"
            "void main(){ float s = uv.x; for (int i = 0; i < 20000; i++) s = fract(s * 1.0001 + z + 0.0001); gl_FragColor = vec4(s * z, 1.0 - z, 1.0, 0.0); }";
        GLuint hp = program(PAT_VS, HEAVY_FS);
        glUseProgram(hp);
        glUniform1f(glGetUniformLocation(hp, "z"), 0.5f);
        for (int i = 0; i < 4000; i++) draw_quad(hp);
    }
    draw_quad(program(PAT_VS, PAT_FS));
    if (nofinish && atoi(getenv("DMABUFTEST_NOFINISH")) == 2) { glFlush(); SAY("stage2: NOFINISH=2: job submitted with glFlush only"); }
    else if (nofinish) SAY("stage2: NOFINISH: job queued, no glFlush/glFinish");
    else glFinish();
    EGLImageKHR img = create(dpy, ctx, EGL_GL_TEXTURE_2D_KHR, (EGLClientBuffer)(uintptr_t)tex, NULL);
    if (img == EGL_NO_IMAGE_KHR) { SAY("stage2: eglCreateImageKHR(GL_TEXTURE_2D) failed %#x", eglGetError()); return 1; }
    struct image_msg msg = { 0 };
    { struct timespec ts = { 0, 0 }; clock_gettime(CLOCK_MONOTONIC, &ts); SAY("stage2: submitting at t=%ld.%03ld", (long)ts.tv_sec, ts.tv_nsec / 1000000); }
    EGLint fourcc, nplanes; EGLuint64KHR mod;
    if (!query(dpy, img, &fourcc, &nplanes, &mod)) { SAY("stage2: ExportDMABUFImageQuery failed %#x", eglGetError()); return 1; }
    int fd = -1;
    if (!export(dpy, img, &fd, &msg.stride, &msg.offset)) { SAY("stage2: ExportDMABUFImage failed %#x", eglGetError()); return 1; }
    msg.fourcc = fourcc; msg.nplanes = nplanes; msg.modifier = mod; msg.stage_ok = 1;
    SAY("stage2: GPU rendered %dx%d, exported fd %d fourcc %#x planes %d modifier %#llx stride %d offset %d",
        W, H, fd, fourcc, nplanes, (unsigned long long)mod, msg.stride, msg.offset);
    if (send_fd(sock, fd, &msg, sizeof msg)) { SAY("stage2: sendmsg: %s", strerror(errno)); return 1; }
    int ack = 0;
    if (read(sock, &ack, sizeof ack) != sizeof ack || ack != 1) { SAY("stage2: B reported failure"); return 1; }
    return 0;
}

static int stage2_b(int sock) {
    int ack = 0, fd;
    struct image_msg msg;
    EGLContext ctx;
    EGLDisplay dpy = open_egl(&ctx);
    if (dpy == EGL_NO_DISPLAY) { write(sock, &ack, sizeof ack); return 1; }
    { int ready = 1; write(sock, &ready, sizeof ready); }
    if (recv_fd(sock, &fd, &msg, sizeof msg) || fd < 0 || !msg.stage_ok) { SAY("stage2: no fd/layout received"); write(sock, &ack, sizeof ack); return 1; }
    SAY("stage2: fd received, sampling at once");
    PFNEGLCREATEIMAGEKHRPROC create = (void *)eglGetProcAddress("eglCreateImageKHR");
    PFNGLEGLIMAGETARGETTEXTURE2DOESPROC target = (void *)eglGetProcAddress("glEGLImageTargetTexture2DOES");
    if (!create || !target) { SAY("stage2: missing create/target entry points"); write(sock, &ack, sizeof ack); return 1; }
    EGLint attr[] = {
        EGL_WIDTH, W, EGL_HEIGHT, H, EGL_LINUX_DRM_FOURCC_EXT, msg.fourcc,
        EGL_DMA_BUF_PLANE0_FD_EXT, fd, EGL_DMA_BUF_PLANE0_OFFSET_EXT, msg.offset, EGL_DMA_BUF_PLANE0_PITCH_EXT, msg.stride,
        EGL_DMA_BUF_PLANE0_MODIFIER_LO_EXT, (EGLint)(msg.modifier & 0xffffffff), EGL_DMA_BUF_PLANE0_MODIFIER_HI_EXT, (EGLint)(msg.modifier >> 32),
        EGL_NONE };
    EGLImageKHR img = create(dpy, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT, NULL, attr);
    if (img == EGL_NO_IMAGE_KHR) { SAY("stage2: eglCreateImageKHR(LINUX_DMA_BUF) failed %#x", eglGetError()); write(sock, &ack, sizeof ack); return 1; }
    GLuint src, dst, fbo;
    glGenTextures(1, &src);
    glBindTexture(GL_TEXTURE_2D, src);
    target(GL_TEXTURE_2D, (GLeglImageOES)img);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glGenTextures(1, &dst);
    glBindTexture(GL_TEXTURE_2D, dst);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, W, H, 0, GL_RGBA, GL_UNSIGNED_BYTE, NULL);
    glGenFramebuffers(1, &fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, dst, 0);
    glViewport(0, 0, W, H);
    GLuint p = program(PAT_VS, COPY_FS);
    glUseProgram(p);
    glBindTexture(GL_TEXTURE_2D, src);
    glUniform1i(glGetUniformLocation(p, "t"), 0);
    draw_quad(p);
    uint8_t px[W * H * 4];
    glReadPixels(0, 0, W, H, GL_RGBA, GL_UNSIGNED_BYTE, px);
    GLenum err = glGetError();
    int bad = check_pattern(px, "B");
    SAY("stage2: sampled the imported dma-buf, GL error %#x, %d of %d pixels wrong", err, bad, W * H);
    ack = (bad == 0 && err == 0);
    write(sock, &ack, sizeof ack);
    return !ack;
}

int main(void) {
    int stage_max = getenv("DMABUFTEST_STAGE") ? atoi(getenv("DMABUFTEST_STAGE")) : 2;
    int rc = 0;
    for (int stage = 1; stage <= stage_max; stage++) {
        int sv[2];
        if (socketpair(AF_UNIX, SOCK_STREAM, 0, sv)) { SAY("socketpair: %s", strerror(errno)); return 1; }
        pid_t pid = fork();
        if (pid == 0) {
            who = "B";
            close(sv[0]);
            _exit(stage == 1 ? stage1_b(sv[1]) : stage2_b(sv[1]));
        }
        close(sv[1]);
        int a = stage == 1 ? stage1_a(sv[0]) : stage2_a(sv[0]);
        int st = 0;
        waitpid(pid, &st, 0);
        int b = !(WIFEXITED(st) && WEXITSTATUS(st) == 0);
        printf("dmabuftest: stage %d %s (A %s, B %s)\n", stage, (a || b) ? "FAIL" : "PASS", a ? "failed" : "ok", b ? "failed" : "ok");
        if (a || b) { rc = 1; break; }
    }
    printf("dmabuftest: %s\n", rc ? "FAIL" : "PASS");
    return rc;
}
