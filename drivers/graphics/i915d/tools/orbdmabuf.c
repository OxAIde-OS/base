/* orbdmabuf (B2 test client): an Orbital window whose contents are GPU dma-bufs.
 * Renders an animated pattern with Mesa/EGL (surfaceless) into 3 exported buffers, attaches
 * them to the window ("X,B" + sendfd), presents the newest ("X,P"), prints the frame rate.
 *   x86_64-unknown-redox-gcc -O2 -o orbdmabuf orbdmabuf.c -lorbital -lEGL -lGLESv2
 * Env: ORBDMABUF_FRAMES=n (default 600), ORBDMABUF_FINISH=0 to skip glFinish before the present
 *      (only safe where the GPU syncs implicitly; crocus/HSW does not), ORBDMABUF_FPS=n frame cap
 *      (default 60, 0 = uncapped), ORBDMABUF_W/H window size, ORBDMABUF_X/Y position (default centred).
 */
#define _GNU_SOURCE
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES2/gl2.h>
#include <GLES2/gl2ext.h>
#include <orbital.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define SLOTS 3
#define X_SENDFD_FLAGS ((1UL << 9) | (1UL << 11) | (1UL << 13)) /* WRITE | FD | FD_CLONE */
extern long redox_sys_call_v0(unsigned long fd, void *payload, unsigned long len, unsigned long flags, const unsigned long *meta, unsigned long meta_len);

static double now_ms(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e3 + t.tv_nsec / 1e6; }

static int send_dmabuf(int winfd, int slot, int dfd, int w, int h, int fourcc, int stride, int offset, unsigned long long mod) {
    char cmd[200];
    int n = snprintf(cmd, sizeof cmd, "X,B,%d,%d,%d,%u,%d,%d,%llu", slot, w, h, (unsigned)fourcc, stride, offset, mod);
    if (write(winfd, cmd, n) != n) { perror("orbdmabuf: X,B write"); return -1; }
    unsigned long fdv = (unsigned long)dfd;
    unsigned long meta[1] = { 0 };
    long r = redox_sys_call_v0(winfd, &fdv, sizeof fdv, X_SENDFD_FLAGS, meta, 0);
    if (r < 0) { printf("orbdmabuf: sendfd failed: %ld\n", r); return -1; }
    return 0;
}

static GLuint prog;
static GLint u_t;

int main(void) {
    int W = getenv("ORBDMABUF_W") ? atoi(getenv("ORBDMABUF_W")) : 640, H = getenv("ORBDMABUF_H") ? atoi(getenv("ORBDMABUF_H")) : 480;
    int frames = getenv("ORBDMABUF_FRAMES") ? atoi(getenv("ORBDMABUF_FRAMES")) : 600;
    int finish = !(getenv("ORBDMABUF_FINISH") && !strcmp(getenv("ORBDMABUF_FINISH"), "0"));
    int fps = getenv("ORBDMABUF_FPS") ? atoi(getenv("ORBDMABUF_FPS")) : 60;
    int X = getenv("ORBDMABUF_X") ? atoi(getenv("ORBDMABUF_X")) : ((int)orb_display_width() - W) / 2;
    int Y = getenv("ORBDMABUF_Y") ? atoi(getenv("ORBDMABUF_Y")) : ((int)orb_display_height() - H) / 2;
    void *win = orb_window_new_flags(X, Y, W, H, "orbdmabuf", ORB_WINDOW_ASYNC);
    if (!win) { printf("orbdmabuf: no window\n"); return 1; }
    int winfd = orb_window_fd(win);

    PFNEGLGETPLATFORMDISPLAYEXTPROC getdpy = (void *)eglGetProcAddress("eglGetPlatformDisplayEXT");
    EGLDisplay dpy = getdpy(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, NULL);
    EGLint ma, mi;
    if (!eglInitialize(dpy, &ma, &mi)) { printf("orbdmabuf: eglInitialize %#x\n", eglGetError()); return 1; }
    eglBindAPI(EGL_OPENGL_ES_API);
    EGLint ca[] = { EGL_CONTEXT_CLIENT_VERSION, 2, EGL_NONE };
    EGLContext ctx = eglCreateContext(dpy, EGL_NO_CONFIG_KHR, EGL_NO_CONTEXT, ca);
    if (!eglMakeCurrent(dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, ctx)) { printf("orbdmabuf: context %#x\n", eglGetError()); return 1; }
    printf("orbdmabuf: %s, %dx%d, finish=%d fps cap=%d\n", glGetString(GL_RENDERER), W, H, finish, fps);

    PFNEGLCREATEIMAGEKHRPROC create = (void *)eglGetProcAddress("eglCreateImageKHR");
    PFNEGLEXPORTDMABUFIMAGEQUERYMESAPROC query = (void *)eglGetProcAddress("eglExportDMABUFImageQueryMESA");
    PFNEGLEXPORTDMABUFIMAGEMESAPROC export = (void *)eglGetProcAddress("eglExportDMABUFImageMESA");
    GLuint tex[SLOTS], fbo[SLOTS];
    glGenTextures(SLOTS, tex);
    glGenFramebuffers(SLOTS, fbo);
    for (int i = 0; i < SLOTS; i++) {
        glBindTexture(GL_TEXTURE_2D, tex[i]);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, W, H, 0, GL_RGBA, GL_UNSIGNED_BYTE, NULL);
        glBindFramebuffer(GL_FRAMEBUFFER, fbo[i]);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex[i], 0);
        EGLImageKHR img = create(dpy, ctx, EGL_GL_TEXTURE_2D_KHR, (EGLClientBuffer)(uintptr_t)tex[i], NULL);
        EGLint fourcc, np; EGLuint64KHR mod; EGLint stride, off; int fd = -1;
        if (img == EGL_NO_IMAGE_KHR || !query(dpy, img, &fourcc, &np, &mod) || !export(dpy, img, &fd, &stride, &off)) {
            printf("orbdmabuf: export of slot %d failed %#x\n", i, eglGetError()); return 1;
        }
        if (send_dmabuf(winfd, i, fd, W, H, fourcc, stride, off, mod)) { printf("orbdmabuf: Orbital refused the dma-buf (old Orbital or no GPU compositor): a client would fall back to the CPU path\n"); return 2; }
        close(fd);
        printf("orbdmabuf: slot %d attached (fourcc %#x modifier %#llx stride %d)\n", i, fourcc, (unsigned long long)mod, stride);
    }
    const char *vs = "attribute vec2 pos; varying vec2 uv; void main(){ uv = pos*0.5+0.5; gl_Position = vec4(pos.x,-pos.y,0.,1.); }"; /* y flipped: the window path shows memory row 0 first */
    const char *fs = "precision mediump float; varying vec2 uv; uniform float t; void main(){ float bar = step(abs(uv.x - fract(t)), 0.02);"
                     "vec4 c = vec4(uv.x*(1.0-bar), uv.y*(1.0-bar), 0.3+0.7*bar, 1.0);"
                     "if (uv.x > 0.92 && uv.y > 0.92) c = vec4(1.0, 0.0, 0.0, 1.0); /* pure red: top-right */\n"
                     "if (uv.x > 0.92 && uv.y < 0.08) c = vec4(0.0, 0.0, 1.0, 1.0); /* pure blue: bottom-right */\n"
                     "if (uv.x < 0.08 && uv.y > 0.92) c = vec4(1.0, 1.0, 1.0, 1.0); /* white: top-left */\n"
                     "gl_FragColor = c; }";
    prog = glCreateProgram();
    GLuint v = glCreateShader(GL_VERTEX_SHADER), f = glCreateShader(GL_FRAGMENT_SHADER);
    glShaderSource(v, 1, &vs, NULL); glCompileShader(v); glShaderSource(f, 1, &fs, NULL); glCompileShader(f);
    glAttachShader(prog, v); glAttachShader(prog, f); glBindAttribLocation(prog, 0, "pos"); glLinkProgram(prog);
    u_t = glGetUniformLocation(prog, "t");
    static const GLfloat quad[] = { -1, -1, 1, -1, -1, 1, 1, 1 };
    double t0 = now_ms(), tlast = t0, tframe = t0;
    int n = 0, nlast = 0;
    for (int frame = 0; frame < frames; frame++) {
        int slot = frame % SLOTS;
        glBindFramebuffer(GL_FRAMEBUFFER, fbo[slot]);
        glViewport(0, 0, W, H);
        glUseProgram(prog);
        glUniform1f(u_t, (float)frame / 120.0f);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, quad);
        glEnableVertexAttribArray(0);
        glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
        if (finish) glFinish(); else glFlush();
        char cmd[32];
        int len = snprintf(cmd, sizeof cmd, "X,P,%d,0", slot);
        if (write(winfd, cmd, len) != len) { perror("orbdmabuf: X,P"); return 1; }
        n++;
        double now = now_ms();
        if (now - tlast >= 1000) { printf("orbdmabuf: %.1f fps\n", (n - nlast) * 1000.0 / (now - tlast)); tlast = now; nlast = n; }
        if (fps > 0) { double next = tframe + 1000.0 / fps; double d = next - now_ms(); if (d > 0) usleep((useconds_t)(d * 1000)); tframe = next; }
    }
    printf("orbdmabuf: done, %d frames, %.1f fps average\n", n, n * 1000.0 / (now_ms() - t0));
    orb_window_destroy(win);
    return 0;
}
