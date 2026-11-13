/* egltest: offscreen OpenGL ES 2 on a render node through Mesa's EGL
 * surfaceless platform. Prints the renderer, clears an FBO, draws a
 * triangle and reads pixels back.
 *   x86_64-unknown-redox-gcc -O2 -o egltest egltest.c -lEGL -lGLESv2
 * EGL_PLATFORM=surfaceless is implied; MESA_LOADER_DRIVER_OVERRIDE and
 * LIBGL_ALWAYS_SOFTWARE work as usual.
 */
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES2/gl2.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#define W 64
#define H 64

static GLuint shader(GLenum type, const char *src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, NULL);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[512];
        glGetShaderInfoLog(s, sizeof log, NULL, log);
        printf("egltest: shader: %s\n", log);
    }
    return s;
}

static double now_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1e3 + t.tv_nsec / 1e6;
}

int main(void) {
    double t0 = now_ms();
    PFNEGLGETPLATFORMDISPLAYEXTPROC getdpy =
        (PFNEGLGETPLATFORMDISPLAYEXTPROC)eglGetProcAddress("eglGetPlatformDisplayEXT");
    if (!getdpy) { printf("egltest: no eglGetPlatformDisplayEXT\n"); return 1; }
    EGLDisplay dpy = getdpy(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, NULL);
    double t_dpy = now_ms();
    EGLint major, minor;
    if (dpy == EGL_NO_DISPLAY || !eglInitialize(dpy, &major, &minor)) {
        printf("egltest: eglInitialize failed: %#x\n", eglGetError());
        return 1;
    }
    double t_init = now_ms();
    printf("egltest: EGL %d.%d, %s\n", major, minor, eglQueryString(dpy, EGL_VENDOR));
    eglBindAPI(EGL_OPENGL_ES_API);
    EGLint cattr[] = { EGL_CONTEXT_CLIENT_VERSION, 2, EGL_NONE };
    EGLContext ctx = eglCreateContext(dpy, EGL_NO_CONFIG_KHR, EGL_NO_CONTEXT, cattr);
    if (ctx == EGL_NO_CONTEXT || !eglMakeCurrent(dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, ctx)) {
        printf("egltest: context failed: %#x\n", eglGetError());
        return 1;
    }
    printf("egltest: GL_RENDERER %s\negltest: GL_VERSION %s\n", glGetString(GL_RENDERER), glGetString(GL_VERSION));
    double t1 = now_ms();
    printf("egltest: startup: get display %.0f ms, eglInitialize %.0f ms, context + current %.0f ms\n",
           t_dpy - t0, t_init - t_dpy, t1 - t_init);

    GLuint fbo, rb;
    glGenFramebuffers(1, &fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glGenRenderbuffers(1, &rb);
    glBindRenderbuffer(GL_RENDERBUFFER, rb);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA4, W, H);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rb);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        printf("egltest: FBO incomplete\n");
        return 1;
    }
    glViewport(0, 0, W, H);
    glClearColor(0.0f, 0.0f, 1.0f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);

    GLuint prog = glCreateProgram();
    glAttachShader(prog, shader(GL_VERTEX_SHADER,
        "attribute vec2 p; void main() { gl_Position = vec4(p, 0.0, 1.0); }"));
    glAttachShader(prog, shader(GL_FRAGMENT_SHADER,
        "precision mediump float; void main() { gl_FragColor = vec4(1.0, 0.0, 0.0, 1.0); }"));
    glBindAttribLocation(prog, 0, "p");
    glLinkProgram(prog);
    glUseProgram(prog);
    static const GLfloat tri[] = { -0.5f, -0.5f, 0.5f, -0.5f, 0.0f, 0.5f };
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, tri);
    glEnableVertexAttribArray(0);
    glDrawArrays(GL_TRIANGLES, 0, 3);

    unsigned char px[W * H * 4];
    memset(px, 0x55, sizeof px);
    glReadPixels(0, 0, W, H, GL_RGBA, GL_UNSIGNED_BYTE, px);
    GLenum err = glGetError();
    double t2 = now_ms();
    const unsigned char *c = px + 4 * (H / 2 * W + W / 2), *k = px;
    printf("egltest: centre %02x%02x%02x%02x, corner %02x%02x%02x%02x, glGetError %#x\n",
           c[0], c[1], c[2], c[3], k[0], k[1], k[2], k[3], err);
    printf("egltest: init %.0f ms, draw+readback %.1f ms\n", t1 - t0, t2 - t1);
    int pass = c[0] == 0xff && c[2] == 0 && k[0] == 0 && k[2] == 0xff && err == GL_NO_ERROR;
    printf("egltest: %s\n", pass ? "PASS (red triangle on blue)" : "FAIL");
    eglTerminate(dpy);
    return pass ? 0 : 1;
}
