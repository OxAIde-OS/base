/* eglwin: a normal EGL window surface on an Orbital window (what Servo/surfman and any EGL app
 * do) - exercises Mesa's Orbital window path, which hands its buffers to Orbital as dma-bufs
 * (B2) or falls back to the CPU copy. Draws the same test card as orbdmabuf (top-left white,
 * top-right red, bottom-right blue; right side up) and prints the frame rate.
 *   x86_64-unknown-redox-gcc -O2 -o eglwin eglwin.c -lorbital -lEGL -lGLESv2
 * Env: EGLWIN_FRAMES (600), EGLWIN_W/H (640x480), EGLWIN_X/Y (centred), EGLWIN_FPS cap (60, 0 = none),
 *      EGL_REDOX_DMABUF=0 forces the old CPU copy path for comparison.
 */
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES2/gl2.h>
#include <orbital.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>

static double now_ms(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e3 + t.tv_nsec / 1e6; }
static int geti(const char *n, int d) { return getenv(n) ? atoi(getenv(n)) : d; }

int main(void) {
    int W = geti("EGLWIN_W", 640), H = geti("EGLWIN_H", 480), frames = geti("EGLWIN_FRAMES", 600), fps = geti("EGLWIN_FPS", 60);
    int X = geti("EGLWIN_X", ((int)orb_display_width() - W) / 2), Y = geti("EGLWIN_Y", ((int)orb_display_height() - H) / 2);
    void *win = orb_window_new_flags(X, Y, W, H, "eglwin", ORB_WINDOW_ASYNC);
    if (!win) { printf("eglwin: no window\n"); return 1; }
    PFNEGLGETPLATFORMDISPLAYEXTPROC getdpy = (void *)eglGetProcAddress("eglGetPlatformDisplayEXT");
    EGLDisplay dpy = getdpy(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, NULL);
    EGLint ma, mi;
    if (!eglInitialize(dpy, &ma, &mi)) { printf("eglwin: eglInitialize %#x\n", eglGetError()); return 1; }
    eglBindAPI(EGL_OPENGL_ES_API);
    EGLint ca[] = { EGL_SURFACE_TYPE, EGL_WINDOW_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_ES2_BIT,
                    EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, geti("EGLWIN_ALPHA", 8), EGL_NONE };
    EGLConfig cfg; EGLint n = 0;
    if (!eglChooseConfig(dpy, ca, &cfg, 1, &n) || n < 1) { printf("eglwin: no window config %#x\n", eglGetError()); return 1; }
    { EGLint r, g, b, a; eglGetConfigAttrib(dpy, cfg, EGL_RED_SIZE, &r); eglGetConfigAttrib(dpy, cfg, EGL_GREEN_SIZE, &g); eglGetConfigAttrib(dpy, cfg, EGL_BLUE_SIZE, &b); eglGetConfigAttrib(dpy, cfg, EGL_ALPHA_SIZE, &a); printf("eglwin: config R%d G%d B%d A%d\n", r, g, b, a); }
    EGLSurface surf = eglCreateWindowSurface(dpy, cfg, (EGLNativeWindowType)(intptr_t)orb_window_fd(win), NULL);
    if (surf == EGL_NO_SURFACE) { printf("eglwin: eglCreateWindowSurface %#x\n", eglGetError()); return 1; }
    EGLint xa[] = { EGL_CONTEXT_CLIENT_VERSION, 2, EGL_NONE };
    EGLContext ctx = eglCreateContext(dpy, cfg, EGL_NO_CONTEXT, xa);
    if (!eglMakeCurrent(dpy, surf, surf, ctx)) { printf("eglwin: eglMakeCurrent %#x\n", eglGetError()); return 1; }
    printf("eglwin: %s, %dx%d at %d,%d\n", glGetString(GL_RENDERER), W, H, X, Y);
    const char *vs = "attribute vec2 pos; varying vec2 uv; void main(){ uv = pos*0.5+0.5; gl_Position = vec4(pos,0.,1.); }";
    const char *fs = "precision mediump float; varying vec2 uv; uniform float t; void main(){ float bar = step(abs(uv.x - fract(t)), 0.02);"
                     "vec4 c = vec4(uv.x*(1.0-bar), uv.y*(1.0-bar), 0.3+0.7*bar, 1.0);"
                     "if (uv.x > 0.92 && uv.y > 0.92) c = vec4(1.0, 0.0, 0.0, 1.0);\n"
                     "if (uv.x > 0.92 && uv.y < 0.08) c = vec4(0.0, 0.0, 1.0, 1.0);\n"
                     "if (uv.x < 0.08 && uv.y > 0.92) c = vec4(1.0, 1.0, 1.0, 1.0);\n"
                     "gl_FragColor = c; }";
    GLuint p = glCreateProgram(), v = glCreateShader(GL_VERTEX_SHADER), f = glCreateShader(GL_FRAGMENT_SHADER);
    glShaderSource(v, 1, &vs, NULL); glCompileShader(v); glShaderSource(f, 1, &fs, NULL); glCompileShader(f);
    glAttachShader(p, v); glAttachShader(p, f); glBindAttribLocation(p, 0, "pos"); glLinkProgram(p);
    GLint ut = glGetUniformLocation(p, "t");
    static const GLfloat quad[] = { -1, -1, 1, -1, -1, 1, 1, 1 };
    double t0 = now_ms(), tlast = t0, tframe = t0; int nl = 0;
    for (int i = 0; i < frames; i++) {
        glViewport(0, 0, W, H);
        glUseProgram(p); glUniform1f(ut, i / 120.0f);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, quad); glEnableVertexAttribArray(0);
        glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
        if (i == 2) { /* what the GPU really wrote: bottom-right (blue) and top-right (red) corners */
            GLubyte px[4];
            glReadPixels(W - 10, 10, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px); printf("eglwin: bottom-right px %u %u %u %u (want 0 0 255 255)\n", px[0], px[1], px[2], px[3]);
            glReadPixels(W - 10, H - 10, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px); printf("eglwin: top-right px %u %u %u %u (want 255 0 0 255)\n", px[0], px[1], px[2], px[3]);
        }
        eglSwapBuffers(dpy, surf);
        double now = now_ms();
        if (now - tlast >= 1000) { printf("eglwin: %.1f fps\n", (i + 1 - nl) * 1000.0 / (now - tlast)); tlast = now; nl = i + 1; }
        if (fps > 0) { double next = tframe + 1000.0 / fps, d = next - now_ms(); if (d > 0) usleep((useconds_t)(d * 1000)); tframe = next; }
    }
    printf("eglwin: done, %d frames, %.1f fps average\n", frames, frames * 1000.0 / (now_ms() - t0));
    return 0;
}
