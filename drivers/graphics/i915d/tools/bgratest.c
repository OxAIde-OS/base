/* bgratest: can GLES take window pixels (0xAARRGGBB, i.e. BGRA in memory)
 * with glTexImage2D(GL_BGRA_EXT), as Orbital's GPU compositor uploads them?
 * Uploads a texture, draws it into an FBO, reads a pixel back.
 *   x86_64-unknown-redox-gcc -O2 -o bgratest bgratest.c -lEGL -lGLESv2
 */
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl3.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define GL_BGRA_EXT 0x80E1
#define GL_BGRA8_EXT 0x93A1

int main(int argc, char **argv) {
    int version = argc > 1 && strcmp(argv[1], "2") == 0 ? 2 : 3;
    PFNEGLGETPLATFORMDISPLAYEXTPROC getdpy = (void *)eglGetProcAddress("eglGetPlatformDisplayEXT");
    EGLDisplay dpy = getdpy(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, NULL);
    eglInitialize(dpy, NULL, NULL);
    eglBindAPI(EGL_OPENGL_ES_API);
    EGLint ca[] = { EGL_CONTEXT_MAJOR_VERSION, version, EGL_NONE };
    EGLContext ctx = eglCreateContext(dpy, EGL_NO_CONFIG_KHR, EGL_NO_CONTEXT, ca);
    eglMakeCurrent(dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, ctx);
    const char *ext = (const char *)glGetString(GL_EXTENSIONS);
    printf("bgratest: GLES %d, %s; EXT_texture_format_BGRA8888 %s\n", version, glGetString(GL_RENDERER),
           ext && strstr(ext, "GL_EXT_texture_format_BGRA8888") ? "yes" : "NO");
    uint32_t px[16];
    for (int i = 0; i < 16; i++) px[i] = 0xff336699; /* A=ff R=33 G=66 B=99 */
    GLuint tex;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    while (glGetError()) {}
    glTexImage2D(GL_TEXTURE_2D, 0, GL_BGRA_EXT, 4, 4, 0, GL_BGRA_EXT, GL_UNSIGNED_BYTE, px);
    GLenum e1 = glGetError();
    printf("bgratest: glTexImage2D(internal GL_BGRA_EXT): error %#x\n", e1);
    if (e1) {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_BGRA8_EXT, 4, 4, 0, GL_BGRA_EXT, GL_UNSIGNED_BYTE, px);
        printf("bgratest: glTexImage2D(internal GL_BGRA8_EXT): error %#x\n", glGetError());
    }
    /* Read it back through an FBO with the texture attached. */
    GLuint fbo;
    glGenFramebuffers(1, &fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
    GLenum st = glCheckFramebufferStatus(GL_FRAMEBUFFER);
    uint8_t rgba[4] = { 0 };
    glReadPixels(1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
    printf("bgratest: fbo status %#x, texel read as r%02x g%02x b%02x a%02x (want r33 g66 b99 aff), error %#x\n",
           st, rgba[0], rgba[1], rgba[2], rgba[3], glGetError());
    return 0;
}
