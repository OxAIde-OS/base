/* dltest: how long loading a DRI driver takes, without initialising it.
 *   x86_64-unknown-redox-gcc -O2 -o dltest dltest.c -ldl
 */
#include <dlfcn.h>
#include <stdio.h>
#include <time.h>

static double now_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1e3 + t.tv_nsec / 1e6;
}

int main(int argc, char **argv) {
    for (int i = 1; i < argc; i++) {
        double t0 = now_ms();
        void *h = dlopen(argv[i], RTLD_NOW | RTLD_LOCAL);
        printf("dltest: %s: %s in %.0f ms\n", argv[i], h ? "loaded" : dlerror(), now_ms() - t0);
    }
    return 0;
}
