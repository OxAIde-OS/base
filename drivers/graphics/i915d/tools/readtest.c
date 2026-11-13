/* readtest: time reading files with read() (1 MiB chunks), to compare with
 * dltest's dlopen time for the same files.
 *   x86_64-unknown-redox-gcc -O2 -o readtest readtest.c
 */
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>

static double now_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1e3 + t.tv_nsec / 1e6;
}

int main(int argc, char **argv) {
    static char buf[1 << 20];
    for (int i = 1; i < argc; i++) {
        double t0 = now_ms();
        int fd = open(argv[i], O_RDONLY);
        if (fd < 0) { perror(argv[i]); continue; }
        long total = 0, n;
        while ((n = read(fd, buf, sizeof buf)) > 0) total += n;
        close(fd);
        double ms = now_ms() - t0;
        printf("readtest: %s: %ld MiB in %.0f ms (%.0f MiB/s)\n", argv[i], total >> 20, ms, (total >> 20) / (ms / 1e3));
    }
    return 0;
}
