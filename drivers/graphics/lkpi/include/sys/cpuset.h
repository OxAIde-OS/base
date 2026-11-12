/* SPDX-License-Identifier: MIT */
/* cpuset(9) subset: the set type from FreeBSD's _cpuset.h, ops on bitset(9). */
#ifndef _REDOX_SYS_CPUSET_H_
#define _REDOX_SYS_CPUSET_H_

#include <redox/kern.h>
#include <sys/_cpuset.h>
#include <sys/bitset.h>

#define CPU_CLR(n, p)       __BIT_CLR(CPU_SETSIZE, n, p)
#define CPU_COPY(f, t)      __BIT_COPY(CPU_SETSIZE, f, t)
#define CPU_ISSET(n, p)     __BIT_ISSET(CPU_SETSIZE, n, p)
#define CPU_SET(n, p)       __BIT_SET(CPU_SETSIZE, n, p)
#define CPU_ZERO(p)         __BIT_ZERO(CPU_SETSIZE, p)
#define CPU_FILL(p)         __BIT_FILL(CPU_SETSIZE, p)
#define CPU_EMPTY(p)        __BIT_EMPTY(CPU_SETSIZE, p)
#define CPU_COUNT(p)        ((int)__BIT_COUNT(CPU_SETSIZE, p))

/* cpuset(2) levels/which used by LinuxKPI's irq affinity calls. */
#define CPU_LEVEL_ROOT   1
#define CPU_LEVEL_CPUSET 2
#define CPU_LEVEL_WHICH  3
#define CPU_WHICH_TID    1
#define CPU_WHICH_PID    2
#define CPU_WHICH_CPUSET 3
#define CPU_WHICH_IRQ    4
extern cpuset_t *cpuset_root;
extern cpuset_t all_cpus;
int intr_setaffinity(int irq, int mode, const void *mask);

#endif
