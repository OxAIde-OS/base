/* SPDX-License-Identifier: MIT */
/*
 * <sys/resourcevar.h>: process resource limits. The Redox backend has no
 * per-process limits for the client, so lim_cur_proc reports "unlimited".
 */
#ifndef _REDOX_SYS_RESOURCEVAR_H_
#define _REDOX_SYS_RESOURCEVAR_H_
#include <redox/base.h>
#ifndef RLIMIT_VMEM
#define RLIMIT_DATA 2
#define RLIMIT_STACK 3
#define RLIMIT_AS 10
#define RLIMIT_VMEM RLIMIT_AS
#endif
#ifndef RLIM_INFINITY
#define RLIM_INFINITY ((uint64_t)(((uint64_t)1 << 63) - 1))
#endif
struct proc;
static inline uint64_t lim_cur_proc(struct proc *p, int which)
{
	(void)p; (void)which;
	return RLIM_INFINITY;
}
#endif
