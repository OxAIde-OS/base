/* SPDX-License-Identifier: MIT */
/*
 * <sys/sysent.h>: per-process ABI. Redox has only native processes, so
 * SV_ABI_LINUX is left undefined and drm_prime's Linux-ABI branch drops out.
 */
#ifndef _REDOX_SYS_SYSENT_H_
#define _REDOX_SYS_SYSENT_H_
#include <redox/base.h>
#define SV_ABI_FREEBSD 9
#define SV_CURPROC_ABI() SV_ABI_FREEBSD
#endif
