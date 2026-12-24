/* SPDX-License-Identifier: BSD-2-Clause */
#ifndef _LKPI_REDOX_DEVFREQ_H_
#define _LKPI_REDOX_DEVFREQ_H_
struct devfreq;
static inline int devfreq_suspend_device(struct devfreq *d) { return 0; }
static inline int devfreq_resume_device(struct devfreq *d) { return 0; }
#endif
