/* SPDX-License-Identifier: BSD-2-Clause */
#ifndef _LKPI_REDOX_PM_OPP_H_
#define _LKPI_REDOX_PM_OPP_H_
struct device;
int dev_pm_opp_add(struct device *dev, unsigned long freq, unsigned long u_volt);
#endif
