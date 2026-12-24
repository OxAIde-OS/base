/* SPDX-License-Identifier: BSD-2-Clause */
#ifndef _LKPI_REDOX_RESET_H_
#define _LKPI_REDOX_RESET_H_
struct device;
struct reset_control;
struct reset_control *devm_reset_control_get(struct device *dev, const char *id);
struct reset_control *reset_control_get(struct device *dev, const char *id);
void reset_control_put(struct reset_control *rst);
int reset_control_assert(struct reset_control *rst);
int reset_control_deassert(struct reset_control *rst);
#endif
