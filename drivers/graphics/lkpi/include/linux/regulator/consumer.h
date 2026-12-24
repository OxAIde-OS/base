/* SPDX-License-Identifier: BSD-2-Clause */
#ifndef _LKPI_REDOX_REGULATOR_H_
#define _LKPI_REDOX_REGULATOR_H_
struct device;
struct regulator;
struct regulator *regulator_get(struct device *dev, const char *id);
void regulator_put(struct regulator *r);
int regulator_enable(struct regulator *r);
int regulator_disable(struct regulator *r);
int regulator_get_voltage(struct regulator *r);
int regulator_set_voltage(struct regulator *r, int min_uV, int max_uV);
#endif
