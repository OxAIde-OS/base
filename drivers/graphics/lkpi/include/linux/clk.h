/* SPDX-License-Identifier: BSD-2-Clause */
/* Clock API for platform drivers; backed by the bpmp scheme (src/kern/tegra_shim.c). */
#ifndef _LKPI_REDOX_CLK_H_
#define _LKPI_REDOX_CLK_H_
#include <linux/types.h>
struct device;
struct clk;
struct clk *clk_get(struct device *dev, const char *id);
struct clk *devm_clk_get(struct device *dev, const char *id);
void clk_put(struct clk *clk);
int clk_prepare_enable(struct clk *clk);
void clk_disable_unprepare(struct clk *clk);
unsigned long clk_get_rate(struct clk *clk);
int clk_set_rate(struct clk *clk, unsigned long rate);
long clk_round_rate(struct clk *clk, unsigned long rate);
#endif
