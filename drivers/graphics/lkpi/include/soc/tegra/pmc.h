/* SPDX-License-Identifier: BSD-2-Clause */
#ifndef _LKPI_REDOX_TEGRA_PMC_H_
#define _LKPI_REDOX_TEGRA_PMC_H_
struct device;
struct tegra_pmc;
#define TEGRA_POWERGATE_3D 1
struct tegra_pmc *devm_tegra_pmc_get(struct device *dev);
int tegra_pmc_powergate_remove_clamping(struct tegra_pmc *pmc, unsigned int id);
#endif
