/* SPDX-License-Identifier: BSD-2-Clause */
#ifndef _LKPI_REDOX_TEGRA_FUSE_H_
#define _LKPI_REDOX_TEGRA_FUSE_H_
#include <linux/types.h>
struct device;
struct tegra_sku_info {
	int gpu_speedo_id;
	int gpu_speedo_value;
};
extern struct tegra_sku_info tegra_sku_info;
int tegra_fuse_readl(unsigned long offset, u32 *value);
bool tegra_dev_iommu_get_stream_id(struct device *dev, u32 *stream_id);
#endif
