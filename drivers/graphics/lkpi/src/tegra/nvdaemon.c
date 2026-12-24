/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * nouveaud entry points: bring the nouveau DRM layer up on the Xavier NX GPU (power cycle, nvkm, drm_dev_register with the
 * platform parent, so the render node dri/renderD128 exists for the drm-render relay) and tear it down again.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <linux/platform_device.h>
#include <drm/drm_drv.h>
#include <core/device.h>
#include <core/tegra.h>
#include <redox/nouveau_compat.h>

#include "nouveau_drv.h"
#include <engine/gr.h>

extern int printf(const char *, ...);
void lkpi_init(void);
struct platform_device *lkpi_tegra_gpu_platform_device(const struct nvkm_device_tegra_func **func);
struct drm_device *nouveau_platform_device_create(const struct nvkm_device_tegra_func *func,
    struct platform_device *pdev, struct nvkm_device **pdevice);
void nouveau_platform_device_destroy(struct drm_device *dev, struct nvkm_device **pdevice);
int lkpi_tegra_gpu_power_cycle(void);
extern int nouveau_tegra_register_node;
extern unsigned long __drm_debug;
char *getenv(const char *);

static struct drm_device *nvd_dev;
static struct nvkm_device *nvd_device;

/* 0 on success, else a negative errno. */
int
nouveaud_init(int power_cycle)
{
	const struct nvkm_device_tegra_func *func;
	struct platform_device *pdev;
	struct drm_device *dev;

	lkpi_init();
	if (getenv("NVDRM_DEBUG") != NULL)
		__drm_debug = 0xffffffff;
	pdev = lkpi_tegra_gpu_platform_device(&func);
	if (power_cycle)
		printf("nouveaud: GPU power cycle = %d\n", lkpi_tegra_gpu_power_cycle());
	nouveau_tegra_register_node = 1;
	dev = nouveau_platform_device_create(func, pdev, &nvd_device);
	if (IS_ERR(dev)) {
		printf("nouveaud: nouveau_platform_device_create = %ld\n", PTR_ERR(dev));
		return (int)PTR_ERR(dev);
	}
	nvd_dev = dev;
	printf("nouveaud: drm device up (%p)\n", dev);
	{
		struct nvkm_gr *gr = nvxx_gr(nouveau_drm(dev));

		/* nvkm initialises an engine on its first user. NVK reads GRAPH_UNITS (GPC/TPC/ROP counts, set by the GR
		 * engine's oneinit) before it creates any GR object, so keep GR referenced for the daemon's lifetime. */
		if (gr != NULL)
			nvkm_engine_ref(&gr->engine);

	}
	return 0;
}

void
nouveaud_fini(void)
{
	if (nvd_dev != NULL) {
		nouveau_platform_device_destroy(nvd_dev, &nvd_device);
		nvd_dev = NULL;
	}
}
