/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * nvdrm-probe: bring up the nouveau DRM layer in-process on the Xavier NX GPU (no render node yet) and call
 * its ioctl handlers directly: GETPARAM, GEM_NEW, VM_INIT, VM_BIND, CHANNEL_ALLOC, EXEC.
 * Usage: nvdrm-probe [nvkm-debug-string] [stage]
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <linux/platform_device.h>
#include <linux/gfp.h>
#include <asm/set_memory.h>
#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <core/device.h>
#include <core/tegra.h>
#include <redox/nouveau_compat.h>

#include "nouveau_drv.h"
#include "nouveau_abi16.h"
#include "nouveau_gem.h"
#include "nouveau_uvmm.h"
#include "nouveau_exec.h"
#include "nouveau_bo.h"
#include <drm/nouveau_drm.h>

extern int printf(const char *, ...);
extern int nouveau_noaccel;
void lkpi_init(void);
struct platform_device *lkpi_tegra_gpu_platform_device(const struct nvkm_device_tegra_func **func);
struct drm_device *nouveau_platform_device_create(const struct nvkm_device_tegra_func *func,
    struct platform_device *pdev, struct nvkm_device **pdevice);

/* Function tracing (NVFN=1 ./build-nvdrm.sh compiles the DRM layer with -finstrument-functions). */
int nvdrm_fn_trace;
void __cyg_profile_func_enter(void *fn, void *site) __attribute__((no_instrument_function));
void __cyg_profile_func_exit(void *fn, void *site) __attribute__((no_instrument_function));
void
__cyg_profile_func_enter(void *fn, void *site)
{
	if (nvdrm_fn_trace)
		printf("F: > %p\n", fn);
}
void
__cyg_profile_func_exit(void *fn, void *site)
{
	if (nvdrm_fn_trace)
		printf("F: < %p\n", fn);
}

int
main(int argc, char **argv)
{
	const struct nvkm_device_tegra_func *func;
	struct platform_device *pdev;
	struct nvkm_device *device = NULL;
	struct drm_device *dev;

	if (argc > 2 && strcmp(argv[2], "pages") == 0) {
		struct page *p;
		int r;

		lkpi_init();
		printf("nvdrm: alloc_page\n");
		p = alloc_page(GFP_KERNEL | __GFP_ZERO);
		printf("nvdrm: page %p\n", p);
		r = set_pages_array_uc(&p, 1);
		printf("nvdrm: set_pages_array_uc = %d\n", r);
		r = set_pages_array_wc(&p, 1);
		printf("nvdrm: set_pages_array_wc = %d\n", r);
		r = set_pages_array_wb(&p, 1);
		printf("nvdrm: set_pages_array_wb = %d\n", r);
		return 0;
	}
	printf("nvdrm: init\n");
	lkpi_init();
	pdev = lkpi_tegra_gpu_platform_device(&func);
	if (argc > 2 && strcmp(argv[2], "alloc") == 0) {
		static struct drm_driver drv = { .driver_features = DRIVER_GEM | DRIVER_RENDER, .name = "t", .desc = "t",
		    .major = 1 };
		struct drm_device *d;

		printf("nvdrm: bare drm_dev_alloc\n");
		d = drm_dev_alloc(&drv, &pdev->dev);
		printf("nvdrm: bare drm_dev_alloc = %p\n", d);
		return 0;
	}
	if (argc > 2 && strstr(argv[2], "noaccel") != NULL)
		nouveau_noaccel = 1;
	printf("nvdrm: nouveau_platform_device_create\n");
	dev = nouveau_platform_device_create(func, pdev, &device);
	if (IS_ERR(dev)) {
		printf("nvdrm: nouveau_platform_device_create = %ld\n", PTR_ERR(dev));
		return 1;
	}
	printf("nvdrm: drm device up (%p)\n", dev);
	if (argc > 2 && strstr(argv[2], "bo") != NULL) {
		struct nouveau_drm *drm = nouveau_drm(dev);
		struct nouveau_bo *bo = NULL;
		u32 domain = NOUVEAU_GEM_DOMAIN_GART | NOUVEAU_GEM_DOMAIN_COHERENT;
		int ret;

		extern int lkpi_tegra_dma_trace;

		lkpi_tegra_dma_trace = 1;
		nvdrm_fn_trace = 1;
		printf("nvdrm: nouveau_bo_new\n");
		ret = nouveau_bo_new(&drm->client, 4096, 0, domain, 0, 0, NULL, NULL, &bo);
		printf("nvdrm: nouveau_bo_new = %d\n", ret);
		if (ret == 0) {
			ret = nouveau_bo_pin(bo, domain, false);
			printf("nvdrm: nouveau_bo_pin = %d\n", ret);
			if (ret == 0) {
				ret = nouveau_bo_map(bo);
				printf("nvdrm: nouveau_bo_map = %d (kmap %p)\n", ret, nvbo_kmap_obj_iovirtual(bo));
			}
		}
	}
	return 0;
}
