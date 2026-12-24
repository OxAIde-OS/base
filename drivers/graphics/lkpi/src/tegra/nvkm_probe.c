/* SPDX-License-Identifier: BSD-2-Clause */
/* nvkm-probe: identify the Jetson Xavier NX GPU through nouveau's nvkm (PMC_BOOT_0 and the chipset). */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <linux/platform_device.h>
#include <core/device.h>
#include <core/tegra.h>
#include <redox/nouveau_compat.h>

extern int printf(const char *, ...);
extern void exit(int) __attribute__((noreturn));
void lkpi_init(void);
struct platform_device *lkpi_tegra_gpu_platform_device(const struct nvkm_device_tegra_func **func);

static DEFINE_MUTEX(probe_mutex);

int
main(int argc, char **argv)
{
	const struct nvkm_device_tegra_func *func;
	struct platform_device *pdev;
	struct nvkm_device *device = NULL;
	int ret;

	printf("nvkm-probe: init\n");
	lkpi_init();
	pdev = lkpi_tegra_gpu_platform_device(&func);
	mutex_lock(&probe_mutex);
	mutex_unlock(&probe_mutex);
	printf("nvkm-probe: static mutex ok\n");
	{
		void *va = devm_platform_ioremap_resource(pdev, 0);
		printf("nvkm-probe: raw PMC_BOOT_0 = %#x\n", *(volatile uint32_t *)va);
	}
	{
		void __iomem *io;

		printf("nvkm-probe: ioremap\n");
		io = ioremap(0x17000000, 0x1000000);
		printf("nvkm-probe: ioremap = %p\n", io);
		printf("nvkm-probe: ioread32 PMC_BOOT_0 = %#x\n", ioread32(io));
		printf("nvkm-probe: ioread32 PMC_BOOT_1 = %#x\n", ioread32((char *)io + 4));
	}
	printf("nvkm-probe: nvkm_device_tegra_new\n");
	ret = nvkm_device_tegra_new(func, pdev, "", argc > 1 ? argv[1] : "*:trace", &device);
	printf("nvkm-probe: nvkm_device_tegra_new = %d\n", ret);
	if (ret == 0) {
		printf("nvkm-probe: PMC_BOOT_0 = %#x, chipset %#x (%s)\n", nvkm_rd32(device, 0),
		    device->chipset, device->chip ? device->chip->name : "?");
	}
	exit(ret != 0);
}
