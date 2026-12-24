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

extern int nvkm_device_init(struct nvkm_device *);
static int
nvkm_device_init_for_test(struct nvkm_device *device)
{
	int ret = nvkm_device_init(device);

	printf("nvkm-probe: nvkm_device_init = %d\n", ret);
	return ret;
}

int
main(int argc, char **argv)
{
	const struct nvkm_device_tegra_func *func;
	struct platform_device *pdev;
	struct nvkm_device *device = NULL;
	int ret;

	if (argc > 2 && strcmp(argv[2], "gicc") == 0) {
		extern int tegra_gic_cpu_if;

		tegra_gic_cpu_if = 1;
	}
	if (argc > 1 && strcmp(argv[1], "smmu") == 0) {
		extern void tegra_host_smmu_dump(unsigned int sid);

		tegra_host_smmu_dump(2);	/* TEGRA194_SID_GPU */
		return 0;
	}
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
	if (ret == 0 && argc > 2 && strcmp(argv[2], "init") == 0) {
		extern int nvkm_device_init(struct nvkm_device *);

		printf("nvkm-probe: nvkm_device_init\n");
		ret = nvkm_device_init(device);
		printf("nvkm-probe: nvkm_device_init = %d\n", ret);
		if (ret == 0) {
			static const struct { const char *n; u32 a; } r[] = {
				{ "PMC_ENABLE", 0x200 }, { "PTIMER time0", 0x9400 }, { "PFIFO intr", 0x2100 },
			};
			unsigned int i;

			for (i = 0; i < sizeof(r) / sizeof(r[0]); i++)
				printf("nvkm-probe: %-18s [%#08x] = %#x\n", r[i].n, r[i].a, nvkm_rd32(device, r[i].a));
		}
	}
	if (ret == 0 && argc > 2 && strncmp(argv[2], "irq", 3) == 0) {
		extern int nvkm_irq_test(struct nvkm_device *);

		ret = nvkm_device_init_for_test(device);
		if (ret == 0)
			ret = nvkm_irq_test(device);
		printf("nvkm-probe: irq test = %d\n", ret);
	}
	if (ret == 0 && argc > 2 && strcmp(argv[2], "chan") == 0) {
		extern int nvkm_chan_test(struct nvkm_device *);

		ret = nvkm_device_init_for_test(device);
		if (ret == 0)
			ret = nvkm_chan_test(device);
		printf("nvkm-probe: chan test = %d\n", ret);
	}
	exit(ret != 0);
}
