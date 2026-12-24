/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Tegra194 platform shim for the vendored nouveau (nvkm): the platform device, clock, reset,
 * regulator, PMC and fuse APIs that nvkm_device_tegra_new() uses, backed by the bpmp scheme
 * (bpmpd) and Device-memory MMIO. Facts about the GPU node come from the Jetson Xavier NX
 * devicetree: gpu@17000000, reg 0x17000000/0x18000000 (16 MiB each), clocks bpmp 0x29 (gpu),
 * 0x2a (pwr), 0x28 (fuse), reset 0x13, power domain 0x1b, SPI 70/71 are not used (polled).
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <linux/types.h>
#include <linux/slab.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/ioport.h>
#include <linux/platform_device.h>
#include <linux/kthread.h>
#include <sys/pctrie.h>
#include <linux/clk.h>
#include <linux/reset.h>
#include <linux/regulator/consumer.h>
#include <linux/pm_opp.h>
#include <soc/tegra/fuse.h>
#include <soc/tegra/pmc.h>
#include <core/tegra.h>
#include <redox/nouveau_compat.h>

void *tegra_host_mmio(unsigned long long phys, unsigned long long size);
int tegra_host_bpmp(const char *path, const char *cmd, char *out, int outlen);
extern int printf(const char *, ...);
void *lkpi_host_dma_alloc(unsigned long size, unsigned long long *phys);
void lkpi_host_dma_free(void *va, unsigned long size);
extern long long strtoll(const char *, char **, int);

#define BPMP_CLK_GPU 0x29
#define BPMP_CLK_PWR 0x2a
#define BPMP_CLK_FUSE 0x28
#define BPMP_RESET_GPU 0x13
#define BPMP_PG_GPU 0x1b

struct clk { int id; };
struct reset_control { int id; };
struct regulator { int dummy; };
struct tegra_pmc { int dummy; };

struct tegra_platform_device {
	struct platform_device pdev;
	struct resource res[2];
};

struct tegra_sku_info tegra_sku_info;

static void
bpmp_path(char *buf, size_t n, const char *kind, int id)
{
	snprintf(buf, n, "%s/0x%x", kind, id);
}

/* ---- clk ---- */

static int
clk_id_by_name(const char *id)
{
	if (id == NULL || strcmp(id, "gpu") == 0)
		return BPMP_CLK_GPU;
	if (strcmp(id, "pwr") == 0)
		return BPMP_CLK_PWR;
	if (strcmp(id, "ref") == 0)
		return BPMP_CLK_FUSE;
	return -1;
}

struct clk *
devm_clk_get(struct device *dev, const char *id)
{
	printf("tegra_shim: clk_get %s\n", id ? id : "(null)");
	struct clk *c;
	int n = clk_id_by_name(id);

	if (n < 0)
		return ERR_PTR(-ENOENT);
	c = kzalloc(sizeof(*c), GFP_KERNEL);
	if (c == NULL)
		return ERR_PTR(-ENOMEM);
	c->id = n;
	return c;
}

struct clk *
clk_get(struct device *dev, const char *id)
{
	return devm_clk_get(dev, id);
}

void
clk_put(struct clk *clk)
{
	kfree(clk);
}

int
clk_prepare_enable(struct clk *clk)
{
	char p[32];

	if (clk == NULL)
		return 0;
	printf("tegra_shim: clk %#x enable\n", clk->id);
	bpmp_path(p, sizeof(p), "clk", clk->id);
	if (tegra_host_bpmp(p, "enable", NULL, 0)) {
		printf("tegra_shim: clk %#x enable failed\n", clk->id);
		return -EIO;
	}
	return 0;
}

void
clk_disable_unprepare(struct clk *clk)
{
	/* Left running: the BPMP shares these clocks with the rest of the SoC. */
	(void)clk;
}

unsigned long
clk_get_rate(struct clk *clk)
{
	char p[32], out[96];
	const char *r;

	if (clk == NULL)
		return 0;
	bpmp_path(p, sizeof(p), "clk", clk->id);
	if (tegra_host_bpmp(p, NULL, out, sizeof(out)))
		return 0;
	r = strstr(out, "rate=");
	return r ? (unsigned long)strtoll(r + 5, NULL, 10) : 0;
}

int
clk_set_rate(struct clk *clk, unsigned long rate)
{
	char p[32], cmd[32];

	if (clk == NULL)
		return 0;
	/*
	 * nvkm asks for ULONG_MAX to get "the fastest": use 408 MHz, the rate the bare register read of
	 * the stage-2 bring-up ran at. Raising it is a later, measured step (BPMP round_rate).
	 */
	if (rate > 1400000000UL)
		rate = 408000000UL;
	printf("tegra_shim: clk %#x set rate %lu\n", clk->id, rate);
	bpmp_path(p, sizeof(p), "clk", clk->id);
	snprintf(cmd, sizeof(cmd), "rate %lu", rate);
	if (tegra_host_bpmp(p, cmd, NULL, 0)) {
		printf("tegra_shim: clk %#x '%s' failed\n", clk->id, cmd);
		return -EIO;
	}
	return 0;
}

long
clk_round_rate(struct clk *clk, unsigned long rate)
{
	return rate;
}

/* ---- reset ---- */

struct reset_control *
devm_reset_control_get(struct device *dev, const char *id)
{
	struct reset_control *r = kzalloc(sizeof(*r), GFP_KERNEL);

	if (r == NULL)
		return ERR_PTR(-ENOMEM);
	r->id = BPMP_RESET_GPU;
	return r;
}

struct reset_control *
reset_control_get(struct device *dev, const char *id)
{
	return devm_reset_control_get(dev, id);
}

void
reset_control_put(struct reset_control *rst)
{
	kfree(rst);
}

/* The BPMP rejects MRQ_RESET for id 0x13 (stage 2); the power domain gate is what resets the block. */
static int
reset_op(struct reset_control *rst, const char *op)
{
	char p[32];

	bpmp_path(p, sizeof(p), "reset", rst->id);
	if (tegra_host_bpmp(p, op, NULL, 0))
		printf("tegra_shim: reset %s of 0x%x refused by the BPMP (ignored)\n", op, rst->id);
	return 0;
}

int reset_control_assert(struct reset_control *rst) { return reset_op(rst, "assert"); }
int reset_control_deassert(struct reset_control *rst) { return reset_op(rst, "deassert"); }

/* ---- regulator, pm_opp, pmc, fuse ---- */

struct regulator *
devm_regulator_get(struct device *dev, const char *id)
{
	return ERR_PTR(-ENODEV);	/* GV11B: power comes from the BPMP power domain */
}

struct regulator *regulator_get(struct device *dev, const char *id) { return ERR_PTR(-ENODEV); }
void regulator_put(struct regulator *r) { }
int regulator_enable(struct regulator *r) { return 0; }
int regulator_disable(struct regulator *r) { return 0; }
int regulator_get_voltage(struct regulator *r) { return 0; }
int regulator_set_voltage(struct regulator *r, int min_uV, int max_uV) { return 0; }
int dev_pm_opp_add(struct device *dev, unsigned long freq, unsigned long u_volt) { return 0; }

struct tegra_pmc *
devm_tegra_pmc_get(struct device *dev)
{
	static struct tegra_pmc pmc;

	return &pmc;
}

int tegra_pmc_powergate_remove_clamping(struct tegra_pmc *pmc, unsigned int id) { return 0; }
int tegra_fuse_readl(unsigned long offset, u32 *value) { *value = 0; return -ENOSYS; }
bool tegra_dev_iommu_get_stream_id(struct device *dev, u32 *stream_id) { return false; }

/*
 * The BPMP owns the GPU power domain. nvkm only skips its own reset/clamp sequence when the device
 * has a PM domain, which is what we want; make sure the domain is on.
 */
bool
lkpi_tegra_has_pm_domain(struct device *dev)
{
	char p[32], out[64];

	printf("tegra_shim: has_pm_domain\n");
	bpmp_path(p, sizeof(p), "pg", BPMP_PG_GPU);
	if (tegra_host_bpmp(p, NULL, out, sizeof(out)) == 0 && strstr(out, "state=1") == NULL) {
		printf("tegra_shim: GPU power domain is off, switching it on\n");
		tegra_host_bpmp(p, "on", NULL, 0);
	}
	return true;
}

/*
 * Power-cycle the GPU domain: the BPMP refuses MRQ_RESET for the GPU, the gate is what resets the block.
 * A previous process may have died (or been killed) with channels live or a faulted engine, and nothing
 * else clears that: run this before nvkm touches the GPU. Returns 0 when the domain came back on.
 */
int
lkpi_tegra_gpu_power_cycle(void)
{
	char p[32], out[64];
	int i;

	bpmp_path(p, sizeof(p), "pg", BPMP_PG_GPU);
	if (tegra_host_bpmp(p, "off", NULL, 0))
		printf("tegra_shim: GPU power domain off refused\n");
	for (i = 0; i < 100; i++) {
		out[0] = 0;
		if (tegra_host_bpmp(p, NULL, out, sizeof(out)) == 0 && strstr(out, "state=0") != NULL)
			break;
		msleep(1);
	}
	printf("tegra_shim: GPU power domain after off: %s (%d ms)\n", out, i);
	msleep(10);
	tegra_host_bpmp(p, "on", NULL, 0);
	for (i = 0; i < 100; i++) {
		out[0] = 0;
		if (tegra_host_bpmp(p, NULL, out, sizeof(out)) == 0 && strstr(out, "state=1") != NULL)
			break;
		msleep(1);
	}
	printf("tegra_shim: GPU power domain after on: %s (%d ms)\n", out, i);
	return strstr(out, "state=1") == NULL;
}

int
lkpi_tegra_dma_set_mask(struct device *dev, u64 mask)
{
	printf("tegra_shim: dma mask %#llx recorded (no dma tag for platform devices yet)\n",
	    (unsigned long long)mask);
	return 0;
}

int lkpi_tegra_dma_trace;

dma_addr_t
lkpi_tegra_dma_map_page(struct device *dev, struct page *page, size_t off, size_t size)
{
	if (lkpi_tegra_dma_trace)
		printf("tegra_shim: dma_map_page page %p -> %#llx\n", page, (unsigned long long)(page_to_phys(page) + off));
	return page_to_phys(page) + off;
}

void *
lkpi_tegra_dma_alloc(struct device *dev, size_t size, dma_addr_t *handle)
{
	unsigned long long phys = 0;
	void *va = lkpi_host_dma_alloc(size, &phys);

	*handle = va ? phys : 0;
	return va;
}

void
lkpi_tegra_dma_free(struct device *dev, size_t size, void *va)
{
	lkpi_host_dma_free(va, size);
}

/* ---- platform device ---- */

struct resource *
platform_get_resource(struct platform_device *pdev, unsigned int type, unsigned int num)
{
	struct tegra_platform_device *t = (struct tegra_platform_device *)pdev;

	printf("tegra_shim: platform_get_resource %u\n", num);
	if (type != IORESOURCE_MEM || num >= 2)
		return NULL;
	return &t->res[num];
}

int
platform_get_irq_byname(struct platform_device *pdev, const char *name)
{
	/* GV11B: SPI 70 "stall" (engine), SPI 71 "nonstall"; the Linux DT is the source */
	if (name != NULL && strcmp(name, "stall") == 0)
		return 70;
	if (name != NULL && strcmp(name, "nonstall") == 0)
		return 71;
	return -ENXIO;
}

/* ---- interrupts: one thread per request, reading /scheme/irq/phandle-<gic>/0,<spi>,4 ---- */
int tegra_host_irq_open(unsigned int spi);
int tegra_host_irq_wait(int fd, unsigned long long *count);
long tegra_host_irq_ack(int fd, unsigned long long count);

struct tegra_irq {
	int fd;
	unsigned int irq;
	irq_handler_t handler;
	void *arg;
	volatile int stop;
	unsigned int count;
	struct tegra_irq *next;
};
static struct tegra_irq *tegra_irqs;

static int
tegra_irq_thread(void *data)
{
	struct tegra_irq *ti = data;
	unsigned long long n;

	while (!ti->stop && tegra_host_irq_wait(ti->fd, &n) == 0) {
		if (ti->stop)
			break;
		ti->count++;
		if (ti->count <= 8)
			printf("tegra_shim: irq SPI %u fired (%llu), count %u\n", ti->irq, n, ti->count);
		ti->handler((int)ti->irq, ti->arg);
		{
			long w = tegra_host_irq_ack(ti->fd, n);

			if (ti->count <= 12 || w != 8)
				printf("tegra_shim: irq SPI %u read count %llu, wrote %llu, write returned %ld\n", ti->irq, n, n, w);
		}
	}
	return 0;
}

/* Diagnostic: also run the handler by polling (the handler reads the interrupt status itself). */
int lkpi_tegra_irq_poll = 0;	/* diagnostic: also run the handler by polling */

static int
tegra_irq_poll_thread(void *data)
{
	struct tegra_irq *ti = data;

	while (!ti->stop) {
		usleep_range(1000, 2000);
		if (lkpi_tegra_irq_poll)
			ti->handler((int)ti->irq, ti->arg);
	}
	return 0;
}

int
lkpi_tegra_request_irq(unsigned int irq, irq_handler_t handler, unsigned long flags,
    const char *name, void *arg)
{
	struct tegra_irq *ti;

	ti = kzalloc(sizeof(*ti), GFP_KERNEL);
	ti->fd = tegra_host_irq_open(irq);
	if (ti->fd < 0) {
		printf("tegra_shim: irq SPI %u open failed\n", irq);
		kfree(ti);
		return -ENXIO;
	}
	ti->irq = irq;
	ti->handler = handler;
	ti->arg = arg;
	ti->next = tegra_irqs;
	tegra_irqs = ti;
	printf("tegra_shim: irq SPI %u (%s) wired\n", irq, name);
	kthread_run(tegra_irq_thread, ti, "tegra-irq");
	kthread_run(tegra_irq_poll_thread, ti, "tegra-irq-poll");
	return 0;
}

void
lkpi_tegra_free_irq(unsigned int irq, void *arg)
{
	struct tegra_irq *ti;

	for (ti = tegra_irqs; ti != NULL; ti = ti->next)
		if (ti->irq == irq && ti->arg == arg)
			ti->stop = 1;	/* the thread is parked in read(); it ends with the process */
}

void *
devm_platform_ioremap_resource(struct platform_device *pdev, unsigned int index)
{
	struct resource *r = platform_get_resource(pdev, IORESOURCE_MEM, index);
	void *va;

	if (r == NULL)
		return ERR_PTR(-EINVAL);
	va = tegra_host_mmio(r->start, r->end - r->start + 1);
	printf("tegra_shim: map %#llx size %#llx -> %p\n", (unsigned long long)r->start,
	    (unsigned long long)(r->end - r->start + 1), va);
	return va ? va : ERR_PTR(-ENOMEM);
}

enum dev_dma_attr
device_get_dma_attr(const struct device *dev)
{
	printf("tegra_shim: device_get_dma_attr\n");
	/* gpu@17000000 is dma-coherent in the Linux devicetree for Xavier (to be checked on the board). */
	return DEV_DMA_COHERENT;
}

/* GV11B platform data: 40-bit DMA, no IOMMU domain (the SMMU is not configured), power from the BPMP. */
static const struct nvkm_device_tegra_func gv11b_platform_data = {
	.dma_bits = 40,
	.iommu_bit = 0,
	.require_vdd = false,
};

/*
 * LinuxKPI creates dev->dma_priv for PCI devices only (linux_pci.c, private struct), and lkpi_dma_map_phys()
 * dereferences it: dma_map_page() on a platform device (TTM's pool does this) faults. This mirrors
 * struct linux_dma_priv (must match vendor/.../linux_pci.c) and builds the default tags, as
 * linux_pdev_dma_init() does for a pci_dev. The GPU is not behind an SMMU (CLIENTPD=1): 40-bit DMA, identity.
 */
struct tegra_dma_priv {
	uint64_t	dma_mask;
	bus_dma_tag_t	dmat;
	uint64_t	dma_coherent_mask;
	bus_dma_tag_t	dmat_coherent;
	struct mtx	lock;
	struct pctrie	ptree;
};
int linux_dma_tag_init(struct device *dev, u64 dma_mask);
int linux_dma_tag_init_coherent(struct device *dev, u64 dma_mask);

static void
tegra_dma_priv_init(struct device *dev)
{
	struct tegra_dma_priv *priv = kzalloc(sizeof(*priv), GFP_KERNEL);

	mtx_init(&priv->lock, "lkpi-priv-dma", NULL, MTX_DEF);
	pctrie_init(&priv->ptree);
	dev->dma_priv = priv;
	linux_dma_tag_init(dev, DMA_BIT_MASK(40));
	linux_dma_tag_init_coherent(dev, DMA_BIT_MASK(40));
}

struct platform_device *
lkpi_tegra_gpu_platform_device(const struct nvkm_device_tegra_func **func)
{
	struct tegra_platform_device *t = kzalloc(sizeof(*t), GFP_KERNEL);

	t->pdev.name = "gpu@17000000";
	t->pdev.id = 0;
	dev_set_name(&t->pdev.dev, "gpu@17000000");	/* drm_dev_init() duplicates dev_name(parent) */
	t->res[0] = (struct resource){ .start = 0x17000000, .end = 0x17ffffff, .name = "bar0", .flags = IORESOURCE_MEM };
	t->res[1] = (struct resource){ .start = 0x18000000, .end = 0x18ffffff, .name = "bar1", .flags = IORESOURCE_MEM };
	/* nvkm/lkpi log and firmware paths dereference dev->bsddev */
	if (root_bus != NULL)
		t->pdev.dev.bsddev = device_add_child(root_bus, "nvgpu", 0);
	if (t->pdev.dev.bsddev != NULL)
		tegra_dma_priv_init(&t->pdev.dev);
	*func = &gv11b_platform_data;
	return &t->pdev;
}
