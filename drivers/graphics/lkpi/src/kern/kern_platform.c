/*
 * Platform (non-PCI) devices under LinuxKPI.
 *
 * LinuxKPI creates dev->dma_priv for PCI devices only (linux_pdev_dma_init in
 * linux_pci.c, a private struct), and lkpi_dma_map_phys()/lkpi_dma_unmap()
 * dereference it: dma_map_page() on a platform device (TTM's page pool does
 * this) faults on NULL. lkpi_platform_dma_init() builds the same state for a
 * platform device: default tags, identity mapping (Redox gives a driver no
 * IOMMU mapping, see kern_busdma.c).
 *
 * struct lkpi_platform_dma_priv MUST match struct linux_dma_priv in
 * vendor/freebsd/.../linux_pci.c; build.sh checks the two field lists.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <sys/lock.h>
#include <sys/mutex.h>
#include <sys/pctrie.h>
#include <sys/bus.h>

#include <linux/device.h>
#include <linux/dma-mapping.h>

#include "lkpi_kern.h"

/* LKPI_DMA_PRIV_BEGIN */
struct lkpi_platform_dma_priv {
	uint64_t	dma_mask;
	bus_dma_tag_t	dmat;
	uint64_t	dma_coherent_mask;
	bus_dma_tag_t	dmat_coherent;
	struct mtx	lock;
	struct pctrie	ptree;
};
/* LKPI_DMA_PRIV_END */

int linux_dma_tag_init(struct device *dev, u64 dma_mask);
int linux_dma_tag_init_coherent(struct device *dev, u64 dma_mask);

/*
 * Give a platform device the DMA state the dma_map_*() API needs. `bits` is
 * the device's DMA address width (e.g. 40 for the Tegra GPU). Returns 0 or a
 * negative errno. Call once, before the first dma_map/dma_alloc call.
 */
int
lkpi_platform_dma_init(struct device *dev, int bits)
{
	struct lkpi_platform_dma_priv *priv;
	int error;

	if (dev == NULL || bits < 32 || bits > 64)
		return (-EINVAL);
	if (dev->dma_priv != NULL)
		return (0);
	priv = malloc(sizeof(*priv), M_DEVBUF, M_WAITOK | M_ZERO);
	mtx_init(&priv->lock, "lkpi-priv-dma", NULL, MTX_DEF);
	pctrie_init(&priv->ptree);
	dev->dma_priv = priv;
	error = linux_dma_tag_init(dev, DMA_BIT_MASK(bits));
	if (error == 0)
		error = linux_dma_tag_init_coherent(dev, DMA_BIT_MASK(bits));
	if (error != 0) {
		dev->dma_priv = NULL;
		mtx_destroy(&priv->lock);
		free(priv, M_DEVBUF);
	}
	return (error);
}
