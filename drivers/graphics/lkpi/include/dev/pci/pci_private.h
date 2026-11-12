/* SPDX-License-Identifier: MIT */
/*
 * The part of FreeBSD's pci_private.h / pcivar.h device records LinuxKPI
 * uses: BAR records and the per-function ivars (capability offsets, MSI
 * state, resource list). The backend fills a pci_devinfo per pcid function
 * and returns it from device_get_ivars().
 */
#ifndef _REDOX_DEV_PCI_PCI_PRIVATE_H_
#define _REDOX_DEV_PCI_PCI_PRIVATE_H_

#include <dev/pci/pcivar.h>

struct pci_map {
	STAILQ_ENTRY(pci_map) pm_link;
	uint64_t pm_value;   /* raw BAR value */
	uint64_t pm_size;
	uint16_t pm_reg;     /* PCIR_BAR(n) */
};

struct pcicfg_msi {
	uint16_t msi_ctrl;
	uint8_t msi_location;	/* capability offset, 0 if none */
	uint8_t msi_msgnum;
	int msi_alloc;
	uint64_t msi_addr;
	uint16_t msi_data;
	int msi_handlers;
};

struct pcicfg_msix {
	uint16_t msix_ctrl;
	uint16_t msix_msgnum;
	uint8_t msix_location;
	uint8_t msix_table_bar;
	uint8_t msix_pba_bar;
	uint32_t msix_table_offset;
	uint32_t msix_pba_offset;
	int msix_alloc;
};

struct pcicfg_pcie {
	uint8_t pcie_location;	/* capability offset, 0 if none */
	uint8_t pcie_type;	/* PCIEM_TYPE_* */
	uint16_t pcie_flags;
};

typedef struct pcicfg {
	uint16_t subvendor, subdevice, vendor, device, cmdreg, statreg;
	uint8_t baseclass, subclass, progif, revid, hdrtype, intpin, intline;
	uint32_t domain;
	uint8_t bus, slot, func;
	struct pcicfg_msi msi;
	struct pcicfg_msix msix;
	struct pcicfg_pcie pcie;
} pcicfgregs;

struct pci_devinfo {
	STAILQ_ENTRY(pci_devinfo) pci_links;
	struct resource_list resources;
	pcicfgregs cfg;
	void *lkpi_host;	/* Redox backend: host handle for config space and BARs */
	int lkpi_msi_irq;	/* first IRQ number of the MSI vectors, or 0 */
	int lkpi_msi_count;
	struct pci_map lkpi_bars[6];	/* pci_find_bar, filled on first use */
	int lkpi_bars_probed;
};

struct pci_map *pci_find_bar(device_t dev, int reg);
extern int pci_enable_aspm;

#endif
