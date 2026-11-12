/* SPDX-License-Identifier: MIT */
/* The part of FreeBSD's pci_private.h LinuxKPI uses: BAR records. */
#ifndef _REDOX_DEV_PCI_PCI_PRIVATE_H_
#define _REDOX_DEV_PCI_PCI_PRIVATE_H_

#include <dev/pci/pcivar.h>

struct pci_map {
	STAILQ_ENTRY(pci_map) pm_link;
	uint64_t pm_value;   /* raw BAR value */
	uint64_t pm_size;
	uint16_t pm_reg;     /* PCIR_BAR(n) */
};

struct pci_map *pci_find_bar(device_t dev, int reg);
extern int pci_enable_aspm;

#endif
