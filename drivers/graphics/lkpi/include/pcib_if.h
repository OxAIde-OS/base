/* SPDX-License-Identifier: MIT */
/*
 * PCI bridge kobj interface (FreeBSD's pcib_if.m). The Redox backend's PCI
 * bus is flat (functions from pcid), so the calls go straight to it.
 */
#ifndef _REDOX_PCIB_IF_H_
#define _REDOX_PCIB_IF_H_
#include <redox/bus.h>
int lkpi_pci_get_id(device_t pcib, device_t dev, int type, uintptr_t *id);
#define PCI_GET_ID(pcib, dev, type, id) lkpi_pci_get_id((pcib), (dev), (type), (id))
#endif
