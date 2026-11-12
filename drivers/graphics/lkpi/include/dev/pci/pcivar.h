/* SPDX-License-Identifier: MIT */
/*
 * pci(9) for LinuxKPI on Redox. The backend implements these on top of
 * pcid (config space, BARs, MSI/MSI-X) for the device_t nodes it creates
 * per PCI function.
 */
#ifndef _REDOX_DEV_PCI_PCIVAR_H_
#define _REDOX_DEV_PCI_PCIVAR_H_

#include <redox/bus.h>
#include <dev/pci/pcireg.h>

#define PCI_POWERSTATE_D0      0
#define PCI_POWERSTATE_D1      1
#define PCI_POWERSTATE_D2      2
#define PCI_POWERSTATE_D3_HOT  3
#define PCI_POWERSTATE_D3      PCI_POWERSTATE_D3_HOT
#define PCI_POWERSTATE_D3_COLD 4
#define PCI_POWERSTATE_UNKNOWN (-1)

#ifndef PCI_RID2BUS	/* also in dev/pci/pcireg.h */
#define PCI_RID2BUS(rid)  (((rid) >> 8) & 0xff)
#define PCI_RID2SLOT(rid) (((rid) >> 3) & 0x1f)
#define PCI_RID2FUNC(rid) ((rid) & 0x7)
#endif

/* Identity (FreeBSD reads these through bus ivars). */
uint16_t pci_get_vendor(device_t dev);
uint16_t pci_get_device(device_t dev);
uint16_t pci_get_subvendor(device_t dev);
uint16_t pci_get_subdevice(device_t dev);
uint8_t pci_get_class(device_t dev);
uint8_t pci_get_subclass(device_t dev);
uint8_t pci_get_progif(device_t dev);
uint8_t pci_get_revid(device_t dev);
uint32_t pci_get_domain(device_t dev);
uint8_t pci_get_bus(device_t dev);
uint8_t pci_get_slot(device_t dev);
uint8_t pci_get_function(device_t dev);
uint8_t pci_get_irq(device_t dev);
uint16_t pci_get_rid(device_t dev);
#define pci_get_base_class(dev) pci_get_class(dev)
uint32_t pci_get_devid(device_t dev);

/* Config space. */
uint32_t pci_read_config(device_t dev, int reg, int width);
void pci_write_config(device_t dev, int reg, uint32_t val, int width);
int pci_find_cap(device_t dev, int capability, int *capreg);
int pci_find_next_cap(device_t dev, int capability, int start, int *capreg);
int pci_find_extcap(device_t dev, int capability, int *capreg);
int pci_find_next_extcap(device_t dev, int capability, int start, int *capreg);
int pci_find_htcap(device_t dev, int capability, int *capreg);

/* Command register and power. */
int pci_enable_busmaster(device_t dev);
int pci_disable_busmaster(device_t dev);
int pci_enable_io(device_t dev, int space);
int pci_disable_io(device_t dev, int space);
int pci_get_powerstate(device_t dev);
int pci_set_powerstate(device_t dev, int state);
int pci_has_pm(device_t dev);
int pci_get_max_payload(device_t dev);
int pci_get_max_read_req(device_t dev);
int pci_set_max_read_req(device_t dev, int size);
int pci_get_relaxed_ordering_enabled(device_t dev);
void pci_save_state(device_t dev);
void pci_restore_state(device_t dev);
int pci_power_reset(device_t dev);
int pcie_flr(device_t dev, u_int max_delay, bool force);
uint32_t pcie_read_config(device_t dev, int reg, int width);
void pcie_write_config(device_t dev, int reg, uint32_t value, int width);
uint32_t pcie_adjust_config(device_t dev, int reg, uint32_t mask, uint32_t value, int width);

/* Interrupts. */
int pci_msi_count(device_t dev);
int pci_msix_count(device_t dev);
int pci_alloc_msi(device_t dev, int *count);
int pci_alloc_msix(device_t dev, int *count);
int pci_release_msi(device_t dev);
int pci_msix_table_bar(device_t dev);
int pci_msix_pba_bar(device_t dev);

/* Lookup. */
device_t pci_find_bsf(uint8_t bus, uint8_t slot, uint8_t func);
device_t pci_find_dbsf(uint32_t domain, uint8_t bus, uint8_t slot, uint8_t func);
device_t pci_find_device(uint16_t vendor, uint16_t device);
device_t pci_find_class(uint8_t class, uint8_t subclass);
device_t pci_find_class_from(uint8_t class, uint8_t subclass, device_t devfrom);
device_t pci_find_base_class_from(uint8_t class, device_t devfrom);
device_t pci_find_pcie_root_port(device_t dev);
int pci_get_id(device_t dev, int type, uintptr_t *id);
#define PCI_ID_RID 0
#define PCI_ID_MSI 1

/* Resources: BARs are bus resources (rid = PCIR_BAR(n)). */
int pci_release_resource(device_t dev, device_t child, struct resource *r);

extern devclass_t pci_devclass;

/* Intel graphics stolen memory (BDSM), set by the Redox backend before i915_init. */
extern vm_paddr_t intel_graphics_stolen_base;
extern vm_paddr_t intel_graphics_stolen_size;

#endif
