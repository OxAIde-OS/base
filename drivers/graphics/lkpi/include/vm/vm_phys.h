/* SPDX-License-Identifier: MIT */
/*
 * <vm/vm_phys.h>: registering device memory (the GTT aperture) as fictitious
 * pages so it can be mapped page by page. On Redox the backend maps BARs
 * with physmap, so these just record the range.
 */
#ifndef _REDOX_VM_VM_PHYS_H_
#define _REDOX_VM_VM_PHYS_H_
#include <redox/base.h>
#include <redox/vm.h>
int vm_phys_fictitious_reg_range(vm_paddr_t start, vm_paddr_t end, vm_memattr_t memattr);
void vm_phys_fictitious_unreg_range(vm_paddr_t start, vm_paddr_t end);
vm_page_t vm_phys_fictitious_to_vm_page(vm_paddr_t pa);
#endif
