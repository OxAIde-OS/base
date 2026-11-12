/* SPDX-License-Identifier: MIT */
/*
 * <dev/agp/agp_i810.h>: FreeBSD's Intel GMCH GTT interface (agp_i810),
 * used by drm-kmod's intel_freebsd.c for pre-Gen6 GPUs only. Neither the
 * SP3 (Haswell) nor newer chips go through it; the Redox backend reports
 * an empty GTT.
 */
#ifndef _REDOX_DEV_AGP_AGP_I810_H_
#define _REDOX_DEV_AGP_AGP_I810_H_
#include <redox/base.h>

struct intel_gtt {
	unsigned int stolen_size;
	unsigned int gtt_total_entries;
	unsigned int gtt_mappable_entries;
	vm_paddr_t gma_bus_addr;
	vm_paddr_t scratch_page_dma;
	unsigned int do_idle_maps;
};

struct intel_gtt *intel_gtt_get(void);
int intel_gtt_chipset_flush(void);
void intel_gtt_clear_range(unsigned int first_entry, unsigned int num_entries);
#endif
