/* SPDX-License-Identifier: MIT */
/*
 * <dev/agp/agpvar.h>: FreeBSD's AGP driver interface. i915 only includes it
 * for the pre-Gen6 GMCH GTT, whose intel_gmch_* functions are declared in
 * <drm/intel/intel-gtt.h> and provided by the Redox backend ("no GMCH").
 */
#ifndef _REDOX_DEV_AGP_AGPVAR_H_
#define _REDOX_DEV_AGP_AGPVAR_H_
#include <redox/base.h>
#endif
