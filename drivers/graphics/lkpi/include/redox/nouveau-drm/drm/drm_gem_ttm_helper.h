/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Redox lkpi: GEM object helpers for TTM-backed buffers, as far as nouveau uses
 * them (vmap, vunmap, mmap, dumb_map_offset). Own implementation written from the
 * TTM/GEM API (see src/tegra/gem_ttm_helper.c); replaces a GPL-2.0-or-later header
 * that is not allowed in this tree. Found before the vendored drm include path.
 */
#ifndef REDOX_DRM_GEM_TTM_HELPER_H
#define REDOX_DRM_GEM_TTM_HELPER_H

#include <drm/drm_device.h>
#include <drm/drm_gem.h>
#include <drm/ttm/ttm_bo.h>

/* The TTM buffer object that embeds a GEM object (struct ttm_buffer_object::base). */
#define drm_gem_ttm_of_gem(gem_obj) \
	container_of(gem_obj, struct ttm_buffer_object, base)

int drm_gem_ttm_vmap(struct drm_gem_object *gem, struct iosys_map *map);
void drm_gem_ttm_vunmap(struct drm_gem_object *gem, struct iosys_map *map);
int drm_gem_ttm_mmap(struct drm_gem_object *gem, struct vm_area_struct *vma);
int drm_gem_ttm_dumb_map_offset(struct drm_file *file, struct drm_device *dev,
				uint32_t handle, uint64_t *offset);

#endif
