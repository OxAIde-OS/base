// SPDX-License-Identifier: BSD-2-Clause
/*
 * Redox lkpi: GEM helpers for TTM-backed buffer objects, as used by nouveau
 * (struct drm_gem_object_funcs .vmap/.vunmap/.mmap and struct drm_driver
 * .dumb_map_offset). Written from the documented TTM and GEM interfaces
 * (ttm_bo_vmap, ttm_bo_vunmap, ttm_bo_mmap_obj, drm_gem_object_lookup,
 * drm_vma_node_offset_addr); not derived from any GPL source.
 */
#include <linux/err.h>
#include <drm/drm_device.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_vma_manager.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/drm_gem_ttm_helper.h>

/* Map the whole buffer object into the kernel address space. */
int drm_gem_ttm_vmap(struct drm_gem_object *gem, struct iosys_map *map)
{
	struct ttm_buffer_object *bo = drm_gem_ttm_of_gem(gem);

	return ttm_bo_vmap(bo, map);
}

/* Undo drm_gem_ttm_vmap(). */
void drm_gem_ttm_vunmap(struct drm_gem_object *gem, struct iosys_map *map)
{
	struct ttm_buffer_object *bo = drm_gem_ttm_of_gem(gem);

	ttm_bo_vunmap(bo, map);
}

/*
 * Map the buffer object into a user address space. drm_gem_mmap_obj() holds a
 * reference on the object for this call, and ttm_bo_mmap_obj() takes one of its
 * own for the mapping (dropped by the vm close operation). The caller's is
 * therefore dropped here on success; on failure the caller drops it itself.
 */
int drm_gem_ttm_mmap(struct drm_gem_object *gem, struct vm_area_struct *vma)
{
	struct ttm_buffer_object *bo = drm_gem_ttm_of_gem(gem);
	int ret;

	ret = ttm_bo_mmap_obj(vma, bo);
	if (ret < 0)
		return ret;
	drm_gem_object_put(gem);
	return 0;
}

/*
 * Return the fake mmap offset of the buffer object behind a dumb-buffer handle.
 * TTM buffer objects get their offset node when they are initialised, so it only
 * has to be read out.
 */
int drm_gem_ttm_dumb_map_offset(struct drm_file *file, struct drm_device *dev,
				uint32_t handle, uint64_t *offset)
{
	struct drm_gem_object *gem;

	gem = drm_gem_object_lookup(file, handle);
	if (!gem)
		return -ENOENT;

	*offset = drm_vma_node_offset_addr(&gem->vma_node);
	drm_gem_object_put(gem);
	return 0;
}
