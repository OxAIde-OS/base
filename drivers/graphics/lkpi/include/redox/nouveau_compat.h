/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Linux APIs newer than the LinuxKPI snapshot that the vendored nouveau (Linux master)
 * uses, plus Tegra platform helpers. Force-included when building ../nouveau/src
 * (check-nouveau.sh); nothing here changes the DRM core glue.
 */
#ifndef _REDOX_NOUVEAU_COMPAT_H_
#define _REDOX_NOUVEAU_COMPAT_H_

#include <linux/slab.h>
#include <linux/overflow.h>
#include <linux/refcount.h>
#include <linux/mutex.h>
#include <linux/list.h>
#include <linux/i2c.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/ioport.h>
#include <linux/platform_device.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/hrtimer.h>
#include <linux/sched.h>

/* Linux APIs the nouveau DRM layer (nouveau_*.c) uses and LinuxKPI lacks. */
#ifndef unrcu_pointer
#define unrcu_pointer(p) ((__typeof__(p))(uintptr_t)(p))
#endif
/* alloc_workqueue(fmt, flags, max_active, args...): the printf-style name is only a label here. */
#undef alloc_workqueue
#define alloc_workqueue(name, flags, max_active, ...) \
	linux_create_workqueue_common(name, max_active)

/* Platform match data comes from our own Tegra probe (src/tegra), not the device tree. */
static inline const void *
of_device_get_match_data(const struct device *dev)
{
	return NULL;
}

/* TTM API of newer kernels used by nouveau master's bo/gem code, mapped onto the 6.14-level TTM in drm-kmod. */
#ifndef ttm_bo_fini
#define ttm_bo_fini(bo) ttm_bo_put(bo)
#endif
#ifndef ttm_bo_setup_export
#define ttm_bo_setup_export(bo, ctx) 0
#endif

/* Newer kernel APIs used by nouveau master's channel/abi16/exec/gem code (drm-kmod core is at the 6.14 level). */
#ifndef __member_size
#define __member_size(p) __builtin_object_size(p, 1)
#endif
/* 6.14 drm_sched_entity_fini() flushes and then kills the queue itself; master calls _kill() first. */
#define drm_sched_entity_kill(entity) do { (void)(entity); } while (0)
#define DRM_GPU_SCHED_STAT_RESET DRM_GPU_SCHED_STAT_NOMINAL
#define vma_get_page_prot(vma) vm_get_page_prot((vma)->vm_flags)

#ifndef WQ_MAX_ACTIVE
#define WQ_MAX_ACTIVE 2048
#endif
/* Sleep for a relative ktime with usleep_range. */
static inline int
schedule_hrtimeout(ktime_t *expires, const enum hrtimer_mode mode)
{
	s64 ns = ktime_to_ns(*expires);

	/* LinuxKPI has only HRTIMER_MODE_REL, which is what nouveau passes. */
	if (ns > 0)
		usleep_range(ns / 1000, ns / 1000 + 50);
	set_current_state(TASK_RUNNING);
	return 0;
}

/* Linux's TRAILING_OVERLAP(): a struct whose NAME member (TYPE with a flexible array FLEX) overlays MEMBERS. */
#ifndef TRAILING_OVERLAP
#define TRAILING_OVERLAP(TYPE, NAME, FLEX, ...) \
	struct { \
		union { \
			TYPE NAME; \
			struct { \
				unsigned char __offset_to_##FLEX[offsetof(TYPE, FLEX)]; \
				__VA_ARGS__ \
			}; \
		}; \
	}
#endif

/* LinuxKPI's kmalloc_objs() passes one argument to size_mul(). */
#undef kmalloc_objs
#define kmalloc_objs(_p, _n, ...) \
    kmalloc(size_mul((_n), sizeof(typeof(_p))), default_gfp(__VA_ARGS__))
#define kvmalloc_obj(_p, ...) kvmalloc(sizeof(typeof(_p)), default_gfp(__VA_ARGS__))
#define kvzalloc_obj(_p, ...) kvzalloc(sizeof(typeof(_p)), default_gfp(__VA_ARGS__))
#define kvmalloc_objs(_p, _n, ...) kvmalloc(size_mul((_n), sizeof(typeof(_p))), default_gfp(__VA_ARGS__))
#define kvzalloc_objs(_p, _n, ...) kvzalloc(size_mul((_n), sizeof(typeof(_p))), default_gfp(__VA_ARGS__))

static inline bool
refcount_dec_not_one(refcount_t *r)
{
	int old = atomic_read(r);

	for (;;) {
		if (old == 1)
			return false;
		if (atomic_cmpxchg(r, old, old - 1) == old)
			return true;
		old = atomic_read(r);
	}
}

static inline bool
refcount_dec_and_mutex_lock(refcount_t *r, struct mutex *lock)
{
	if (refcount_dec_not_one(r))
		return false;
	mutex_lock(lock);
	if (!refcount_dec_and_test(r)) {
		mutex_unlock(lock);
		return false;
	}
	return true;
}

static inline void
list_rotate_left(struct list_head *head)
{
	if (!list_empty(head))
		list_move_tail(head->next, head);
}

#ifndef dma_wmb
#define dma_wmb() __asm__ __volatile__("dmb oshst" ::: "memory")
#endif

struct i2c_board_info {
	char type[20];
	unsigned short flags;
	unsigned short addr;
	void *platform_data;
};

#define pci_disable_rom(dev) do { (void)(dev); } while (0)
#define pci_enable_rom(dev) 0
#ifndef IORESOURCE_MEM_64
#define IORESOURCE_MEM_64 0x00100000
#endif

/* nvkm i2c: bit-banged algorithm lives in i2c-algo-bit; not provided by LinuxKPI. */
extern const struct i2c_algorithm i2c_bit_algo;

/* Not in LinuxKPI: kernel module loading by request_module() (no loadable modules here). */
struct thread;
int kern_kldload(struct thread *td, const char *file, int *fileid);

/* No IOMMU domain is created on this platform (iommu_bit = 0): these are never reached. */
struct iommu_domain;
size_t iommu_unmap(struct iommu_domain *domain, unsigned long iova, size_t size);
int iommu_map(struct iommu_domain *domain, unsigned long iova, unsigned long paddr, size_t size,
    int prot, unsigned int gfp);
#define dma_need_sync(dev, addr) false
#define IOMMU_READ 1
#define IOMMU_WRITE 2
#define IOMMU_CACHE 4
#define IOMMU_NOEXEC 8
struct i2c_client *i2c_new_client_device(struct i2c_adapter *adap, struct i2c_board_info const *info);

/*
 * Platform devices have no bus_dma state in LinuxKPI (dma_priv is created for PCI devices only), so
 * dma_set_mask() on the GPU's platform device would fail. The shim records the mask; real DMA
 * (instmem, firmware, ACR) needs a dma tag for this device and is a later step.
 */
int lkpi_tegra_dma_set_mask(struct device *dev, u64 mask);
#define dma_set_mask(dev, mask) lkpi_tegra_dma_set_mask(dev, mask)
#define dma_set_mask_and_coherent(dev, mask) lkpi_tegra_dma_set_mask(dev, mask)

/*
 * DMA API of the GPU's platform device: no IOMMU is configured (the SMMU is untouched), so the GPU
 * address of a buffer is its physical address. Memory comes from the host DMA allocator.
 */
dma_addr_t lkpi_tegra_dma_map_page(struct device *dev, struct page *page, size_t off, size_t size);
void *lkpi_tegra_dma_alloc(struct device *dev, size_t size, dma_addr_t *handle);
void lkpi_tegra_dma_free(struct device *dev, size_t size, void *va);
#undef dma_map_page
#define dma_map_page(dev, page, off, size, dir) lkpi_tegra_dma_map_page(dev, page, off, size)
#undef dma_unmap_page
#define dma_unmap_page(dev, addr, size, dir) do { (void)(dev); (void)(addr); } while (0)
#undef dma_mapping_error
#define dma_mapping_error(dev, addr) ((addr) == 0)
#undef dma_alloc_coherent
#define dma_alloc_coherent(dev, size, handle, gfp) lkpi_tegra_dma_alloc(dev, size, handle)
#undef dma_alloc_attrs
#define dma_alloc_attrs(dev, size, handle, gfp, attrs) lkpi_tegra_dma_alloc(dev, size, handle)
#undef dma_alloc_noncoherent
#define dma_alloc_noncoherent(dev, size, handle, dir, gfp) lkpi_tegra_dma_alloc(dev, size, handle)
#undef dma_free_coherent
#define dma_free_coherent(dev, size, va, handle) lkpi_tegra_dma_free(dev, size, va)
#undef dma_free_attrs
#define dma_free_attrs(dev, size, va, handle, attrs) lkpi_tegra_dma_free(dev, size, va)
#undef dma_free_noncoherent
#define dma_free_noncoherent(dev, size, va, handle, dir) lkpi_tegra_dma_free(dev, size, va)
#undef dma_sync_single_for_device
#define dma_sync_single_for_device(dev, addr, size, dir) __asm__ __volatile__("dsb sy" ::: "memory")
#undef dma_sync_single_for_cpu
#define dma_sync_single_for_cpu(dev, addr, size, dir) __asm__ __volatile__("dsb sy" ::: "memory")

/* Regulator consumer API (LinuxKPI's consumer.h is empty); implemented by tegra_shim.c. */
struct regulator;
struct regulator *devm_regulator_get(struct device *dev, const char *id);
struct regulator *regulator_get(struct device *dev, const char *id);
void regulator_put(struct regulator *r);
int regulator_enable(struct regulator *r);
int regulator_disable(struct regulator *r);
int regulator_get_voltage(struct regulator *r);
int regulator_set_voltage(struct regulator *r, int min_uV, int max_uV);

/* Platform devices created by tegra_shim.c carry their resources in a wrapper object. */
struct platform_device;
struct resource;
struct resource *platform_get_resource(struct platform_device *pdev, unsigned int type, unsigned int num);
int platform_get_irq_byname(struct platform_device *pdev, const char *name);
void *devm_platform_ioremap_resource(struct platform_device *pdev, unsigned int index);
enum dev_dma_attr { DEV_DMA_NOT_SUPPORTED, DEV_DMA_NON_COHERENT, DEV_DMA_COHERENT };
enum dev_dma_attr device_get_dma_attr(const struct device *dev);

/* struct device has no pm_domain in LinuxKPI; the BPMP owns the power domain (tegra_shim.c). */
struct device;
bool lkpi_tegra_has_pm_domain(struct device *dev);


/*
 * The GPU's interrupts are GIC SPIs reached through the kernel irq scheme (not a bus resource):
 * platform_get_irq_byname() returns the SPI number and request_irq()/free_irq() go to the shim.
 */
#include <linux/interrupt.h>
int lkpi_tegra_request_irq(unsigned int irq, irq_handler_t handler, unsigned long flags,
    const char *name, void *arg);
void lkpi_tegra_free_irq(unsigned int irq, void *arg);
#undef request_irq
#undef free_irq
#define request_irq(irq, h, fl, name, arg) lkpi_tegra_request_irq(irq, h, fl, name, arg)
#define free_irq(irq, arg) lkpi_tegra_free_irq(irq, arg)


/* nvkm debug/trace messages go through dev_dbg(); make them visible for bring-up */
#include <linux/device.h>
#undef dev_dbg
#define dev_dbg(dev, fmt, ...) dev_info(dev, fmt, ##__VA_ARGS__)

#endif
