/*
 * FreeBSD newbus, rman, bus_space, busdma and interrupt interfaces for
 * LinuxKPI on Redox. The backend keeps a small device tree (PCI functions
 * from pcid) and dispatches DEVMETHOD tables by method name, so LinuxKPI's
 * own PCI glue (linux_pci.c) runs unchanged.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#ifndef _REDOX_LKPI_BUS_H_
#define _REDOX_LKPI_BUS_H_

#include <redox/misc.h>

/* ---- kobj / driver method tables ---- */
typedef int (*kobjop_t)(void);
struct kobj_method { const char *name; kobjop_t func; };
typedef struct kobj_method kobj_method_t;
typedef struct kobj_method device_method_t;
#define DEVMETHOD(name, func) { #name, (kobjop_t)(func) }
#define DEVMETHOD_END { NULL, NULL }
#define KOBJMETHOD(name, func) DEVMETHOD(name, func)
#define KOBJMETHOD_END DEVMETHOD_END
struct kobj_class { const char *name; kobj_method_t *methods; size_t size; void *baseclasses; u_int refs; void *ops; };
typedef struct kobj_class driver_t;
typedef struct kobj_class *kobj_class_t;
#define DEFINE_CLASS_0(name, classvar, methods, size) driver_t classvar = { #name, methods, size }

typedef int device_probe_t(device_t dev);
typedef int device_attach_t(device_t dev);
typedef int device_detach_t(device_t dev);
typedef int device_shutdown_t(device_t dev);
typedef int device_suspend_t(device_t dev);
typedef int device_resume_t(device_t dev);
typedef void device_identify_t(driver_t *driver, device_t parent);
typedef int bus_child_present_t(device_t dev, device_t child);

#define BUS_PROBE_SPECIFIC 0
#define BUS_PROBE_VENDOR (-10)
#define BUS_PROBE_DEFAULT (-20)
#define BUS_PROBE_LOW_PRIORITY (-40)
#define BUS_PROBE_GENERIC (-100)
#define BUS_PROBE_HOOVER (-1000000)
#define BUS_PROBE_NOWILDCARD (-2000000000)
#define BUS_PASS_DEFAULT __INT_MAX__
#define BUS_PASS_ORDER_MIDDLE 5

void lkpi_driver_module(const char *busname, driver_t *driver);
#define DRIVER_MODULE(name, busname, driver, evh, arg) \
    __attribute__((constructor)) static void name##_##busname##_drvmod(void) { lkpi_driver_module(#busname, &(driver)); }
#define DRIVER_MODULE_ORDERED(name, busname, driver, evh, arg, order) DRIVER_MODULE(name, busname, driver, evh, arg)
#define EARLY_DRIVER_MODULE(name, busname, driver, evh, arg, pass) DRIVER_MODULE(name, busname, driver, evh, arg)
#define EARLY_DRIVER_MODULE_ORDERED(name, busname, driver, evh, arg, order, pass) DRIVER_MODULE(name, busname, driver, evh, arg)

/* ---- device_t ---- */
device_t device_add_child(device_t dev, const char *name, int unit);
device_t device_add_child_ordered(device_t dev, u_int order, const char *name, int unit);
#define DEVICE_UNIT_ANY (-1)
int device_delete_child(device_t dev, device_t child);
int device_delete_children(device_t dev);
device_t device_find_child(device_t dev, const char *classname, int unit);
int device_get_children(device_t dev, device_t **listp, int *countp);
device_t device_get_parent(device_t dev);
void *device_get_softc(device_t dev);
void device_set_softc(device_t dev, void *softc);
void device_free_softc(void *softc);
void device_claim_softc(device_t dev);
void *device_get_ivars(device_t dev);
void device_set_ivars(device_t dev, void *ivars);
driver_t *device_get_driver(device_t dev);
int device_set_driver(device_t dev, driver_t *driver);
devclass_t device_get_devclass(device_t dev);
const char *device_get_name(device_t dev);
const char *device_get_nameunit(device_t dev);
int device_get_unit(device_t dev);
const char *device_get_desc(device_t dev);
void device_set_desc(device_t dev, const char *desc);
void device_set_desc_copy(device_t dev, const char *desc);
void device_set_descf(device_t dev, const char *fmt, ...) __printflike(2, 3);
int device_printf(device_t dev, const char *fmt, ...) __printflike(2, 3);
int device_log(device_t dev, int pri, const char *fmt, ...) __printflike(3, 4);
int device_probe(device_t dev);
int device_attach(device_t dev);
int device_detach(device_t dev);
int device_probe_and_attach(device_t dev);
int device_shutdown(device_t dev);
int device_suspend(device_t dev);
int device_resume(device_t dev);
int device_is_attached(device_t dev);
int device_is_alive(device_t dev);
int device_is_enabled(device_t dev);
void device_quiet(device_t dev);
void device_verbose(device_t dev);
int device_is_quiet(device_t dev);
int device_get_flags(device_t dev);
void device_set_flags(device_t dev, uint32_t flags);
#define device_set_usb_desc(dev) ((void)0)
#define device_get_sysctl_ctx(dev) ((struct sysctl_ctx_list *)0)
#define device_get_sysctl_tree(dev) ((struct sysctl_oid *)0)
int device_get_mac_address(device_t dev, uint8_t *mac);
#define device_timestamp_compat 0
devclass_t devclass_find(const char *classname);
devclass_t devclass_create(const char *classname);
device_t devclass_get_device(devclass_t dc, int unit);
int devclass_get_maxunit(devclass_t dc);
const char *devclass_get_name(devclass_t dc);
int devclass_add_driver(devclass_t dc, driver_t *driver, int pass, devclass_t *dcp);
int devclass_delete_driver(devclass_t busclass, driver_t *driver);
void bus_topo_lock(void);
void bus_topo_unlock(void);
#define bus_topo_assert() ((void)0)
void bus_attach_children(device_t dev);
void bus_identify_children(device_t dev);
void bus_enumerate_hinted_children(device_t bus);
int bus_generic_attach(device_t dev);
int bus_generic_detach(device_t dev);
int bus_generic_suspend(device_t dev);
int bus_generic_resume(device_t dev);
int bus_generic_shutdown(device_t dev);
device_t bus_generic_add_child(device_t dev, u_int order, const char *name, int unit);
int bus_child_present(device_t child);
int bus_get_domain(device_t dev, int *domain);
#define BUS_ADD_CHILD(bus, order, name, unit) device_add_child_ordered((bus), (order), (name), (unit))
#define BUS_RESCAN(dev) 0

/* ---- rman / resources ---- */
typedef uint64_t rman_res_t;
struct resource;
/* resource_list(9): a device's assigned resources (BARs, IRQs). */
struct resource_list_entry {
	STAILQ_ENTRY(resource_list_entry) link;
	int type;
	int rid;
	struct resource *res;
	rman_res_t start;
	rman_res_t end;
	rman_res_t count;
	int flags;
};
STAILQ_HEAD(resource_list, resource_list_entry);
struct resource_list_entry *resource_list_find(struct resource_list *rl, int type, int rid);
struct resource_list_entry *resource_list_add(struct resource_list *rl, int type, int rid, rman_res_t start,
    rman_res_t end, rman_res_t count);
void resource_list_delete(struct resource_list *rl, int type, int rid);
#define SYS_RES_IRQ 1
#define SYS_RES_DRQ 2
#define SYS_RES_MEMORY 3
#define SYS_RES_IOPORT 4
#define RF_ALLOCATED 0x0001
#define RF_ACTIVE 0x0002
#define RF_SHAREABLE 0x0004
#define RF_PREFETCHABLE 0x0400
#define RF_UNMAPPED 0x0800
struct resource *bus_alloc_resource(device_t dev, int type, int *rid, rman_res_t start, rman_res_t end,
    rman_res_t count, u_int flags);
#define bus_alloc_resource_any(dev, type, rid, flags) bus_alloc_resource((dev), (type), (rid), 0, ~0ULL, 1, (flags))
int bus_release_resource(device_t dev, int type, int rid, struct resource *r);
int bus_activate_resource(device_t dev, int type, int rid, struct resource *r);
int bus_deactivate_resource(device_t dev, int type, int rid, struct resource *r);
int bus_translate_resource(device_t dev, int type, rman_res_t start, rman_res_t *newstart);
rman_res_t rman_get_start(struct resource *r);
rman_res_t rman_get_end(struct resource *r);
rman_res_t rman_get_size(struct resource *r);
int rman_get_rid(struct resource *r);
void *rman_get_virtual(struct resource *r);
bus_space_tag_t rman_get_bustag(struct resource *r);
bus_space_handle_t rman_get_bushandle(struct resource *r);

/* ---- bus_space: memory BARs are mapped; the handle is the address ---- */
#define BUS_SPACE_MAXADDR 0xFFFFFFFFFFFFFFFFULL
#define BUS_SPACE_MAXADDR_32BIT 0xFFFFFFFFULL
#define BUS_SPACE_MAXADDR_40BIT 0xFFFFFFFFFFULL
#define BUS_SPACE_MAXSIZE 0xFFFFFFFFFFFFFFFFULL
#define BUS_SPACE_MAXSIZE_32BIT 0xFFFFFFFFULL
#define BUS_SPACE_UNRESTRICTED (~0)
#define BUS_SPACE_BARRIER_READ 0x01
#define BUS_SPACE_BARRIER_WRITE 0x02
#define X86_BUS_SPACE_IO 0
#define X86_BUS_SPACE_MEM 1
#define _RLK_BS(W, T)                                                                          \
static inline T bus_space_read_##W(bus_space_tag_t t, bus_space_handle_t h, bus_size_t o)      \
{ (void)t; return *(volatile T *)(uintptr_t)(h + o); }                                         \
static inline void bus_space_write_##W(bus_space_tag_t t, bus_space_handle_t h, bus_size_t o, T v) \
{ (void)t; *(volatile T *)(uintptr_t)(h + o) = v; }
_RLK_BS(1, uint8_t)
_RLK_BS(2, uint16_t)
_RLK_BS(4, uint32_t)
_RLK_BS(8, uint64_t)
static inline void bus_space_barrier(bus_space_tag_t t, bus_space_handle_t h, bus_size_t o, bus_size_t l, int f)
{ (void)t; (void)h; (void)o; (void)l; (void)f; __atomic_thread_fence(__ATOMIC_SEQ_CST); }
#define bus_read_1(r, o) bus_space_read_1(0, rman_get_bushandle(r), (o))
#define bus_read_2(r, o) bus_space_read_2(0, rman_get_bushandle(r), (o))
#define bus_read_4(r, o) bus_space_read_4(0, rman_get_bushandle(r), (o))
#define bus_read_8(r, o) bus_space_read_8(0, rman_get_bushandle(r), (o))
#define bus_write_1(r, o, v) bus_space_write_1(0, rman_get_bushandle(r), (o), (v))
#define bus_write_2(r, o, v) bus_space_write_2(0, rman_get_bushandle(r), (o), (v))
#define bus_write_4(r, o, v) bus_space_write_4(0, rman_get_bushandle(r), (o), (v))
#define bus_write_8(r, o, v) bus_space_write_8(0, rman_get_bushandle(r), (o), (v))
#define bus_barrier(r, o, l, f) bus_space_barrier(0, 0, (o), (l), (f))

/* ---- busdma: no IOMMU on the SP3, bus address = physical address ---- */
typedef struct bus_dma_tag *bus_dma_tag_t;
typedef struct bus_dmamap *bus_dmamap_t;
typedef struct bus_dma_segment { bus_addr_t ds_addr; bus_size_t ds_len; } bus_dma_segment_t;
typedef int bus_dmasync_op_t;
typedef void bus_dmamap_callback_t(void *, bus_dma_segment_t *, int, int);
typedef void bus_dmamap_callback2_t(void *, bus_dma_segment_t *, int, bus_size_t, int);
typedef int bus_dma_filter_t(void *, bus_addr_t);
typedef void bus_dma_lock_t(void *, int);
#define BUS_DMA_WAITOK 0x00
#define BUS_DMA_NOWAIT 0x01
#define BUS_DMA_ALLOCNOW 0x02
#define BUS_DMA_COHERENT 0x04
#define BUS_DMA_ZERO 0x08
#define BUS_DMA_NOCACHE 0x100
#define BUS_DMA_NOWRITE 0x100
#define BUS_DMA_KEEP_PG_OFFSET 0x400
#define BUS_DMA_LOAD_MBUF 0x800
#define BUS_DMASYNC_PREREAD 1
#define BUS_DMASYNC_POSTREAD 2
#define BUS_DMASYNC_PREWRITE 4
#define BUS_DMASYNC_POSTWRITE 8
bus_dma_tag_t bus_get_dma_tag(device_t dev);
int bus_dma_tag_create(bus_dma_tag_t parent, bus_size_t alignment, bus_addr_t boundary, bus_addr_t lowaddr,
    bus_addr_t highaddr, bus_dma_filter_t *filtfunc, void *filtfuncarg, bus_size_t maxsize, int nsegments,
    bus_size_t maxsegsz, int flags, bus_dma_lock_t *lockfunc, void *lockfuncarg, bus_dma_tag_t *dmat);
int bus_dma_tag_destroy(bus_dma_tag_t dmat);
int bus_dmamap_create(bus_dma_tag_t dmat, int flags, bus_dmamap_t *mapp);
int bus_dmamap_destroy(bus_dma_tag_t dmat, bus_dmamap_t map);
int bus_dmamem_alloc(bus_dma_tag_t dmat, void **vaddr, int flags, bus_dmamap_t *mapp);
void bus_dmamem_free(bus_dma_tag_t dmat, void *vaddr, bus_dmamap_t map);
int bus_dmamap_load(bus_dma_tag_t dmat, bus_dmamap_t map, void *buf, bus_size_t buflen,
    bus_dmamap_callback_t *callback, void *callback_arg, int flags);
int bus_dmamap_load_phys(bus_dma_tag_t dmat, bus_dmamap_t map, vm_paddr_t paddr, bus_size_t buflen,
    int flags, bus_dma_segment_t *segs, int *segp);
void bus_dmamap_unload(bus_dma_tag_t dmat, bus_dmamap_t map);
void bus_dmamap_sync(bus_dma_tag_t dmat, bus_dmamap_t map, bus_dmasync_op_t op);
bool bus_dma_id_mapped(bus_dma_tag_t dmat, vm_paddr_t buf, bus_size_t buflen);
int bus_dma_tag_set_domain(bus_dma_tag_t dmat, int domain);
#define busdma_lock_mutex ((bus_dma_lock_t *)0)
#define _bus_dmamap_load_phys(t, m, p, l, f, s, sp) bus_dmamap_load_phys((t), (m), (p), (l), (f), (s), (sp))

/* ---- interrupts: an interrupt is a thread waiting on the irq scheme ---- */
typedef int driver_filter_t(void *);
typedef void driver_intr_t(void *);
#define FILTER_STRAY 0x01
#define FILTER_HANDLED 0x02
#define FILTER_SCHEDULE_THREAD 0x04
#define INTR_TYPE_TTY 1
#define INTR_TYPE_BIO 2
#define INTR_TYPE_NET 4
#define INTR_TYPE_CAM 8
#define INTR_TYPE_MISC 16
#define INTR_TYPE_CLK 32
#define INTR_TYPE_AV 64
#define INTR_EXCL 256
#define INTR_MPSAFE 512
#define INTR_ENTROPY 1024
#define INTR_MD1 4096
int bus_setup_intr(device_t dev, struct resource *r, int flags, driver_filter_t filter, driver_intr_t handler,
    void *arg, void **cookiep);
int bus_teardown_intr(device_t dev, struct resource *r, void *cookie);
int bus_bind_intr(device_t dev, struct resource *r, int cpu);
int bus_describe_intr(device_t dev, struct resource *irq, void *cookie, const char *fmt, ...);

/* Root of the backend device tree (pcid functions hang off a pci bus under it). */
extern device_t root_bus;

/* ---- bus methods called on a parent (dispatched by the backend) ---- */
struct resource *lkpi_bus_alloc_resource(device_t bus, device_t child, int type, int rid,
    rman_res_t start, rman_res_t end, rman_res_t count, u_int flags);
int lkpi_bus_release_resource(device_t bus, device_t child, struct resource *r);
int lkpi_bus_deactivate_resource(device_t bus, device_t child, struct resource *r);
#define BUS_ALLOC_RESOURCE(bus, child, type, rid, start, end, count, flags) \
    lkpi_bus_alloc_resource((bus), (child), (type), (rid), (start), (end), (count), (flags))
#define BUS_RELEASE_RESOURCE(bus, child, r) lkpi_bus_release_resource((bus), (child), (r))
#define BUS_DEACTIVATE_RESOURCE(bus, child, r) lkpi_bus_deactivate_resource((bus), (child), (r))
int device_print_prettyname(device_t dev);
struct resource *pci_reserve_map(device_t dev, device_t child, int type, int rid,
    rman_res_t start, rman_res_t end, rman_res_t count, u_int num, u_int flags);
bool pci_has_pme(device_t dev, uint32_t state);
bool is_pci_device(device_t dev);
void *vga_pci_map_bios(device_t dev, size_t *size);
void vga_pci_unmap_bios(device_t dev, void *bios);

/* ---- x86 port I/O (VGA registers); needs iopl in the driver ---- */
<<<<<<< ours
=======
#if defined(__x86_64__)
>>>>>>> theirs
static inline uint8_t inb(u_int port)
{
	uint8_t v;
	__asm__ volatile("inb %w1, %0" : "=a"(v) : "Nd"(port));
	return v;
}
static inline void outb(u_int port, uint8_t v)
{
	__asm__ volatile("outb %0, %w1" : : "a"(v), "Nd"(port));
}
<<<<<<< ours
=======
#endif
>>>>>>> theirs

#endif
