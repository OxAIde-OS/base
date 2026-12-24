/*
 * newbus(9) for LinuxKPI on Redox: a small device tree with method tables
 * dispatched by name, plus the PCI bus and its device accessors.
 *
 * Tree:  root0 -> pci0 -> one child per PCI function the daemon was given
 *        (from pcid). A display-class function becomes vgapci<N>, whose
 *        attach adds a "drmn" child, as FreeBSD's vga_pci does: LinuxKPI
 *        registers DRM PCI drivers (named "drmn") on the vgapci devclass.
 *
 * Probing follows subr_bus.c: candidates are the drivers registered on the
 * parent's devclass (only the one whose name matches when the child already
 * has a devclass); the softc is allocated before probe; the highest probe
 * value <= 0 wins; adding a driver to a devclass re-probes the driverless
 * children of every attached bus of that class.
 *
 * Copyright (c) 2026 the Redox SP3 port authors. SPDX-License-Identifier: MIT
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <redox/kern.h>
#include <redox/misc.h>
#include <redox/bus.h>
#include <dev/pci/pcireg.h>
#include <dev/pci/pcivar.h>
#include <dev/pci/pci_private.h>
#include <pcib_if.h>

#include "lkpi_host.h"
#include "lkpi_kern.h"

enum dev_state { DS_NOTPRESENT, DS_ALIVE, DS_ATTACHED };

struct driverlink {
	TAILQ_ENTRY(driverlink) link;
	driver_t *driver;
	int pass;
};

struct devclass {
	TAILQ_ENTRY(devclass) link;
	char *name;
	TAILQ_HEAD(, driverlink) drivers;
	device_t *devices;	/* by unit */
	int maxunit;
};

struct _device {
	TAILQ_ENTRY(_device) link;	/* in parent's children */
	TAILQ_HEAD(, _device) children;
	device_t parent;
	devclass_t devclass;
	int unit;
	u_int order;
	char nameunit[32];
	driver_t *driver;
	void *softc;
	int softc_static;		/* set by device_set_softc: not ours to free */
	void *ivars;
	char *desc;
	int desc_alloc;
	uint32_t flags;
	enum dev_state state;
	int quiet;
	struct resource_list *rl;	/* allocated resources (PCI children) */
};

static TAILQ_HEAD(, devclass) devclasses = TAILQ_HEAD_INITIALIZER(devclasses);
static struct sx topo_lock;
device_t root_bus;
static device_t pci_bus;

/* ---- kobj method lookup ---- */

static kobjop_t
kobj_find(kobj_class_t cls, const char *name)
{
	kobj_method_t *m;
	kobj_class_t *base;

	if (cls == NULL)
		return NULL;
	for (m = cls->methods; m != NULL && m->name != NULL; m++)
		if (strcmp(m->name, name) == 0)
			return m->func;
	for (base = cls->baseclasses; base != NULL && *base != NULL; base++) {
		kobjop_t f = kobj_find(*base, name);

		if (f != NULL)
			return f;
	}
	return NULL;
}

kobjop_t
lkpi_kobj_find(device_t dev, const char *name)
{
	return kobj_find(dev->driver, name);
}

#define CALL(dev, name, type, dflt, ...) ({					\
	kobjop_t _f = kobj_find((dev)->driver, name);				\
	_f != NULL ? ((type)_f)(__VA_ARGS__) : (dflt);				\
})

/* ---- devclasses ---- */

devclass_t
devclass_find(const char *name)
{
	devclass_t dc;

	if (name == NULL)
		return NULL;
	TAILQ_FOREACH(dc, &devclasses, link)
		if (strcmp(dc->name, name) == 0)
			return dc;
	return NULL;
}

devclass_t
devclass_create(const char *name)
{
	devclass_t dc = devclass_find(name);

	if (dc != NULL || name == NULL)
		return dc;
	dc = lkpi_bsd_malloc(sizeof(*dc), M_WAITOK | M_ZERO);
	dc->name = lkpi_bsd_strdup(name, M_WAITOK);
	TAILQ_INIT(&dc->drivers);
	TAILQ_INSERT_TAIL(&devclasses, dc, link);
	return dc;
}

const char *
devclass_get_name(devclass_t dc)
{
	return dc->name;
}

device_t
devclass_get_device(devclass_t dc, int unit)
{
	if (dc == NULL || unit < 0 || unit >= dc->maxunit)
		return NULL;
	return dc->devices[unit];
}

int
devclass_get_maxunit(devclass_t dc)
{
	return dc == NULL ? -1 : dc->maxunit;
}

static int
devclass_add_device(devclass_t dc, device_t dev, int unit)
{
	if (unit < 0) {
		for (unit = 0; unit < dc->maxunit; unit++)
			if (dc->devices[unit] == NULL)
				break;
	} else if (unit < dc->maxunit && dc->devices[unit] != NULL) {
		return EEXIST;
	}
	if (unit >= dc->maxunit) {
		int n = unit + 8;

		dc->devices = lkpi_bsd_realloc(dc->devices, (size_t)n * sizeof(device_t), M_WAITOK);
		memset(dc->devices + dc->maxunit, 0, (size_t)(n - dc->maxunit) * sizeof(device_t));
		dc->maxunit = n;
	}
	dc->devices[unit] = dev;
	dev->devclass = dc;
	dev->unit = unit;
	snprintf(dev->nameunit, sizeof(dev->nameunit), "%s%d", dc->name, unit);
	return 0;
}

static void
devclass_remove_device(device_t dev)
{
	devclass_t dc = dev->devclass;

	if (dc != NULL && dev->unit >= 0 && dev->unit < dc->maxunit && dc->devices[dev->unit] == dev)
		dc->devices[dev->unit] = NULL;
	dev->devclass = NULL;
	dev->unit = -1;
	dev->nameunit[0] = '\0';
}

static void bus_driver_added(device_t bus, driver_t *driver);

int
devclass_add_driver(devclass_t dc, driver_t *driver, int pass, devclass_t *dcp)
{
	struct driverlink *dl;
	int i;

	dl = lkpi_bsd_malloc(sizeof(*dl), M_WAITOK | M_ZERO);
	dl->driver = driver;
	dl->pass = pass;
	TAILQ_INSERT_TAIL(&dc->drivers, dl, link);
	driver->refs++;
	if (dcp != NULL)
		*dcp = devclass_create(driver->name);
	else
		devclass_create(driver->name);
	for (i = 0; i < dc->maxunit; i++)
		if (dc->devices[i] != NULL && dc->devices[i]->state == DS_ATTACHED)
			bus_driver_added(dc->devices[i], driver);
	return 0;
}

int
devclass_delete_driver(devclass_t dc, driver_t *driver)
{
	struct driverlink *dl;
	int i;

	TAILQ_FOREACH(dl, &dc->drivers, link)
		if (dl->driver == driver)
			break;
	if (dl == NULL)
		return ENOENT;
	for (i = 0; i < dc->maxunit; i++) {
		device_t bus = dc->devices[i];
		device_t child;

		if (bus == NULL)
			continue;
		TAILQ_FOREACH(child, &bus->children, link) {
			if (child->driver == driver) {
				int error = device_detach(child);

				if (error != 0)
					return error;
			}
		}
	}
	TAILQ_REMOVE(&dc->drivers, dl, link);
	lkpi_bsd_free(dl);
	driver->refs--;
	return 0;
}

/* ---- devices ---- */

static device_t
make_device(device_t parent, const char *name, int unit)
{
	device_t dev = lkpi_bsd_malloc(sizeof(*dev), M_WAITOK | M_ZERO);

	TAILQ_INIT(&dev->children);
	dev->parent = parent;
	dev->unit = -1;
	if (name != NULL)
		devclass_add_device(devclass_create(name), dev, unit);
	return dev;
}

device_t
device_add_child_ordered(device_t parent, u_int order, const char *name, int unit)
{
	device_t dev = make_device(parent, name, unit), it;

	dev->order = order;
	TAILQ_FOREACH(it, &parent->children, link)
		if (it->order > order)
			break;
	if (it != NULL)
		TAILQ_INSERT_BEFORE(it, dev, link);
	else
		TAILQ_INSERT_TAIL(&parent->children, dev, link);
	return dev;
}

device_t
device_add_child(device_t parent, const char *name, int unit)
{
	return device_add_child_ordered(parent, 0, name, unit);
}

device_t
bus_generic_add_child(device_t dev, u_int order, const char *name, int unit)
{
	return device_add_child_ordered(dev, order, name, unit);
}

static void
free_softc(device_t dev)
{
	if (dev->softc != NULL && !dev->softc_static)
		lkpi_bsd_free(dev->softc);
	dev->softc = NULL;
	dev->softc_static = 0;
}

int
device_set_driver(device_t dev, driver_t *driver)
{
	if (dev->driver == driver)
		return 0;
	free_softc(dev);
	dev->driver = driver;
	if (driver != NULL && driver->size > 0)
		dev->softc = lkpi_bsd_malloc(driver->size, M_WAITOK | M_ZERO);
	return 0;
}

int
device_delete_child(device_t parent, device_t child)
{
	device_t gc;
	int error;

	while ((gc = TAILQ_FIRST(&child->children)) != NULL) {
		error = device_delete_child(child, gc);
		if (error != 0)
			return error;
	}
	if (child->state == DS_ATTACHED && (error = device_detach(child)) != 0)
		return error;
	device_set_driver(child, NULL);
	devclass_remove_device(child);
	TAILQ_REMOVE(&parent->children, child, link);
	if (child->desc_alloc)
		lkpi_bsd_free(child->desc);
	lkpi_bsd_free(child);
	return 0;
}

int
device_delete_children(device_t dev)
{
	device_t child;
	int error;

	while ((child = TAILQ_FIRST(&dev->children)) != NULL)
		if ((error = device_delete_child(dev, child)) != 0)
			return error;
	return 0;
}

device_t
device_find_child(device_t dev, const char *classname, int unit)
{
	device_t child;

	TAILQ_FOREACH(child, &dev->children, link)
		if (child->devclass != NULL && strcmp(child->devclass->name, classname) == 0 &&
		    (unit == -1 || child->unit == unit))
			return child;
	return NULL;
}

int
device_get_children(device_t dev, device_t **listp, int *countp)
{
	device_t child, *list;
	int n = 0;

	TAILQ_FOREACH(child, &dev->children, link)
		n++;
	list = lkpi_bsd_malloc((size_t)(n ? n : 1) * sizeof(device_t), M_WAITOK | M_ZERO);
	n = 0;
	TAILQ_FOREACH(child, &dev->children, link)
		list[n++] = child;
	*listp = list;
	*countp = n;
	return 0;
}

device_t device_get_parent(device_t dev) { return dev->parent; }
void *device_get_softc(device_t dev) { return dev->softc; }
void *device_get_ivars(device_t dev) { return dev->ivars; }
void device_set_ivars(device_t dev, void *ivars) { dev->ivars = ivars; }
driver_t *device_get_driver(device_t dev) { return dev->driver; }
devclass_t device_get_devclass(device_t dev) { return dev->devclass; }
int device_get_unit(device_t dev) { return dev->unit; }
const char *device_get_desc(device_t dev) { return dev->desc; }
int device_is_attached(device_t dev) { return dev->state == DS_ATTACHED; }
int device_is_alive(device_t dev) { return dev->state >= DS_ALIVE; }
int device_is_enabled(device_t dev) { (void)dev; return 1; }
void device_quiet(device_t dev) { dev->quiet = 1; }
void device_verbose(device_t dev) { dev->quiet = 0; }
int device_is_quiet(device_t dev) { return dev->quiet; }
int device_get_flags(device_t dev) { return (int)dev->flags; }
void device_set_flags(device_t dev, uint32_t flags) { dev->flags = flags; }

void
device_set_softc(device_t dev, void *softc)
{
	free_softc(dev);
	dev->softc = softc;
	dev->softc_static = softc != NULL;
}

void
device_free_softc(void *softc)
{
	lkpi_bsd_free(softc);
}

void
device_claim_softc(device_t dev)
{
	dev->softc_static = 1;
}

const char *
device_get_name(device_t dev)
{
	return dev->devclass != NULL ? dev->devclass->name : NULL;
}

const char *
device_get_nameunit(device_t dev)
{
	return dev->nameunit[0] ? dev->nameunit : "?";
}

static void
set_desc(device_t dev, const char *desc, bool copy)
{
	if (dev->desc_alloc)
		lkpi_bsd_free(dev->desc);
	dev->desc_alloc = copy && desc != NULL;
	dev->desc = copy && desc != NULL ? lkpi_bsd_strdup(desc, M_WAITOK) : __DECONST(char *, desc);
}

void device_set_desc(device_t dev, const char *desc) { set_desc(dev, desc, false); }
void device_set_desc_copy(device_t dev, const char *desc) { set_desc(dev, desc, true); }

void
device_set_descf(device_t dev, const char *fmt, ...)
{
	char buf[128];
	__va_list ap;

	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	set_desc(dev, buf, true);
}

int
device_print_prettyname(device_t dev)
{
	return printf("%s: ", device_get_nameunit(dev));
}

int
device_printf(device_t dev, const char *fmt, ...)
{
	__va_list ap;
	int n;

	n = device_print_prettyname(dev);
	va_start(ap, fmt);
	n += vprintf(fmt, ap);
	va_end(ap);
	return n;
}

int
device_log(device_t dev, int pri, const char *fmt, ...)
{
	__va_list ap;
	int n;

	(void)pri;
	n = device_print_prettyname(dev);
	va_start(ap, fmt);
	n += vprintf(fmt, ap);
	va_end(ap);
	return n;
}

int
device_get_mac_address(device_t dev, uint8_t *mac)
{
	(void)dev;
	(void)mac;
	return ENXIO;
}

/* ---- probe / attach ---- */

int
device_probe(device_t dev)
{
	devclass_t busdc;
	struct driverlink *dl;
	driver_t *best = NULL;
	int bestpri = 0, last_was_best = 0;
	bool fixed = dev->devclass != NULL;

	if (dev->state >= DS_ALIVE)
		return 0;
	if (dev->parent == NULL || (busdc = dev->parent->devclass) == NULL)
		return ENXIO;
	TAILQ_FOREACH(dl, &busdc->drivers, link) {
		int pri;

		if (fixed && strcmp(dl->driver->name, dev->devclass->name) != 0)
			continue;
		device_set_driver(dev, dl->driver);
		pri = CALL(dev, "device_probe", device_probe_t *, 0, dev);
		last_was_best = 0;
		if (pri > 0)
			continue;
		if (best == NULL || pri > bestpri) {
			best = dl->driver;
			bestpri = pri;
			last_was_best = 1;
		}
	}
	if (best == NULL) {
		device_set_driver(dev, NULL);
		return ENXIO;
	}
	if (!last_was_best) {
		device_set_driver(dev, best);
		CALL(dev, "device_probe", device_probe_t *, 0, dev);
	}
	if (!fixed)
		devclass_add_device(devclass_create(best->name), dev, -1);
	dev->state = DS_ALIVE;
	return 0;
}

int
device_attach(device_t dev)
{
	int error;

	error = CALL(dev, "device_attach", device_attach_t *, 0, dev);
	if (error != 0) {
		device_printf(dev, "attach returned %d\n", error);
		device_set_driver(dev, NULL);
		dev->state = DS_NOTPRESENT;
		return error;
	}
	dev->state = DS_ATTACHED;
	if (!dev->quiet && dev->desc != NULL)
		device_printf(dev, "<%s>\n", dev->desc);
	return 0;
}

int
device_probe_and_attach(device_t dev)
{
	int error;

	if (dev->state >= DS_ALIVE)
		return 0;
	error = device_probe(dev);
	if (error != 0)
		return error;
	return device_attach(dev);
}

int
device_detach(device_t dev)
{
	int error;

	if (dev->state != DS_ATTACHED)
		return 0;
	error = CALL(dev, "device_detach", device_detach_t *, 0, dev);
	if (error != 0)
		return error;
	dev->state = DS_NOTPRESENT;
	device_set_driver(dev, NULL);
	return 0;
}

#define SIMPLE_METHOD(fn, name, type)						\
int fn(device_t dev)								\
{										\
	return dev->state == DS_ATTACHED ? CALL(dev, name, type, 0, dev) : 0;	\
}
SIMPLE_METHOD(device_shutdown, "device_shutdown", device_shutdown_t *)
SIMPLE_METHOD(device_suspend, "device_suspend", device_suspend_t *)
SIMPLE_METHOD(device_resume, "device_resume", device_resume_t *)

void
bus_identify_children(device_t bus)
{
	struct driverlink *dl;

	if (bus->devclass == NULL)
		return;
	TAILQ_FOREACH(dl, &bus->devclass->drivers, link) {
		kobjop_t f = kobj_find(dl->driver, "device_identify");

		if (f != NULL)
			((device_identify_t *)f)(dl->driver, bus);
	}
}

void
bus_attach_children(device_t bus)
{
	device_t child;

	TAILQ_FOREACH(child, &bus->children, link)
		device_probe_and_attach(child);
}

void
bus_enumerate_hinted_children(device_t bus)
{
	(void)bus;
}

int
bus_generic_attach(device_t dev)
{
	bus_attach_children(dev);
	return 0;
}

#define GENERIC_ALL(fn, each)							\
int fn(device_t dev)								\
{										\
	device_t child;								\
	int error;								\
										\
	TAILQ_FOREACH(child, &dev->children, link)				\
		if ((error = each(child)) != 0)					\
			return error;						\
	return 0;								\
}
GENERIC_ALL(bus_generic_detach, device_detach)
GENERIC_ALL(bus_generic_suspend, device_suspend)
GENERIC_ALL(bus_generic_resume, device_resume)
GENERIC_ALL(bus_generic_shutdown, device_shutdown)

/* BUS_DRIVER_ADDED: identify, then try the new driver on driverless children. */
static void
bus_driver_added(device_t bus, driver_t *driver)
{
	kobjop_t ident = kobj_find(driver, "device_identify");
	device_t child;

	if (ident != NULL)
		((device_identify_t *)ident)(driver, bus);
	TAILQ_FOREACH(child, &bus->children, link)
		if (child->state == DS_NOTPRESENT)
			device_probe_and_attach(child);
}

int
bus_child_present(device_t child)
{
	(void)child;
	return 1;
}

int
bus_get_domain(device_t dev, int *domain)
{
	(void)dev;
	*domain = 0;
	return 0;
}

void
bus_topo_lock(void)
{
	sx_xlock(&topo_lock);
}

void
bus_topo_unlock(void)
{
	sx_xunlock(&topo_lock);
}

/* ---- DRIVER_MODULE: recorded from constructors, registered at init ---- */

static struct { const char *bus; driver_t *driver; } drvmods[64];
static int ndrvmods;

void
lkpi_driver_module(const char *busname, driver_t *driver)
{
	if (ndrvmods == (int)nitems(drvmods)) {
		static const char msg[] = "lkpi: too many DRIVER_MODULEs\n";
		lkpi_host_write(msg, sizeof(msg) - 1);
		lkpi_host_abort();
	}
	drvmods[ndrvmods].bus = busname;
	drvmods[ndrvmods].driver = driver;
	ndrvmods++;
}

/* ---- the PCI bus and vgapci ---- */

static int
vgapci_probe(device_t dev)
{
	device_set_desc(dev, "VGA-compatible display");
	return BUS_PROBE_GENERIC;
}

static int
vgapci_attach(device_t dev)
{
	bus_identify_children(dev);
	device_add_child(dev, "drmn", DEVICE_UNIT_ANY);
	bus_attach_children(dev);
	return 0;
}

static device_method_t vgapci_methods[] = {
	DEVMETHOD(device_probe, vgapci_probe),
	DEVMETHOD(device_attach, vgapci_attach),
	DEVMETHOD(device_detach, bus_generic_detach),
	DEVMETHOD(bus_add_child, bus_generic_add_child),
	DEVMETHOD_END
};
static driver_t vgapci_driver = { "vgapci", vgapci_methods, 0 };

/*
 * The PCI function a device sits on. Children of the function (drmn under
 * vgapci) read its ivars, as FreeBSD's vgapci forwards BUS_READ_IVAR.
 */
static struct pci_devinfo *
dinfo_of(device_t dev)
{
	while (dev != NULL && device_get_parent(dev) != pci_bus)
		dev = device_get_parent(dev);
	if (dev == NULL)
		panic("lkpi: PCI accessor on a device that is not under pci0");
	return dev->ivars;
}

struct lkpi_pci_func {
	void *host;		/* host-side handle for config space / BARs */
};

/*
 * Add a PCI function handed to the daemon (by pcid) and attach drivers.
 * cfg is the function's 256-byte config header; host is passed back to
 * the lkpi_host_pci_* hooks.
 */
device_t
lkpi_pci_add_function(const uint8_t *cfg, uint32_t domain, uint8_t bus, uint8_t slot, uint8_t func, void *host)
{
	struct pci_devinfo *d = lkpi_bsd_malloc(sizeof(*d), M_WAITOK | M_ZERO);
	device_t dev;

#define C8(o) (cfg[(o)])
#define C16(o) ((uint16_t)(cfg[(o)] | cfg[(o) + 1] << 8))
	d->cfg.vendor = C16(PCIR_VENDOR);
	d->cfg.device = C16(PCIR_DEVICE);
	d->cfg.cmdreg = C16(PCIR_COMMAND);
	d->cfg.statreg = C16(PCIR_STATUS);
	d->cfg.revid = C8(PCIR_REVID);
	d->cfg.progif = C8(PCIR_PROGIF);
	d->cfg.subclass = C8(PCIR_SUBCLASS);
	d->cfg.baseclass = C8(PCIR_CLASS);
	d->cfg.hdrtype = C8(PCIR_HDRTYPE) & PCIM_HDRTYPE;
	d->cfg.subvendor = C16(PCIR_SUBVEND_0);
	d->cfg.subdevice = C16(PCIR_SUBDEV_0);
	d->cfg.intpin = C8(PCIR_INTPIN);
	d->cfg.intline = C8(PCIR_INTLINE);
	d->cfg.domain = domain;
	d->cfg.bus = bus;
	d->cfg.slot = slot;
	d->cfg.func = func;
	/* Capability list: MSI, MSI-X, PCIe. */
	if (C16(PCIR_STATUS) & PCIM_STATUS_CAPPRESENT) {
		uint8_t p = C8(PCIR_CAP_PTR) & ~3;
		int guard = 48;

		while (p >= 0x40 && guard-- > 0) {
			switch (C8(p)) {
			case PCIY_MSI:
				d->cfg.msi.msi_location = p;
				d->cfg.msi.msi_ctrl = C16(p + PCIR_MSI_CTRL);
				d->cfg.msi.msi_msgnum = 1 << ((d->cfg.msi.msi_ctrl & PCIM_MSICTRL_MMC_MASK) >> 1);
				break;
			case PCIY_MSIX:
				d->cfg.msix.msix_location = p;
				d->cfg.msix.msix_ctrl = C16(p + PCIR_MSIX_CTRL);
				d->cfg.msix.msix_msgnum = (d->cfg.msix.msix_ctrl & PCIM_MSIXCTRL_TABLE_SIZE) + 1;
				break;
			case PCIY_EXPRESS:
				d->cfg.pcie.pcie_location = p;
				d->cfg.pcie.pcie_flags = C16(p + PCIER_FLAGS);
				d->cfg.pcie.pcie_type = d->cfg.pcie.pcie_flags & PCIEM_FLAGS_TYPE;
				break;
			}
			p = C8(p + 1) & ~3;
		}
	}
#undef C8
#undef C16
	STAILQ_INIT(&d->resources);
	d->lkpi_host = host;

	bus_topo_lock();
	dev = device_add_child(pci_bus, d->cfg.baseclass == PCIC_DISPLAY ? "vgapci" : NULL, DEVICE_UNIT_ANY);
	dev->ivars = d;
	lkpi_intel_stolen_probe(dev);	/* i915 reads it in its probe */
	device_probe_and_attach(dev);
	bus_topo_unlock();
	return dev;
}

/* Intel stolen memory (FreeBSD reads it in its early PCI quirks). */

vm_paddr_t intel_graphics_stolen_base;
vm_paddr_t intel_graphics_stolen_size;

/*
 * Gen6+ integrated graphics at 0:2.0: BDSM (0x5c) holds the base, the
 * GMCH control word (0x50) the size (GMS, bits 7:3, in 32 MiB units; gen8+
 * uses bits 15:8). Called when the IGD's function is added.
 */
void
lkpi_intel_stolen_probe(device_t dev)
{
	uint16_t devid = pci_get_device(dev), gmch;
	uint32_t bdsm;
	unsigned int gms;
	bool gen8plus;

	if (pci_get_vendor(dev) != 0x8086 || pci_get_class(dev) != PCIC_DISPLAY || pci_get_bus(dev) != 0 ||
	    pci_get_slot(dev) != 2 || pci_get_function(dev) != 0)
		return;
	/* Haswell (0x04xx, 0x0axx, 0x0cxx, 0x0dxx) and older are gen6/7 style. */
	gen8plus = !((devid & 0xff00) == 0x0100 || (devid & 0xff00) == 0x0400 ||
	    (devid & 0xff00) == 0x0a00 || (devid & 0xff00) == 0x0c00 || (devid & 0xff00) == 0x0d00 ||
	    (devid & 0xff00) == 0x0f00);
	bdsm = pci_read_config(dev, 0x5c, 4);
	gmch = pci_read_config(dev, 0x50, 2);
	gms = gen8plus ? (gmch >> 8) & 0xff : (gmch >> 3) & 0x1f;
	intel_graphics_stolen_base = bdsm & 0xfff00000u;
	intel_graphics_stolen_size = (vm_paddr_t)gms * 32 * 1024 * 1024;
	/*
	 * i915_init() (module load, before any function is added) copied the
	 * then-empty values into intel_graphics_stolen_res, a Linux struct
	 * resource { start, end, ... }; refresh it.
	 */
	{
		extern struct { uint64_t start, end; } intel_graphics_stolen_res;

		intel_graphics_stolen_res.start = intel_graphics_stolen_base;
		intel_graphics_stolen_res.end = intel_graphics_stolen_base + intel_graphics_stolen_size - 1;
	}
	printf("lkpi: Intel stolen memory %#jx, %ju MiB\n", (uintmax_t)intel_graphics_stolen_base,
	    (uintmax_t)(intel_graphics_stolen_size >> 20));
}

void
lkpi_bus_init(void)
{
	devclass_t dc;
	int i;

	sx_init(&topo_lock, "bus topology");
	root_bus = make_device(NULL, "root", 0);
	root_bus->state = DS_ATTACHED;
	pci_bus = device_add_child(root_bus, "pci", 0);
	pci_bus->state = DS_ATTACHED;
	dc = devclass_create("pci");
	devclass_add_driver(dc, &vgapci_driver, BUS_PASS_DEFAULT, NULL);
	for (i = 0; i < ndrvmods; i++)
		devclass_add_driver(devclass_create(drvmods[i].bus), drvmods[i].driver, BUS_PASS_DEFAULT, NULL);
}

/* ---- PCI accessors ---- */

#define PCI_GET(fn, field, type) type fn(device_t dev) { return (type)dinfo_of(dev)->cfg.field; }
/*
 * drm_dev_alias() (drm_os_freebsd.c, run by drm_dev_alloc/drm_dev_register)
 * reads the PCI ids of the DRM parent for a sysctl. A platform parent (no PCI
 * function above it) has none: answer 0 for these two getters instead of
 * panicking in dinfo_of(). Other accessors still require a PCI device.
 */
static bool
under_pci(device_t dev)
{
	while (dev != NULL && device_get_parent(dev) != pci_bus)
		dev = device_get_parent(dev);
	return (dev != NULL);
}
uint16_t pci_get_vendor(device_t dev) { return under_pci(dev) ? (uint16_t)dinfo_of(dev)->cfg.vendor : 0; }
uint16_t pci_get_device(device_t dev) { return under_pci(dev) ? (uint16_t)dinfo_of(dev)->cfg.device : 0; }
PCI_GET(pci_get_subvendor, subvendor, uint16_t)
PCI_GET(pci_get_subdevice, subdevice, uint16_t)
PCI_GET(pci_get_revid, revid, uint8_t)
PCI_GET(pci_get_class, baseclass, uint8_t)
PCI_GET(pci_get_subclass, subclass, uint8_t)
PCI_GET(pci_get_progif, progif, uint8_t)
PCI_GET(pci_get_domain, domain, uint32_t)
PCI_GET(pci_get_bus, bus, uint8_t)
PCI_GET(pci_get_slot, slot, uint8_t)
PCI_GET(pci_get_function, func, uint8_t)

uint32_t
pci_read_config(device_t dev, int reg, int width)
{
	return lkpi_host_pci_read(dinfo_of(dev)->lkpi_host, reg, width);
}

void
pci_write_config(device_t dev, int reg, uint32_t val, int width)
{
	lkpi_host_pci_write(dinfo_of(dev)->lkpi_host, reg, val, width);
}

static int
cmd_bits(device_t dev, uint16_t set, uint16_t clear)
{
	uint16_t cmd = (uint16_t)pci_read_config(dev, PCIR_COMMAND, 2);

	pci_write_config(dev, PCIR_COMMAND, (cmd | set) & ~clear, 2);
	return 0;
}

int pci_enable_busmaster(device_t dev) { return cmd_bits(dev, PCIM_CMD_BUSMASTEREN, 0); }
int pci_disable_busmaster(device_t dev) { return cmd_bits(dev, 0, PCIM_CMD_BUSMASTEREN); }

int
pci_enable_io(device_t dev, int space)
{
	return cmd_bits(dev, space == SYS_RES_IOPORT ? PCIM_CMD_PORTEN : PCIM_CMD_MEMEN, 0);
}

int
pci_disable_io(device_t dev, int space)
{
	return cmd_bits(dev, 0, space == SYS_RES_IOPORT ? PCIM_CMD_PORTEN : PCIM_CMD_MEMEN);
}

int
pci_msi_count(device_t dev)
{
	return dinfo_of(dev)->cfg.msi.msi_location ? dinfo_of(dev)->cfg.msi.msi_msgnum : 0;
}

int
pci_msix_count(device_t dev)
{
	return dinfo_of(dev)->cfg.msix.msix_location ? dinfo_of(dev)->cfg.msix.msix_msgnum : 0;
}

int
pci_set_powerstate(device_t dev, int state)
{
	(void)dev;
	(void)state;
	return 0;	/* the function is in D0 while the daemon runs */
}

void
pci_save_state(device_t dev)
{
	(void)dev;
}

void
pci_restore_state(device_t dev)
{
	(void)dev;
}

static device_t
pci_find(bool (*match)(const pcicfgregs *, const void *), const void *arg, device_t from)
{
	device_t child;
	bool seen = from == NULL;

	if (pci_bus == NULL)
		return NULL;
	TAILQ_FOREACH(child, &pci_bus->children, link) {
		if (!seen) {
			seen = child == from;
			continue;
		}
		if (child->ivars != NULL && match(&dinfo_of(child)->cfg, arg))
			return child;
	}
	return NULL;
}

struct dbsf { uint32_t d; uint8_t b, s, f; };
static bool m_dbsf(const pcicfgregs *c, const void *a)
{ const struct dbsf *x = a; return c->domain == x->d && c->bus == x->b && c->slot == x->s && c->func == x->f; }
struct vd { uint16_t v, d; };
static bool m_vd(const pcicfgregs *c, const void *a)
{ const struct vd *x = a; return c->vendor == x->v && c->device == x->d; }
struct cls { int c, s; };
static bool m_cls(const pcicfgregs *c, const void *a)
{ const struct cls *x = a; return c->baseclass == x->c && (x->s < 0 || c->subclass == x->s); }

device_t
pci_find_dbsf(uint32_t domain, uint8_t bus, uint8_t slot, uint8_t func)
{
	struct dbsf x = { domain, bus, slot, func };

	return pci_find(m_dbsf, &x, NULL);
}

device_t
pci_find_bsf(uint8_t bus, uint8_t slot, uint8_t func)
{
	return pci_find_dbsf(0, bus, slot, func);
}

device_t
pci_find_device(uint16_t vendor, uint16_t device)
{
	struct vd x = { vendor, device };

	return pci_find(m_vd, &x, NULL);
}

device_t
pci_find_class_from(uint8_t class, uint8_t subclass, device_t from)
{
	struct cls x = { class, subclass };

	return pci_find(m_cls, &x, from);
}

device_t
pci_find_class(uint8_t class, uint8_t subclass)
{
	return pci_find_class_from(class, subclass, NULL);
}

device_t
pci_find_base_class_from(uint8_t class, device_t from)
{
	struct cls x = { class, -1 };

	return pci_find(m_cls, &x, from);
}

device_t
pci_find_pcie_root_port(device_t dev)
{
	(void)dev;
	return NULL;	/* pcid hands us functions, not the bridge hierarchy */
}

bool
is_pci_device(device_t dev)
{
	return dev->parent == pci_bus;
}

bool
pci_has_pme(device_t dev, uint32_t state)
{
	(void)dev;
	(void)state;
	return false;
}

int
lkpi_pci_get_id(device_t pcib, device_t dev, int type, uintptr_t *id)
{
	struct pci_devinfo *d = dinfo_of(dev);

	(void)pcib;
	if (type != PCI_ID_RID || d == NULL)
		return ENXIO;
	*id = (uintptr_t)d->cfg.bus << 8 | (uintptr_t)d->cfg.slot << 3 | d->cfg.func;
	return 0;
}

int
pci_get_id(device_t dev, int type, uintptr_t *id)
{
	return lkpi_pci_get_id(dev->parent, dev, type, id);
}

/* ---- resources ---- */

struct resource {
	int type;
	int rid;
	rman_res_t start, end, count;
	void *va;
	device_t dev;
};

struct resource_list_entry *
resource_list_find(struct resource_list *rl, int type, int rid)
{
	struct resource_list_entry *rle;

	STAILQ_FOREACH(rle, rl, link)
		if (rle->type == type && rle->rid == rid)
			return rle;
	return NULL;
}

struct resource_list_entry *
resource_list_add(struct resource_list *rl, int type, int rid, rman_res_t start, rman_res_t end, rman_res_t count)
{
	struct resource_list_entry *rle = resource_list_find(rl, type, rid);

	if (rle == NULL) {
		rle = lkpi_bsd_malloc(sizeof(*rle), M_WAITOK | M_ZERO);
		rle->type = type;
		rle->rid = rid;
		STAILQ_INSERT_TAIL(rl, rle, link);
	}
	rle->start = start;
	rle->end = end;
	rle->count = count;
	return rle;
}

void
resource_list_delete(struct resource_list *rl, int type, int rid)
{
	struct resource_list_entry *rle = resource_list_find(rl, type, rid);

	if (rle != NULL) {
		STAILQ_REMOVE(rl, rle, resource_list_entry, link);
		lkpi_bsd_free(rle);
	}
}

rman_res_t rman_get_start(struct resource *r) { return r->start; }
rman_res_t rman_get_end(struct resource *r) { return r->end; }
rman_res_t rman_get_size(struct resource *r) { return r->end - r->start + 1; }
int rman_get_rid(struct resource *r) { return r->rid; }
void *rman_get_virtual(struct resource *r) { return r->va; }
bus_space_tag_t rman_get_bustag(struct resource *r) { return r->type == SYS_RES_IOPORT ? X86_BUS_SPACE_IO : X86_BUS_SPACE_MEM; }
bus_space_handle_t rman_get_bushandle(struct resource *r) { return (bus_space_handle_t)(uintptr_t)r->va; }

/* The PCI function a (possibly drmn/vgapci) device stands for. */
static device_t
pci_function_of(device_t dev)
{
	while (dev != NULL && dev->parent != pci_bus)
		dev = dev->parent;
	return dev;
}

struct resource *
bus_alloc_resource(device_t dev, int type, int *rid, rman_res_t start, rman_res_t end, rman_res_t count, u_int flags)
{
	device_t fn = pci_function_of(dev);
	struct pci_devinfo *d;
	struct resource *r;
	unsigned long long base, size;

	(void)start;
	(void)end;
	(void)count;
	if (fn == NULL || (d = dinfo_of(fn)) == NULL)
		return NULL;
	if (type == SYS_RES_IRQ) {
		struct resource_list_entry *rle = resource_list_find(&d->resources, SYS_RES_IRQ, *rid);

		if (rle == NULL)
			return NULL;	/* rid 0 (INTx) is never set up: MSI only */
		r = lkpi_bsd_malloc(sizeof(*r), M_WAITOK | M_ZERO);
		r->type = type;
		r->rid = *rid;
		r->start = r->end = rle->start;
		r->count = 1;
		r->dev = dev;
		return r;
	}
	if (type != SYS_RES_MEMORY) {
		/* I/O ports: i915 doesn't need them (VGA arbitration is off). */
		printf("lkpi: %s: resource type %d rid %#x not supported\n", device_get_nameunit(dev), type, *rid);
		return NULL;
	}
	if (lkpi_host_pci_bar(d->lkpi_host, *rid, &base, &size) != 0 || size == 0)
		return NULL;
	r = lkpi_bsd_malloc(sizeof(*r), M_WAITOK | M_ZERO);
	r->type = type;
	r->rid = *rid;
	r->start = base;
	r->end = base + size - 1;
	r->count = size;
	r->dev = dev;
	if (flags & RF_ACTIVE) {
		r->va = lkpi_host_physmap(base, size, (flags & RF_PREFETCHABLE) != 0);
		if (r->va == NULL) {
			lkpi_bsd_free(r);
			return NULL;
		}
	}
	return r;
}

int
bus_release_resource(device_t dev, int type, int rid, struct resource *r)
{
	(void)dev;
	(void)type;
	(void)rid;
	if (r == NULL)
		return EINVAL;
	if (r->va != NULL)
		lkpi_host_physunmap(r->va, r->count);
	lkpi_bsd_free(r);
	return 0;
}

int
bus_translate_resource(device_t dev, int type, rman_res_t start, rman_res_t *newstart)
{
	(void)dev;
	(void)type;
	*newstart = start;	/* no address translation between bus and CPU */
	return 0;
}

struct resource *
lkpi_bus_alloc_resource(device_t bus, device_t child, int type, int rid, rman_res_t start, rman_res_t end,
    rman_res_t count, u_int flags)
{
	(void)bus;
	return bus_alloc_resource(child, type, &rid, start, end, count, flags);
}

int
lkpi_bus_release_resource(device_t bus, device_t child, struct resource *r)
{
	(void)bus;
	return bus_release_resource(child, r->type, r->rid, r);
}

int
lkpi_bus_deactivate_resource(device_t bus, device_t child, struct resource *r)
{
	(void)bus;
	(void)child;
	if (r->va != NULL) {
		lkpi_host_physunmap(r->va, r->count);
		r->va = NULL;
	}
	return 0;
}

struct resource *
pci_reserve_map(device_t dev, device_t child, int type, int rid, rman_res_t start, rman_res_t end,
    rman_res_t count, u_int num, u_int flags)
{
	device_t fn = pci_function_of(child);
	struct pci_devinfo *d;
	struct resource_list_entry *rle;
	struct resource *r;

	(void)dev;
	(void)num;
	if (fn == NULL || (d = dinfo_of(fn)) == NULL)
		return NULL;
	rle = resource_list_find(&d->resources, type, rid);
	if (rle != NULL && rle->res != NULL)
		return rle->res;
	r = bus_alloc_resource(child, type, &rid, start, end, count, flags & ~RF_ACTIVE);
	if (r == NULL)
		return NULL;
	/* As FreeBSD's PCI bus: the reserved BAR shows up in the resource list. */
	rle = resource_list_add(&d->resources, type, rid, r->start, r->end, r->count);
	rle->res = r;
	return r;
}

/* ---- MSI and interrupt handlers ----
 *
 * MSI vectors come from the host (pcid + the irq scheme); each gets an
 * IRQ number from first_msi_irq up, recorded as SYS_RES_IRQ rid 1..n as
 * FreeBSD's pci_alloc_msi does. A host thread per vector calls intr_fire.
 */
int first_msi_irq = 256;
int num_msi_irqs = 2048;
static int next_msi_irq = 256;

struct intr {
	driver_filter_t *filter;
	driver_intr_t *handler;
	void *arg;
	volatile int enabled;
	volatile int running;
	int irq;
	int started;		/* host thread running */
};
#define LKPI_NINTR 64
static struct intr intrs[LKPI_NINTR];

static struct intr *
intr_of(int irq)
{
	int i = irq - first_msi_irq;

	return (i >= 0 && i < LKPI_NINTR) ? &intrs[i] : NULL;
}

static void
intr_fire(void *arg)
{
	struct intr *it = arg;
	int r = FILTER_SCHEDULE_THREAD;

	static volatile int fired;

	if (atomic_fetchadd_int(&fired, 1) == 0)
		printf("lkpi: first interrupt (irq %d, handler %s)\n", it->irq, it->enabled ? "on" : "off");
	atomic_add_int(&it->running, 1);
	if (it->enabled) {
		if (it->filter != NULL)
			r = it->filter(it->arg);
		if (it->handler != NULL && (r & FILTER_SCHEDULE_THREAD))
			it->handler(it->arg);
	}
	atomic_subtract_int(&it->running, 1);
}

int
pci_alloc_msi(device_t dev, int *count)
{
	struct pci_devinfo *d = dinfo_of(dev);
	int i, n;

	if (d->lkpi_msi_count != 0)
		return (ENXIO);	/* already allocated */
	if (d->cfg.msi.msi_location == 0 || *count < 1)
		return (ENXIO);
	n = lkpi_host_pci_msi_alloc(d->lkpi_host, *count);
	if (n < 1)
		return (n < 0 ? -n : ENXIO);
	if (next_msi_irq + n > first_msi_irq + LKPI_NINTR) {
		lkpi_host_pci_msi_release(d->lkpi_host);
		return (ENOSPC);
	}
	d->lkpi_msi_irq = next_msi_irq;
	d->lkpi_msi_count = n;
	next_msi_irq += n;
	for (i = 0; i < n; i++)
		resource_list_add(&d->resources, SYS_RES_IRQ, 1 + i, d->lkpi_msi_irq + i, d->lkpi_msi_irq + i, 1);
	*count = n;
	return (0);
}

int
pci_alloc_msix(device_t dev, int *count)
{
	(void)dev;
	(void)count;
	return (ENXIO);	/* the SP3's IGD has MSI only; use MSI */
}

int
pci_release_msi(device_t dev)
{
	struct pci_devinfo *d = dinfo_of(dev);
	int i;

	if (d->lkpi_msi_count == 0)
		return (ENODEV);
	for (i = 0; i < d->lkpi_msi_count; i++) {
		struct intr *it = intr_of(d->lkpi_msi_irq + i);

		if (it != NULL)
			it->enabled = 0;
		resource_list_delete(&d->resources, SYS_RES_IRQ, 1 + i);
	}
	/* The vectors stay with the host (its threads keep running, quietly). */
	d->lkpi_msi_count = 0;
	return (0);
}

int
bus_setup_intr(device_t dev, struct resource *r, int flags, driver_filter_t filter, driver_intr_t handler,
    void *arg, void **cookiep)
{
	device_t fn = pci_function_of(dev);
	struct pci_devinfo *d = fn != NULL ? dinfo_of(fn) : NULL;
	struct intr *it;
	int error;

	(void)flags;
	if (r == NULL || r->type != SYS_RES_IRQ || d == NULL || (it = intr_of((int)r->start)) == NULL)
		return (EINVAL);
	if (it->enabled)
		return (EBUSY);
	it->filter = filter;
	it->handler = handler;
	it->arg = arg;
	it->irq = (int)r->start;
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
	it->enabled = 1;
	if (!it->started) {
		error = lkpi_host_pci_irq_start(d->lkpi_host, it->irq - d->lkpi_msi_irq, intr_fire, it);
		if (error != 0) {
			it->enabled = 0;
			return (-error);
		}
		it->started = 1;
	}
	*cookiep = it;
	return (0);
}

int
bus_teardown_intr(device_t dev, struct resource *r, void *cookie)
{
	struct intr *it = cookie;

	(void)dev;
	(void)r;
	if (it == NULL)
		return (EINVAL);
	it->enabled = 0;
	while (it->running != 0)
		pause("intrtd", 1);
	return (0);
}

void
_intr_drain(int irq)
{
	struct intr *it = intr_of(irq);

	while (it != NULL && it->running != 0)
		pause("intrdr", 1);
}

int
bus_bind_intr(device_t dev, struct resource *r, int cpu)
{
	(void)dev;
	(void)r;
	(void)cpu;
	return (0);	/* the irq scheme picks the CPU */
}

/* ---- BAR maps, VGA BIOS ---- */

struct pci_map *
pci_find_bar(device_t dev, int reg)
{
	struct pci_devinfo *d = dinfo_of(dev);
	unsigned long long base, size;
	int i;

	if (reg < PCIR_BAR(0) || reg > PCIR_BAR(5) || (reg & 3) != 0)
		return (NULL);
	if (!d->lkpi_bars_probed) {
		for (i = 0; i < 6; i++) {
			struct pci_map *pm = &d->lkpi_bars[i];

			pm->pm_reg = PCIR_BAR(i);
			if (lkpi_host_pci_bar(d->lkpi_host, PCIR_BAR(i), &base, &size) == 0 && size != 0) {
				pm->pm_value = (uint64_t)pci_read_config(dev, PCIR_BAR(i), 4);
				if (PCI_BAR_MEM(pm->pm_value) && (pm->pm_value & PCIM_BAR_MEM_TYPE) == PCIM_BAR_MEM_64)
					pm->pm_value |= (uint64_t)pci_read_config(dev, PCIR_BAR(i) + 4, 4) << 32;
				pm->pm_size = (uint64_t)flsll(size) - 1;	/* log2, as FreeBSD */
			}
		}
		d->lkpi_bars_probed = 1;
	}
	i = (reg - PCIR_BAR(0)) / 4;
	return (d->lkpi_bars[i].pm_value != 0 ? &d->lkpi_bars[i] : NULL);
}

void *
vga_pci_map_bios(device_t dev, size_t *size)
{
	(void)dev;
	*size = 0;
	return (NULL);	/* i915 takes the VBT from the ACPI OpRegion */
}

void
vga_pci_unmap_bios(device_t dev, void *bios)
{
	(void)dev;
	(void)bios;
}
