//! The C side: drivers/graphics/lkpi (src/host/lkpi_host.h, src/kern/lkpi_kern.h,
//! src/kern/lkpi_dev.h, src/kern/lkpi_fake.h).

use std::ffi::{c_char, c_int, c_uint, c_ulong, c_void};

/// `struct lkpi_host_pci`: how the backend reaches a PCI function.
#[repr(C)]
pub struct LkpiHostPci {
    pub read: extern "C" fn(h: *mut LkpiHostPci, reg: c_int, width: c_int) -> c_uint,
    pub write: extern "C" fn(h: *mut LkpiHostPci, reg: c_int, val: c_uint, width: c_int),
    pub bar: extern "C" fn(h: *mut LkpiHostPci, rid: c_int, base: *mut u64, size: *mut u64) -> c_int,
    pub msi_alloc: extern "C" fn(h: *mut LkpiHostPci, count: c_int) -> c_int,
    pub msi_release: extern "C" fn(h: *mut LkpiHostPci),
    pub irq_start: extern "C" fn(
        h: *mut LkpiHostPci,
        idx: c_int,
        fire: extern "C" fn(arg: *mut c_void),
        arg: *mut c_void,
    ) -> c_int,
}

extern "C" {
    /// Threads, callouts, taskqueues, then every SYSINIT (drm and i915 module init).
    pub fn lkpi_init();
    /// Add a PCI function (256-byte config header) and attach drivers to it.
    pub fn lkpi_pci_add_function(
        cfg: *const u8,
        domain: u32,
        bus: u8,
        slot: u8,
        func: u8,
        host: *mut c_void,
    ) -> *mut c_void;
    /// The fake GPU (a KMS-only test DRM driver on a fake PCI function).
    pub fn lkpi_fake_gpu_attach() -> c_int;
    /// Registered device nodes, NUL-separated; returns the bytes needed.
    pub fn lkpi_dev_list(buf: *mut c_char, len: c_ulong) -> c_ulong;
}
