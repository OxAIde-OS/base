//! The PCI function behind the backend's `lkpi_host_pci` hooks: config
//! space through pcid, BAR addresses from pcid's view of the function, MSI
//! through pcid's interrupt helpers and the irq scheme.

use std::ffi::{c_int, c_uint, c_void};
use std::fs::File;
use std::io::{Read, Write};
use std::os::fd::AsRawFd;
use std::sync::Mutex;

use pcid_interface::irq_helpers::{pci_try_allocate_interrupt_vector, InterruptMethod, InterruptVector};
use pcid_interface::{PciBar, PciFunctionHandle};

use crate::ffi::LkpiHostPci;

/// `ops` must stay the first field: the backend hands back `*mut LkpiHostPci`.
#[repr(C)]
pub struct PciHost {
    ops: LkpiHostPci,
    handle: Mutex<PciFunctionHandle>,
    bars: [PciBar; 6],
    vectors: Mutex<Vec<InterruptVector>>,
}

impl PciHost {
    /// Leaked: the backend keeps the pointer for the life of the process.
    pub fn new(handle: PciFunctionHandle) -> &'static mut PciHost {
        let bars = handle.config().func.bars;
        Box::leak(Box::new(PciHost {
            ops: LkpiHostPci {
                read: host_read,
                write: host_write,
                bar: host_bar,
                msi_alloc: host_msi_alloc,
                msi_release: host_msi_release,
                irq_start: host_irq_start,
            },
            handle: Mutex::new(handle),
            bars,
            vectors: Mutex::new(Vec::new()),
        }))
    }

    pub fn as_host(&mut self) -> *mut c_void {
        (self as *mut PciHost).cast()
    }

    /// The 256-byte config header, for `lkpi_pci_add_function`.
    pub fn config_header(&self) -> [u8; 256] {
        let mut cfg = [0u8; 256];
        let mut handle = self.handle.lock().unwrap();
        for off in (0..256).step_by(4) {
            let v = unsafe { handle.read_config(off as u16) };
            cfg[off..off + 4].copy_from_slice(&v.to_le_bytes());
        }
        cfg
    }

    fn read_dword(&self, reg: u16) -> u32 {
        unsafe { self.handle.lock().unwrap().read_config(reg) }
    }
}

fn host<'a>(h: *mut LkpiHostPci) -> &'a PciHost {
    unsafe { &*h.cast::<PciHost>() }
}

extern "C" fn host_read(h: *mut LkpiHostPci, reg: c_int, width: c_int) -> c_uint {
    let host = host(h);
    if !(0..4096).contains(&reg) {
        return !0;
    }
    let reg = reg as u16;
    let shift = (reg & 3) * 8;
    let v = host.read_dword(reg & !3) >> shift;
    match width {
        1 => v & 0xff,
        2 => v & 0xffff,
        _ => v,
    }
}

extern "C" fn host_write(h: *mut LkpiHostPci, reg: c_int, val: c_uint, width: c_int) {
    let host = host(h);
    if !(0..4096).contains(&reg) {
        return;
    }
    let reg = reg as u16;
    let aligned = reg & !3;
    let shift = (reg & 3) * 8;
    let mut handle = host.handle.lock().unwrap();
    let v = match width {
        4 => val,
        _ => {
            // Sub-dword writes go through a dword read-modify-write.
            let mask: u32 = if width == 1 { 0xff } else { 0xffff };
            let old = unsafe { handle.read_config(aligned) };
            (old & !(mask << shift)) | ((val & mask) << shift)
        }
    };
    unsafe { handle.write_config(aligned, v) };
}

extern "C" fn host_bar(h: *mut LkpiHostPci, rid: c_int, base: *mut u64, size: *mut u64) -> c_int {
    let host = host(h);
    if !(0x10..=0x24).contains(&rid) || rid % 4 != 0 {
        return 6; // ENXIO
    }
    let (b, s) = match host.bars[((rid - 0x10) / 4) as usize] {
        PciBar::Memory32 { addr, size } => (u64::from(addr), u64::from(size)),
        PciBar::Memory64 { addr, size } => (addr, size),
        _ => return 6,
    };
    unsafe {
        *base = b;
        *size = s;
    }
    0
}

extern "C" fn host_msi_alloc(h: *mut LkpiHostPci, _count: c_int) -> c_int {
    let host = host(h);
    let mut vectors = host.vectors.lock().unwrap();
    if !vectors.is_empty() {
        return vectors.len() as c_int;
    }
    let mut handle = host.handle.lock().unwrap();
    match pci_try_allocate_interrupt_vector(&mut handle, "i915d") {
        Some((vector, InterruptMethod::Msi)) => {
            log::info!("i915d: MSI vector {}", vector.vector());
            vectors.push(vector);
            1
        }
        Some((_, InterruptMethod::Intx)) | None => {
            log::warn!("i915d: no MSI for this function");
            -6 // -ENXIO
        }
    }
}

extern "C" fn host_msi_release(_h: *mut LkpiHostPci) {
    // The vector stays allocated; the backend stops dispatching to it.
}

/// Interrupts delivered to the driver (diagnostics).
pub static IRQ_FIRES: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

struct SendPtr(*mut c_void);
unsafe impl Send for SendPtr {}

extern "C" fn host_irq_start(
    h: *mut LkpiHostPci,
    idx: c_int,
    fire: extern "C" fn(arg: *mut c_void),
    arg: *mut c_void,
) -> c_int {
    let host = host(h);
    let vectors = host.vectors.lock().unwrap();
    let Some(vector) = vectors.get(idx as usize) else {
        return -22; // -EINVAL
    };
    let mut irq: File = match vector.irq_handle().try_clone() {
        Ok(f) => f,
        Err(err) => {
            log::error!("i915d: cloning the irq handle: {err}");
            return -5; // -EIO
        }
    };
    let arg = SendPtr(arg);
    // A read with nothing pending returns 0 bytes: wait for the fd to be
    // readable first, as the other Redox drivers do.
    let queue = match event::RawEventQueue::new() {
        Ok(q) => q,
        Err(err) => {
            log::error!("i915d: irq event queue: {err}");
            return -5;
        }
    };
    if let Err(err) = queue.subscribe(irq.as_raw_fd() as usize, 0, event::EventFlags::READ) {
        log::error!("i915d: subscribing to the irq: {err}");
        return -5;
    }
    let spawned = std::thread::Builder::new()
        .name(format!("i915d-irq{idx}"))
        .spawn(move || {
            let arg = arg;
            let mut buf = [0u8; 8];
            loop {
                match irq.read(&mut buf) {
                    Ok(8) => {}
                    Ok(_) => {
                        if let Err(err) = queue.next_event() {
                            log::error!("i915d: irq event queue: {err}");
                            return;
                        }
                        continue;
                    }
                    Err(err) => {
                        log::error!("i915d: irq read: {err}");
                        return;
                    }
                }
                IRQ_FIRES.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                fire(arg.0);
                // MSI is edge triggered: ack after the handler ran.
                if let Err(err) = irq.write(&buf) {
                    log::error!("i915d: irq ack: {err}");
                    return;
                }
            }
        });
    match spawned {
        Ok(_) => 0,
        Err(_) => -12, // -ENOMEM
    }
}

/*
 * Crash guard. While i915 runs, the GPU reads and writes RAM this process
 * owns (GGTT-bound objects, context images, the status page). If the process
 * dies, that RAM goes back to Redox while the GPU may still write to it, and
 * the corruption takes the whole system down. So on a panic or a fatal
 * signal, turn off bus mastering (and memory decode) first.
 */
static GUARD: std::sync::atomic::AtomicPtr<PciHost> = std::sync::atomic::AtomicPtr::new(std::ptr::null_mut());

/// Clear PCI command bits 1 (memory) and 2 (bus master). Best effort: if the
/// pcid handle is busy (the crash came from inside a config access), retry
/// briefly, then give up.
pub fn quiesce_device() {
    let host = GUARD.swap(std::ptr::null_mut(), std::sync::atomic::Ordering::SeqCst);
    if host.is_null() {
        return;
    }
    let host = unsafe { &*host };
    for _ in 0..100 {
        let mut handle = match host.handle.try_lock() {
            Ok(h) => h,
            Err(std::sync::TryLockError::Poisoned(p)) => p.into_inner(),
            Err(std::sync::TryLockError::WouldBlock) => {
                std::thread::sleep(std::time::Duration::from_millis(1));
                continue;
            }
        };
        unsafe {
            let cmd = handle.read_config(0x04);
            handle.write_config(0x04, cmd & !0x6);
        }
        let msg = b"i915d: crash guard: GPU bus mastering off\n";
        unsafe { libc::write(2, msg.as_ptr().cast(), msg.len()) };
        return;
    }
}

/// Write "label 0x<hex>" to stderr without allocating (signal context).
fn write_hex(label: &[u8], v: u64) {
    let mut buf = [0u8; 64];
    let mut n = 0;
    for &b in label.iter().take(40) {
        buf[n] = b;
        n += 1;
    }
    buf[n..n + 3].copy_from_slice(b" 0x");
    n += 3;
    for i in (0..16).rev() {
        buf[n] = b"0123456789abcdef"[((v >> (i * 4)) & 0xf) as usize];
        n += 1;
    }
    buf[n] = b'\n';
    unsafe { libc::write(2, buf.as_ptr().cast(), n + 1) };
}

extern "C" fn guard_signal(sig: libc::c_int, _info: *mut libc::siginfo_t, uc: *mut libc::c_void) {
    // Where it died: rip from relibc's ucontext (uc_mcontext at 64, rip at
    // 848 within it), and this function's runtime address so the offset
    // into the binary can be worked out (nm i915d | grep guard_signal).
    write_hex(b"i915d: fatal signal", sig as u64);
    if !uc.is_null() {
        let rip = unsafe { (uc as *const u8).add(64 + 848).cast::<u64>().read_unaligned() };
        let rsp = unsafe { (uc as *const u8).add(64 + 856).cast::<u64>().read_unaligned() };
        write_hex(b"i915d: fault rip", rip);
        write_hex(b"i915d: fault rsp", rsp);
    }
    write_hex(b"i915d: guard_signal at", guard_signal as usize as u64);
    quiesce_device();
    // SA_RESETHAND restored the default action: die of the same signal.
    unsafe { libc::raise(sig) };
}

pub fn install_crash_guard(host: &'static PciHost) {
    GUARD.store((host as *const PciHost).cast_mut(), std::sync::atomic::Ordering::SeqCst);
    let prev = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        quiesce_device();
        prev(info);
    }));
    for sig in [libc::SIGSEGV, libc::SIGBUS, libc::SIGILL, libc::SIGFPE, libc::SIGABRT, libc::SIGTERM] {
        unsafe {
            let mut sa: libc::sigaction = std::mem::zeroed();
            sa.sa_sigaction = guard_signal as *const () as usize;
            sa.sa_flags = libc::SA_RESETHAND | libc::SA_SIGINFO;
            libc::sigemptyset(&mut sa.sa_mask);
            libc::sigaction(sig, &sa, std::ptr::null_mut());
        }
    }
}
