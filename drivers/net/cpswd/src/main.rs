//! cpswd: TI K3 MCU CPSW2G Ethernet (AI-64) on devicetree platforms. Started by hwd (compatible
//! `ti,j721e-cpsw-nuss`, the MCU node at 0x46000000 only); serves `network.cpsw` for netstack.
//!
//! Needs tiscid (power, Resource Manager, PSI-L pairing) and a kernel with `sys:navss_mmio`: the NAVSS ring and
//! channel run-time pages reject EL0 accesses, so those go through the kernel in batches; the CPSW2G registers are
//! mapped and accessed directly (CPSWD_MMIO=kernel sends them through the kernel call too).
//! Polled (a 2 ms tick); interrupts through the MCU NAVSS INTA/INTR come later.

use std::io::{Read, Write};
use std::os::fd::AsRawFd;
use std::time::{Duration, Instant};
use std::{process, thread};

use driver_network::NetworkScheme;
use dt_interface::{DtDevice, Tree};
use event::{user_data, EventQueue};
use navss_mmio::{Navss, Op};

mod device;
mod irq;
mod mii;
mod regs;
mod tisci;

use device::{Cpsw, PhyParams};

const LINK_POLL: Duration = Duration::from_secs(1);
const STATS_INTERVAL: Duration = Duration::from_secs(30);
const TICK: Duration = Duration::from_millis(2);
/// Safety-net poll when the ring interrupts work.
/// Adaptive polling: shortest period while frames keep arriving, doubling back to TICK when idle.
const TICK_MIN_US: u64 = 100;
/// Interrupt mode: the safety poll period while sleeping on the interrupt, and how long the rings must stay empty
/// before the line is unmasked again.
const TICK_IRQ: Duration = Duration::from_millis(100);
const NAPI_IDLE: Duration = Duration::from_millis(2);
const LINK_WAIT: Duration = Duration::from_secs(8);

/// Register access. The NAVSS ring/channel run-time pages (and nothing else) always go through the kernel's
/// batched call: the interconnect rejects EL0 accesses to them. The CPSW2G window and the two control-module
/// registers are ordinary peripheral MMIO, mapped here as device memory and accessed directly from EL0;
/// `CPSWD_MMIO=kernel` or the file /etc/cpswd-mmio-kernel sends those through the kernel call as well (fallback, needs the kernel whitelist for them).
pub struct Regs {
    nav: Navss,
    direct: Option<Direct>,
}

struct Direct {
    cpsw: *mut u8,
    efuse: *mut u8,
    gmii: *mut u8,
}

impl Regs {
    fn open() -> Result<Regs, String> {
        let nav = Navss::open().map_err(|e| format!("open /scheme/sys/navss_mmio (needs root and a kernel with it): {e}"))?;
        // hwd starts the daemon without a settable environment: a file /etc/cpswd-mmio-kernel does the same.
        let kernel_mode = std::env::var("CPSWD_MMIO").as_deref() == Ok("kernel") || std::path::Path::new("/etc/cpswd-mmio-kernel").exists();
        let direct = if kernel_mode {
            log::info!("cpswd: CPSWD_MMIO=kernel (or /etc/cpswd-mmio-kernel): all device registers through the kernel call");
            None
        } else {
            let map = |phys: u64, len: usize| -> Result<*mut u8, String> {
                unsafe { common::physmap(phys as usize, len, common::Prot::RW, common::MemoryType::DeviceMemory) }
                    .map(|p| p as *mut u8)
                    .map_err(|e| format!("physmap {phys:#x}: {e}"))
            };
            Some(Direct {
                cpsw: map(regs::CPSW_BASE, 0x20_0000)?,
                efuse: map(regs::MAC_EFUSE & !0xfff, 0x1000)?,
                gmii: map(regs::GMII_SEL_PORT1 & !0xfff, 0x1000)?,
            })
        };
        Ok(Regs { nav, direct })
    }

    /// The EL0 pointer for an address in one of the directly mapped blocks.
    fn ptr(&self, addr: u64) -> Option<*mut u32> {
        let d = self.direct.as_ref()?;
        let p = if (regs::CPSW_BASE..regs::CPSW_BASE + 0x20_0000).contains(&addr) {
            unsafe { d.cpsw.add((addr - regs::CPSW_BASE) as usize) }
        } else if addr & !0xfff == regs::MAC_EFUSE & !0xfff {
            unsafe { d.efuse.add((addr & 0xfff) as usize) }
        } else if addr & !0xfff == regs::GMII_SEL_PORT1 & !0xfff {
            unsafe { d.gmii.add((addr & 0xfff) as usize) }
        } else {
            return None;
        };
        Some(p as *mut u32)
    }

    pub fn is_direct(&self) -> bool {
        self.direct.is_some()
    }

    pub fn rd(&self, addr: u64) -> u32 {
        if let Some(p) = self.ptr(addr) {
            let v = unsafe { std::ptr::read_volatile(p) };
            unsafe { std::arch::asm!("dsb sy", "isb") };
            return v;
        }
        self.nav.read(addr).unwrap_or_else(|e| panic!("cpswd: register read {addr:#x}: {e}"))
    }
    pub fn wr(&self, addr: u64, v: u32) {
        if let Some(p) = self.ptr(addr) {
            unsafe { std::ptr::write_volatile(p, v) };
            unsafe { std::arch::asm!("dsb sy", "isb") };
            return;
        }
        self.nav.write(addr, v).unwrap_or_else(|e| panic!("cpswd: register write {addr:#x}: {e}"))
    }
    /// NAVSS ring/channel pages only (kernel call).
    pub fn batch(&self, ops: &mut [Op]) {
        self.nav.batch(ops).unwrap_or_else(|e| panic!("cpswd: register batch: {e}"))
    }
}

fn phy_params(path: &str) -> PhyParams {
    let mut p = PhyParams { addr: 0, rx_delay: 7, tx_delay: 7, fifo_depth: 1 };
    let Ok(dtb) = dt_interface::read_dtb() else { return p };
    let Ok(tree) = Tree::parse(&dtb) else { return p };
    if let Some(node) = tree.find_path(&format!("{path}/mdio@f00/ethernet-phy@0")) {
        p.addr = tree.prop_u32(node, "reg").unwrap_or(p.addr);
        p.rx_delay = tree.prop_u32(node, "ti,rx-internal-delay").unwrap_or(p.rx_delay);
        p.tx_delay = tree.prop_u32(node, "ti,tx-internal-delay").unwrap_or(p.tx_delay);
        p.fifo_depth = tree.prop_u32(node, "ti,fifo-depth").unwrap_or(p.fifo_depth);
    }
    p
}

/// The UDMAP channel counts (CAP2 of the global configuration, readable from EL0).
fn udmap_caps() -> Result<(u32, u32), String> {
    let p = unsafe { common::physmap(regs::UDMAP_GCFG as usize, 0x1000, common::Prot::RW, common::MemoryType::DeviceMemory) }
        .map_err(|e| format!("physmap UDMAP gcfg: {e}"))?;
    let cap2 = unsafe { std::ptr::read_volatile((p as *const u8).add(0x28) as *const u32) };
    Ok((cap2 & 0x1ff, (cap2 >> 9) & 0x1ff))
}

fn log_stats(c: &Cpsw) {
    log::info!("cpswd: stats {:?} link {}", c.stats, if c.is_up() { "up" } else { "down" });
}

/// Period of the fast poll loop measured with the generic counter: histogram, printed once.
struct Hist {
    last: u64,
    freq: u64,
    n: u32,
    buckets: [u32; 7],
}

const HIST_LIMITS_US: [u64; 7] = [150, 250, 500, 1000, 2000, 5000, 20000];

fn cntvct() -> u64 {
    let v: u64;
    unsafe { std::arch::asm!("mrs {}, cntvct_el0", out(reg) v) };
    v
}

impl Hist {
    fn new() -> Self {
        let f: u64;
        unsafe { std::arch::asm!("mrs {}, cntfrq_el0", out(reg) f) };
        Hist { last: 0, freq: f.max(1), n: 0, buckets: [0; 7] }
    }
    /// A fast-poll tick; `restart` after a pause (the first sample is then not a period).
    fn tick(&mut self, restart: bool) {
        let now = cntvct();
        if !restart && self.last != 0 && self.n < 5000 {
            let us = (now - self.last) * 1_000_000 / self.freq;
            // Gaps of 20 ms and more are pauses (sleeping on the interrupt), not loop periods.
            if let Some(b) = HIST_LIMITS_US.iter().position(|l| us < *l) {
                self.buckets[b] += 1;
                self.n += 1;
            }
            if self.n == 5000 {
                log::info!(
                    "cpswd: fast poll period histogram (5000 ticks; <150us <250 <500 <1ms <2ms <5ms <20ms): {:?}",
                    self.buckets
                );
            }
        }
        self.last = now;
    }
}

fn service_and_tick(scheme: &mut NetworkScheme<Cpsw>) -> usize {
    let n = scheme.adapter_mut().service();
    scheme.tick().expect("cpswd: scheme tick failed");
    n
}

/// The kernel's sleeps end on its 2.25 ms timer tick (a 100 us sleep lasts 2 to 20 ms), so while frames keep arriving
/// the driver yields instead of sleeping: up to SPIN_IDLE after the last frame, at most SPIN_MAX per call (so the
/// link and statistics timers still run).
const SPIN_IDLE: Duration = Duration::from_millis(1);
const SPIN_MAX: Duration = Duration::from_millis(50);

fn spin(scheme: &mut NetworkScheme<Cpsw>) {
    let start = Instant::now();
    let mut last = start;
    loop {
        if service_and_tick(scheme) > 0 {
            last = Instant::now();
        } else if last.elapsed() >= SPIN_IDLE {
            return;
        }
        if start.elapsed() >= SPIN_MAX {
            return;
        }
        thread::yield_now();
    }
}

/// Diagnostic: spin for `ms`, sampling the ring occupancies and the vint status about every 100 us, logging every change.
/// Shows whether a ring holds entries while the vint status stays clear (an event that was not generated).
fn watch(i: &irq::Irq, c: &Cpsw, ms: u64, tag: &str) {
    let freq: u64;
    unsafe { std::arch::asm!("mrs {}, cntfrq_el0", out(reg) freq) };
    let t0 = cntvct();
    let us = |t: u64| (t - t0) * 1_000_000 / freq.max(1);
    let (mut last, mut lines, mut samples) = ((u32::MAX, u32::MAX, u32::MAX, u32::MAX), 0, 0u32);
    let mut next = t0;
    while us(cntvct()) < ms * 1000 {
        let occ = c.occupancy();
        let st = i.status(c.regs());
        samples += 1;
        let cur = (occ.0, occ.1, st.0, st.1);
        if cur != last && lines < 40 {
            lines += 1;
            log::info!("cpswd: watch {tag} +{} us: rx cq {} tx cq {} STATUS {:#x} STATUSM {:#x}", us(cntvct()), occ.0, occ.1, st.0, st.1);
        }
        last = cur;
        next += freq / 10_000;
        while cntvct() < next {}
    }
    log::info!("cpswd: watch {tag}: {samples} samples in {ms} ms, {lines} changes");
}

fn daemon(daemon: daemon::Daemon) -> ! {
    common::setup_logging("net", "cpsw", "cpswd", common::output_level(), common::file_level());

    let device = DtDevice::from_env().expect("cpswd: not started by hwd (no HWD_DT_PATH)");
    if device.regs.first().map(|r| r.0) != Some(regs::CPSW_BASE) {
        log::info!("cpswd: {} is not the MCU CPSW2G; exiting", device.path);
        daemon.ready();
        process::exit(0);
    }
    for _ in 0..200 {
        if std::fs::metadata("/scheme/tisci/host").is_ok() {
            break;
        }
        thread::sleep(Duration::from_millis(50));
    }
    let phy = phy_params(&device.path);
    log::info!("cpswd: {}: PHY address {} rx-delay {} tx-delay {} fifo-depth {}", device.path, phy.addr, phy.rx_delay, phy.tx_delay, phy.fifo_depth);

    let setup = || -> Result<Cpsw, String> {
        let regs = Regs::open()?;
        let caps = udmap_caps()?;
        Cpsw::new(regs, &phy, caps)
    };
    let mut cpsw = match setup() {
        Ok(c) => c,
        Err(err) => {
            log::error!("cpswd: {}: {err}", device.path);
            daemon.ready();
            process::exit(1);
        }
    };

    // Autonegotiation takes a few seconds; netstack should see the carrier before it starts DHCP.
    let start = Instant::now();
    while start.elapsed() < LINK_WAIT {
        cpsw.service();
        if cpsw.update_link() && cpsw.is_up() {
            break;
        }
        thread::sleep(Duration::from_millis(20));
    }
    if !cpsw.is_up() {
        log::info!("cpswd: no link yet (cable unplugged?), continuing");
    }

    // Adaptive polling is the default. Ring completion interrupts are opt-in (/etc/cpswd-irq or CPSWD_IRQ=1); any
    // failure leaves the polling.
    let want_irq = std::path::Path::new("/etc/cpswd-irq").exists() || std::env::var("CPSWD_IRQ").as_deref() == Ok("1");
    let mut irq = if !want_irq {
        log::info!("cpswd: adaptive polling (interrupts: /etc/cpswd-irq or CPSWD_IRQ=1)");
        None
    } else {
        match irq::setup(cpsw.regs(), cpsw.plan()) {
            Ok(i) => {
                log::info!("cpswd: interrupt driven: vint {} SPI {} rings {:?}; 100 ms safety poll", i.vint(), i.spi, i.events());
                Some(i)
            }
            Err(e) => {
                log::warn!("cpswd: ring interrupts unavailable ({e}); adaptive polling");
                None
            }
        }
    };
    let tick = if irq.is_some() { TICK_IRQ } else { TICK };

    let period_us = std::sync::Arc::new(std::sync::atomic::AtomicU64::new(tick.as_micros() as u64));
    let period_thread = period_us.clone();
    // Fast polling (plain sleeps of the adaptive period) or sleeping on the interrupt (parked, safety timeout).
    let fast = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(irq.is_none()));
    let fast_thread = fast.clone();
    let (mut tick_rx, mut tick_tx) = std::io::pipe().expect("cpswd: failed to create pipe");
    let tick_thread = thread::Builder::new()
        .name("cpswd-tick".into())
        .spawn(move || loop {
            if fast_thread.load(std::sync::atomic::Ordering::Relaxed) {
                thread::sleep(Duration::from_micros(period_thread.load(std::sync::atomic::Ordering::Relaxed)));
            } else {
                // Parked, so that the interrupt handler can start the fast polling at once.
                thread::park_timeout(TICK_IRQ);
            }
            if tick_tx.write_all(&[0]).is_err() {
                return;
            }
        })
        .expect("cpswd: failed to spawn tick thread");
    let tick_thread = tick_thread.thread().clone();

    let mut scheme = NetworkScheme::new(move || cpsw, daemon, "network.cpsw".to_string());

    user_data! {
        enum Source {
            Irq,
            Tick,
            Scheme,
        }
    }
    // The tick pipe must be NON-blocking: events are edge-style and can be stale (their byte was already drained by an
    // earlier read, and one read takes up to 64 bytes), and a blocking read here then parks the main thread until the
    // next tick byte, up to the 100 ms safety tick, while interrupt events wait behind it (OxAIde-OS/base#24).
    let _ = syscall::fcntl(tick_rx.as_raw_fd() as usize, syscall::F_SETFL, syscall::O_NONBLOCK);
    let event_queue = EventQueue::<Source>::new().expect("cpswd: failed to create event queue");
    if let Some(i) = &irq {
        event_queue
            .subscribe(i.file.as_raw_fd() as usize, Source::Irq, event::EventFlags::READ)
            .expect("cpswd: failed to watch the interrupt");
    }
    event_queue
        .subscribe(tick_rx.as_raw_fd() as usize, Source::Tick, event::EventFlags::READ)
        .expect("cpswd: failed to watch the tick pipe");
    event_queue
        .subscribe(scheme.event_handle().raw(), Source::Scheme, event::EventFlags::READ)
        .expect("cpswd: failed to watch the scheme");

    libredox::call::setrens(0, 0).expect("cpswd: failed to enter null namespace");

    service_and_tick(&mut scheme);
    let mut last_link = Instant::now();
    let mut last_stats = Instant::now();
    let mut drain = [0u8; 64];
    let mut pending: Option<[u8; 8]> = None;
    let mut hist = Hist::new();
    let mut spin_now;
    let mut cycles = 0u32;
    let mut idle_since = Instant::now();
    let mut event_queue = event_queue;
    loop {
        let event = match event_queue.next() {
            Some(Ok(event)) => event,
            Some(Err(e)) if e.errno() == syscall::EINTR => continue,
            Some(Err(e)) => panic!("cpswd: failed to get next event: {e}"),
            None => break,
        };
        spin_now = false;
        if let Source::Irq = event.user_data {
            let i = irq.as_mut().expect("irq event without irq");
            let mut count = [0u8; 8];
            if matches!(i.file.read(&mut count), Ok(8)) && pending.is_none() {
                // The line stays masked while the rings are polled (the ring event is level-like: up when non-empty,
                // down when empty); it is unmasked when they have been empty for NAPI_IDLE.
                scheme.adapter_mut().stats.irqs += 1;
                pending = Some(count);
                idle_since = Instant::now();
                period_us.store(TICK_MIN_US, std::sync::atomic::Ordering::Relaxed);
                fast.store(true, std::sync::atomic::Ordering::Relaxed);
                tick_thread.unpark();
            }
        }
        if let Source::Tick = event.user_data {
            // drain until the pipe is empty (EAGAIN): a stale event finds nothing and does not block
            while matches!(tick_rx.read(&mut drain), Ok(n) if n > 0) {}
            hist.tick(!fast.load(std::sync::atomic::Ordering::Relaxed));
            let c = scheme.adapter_mut();
            if let Some(i) = irq.as_mut() {
                let n = c.service();
                c.stats.poll_found += n as u64;
                match pending {
                    Some(count) => {
                        if n > 0 {
                            idle_since = Instant::now();
                        } else if idle_since.elapsed() >= NAPI_IDLE {
                            // Quiet: clear the status, look at the rings once more, then unmask and sleep on the interrupt.
                            i.clear(c.regs(), false);
                            let again = c.service();
                            c.stats.poll_found += again as u64;
                            if again > 0 {
                                idle_since = Instant::now();
                            } else {
                                cycles += 1;
                                if cycles <= 50 {
                                    let occ = c.occupancy();
                                    i.trace(c.regs(), occ, &format!("re-arm {cycles}: before unmask"));
                                }
                                let _ = i.file.write(&count);
                                if cycles <= 50 {
                                    let occ = c.occupancy();
                                    i.trace(c.regs(), occ, &format!("re-arm {cycles}: after unmask"));
                                }
                                if cycles <= 5 || cycles == 10 || cycles == 20 || cycles == 40 {
                                    watch(i, c, 50, &format!("re-arm {cycles}"));
                                }
                                pending = None;
                                fast.store(false, std::sync::atomic::Ordering::Relaxed);
                            }
                        }
                    }
                    None => {
                        // An interrupt whose event never reached us stays masked until acknowledged.
                        let mut count = [0u8; 8];
                        if matches!(i.file.read(&mut count), Ok(8)) {
                            pending = Some(count);
                            idle_since = Instant::now();
                            period_us.store(TICK_MIN_US, std::sync::atomic::Ordering::Relaxed);
                            fast.store(true, std::sync::atomic::Ordering::Relaxed);
                            tick_thread.unpark();
                        }
                    }
                }
            } else {
                // Polling: spin briefly while traffic flows, back off to the idle period.
                let n = c.service();
                spin_now = n > 0;
                let cur = period_us.load(std::sync::atomic::Ordering::Relaxed);
                let next = if n > 0 { TICK_MIN_US } else { (cur * 2).min(TICK.as_micros() as u64) };
                period_us.store(next, std::sync::atomic::Ordering::Relaxed);
            }
            if last_link.elapsed() >= LINK_POLL {
                last_link = Instant::now();
                c.update_link();
            }
            if last_stats.elapsed() >= STATS_INTERVAL {
                last_stats = Instant::now();
                log_stats(c);
            }
        }
        service_and_tick(&mut scheme);
        if spin_now {
            spin(&mut scheme);
        }
    }
    unreachable!()
}

fn main() {
    common::init();
    daemon::Daemon::new(daemon);
}
