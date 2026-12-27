//! genetd: Broadcom GENET v5 Ethernet (BCM2711, Raspberry Pi 4) on
//! devicetree platforms. Started by hwd from the root filesystem; serves
//! `network.genet` for netstack. Hardware programming follows FreeBSD's
//! if_genet.c (BSD-2-Clause); see device.rs and regs.rs.
//!
//! One thread serves everything: interrupts (INTRL2_0 rx/tx DMA done), the
//! scheme, and a slow tick (link poll once a second, stats every 30 s, and a
//! safety net if an interrupt is lost). Without a usable interrupt the tick
//! thread runs every few milliseconds and the driver polls.

use std::io::{Read, Write};
use std::os::fd::AsRawFd;
use std::time::{Duration, Instant};
use std::{process, thread};

use driver_network::NetworkScheme;
use dt_interface::{DtDevice, Tree};
use event::{user_data, EventQueue};

mod device;
mod regs;

use device::{Genet, PhyMode};

const LINK_POLL: Duration = Duration::from_secs(1);
const STATS_INTERVAL: Duration = Duration::from_secs(30);
/// Wait this long for autonegotiation before netstack sees the adapter, so
/// DHCP's first packets aren't dropped for lack of carrier.
const LINK_WAIT: Duration = Duration::from_secs(6);
/// Used when neither the devicetree nor the controller has an address:
/// locally administered, unicast.
const FALLBACK_MAC: [u8; 6] = [0x02, 0x52, 0x44, 0x58, 0x47, 0x45];

struct DtInfo {
    phy_mode: PhyMode,
    phy_addr: u32,
    mac: Option<[u8; 6]>,
}

fn read_dt(path: &str) -> DtInfo {
    let mut info = DtInfo { phy_mode: PhyMode::RgmiiRxId, phy_addr: 1, mac: None };
    let dtb = match dt_interface::read_dtb() {
        Ok(dtb) => dtb,
        Err(err) => {
            log::warn!("genetd: cannot read the devicetree ({err}); using defaults");
            return info;
        }
    };
    let Ok(tree) = Tree::parse(&dtb) else {
        log::warn!("genetd: cannot parse the devicetree; using defaults");
        return info;
    };
    let Some(node) = tree.find_path(path) else {
        log::warn!("genetd: {path} not in the devicetree; using defaults");
        return info;
    };

    match tree.strings(node, "phy-mode").first() {
        Some(s) => match PhyMode::from_dt(s) {
            Some(mode) => info.phy_mode = mode,
            None => log::warn!("genetd: unknown phy-mode {s:?}; using rgmii-rxid"),
        },
        None => log::warn!("genetd: no phy-mode; using rgmii-rxid"),
    }

    if let Some(phy) = tree.prop_u32(node, "phy-handle").and_then(|h| tree.by_phandle(h)) {
        if let Some(reg) = tree.prop_u32(phy, "reg") {
            info.phy_addr = reg;
        }
    }

    for name in ["mac-address", "local-mac-address", "address"] {
        if let Some(v) = tree.prop(node, name) {
            if v.len() == 6 {
                let mut mac = [0u8; 6];
                mac.copy_from_slice(v);
                // An all-zero property is a placeholder for the bootloader.
                if mac != [0; 6] {
                    info.mac = Some(mac);
                    break;
                }
            }
        }
    }
    info
}

/// The address the firmware may have left in the controller (FreeBSD reads
/// it only when RBUF is not held in reset).
fn mac_from_registers(base: usize) -> Option<[u8; 6]> {
    let rd = |off: usize| unsafe { std::ptr::read_volatile((base + off) as *const u32) };
    if rd(regs::SYS_RBUF_FLUSH_CTRL) & regs::SYS_RBUF_FLUSH_RESET != 0 {
        return None;
    }
    let (m0, m1) = (rd(regs::UMAC_MAC0), rd(regs::UMAC_MAC1));
    if m0 == 0 && (m1 & 0xffff) == 0 {
        return None;
    }
    Some([(m0 >> 24) as u8, (m0 >> 16) as u8, (m0 >> 8) as u8, m0 as u8, (m1 >> 8) as u8, m1 as u8])
}

fn log_stats(g: &Genet) {
    let s = &g.stats;
    log::info!(
        "stats: rx frames {} bytes {} errors {} queue-drops {} ring-full {}; tx frames {} no-link {} ring-full {} oversize {}; irqs {} (recovered {}) link {}",
        s.rx_frames,
        s.rx_bytes,
        s.rx_errors,
        s.rx_queue_drops,
        s.rx_ring_full,
        s.tx_frames,
        s.tx_nolink,
        s.tx_ring_full,
        s.tx_oversize,
        s.irqs,
        s.irq_recovered,
        match g.link() {
            Some(l) => format!("{} Mb/s {}", l.speed, if l.full { "full" } else { "half" }),
            None => "down".to_string(),
        }
    );
}

/// Drain the hardware rings, then let netstack's pending reads/writes run.
fn service_and_tick(scheme: &mut NetworkScheme<Genet>) {
    scheme.adapter_mut().service();
    scheme.tick().expect("genetd: scheme tick failed");
}

fn daemon(daemon: daemon::Daemon) -> ! {
    common::setup_logging("net", "genet", "genetd", common::output_level(), common::file_level());

    let device = DtDevice::from_env().expect("genetd: not started by hwd (no HWD_DT_PATH)");
    let base_ptr = unsafe { device.map_reg(0) }.expect("genetd: map registers");
    let base = base_ptr as usize;
    let dt = read_dt(&device.path);

    let (mac, source) = if let Some(mac) = dt.mac {
        (mac, "devicetree")
    } else if let Some(mac) = mac_from_registers(base) {
        (mac, "controller registers")
    } else {
        (FALLBACK_MAC, "fixed fallback")
    };
    log::info!(
        "genetd: {}: MAC {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x} from {source}, phy-mode {:?}, phy address {}",
        device.path,
        mac[0],
        mac[1],
        mac[2],
        mac[3],
        mac[4],
        mac[5],
        dt.phy_mode,
        dt.phy_addr
    );

    // Interrupt 0 (SPI 157); polling if it can't be opened.
    let mut irq = match device.open_irq(0) {
        Ok(f) => Some(f),
        Err(err) => {
            log::warn!("genetd: {err}; polling");
            None
        }
    };
    log::info!("genetd: {}", if irq.is_some() { "interrupt driven" } else { "polled" });

    let mut genet = match unsafe { Genet::new(base, mac, dt.phy_addr, dt.phy_mode) } {
        Ok(g) => g,
        Err(err) => {
            log::error!("genetd: {}: {err}", device.path);
            daemon.ready();
            process::exit(1);
        }
    };

    // Autonegotiation takes a few seconds. Poll with yield_now: timed sleeps
    // on Redox can overshoot by seconds when the system is idle.
    let start = Instant::now();
    while start.elapsed() < LINK_WAIT {
        if genet.update_link() && genet.is_up() {
            break;
        }
        for _ in 0..1000 {
            thread::yield_now();
        }
    }
    if !genet.is_up() {
        log::info!("genetd: no link yet (cable unplugged?), continuing");
    }

    // Slow tick through a pipe so the single event loop owns the hardware.
    let (mut tick_rx, mut tick_tx) = std::io::pipe().expect("genetd: failed to create pipe");
    let period = if irq.is_some() { LINK_POLL } else { Duration::from_millis(2) };
    thread::Builder::new()
        .name("genetd-tick".into())
        .spawn(move || loop {
            thread::sleep(period);
            if tick_tx.write_all(&[0]).is_err() {
                return;
            }
        })
        .expect("genetd: failed to spawn tick thread");

    let mut scheme = NetworkScheme::new(move || genet, daemon, "network.genet".to_string());

    user_data! {
        enum Source {
            Irq,
            Tick,
            Scheme,
        }
    }

    let event_queue = EventQueue::<Source>::new().expect("genetd: failed to create event queue");
    if let Some(irq) = &irq {
        event_queue
            .subscribe(irq.as_raw_fd() as usize, Source::Irq, event::EventFlags::READ)
            .expect("genetd: failed to watch the interrupt");
    }
    event_queue
        .subscribe(tick_rx.as_raw_fd() as usize, Source::Tick, event::EventFlags::READ)
        .expect("genetd: failed to watch the tick pipe");
    event_queue
        .subscribe(scheme.event_handle().raw(), Source::Scheme, event::EventFlags::READ)
        .expect("genetd: failed to watch the scheme");

    libredox::call::setrens(0, 0).expect("genetd: failed to enter null namespace");

    service_and_tick(&mut scheme);
    let mut last_link = Instant::now();
    let mut last_stats = Instant::now();
    let mut drain = [0u8; 64];
    // The tick pipe must be NON-blocking: tick events can be stale (their byte was already drained by an earlier
    // read, and one read takes up to 64 bytes), and a blocking read then parks the main thread until the next tick
    // byte while interrupt events wait behind it (OxAIde-OS/base#59, same fault as cpswd, base#24).
    let _ = syscall::fcntl(tick_rx.as_raw_fd() as usize, syscall::F_SETFL, syscall::O_NONBLOCK);

    let mut event_queue = event_queue;
    loop {
        let event = match event_queue.next() {
            Some(Ok(event)) => event,
            // The wait was interrupted (seen on the Pi 4 under SSH load);
            // nothing happened, wait again.
            Some(Err(e)) if e.errno() == syscall::EINTR => continue,
            Some(Err(e)) => panic!("genetd: failed to get next event: {e}"),
            None => break,
        };
        driver_network::lat::mark("d_evt");
        driver_network::prof::ev(driver_network::prof::E::DEvt);
        match event.user_data {
            Source::Irq => {
                driver_network::lat::mark("d_irq");
                let irq = irq.as_mut().expect("irq event without irq");
                let mut count = [0u8; 8];
                // 0 bytes: nothing new since the last acknowledgement.
                let fresh = matches!(irq.read(&mut count), Ok(8));
                let g = scheme.adapter_mut();
                g.stats.irqs += 1;
                let bits = g.irq_status();
                let known = regs::IRQ_RXDMA_DONE | regs::IRQ_TXDMA_DONE;
                if bits & !known != 0 {
                    g.stats.unexpected_irq_bits += 1;
                }
                // Acknowledge to the kernel (unmask the level interrupt).
                if fresh {
                    let _ = irq.write(&count);
                }
            }
            Source::Tick => {
                // drain until the pipe is empty (EAGAIN): a stale event finds nothing and does not block
                while matches!(tick_rx.read(&mut drain), Ok(n) if n > 0) {}
                // An interrupt whose event never arrived stays masked in the
                // kernel until it is acknowledged: the network then runs only
                // from this tick (seen on the Pi 4 with 4 CPUs). Reading the
                // irq file is non-blocking and returns the count if it is
                // unacknowledged; acknowledge it here.
                if let Some(irq) = irq.as_mut() {
                    let mut count = [0u8; 8];
                    if matches!(irq.read(&mut count), Ok(8)) {
                        let g = scheme.adapter_mut();
                        g.stats.irq_recovered += 1;
                        let _ = g.irq_status();
                        let _ = irq.write(&count);
                    }
                }
                let g = scheme.adapter_mut();
                if last_link.elapsed() >= LINK_POLL {
                    last_link = Instant::now();
                    g.update_link();
                }
                if last_stats.elapsed() >= STATS_INTERVAL {
                    last_stats = Instant::now();
                    log_stats(g);
                }
            }
            Source::Scheme => {}
        }
        service_and_tick(&mut scheme);
        driver_network::lat::mark("d_tickd");
    }
    unreachable!()
}

fn main() {
    common::init();
    daemon::Daemon::new(daemon);
}
