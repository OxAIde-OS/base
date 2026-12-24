//! cpswd: TI K3 MCU CPSW2G Ethernet (AI-64) on devicetree platforms. Started by hwd (compatible
//! `ti,j721e-cpsw-nuss`, the MCU node at 0x46000000 only); serves `network.cpsw` for netstack.
//!
//! Needs tiscid (power, Resource Manager, PSI-L pairing) and a kernel with `sys:navss_mmio`: the NAVSS ring and
//! channel run-time pages reject EL0 accesses, so every device register access is done by the kernel in batches.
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
mod mii;
mod regs;
mod tisci;

use device::{Cpsw, PhyParams};

const LINK_POLL: Duration = Duration::from_secs(1);
const STATS_INTERVAL: Duration = Duration::from_secs(30);
const TICK: Duration = Duration::from_millis(2);
const LINK_WAIT: Duration = Duration::from_secs(8);

/// Register access through the kernel's batched call.
pub struct Regs(Navss);

impl Regs {
    fn open() -> std::io::Result<Regs> {
        Navss::open().map(Regs)
    }
    pub fn rd(&self, addr: u64) -> u32 {
        self.0.read(addr).unwrap_or_else(|e| panic!("cpswd: register read {addr:#x}: {e}"))
    }
    pub fn wr(&self, addr: u64, v: u32) {
        self.0.write(addr, v).unwrap_or_else(|e| panic!("cpswd: register write {addr:#x}: {e}"))
    }
    pub fn batch(&self, ops: &mut [Op]) {
        self.0.batch(ops).unwrap_or_else(|e| panic!("cpswd: register batch: {e}"))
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

fn service_and_tick(scheme: &mut NetworkScheme<Cpsw>) {
    scheme.adapter_mut().service();
    scheme.tick().expect("cpswd: scheme tick failed");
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
        let regs = Regs::open().map_err(|e| format!("open /scheme/sys/navss_mmio (needs root and a kernel with it): {e}"))?;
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

    let (mut tick_rx, mut tick_tx) = std::io::pipe().expect("cpswd: failed to create pipe");
    thread::Builder::new()
        .name("cpswd-tick".into())
        .spawn(move || loop {
            thread::sleep(TICK);
            if tick_tx.write_all(&[0]).is_err() {
                return;
            }
        })
        .expect("cpswd: failed to spawn tick thread");

    let mut scheme = NetworkScheme::new(move || cpsw, daemon, "network.cpsw".to_string());

    user_data! {
        enum Source {
            Tick,
            Scheme,
        }
    }
    let event_queue = EventQueue::<Source>::new().expect("cpswd: failed to create event queue");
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
    let mut event_queue = event_queue;
    loop {
        let event = match event_queue.next() {
            Some(Ok(event)) => event,
            Some(Err(e)) if e.errno() == syscall::EINTR => continue,
            Some(Err(e)) => panic!("cpswd: failed to get next event: {e}"),
            None => break,
        };
        if let Source::Tick = event.user_data {
            let _ = tick_rx.read(&mut drain);
            let c = scheme.adapter_mut();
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
    }
    unreachable!()
}

fn main() {
    common::init();
    daemon::Daemon::new(daemon);
}
