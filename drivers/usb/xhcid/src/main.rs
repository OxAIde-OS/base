//! The eXtensible Host Controller Interface (XHCI) Daemon
//!
//! This crate provides the executable xhcid daemon that implements the driver for interacting with
//! a PCIe XHCI device
//!
//! XHCI is a standard for the USB Host Controller interface specified by Intel that provides a
//! common register interface for systems to use to interact with the Universal Serial Bus (USB)
//! subsystem.
//!
//! USB consists of three types of devices: The Host Controller/Root Hub, USB Hubs, and Endpoints.
//! Endpoints represent actual devices connected to the USB fabric. USB Hubs are intermediaries
//! between the Host Controller and the endpoints that report when devices have been connected/disconnected.
//! The Host Controller provides the interface to the USB subsystem that software running on the
//! system's CPU can interact with. It's a tree-like structure, which the Host Controller enumerating
//! and addressing all the hubs and endpoints in the tree. Data then flows through the fabric
//! using the USB protocol (2.0 or 3.2) as packets. Hubs have multiple ports that endpoints can
//! connect to, and they notify the Host Controller/Root Hub when devices are hot plugged or removed.
//!
//! This documentation will refer directly to the relevant standards, which are as follows:
//!
//! - XHCI  - [eXtensible Host Controller Interface for Universal Serial Bus (xHCI) Requirements Specification](https://www.intel.com/content/dam/www/public/us/en/documents/technical-specifications/extensible-host-controler-interface-usb-xhci.pdf)
//! - USB2  - [Universal Serial Bus Specification](https://www.usb.org/document-library/usb-20-specification)
//! - USB32 - [Universal Serial Bus 3.2 Specification Revision 1.1](https://usb.org/document-library/usb-32-revision-11-june-2022)
//!
#![allow(warnings)]

#[macro_use]
extern crate bitflags;

use std::sync::Arc;

use common::MemoryType;
use pcid_interface::irq_helpers::{self, pci_try_allocate_interrupt_vector, InterruptVector};
use pcid_interface::PciFunctionHandle;
use redox_scheme::scheme::register_sync_scheme;
use redox_scheme::Socket;
use scheme_utils::Blocking;

use crate::xhci::{InterruptMethod, Xhci};

// Declare as pub so that no warnings appear due to parts of the interface code not being used by
// the driver. Since there's also a dedicated crate for the driver interface, those warnings don't
// mean anything.
pub mod driver_interface;

mod dwc3;
mod serdes2;
mod serdes2_tables;
mod executor;
mod chmap;
mod req_track;
mod stats;
// Shared with dwc2d: lives in the interface crate.
pub(crate) use xhcid_interface::spawner;
mod intel_quirks;
mod usb;
mod xhci;

fn get_int_method(
    pcid_handle: &mut PciFunctionHandle,
) -> (Option<InterruptVector>, InterruptMethod) {
    // Interrupt-driven by default (A3 in the SP3 roadmap). `/etc/xhcid-polling`
    // forces the old polling reactor, which keeps a core busy.
    if std::path::Path::new("/etc/xhcid-polling").exists() {
        log::info!("xhcid: /etc/xhcid-polling present, polling");
        return (None, InterruptMethod::Polling);
    }

    match pci_try_allocate_interrupt_vector(pcid_handle, "xhcid") {
        Some((interrupt_vector, interrupt_method)) => (
            Some(interrupt_vector),
            match interrupt_method {
                irq_helpers::InterruptMethod::Intx => InterruptMethod::Intx,
                irq_helpers::InterruptMethod::Msi => InterruptMethod::Msi,
            },
        ),
        None => {
            // no interrupts at all
            (None, InterruptMethod::Polling)
        }
    }
}

//TODO: cleanup CSZ support
fn daemon_with_context_size<const N: usize>(
    daemon: daemon::Daemon,
    mut pcid_handle: PciFunctionHandle,
) -> ! {
    let pci_config = pcid_handle.config();

    let mut name = pci_config.func.name();
    name.push_str("_xhci");
    // Set by `--pci`: the scheme of a stopped xhcid can linger in the namespace.
    if let Ok(suffix) = std::env::var("XHCID_SCHEME_SUFFIX") {
        name.push_str(&suffix);
    }

    common::setup_logging(
        "usb",
        "host",
        &name,
        common::output_level(),
        common::file_level(),
    );

    log::debug!("XHCI PCI CONFIG: {:?}", pci_config);

    let address = unsafe { pcid_handle.map_bar(0, MemoryType::Uncacheable) }
        .ptr
        .as_ptr()
        .expose_provenance();

    // Take the controller from the firmware before touching it.
    Xhci::<N>::bios_handoff(address);

    // Must happen before controller init so USB2 devices appear on this HC.
    intel_quirks::route_all_ports_to_xhci(&mut pcid_handle);

    let (irq_file, interrupt_method) = get_int_method(&mut pcid_handle);

    log::info!("XHCI {}", pci_config.func.display());

    run::<N>(daemon, name, address, irq_file, interrupt_method, Some(pcid_handle))
}

/// Everything after the controller's registers are mapped and its
/// interrupt is known; shared by PCI and platform (devicetree) controllers.
fn run<const N: usize>(
    daemon: daemon::Daemon,
    name: String,
    address: usize,
    irq_file: Option<InterruptVector>,
    interrupt_method: InterruptMethod,
    pcid_handle: Option<PciFunctionHandle>,
) -> ! {
    // While still single-threaded (see spawner.rs).
    spawner::init("/etc/xhcid-spawner");
    let scheme_name = format!("usb.{}", name);
    let socket = Arc::new(Socket::create().expect("xhcid: failed to create usb scheme"));

    let hci = Arc::new(
        Xhci::<N>::new(scheme_name.clone(), address, interrupt_method, pcid_handle)
            .expect("xhcid: failed to allocate device"),
    );
    register_sync_scheme(&socket, &scheme_name, &mut &*hci)
        .expect("xhcid: failed to regsiter scheme to namespace");

    daemon.ready();
    {
        let hci = Arc::clone(&hci);
        req_track::set_dump(Box::new(move |slot| hci.dump_slot_ep0(slot)));
    }
    req_track::start_monitor();
    log::info!("controller initialized, starting event reactor and device enumerator");

    xhci::start_irq_reactor(&hci, irq_file);
    xhci::start_device_enumerator(&hci);
    xhci::start_port_snapshots(&hci);

    hci.poll();

    // Serve the scheme from a pool of workers, one request per worker at a
    // time. Endpoint reads block until the device answers (an idle keyboard
    // or NIC can take indefinitely), so a single request loop let one
    // driver's pending interrupt/bulk read stall every other USB driver,
    // e.g. usbscsid's commands behind usbhidd's keyboard read. Requests from
    // one client stay ordered because each client waits for its reply.
    // Drivers that could not be spawned from the initfs (before the root
    // switch) are retried until the root filesystem's drivers exist.
    {
        let hci = Arc::clone(&hci);
        std::thread::Builder::new()
            .name("xhcid-pending".into())
            .spawn(move || {
                while hci.retry_pending_spawns() {
                    std::thread::sleep(std::time::Duration::from_secs(2));
                }
            })
            .expect("xhcid: failed to spawn pending-driver thread");
    }
    for i in 1..SCHEME_WORKERS {
        let socket = Arc::clone(&socket);
        let hci = Arc::clone(&hci);
        std::thread::Builder::new()
            .name(format!("xhcid-req-{i}"))
            .spawn(move || serve_requests(socket, &*hci))
            .expect("xhcid: failed to spawn request worker");
    }
    serve_requests(socket, &*hci)
}

/// One request worker. With several threads blocked reading the same scheme
/// socket, a woken reader can find the request already taken (EAGAIN/EINTR),
/// which `process_requests_blocking` treats as fatal; just try again.
fn serve_requests<const N: usize>(socket: Arc<Socket>, hci: &Xhci<N>) -> ! {
    let mut handler = Blocking::new(socket, 1);
    let mut scheme = hci;
    loop {
        if let Err(err) = handler.process_requests_nonblocking(&mut scheme) {
            panic!("xhcid: failed to process requests: {err}");
        }
    }
}

/// Number of threads serving xhcid's scheme. Each can be parked in one
/// blocking transfer, so this bounds concurrent outstanding transfers.
const SCHEME_WORKERS: usize = 32;

/// A controller described by the devicetree, started by hwd (hwd.toml):
/// `generic-xhci`, or a Synopsys DWC3 core that is first put into host mode.
fn platform_daemon(daemon: daemon::Daemon) -> ! {
    let device = dt_interface::DtDevice::from_env().expect("xhcid: no HWD_DT_PATH");
    // Cadence USB3 (TI J721E: `cdns,usb3`): regs are "otg", "xhci", "dev"; the xHCI registers are
    // reg 1. Only the host-mode node is used (the AI-64's usb0 is peripheral-only and unpowered).
    let is_cdns = device.compatible.iter().any(|c| c == "cdns,usb3");
    let xhci_reg = if is_cdns { 1 } else { 0 };
    let phys = device.regs.get(xhci_reg).map(|r| r.0).unwrap_or(0);
    let name = format!("platform-{phys:x}_xhci");
    common::setup_logging("usb", "host", &name, common::output_level(), common::file_level());

    // The Cadence controller has been seen to lose or ignore a doorbell for a bulk OUT TD, a control TD or a command (see doorbell_watchdog).
    if is_cdns {
        xhci::irq_reactor::set_doorbell_watchdog(true);
        xhci::set_cadence_quirks(true);
    }
    if is_cdns {
        let mode = dt_interface::read_dtb()
            .ok()
            .and_then(|dtb| {
                let tree = dt_interface::Tree::parse(&dtb).ok()?;
                let node = tree.find_path(&device.path)?;
                Some(
                    tree.strings(node, "dr_mode")
                        .first()
                        .map(|s| s.to_string())
                        .unwrap_or_default(),
                )
            })
            .unwrap_or_default();
        if mode != "host" && mode != "otg" {
            log::info!("xhcid: {} dr_mode {:?}: not a host controller, exiting", device.path, mode);
            std::process::exit(0);
        }
        // The block is powered by the DMSC System Firmware, which U-Boot's
        // teardown left off: any access faults (SError). Power the wrapper
        // (TI-SCI device 289 = USB1) and its clocks through tiscid first.
        // Ids are the J721E ones (power-domains/clocks of usbss1 in the DT).
        if let Err(e) = tisci_power_usb1() {
            log::error!("xhcid: cannot power the USB wrapper through tiscid: {e}");
            std::process::exit(1);
        }
        // TI USB wrapper (parent node, e.g. cdns-usb@4114000): the controller is held in
        // reset (PWRUP_RST clear) until the wrapper is configured; touching it earlier
        // hangs the bus. Register facts: PID 0x0, W1 0x4 (bit0 PWRUP_RST, bit9 MODESTRAP_SEL,
        // bits18:17 MODESTRAP, bit19 USB2_ONLY), STATIC_CONFIG 0x8 (bits8:5 PLL_REF_SEL).
        // Opt-in SuperSpeed lane bring-up (bootarg xhciserdes=N, see serdes2.rs); off by default.
        let serdes_up = match serdes2::run(serdes2::bootarg("xhciserdes").unwrap_or(255)) {
            Ok(up) => up,
            Err(e) => {
                log::error!("xhcid: serdes2: {e}");
                false
            }
        };
        if let Err(e) = ti_usb_wrapper(&device.path, serdes_up) {
            log::error!("xhcid: TI USB wrapper setup failed: {e}");
            std::process::exit(1);
        }
        // Cadence USBSS OTG block (register map from the controller documentation / U-Boot
        // drd.h facts): DID 0x0, RID 0x4, CAPABILITIES 0x8, CMD 0x10, STS 0x14, STATE 0x18.
        // Firmware (U-Boot `usb start`) may or may not have left the host side running, so
        // request it: CMD.HOST_BUS_REQ (bit 1) with the OTG state machine disabled (bit 3),
        // then wait for STS.XHCI_READY (bit 26).
        if let Ok(otg) = unsafe { device.map_reg(0) } {
            let rd = |off: usize| unsafe { std::ptr::read_volatile(otg.add(off) as *const u32) };
            log::info!(
                "xhcid: cdns otg DID {:#010x} RID {:#010x} CAP {:#010x} CMD {:#010x} STS {:#010x} STATE {:#010x}",
                rd(0x0), rd(0x4), rd(0x8), rd(0x10), rd(0x14), rd(0x18)
            );
            const STS_XHCI_READY: u32 = 1 << 26;
            if rd(0x14) & STS_XHCI_READY == 0 {
                unsafe { std::ptr::write_volatile(otg.add(0x10) as *mut u32, (1 << 1) | (1 << 3)) };
                for _ in 0..1000 {
                    if rd(0x14) & STS_XHCI_READY != 0 {
                        break;
                    }
                    std::thread::sleep(std::time::Duration::from_millis(1));
                }
                log::info!(
                    "xhcid: cdns host requested: CMD {:#010x} STS {:#010x} (xhci ready: {})",
                    rd(0x10), rd(0x14), rd(0x14) & STS_XHCI_READY != 0
                );
            }
        }
    }

    let address = unsafe { device.map_reg(xhci_reg) }.expect("xhcid: map registers") as usize;
    if is_cdns {
        let caplen = unsafe { std::ptr::read_volatile(address as *const u32) };
        let usbsts_off = (caplen & 0xff) as usize;
        let sts = unsafe { std::ptr::read_volatile((address + usbsts_off + 4) as *const u32) };
        let cmd = unsafe { std::ptr::read_volatile((address + usbsts_off) as *const u32) };
        log::info!("xhcid: cdns xhci cap {caplen:#010x} USBCMD {cmd:#010x} USBSTS {sts:#010x}");
    }
    let stage = if is_cdns { xhci_stage() } else { 4 };
    log::info!("xhcid: bring-up stage {stage}");
    if stage == 1 {
        log::info!("xhcid: stage 1: stopping after the register dump");
        std::process::exit(0);
    }
    if stage == 2 {
        let op = (address + (unsafe { std::ptr::read_volatile(address as *const u32) } & 0xff) as usize) as *mut u32;
        unsafe {
            let sts = |o: *mut u32| std::ptr::read_volatile(o.add(1));
            log::info!("xhcid: stage 2: USBCMD {:#x} USBSTS {:#x}", std::ptr::read_volatile(op), sts(op));
            std::ptr::write_volatile(op, std::ptr::read_volatile(op) & !1); // RS = 0
            std::thread::sleep(std::time::Duration::from_millis(20));
            std::ptr::write_volatile(op, 1 << 1); // HCRST
            let start = std::time::Instant::now();
            // during the reset read nothing but USBCMD/USBSTS
            while std::ptr::read_volatile(op) & (1 << 1) != 0 && start.elapsed().as_secs() < 2 {}
            while sts(op) & (1 << 11) != 0 && start.elapsed().as_secs() < 3 {}
            log::info!("xhcid: stage 2: after HCRST USBCMD {:#x} USBSTS {:#x}", std::ptr::read_volatile(op), sts(op));
        }
        std::process::exit(0);
    }
    let is_fsl_dwc3 = device
        .compatible
        .iter()
        .any(|c| c == "fsl,ls1046a-dwc3" || c == "fsl,ls1028a-dwc3");
    if is_fsl_dwc3 || device.compatible.iter().any(|c| c == "snps,dwc3") {
        unsafe { dwc3::init_host(address, is_fsl_dwc3) };
    }
    // DWC3 lists host/peripheral/otg/wakeup interrupts; the first is the host's.
    let (irq_file, interrupt_method) = if std::path::Path::new("/etc/xhcid-polling").exists() || stage == 3 {
        (None, InterruptMethod::Polling)
    } else {
        match device.open_irq(0) {
            Ok(file) => (Some(InterruptVector::from_irq_file(file)), InterruptMethod::Intx),
            Err(err) => {
                log::warn!("xhcid: {err}; polling");
                (None, InterruptMethod::Polling)
            }
        }
    };
    log::info!("XHCI {} at {:#x}", device.path, phys);

    // Diagnostic only: off unless the marker file /etc/xhcid-irqwatch exists.
    if is_cdns && std::path::Path::new("/etc/xhcid-irqwatch").exists() {
        // IRQ bring-up: sample the controller's interrupt state every 5 s for a minute, together
        // with the GICv3 distributor's view of the xHCI SPI (INTID 32 + first DT interrupt).
        let gicd: Option<(usize, usize)> = (|| {
            let dtb = dt_interface::read_dtb().ok()?;
            let tree = dt_interface::Tree::parse(&dtb).ok()?;
            let gic = (0..tree.nodes.len()).find(|&n| tree.strings(n, "compatible").iter().any(|c| c.starts_with("arm,gic-v3")))?;
            let base = tree.regs(gic).first()?.0 as usize;
            let intid = 32 + 104; // SPI 104 (the usb1 host interrupt in the J721E DT)
            let p = unsafe { common::physmap(base, 0x10000, common::Prot::RO, common::MemoryType::DeviceMemory) }.ok()? as usize;
            Some((p, intid))
        })();
        std::thread::spawn(move || {
            let rd = |a: usize| unsafe { std::ptr::read_volatile(a as *const u32) };
            let caplen = (rd(address) & 0xff) as usize;
            let op = address + caplen;
            let rt = address + rd(address + 0x18) as usize;
            for i in 0..12 {
                std::thread::sleep(std::time::Duration::from_secs(5));
                log::info!(
                    "xhcid: irq-watch {}: USBCMD {:#x} USBSTS {:#x} IMAN {:#x} IMOD {:#x} ERDP {:#x}{:08x}",
                    i, rd(op), rd(op + 4), rd(rt + 0x20), rd(rt + 0x24), rd(rt + 0x3c), rd(rt + 0x38)
                );
                if let Some((g, intid)) = gicd {
                    let w = intid / 32;
                    let bit = 1u32 << (intid % 32);
                    let f = |off: usize| (rd(g + off + w * 4) & bit != 0) as u8;
                    log::info!(
                        "xhcid: gicd INTID {intid}: enabled {} pending {} active {} cfg {:#x} route {:#x}{:08x}",
                        f(0x100), f(0x200), f(0x300),
                        (rd(g + 0xc00 + (intid / 16) * 4) >> ((intid % 16) * 2)) & 3,
                        rd(g + 0x6000 + intid * 8 + 4), rd(g + 0x6000 + intid * 8)
                    );
                }
            }
        });
    }
    let cap = unsafe { &mut *(address as *mut xhci::CapabilityRegs) };
    if cap.csz() {
        run::<{ xhci::CONTEXT_64 }>(daemon, name, address, irq_file, interrupt_method, None)
    } else {
        run::<{ xhci::CONTEXT_32 }>(daemon, name, address, irq_file, interrupt_method, None)
    }
}

fn main() {
    // Driver-spawning helper (see spawner.rs); must run before anything else.
    if std::env::args().nth(1).as_deref() == Some("--spawner") {
        spawner::run_helper();
    }
    // Platform controller started by hwd from the devicetree.
    if std::env::var_os(dt_interface::ENV_PATH).is_some() {
        common::init();
        daemon::Daemon::new(platform_daemon);
    }
    // `xhcid --pci 0000--00--14.0`: start by hand (not from pcid-spawner), for
    // testing a new build on a running system after stopping the old xhcid.
    let mut args = std::env::args().skip(1);
    if args.next().as_deref() == Some("--pci") {
        let path = std::path::Path::new("/scheme/pci").join(args.next().expect("--pci needs an address"));
        if std::env::var_os("XHCID_SCHEME_SUFFIX").is_none() {
            unsafe { std::env::set_var("XHCID_SCHEME_SUFFIX", "_test") };
        }
        daemon::Daemon::new_unsupervised(move |d| {
            common::init();
            let handle = PciFunctionHandle::connect_by_path(&path)
                .unwrap_or_else(|e| panic!("xhcid: cannot open {}: {e}", path.display()));
            daemon(d, handle)
        });
    }
    pcid_interface::pci_daemon(daemon);
}

fn daemon(daemon: daemon::Daemon, mut pcid_handle: PciFunctionHandle) -> ! {
    let address = unsafe { pcid_handle.map_bar(0, MemoryType::Uncacheable) }
        .ptr
        .as_ptr()
        .expose_provenance();
    let cap = unsafe { &mut *(address as *mut xhci::CapabilityRegs) };
    if cap.csz() {
        daemon_with_context_size::<{ xhci::CONTEXT_64 }>(daemon, pcid_handle)
    } else {
        daemon_with_context_size::<{ xhci::CONTEXT_32 }>(daemon, pcid_handle)
    }
}

/// Wait for `/scheme/tisci` (tiscid starts first, but be safe) and bring up
/// USB1 on the J721E: device 289 on, USB2_REFCLK (clock 15) parented to HFOSC0
/// (clock 16) and enabled, the low-power clock (3) enabled.
fn tisci_power_usb1() -> Result<(), String> {
    use std::io::Write;
    let start = std::time::Instant::now();
    while !std::path::Path::new("/scheme/tisci/version").exists() {
        if start.elapsed() > std::time::Duration::from_secs(10) {
            return Err("no /scheme/tisci".into());
        }
        std::thread::sleep(std::time::Duration::from_millis(50));
    }
    let put = |path: &str, cmd: &str| -> Result<(), String> {
        let mut f = std::fs::OpenOptions::new().write(true).open(path).map_err(|e| format!("{path}: {e}"))?;
        f.write_all(cmd.as_bytes()).map_err(|e| format!("{path} <- {cmd}: {e}"))?;
        Ok(())
    };
    put("/scheme/tisci/dev/289", "on")?;
    put("/scheme/tisci/clk/289/15", "parent 16")?;
    put("/scheme/tisci/clk/289/15", "enable")?;
    put("/scheme/tisci/clk/289/3", "enable")?;
    for p in ["/scheme/tisci/version", "/scheme/tisci/dev/289", "/scheme/tisci/clk/289/15", "/scheme/tisci/clk/289/3"] {
        match std::fs::read_to_string(p) {
            Ok(t) => log::info!("xhcid: {p}: {}", t.trim()),
            Err(e) => log::warn!("xhcid: {p}: {e}"),
        }
    }
    Ok(())
}

/// Bring the J721E USB wrapper out of reset in host, USB2-only mode (no SERDES yet).
fn ti_usb_wrapper(path: &str, serdes_up: bool) -> Result<(), String> {
    let parent = path.rsplit_once('/').ok_or("bad path")?.0;
    let addr = parent
        .rsplit_once('@')
        .and_then(|(_, a)| u64::from_str_radix(a, 16).ok())
        .ok_or("no unit address in the parent node")?;
    let base = unsafe {
        common::physmap(addr as usize, 0x1000, common::Prot::RW, common::MemoryType::DeviceMemory)
    }
    .map_err(|e| format!("physmap {addr:#x}: {e}"))? as *mut u8;
    let rd = |off: usize| unsafe { std::ptr::read_volatile(base.add(off) as *const u32) };
    let wr = |off: usize, v: u32| unsafe { std::ptr::write_volatile(base.add(off) as *mut u32, v) };
    log::info!("xhcid: wrapper {addr:#x}: PID {:#010x} W1 {:#010x} STATIC {:#010x}", rd(0), rd(4), rd(8));
    // Reference clock rate code (kHz table), from the clock tiscid just enabled.
    const RATES_KHZ: [u64; 13] = [9600, 10000, 12000, 19200, 20000, 24000, 25000, 26000, 38400, 40000, 58000, 50000, 52000];
    let clk = std::fs::read_to_string("/scheme/tisci/clk/289/15").map_err(|e| format!("tisci clk: {e}"))?;
    let hz: u64 = clk
        .split_whitespace()
        .find_map(|w| w.strip_prefix("rate="))
        .and_then(|v| v.parse().ok())
        .ok_or("no rate in the clk reply")?;
    let code = RATES_KHZ.iter().position(|&k| k == hz / 1000).ok_or(format!("unsupported refclk {hz} Hz"))? as u32;
    let mut w1 = rd(4);
    wr(4, w1 & !1); // assert reset
    let mut st = rd(8);
    st &= !(0xf << 5);
    st |= code << 5;
    st &= !(0x3 << 1);
    wr(8, st);
    w1 = rd(4);
    if serdes_up {
        w1 &= !(1 << 19); // SuperSpeed lane is up
    } else {
        w1 |= 1 << 19; // USB2 only until the SERDES is brought up
    }
    w1 |= 1 << 9; // modestrap select
    w1 &= !(0x3 << 17);
    w1 |= 1 << 17; // host
    wr(4, w1);
    wr(4, w1 | 1); // release reset
    std::thread::sleep(std::time::Duration::from_millis(20));
    log::info!("xhcid: wrapper configured (refclk {hz} Hz code {code}): W1 {:#010x} STATIC {:#010x}", rd(4), rd(8));
    Ok(())
}

/// Bring-up bisect knob: `xhcistage=N` in /chosen/bootargs (U-Boot: `fdt set /chosen bootargs xhcistage=2`).
/// 1: stop after the register dump; 2: stop after one HCRST + CNR wait; 3: run without interrupts
/// (polling, the default for cdns); 4: normal interrupt mode.
/// KNOWN ISSUE: in IRQ mode on the AI-64 about 1 boot in 4 loses an event (usbhubd configure_endpoints
/// times out), probably a reactor/poll race; hence polling by default until that is understood.
fn xhci_stage() -> u32 {
    let dtb = match dt_interface::read_dtb() { Ok(d) => d, Err(_) => return 3 };
    let Ok(tree) = dt_interface::Tree::parse(&dtb) else { return 3 };
    let Some(chosen) = tree.find_path("/chosen") else { return 3 };
    tree.strings(chosen, "bootargs")
        .iter()
        .flat_map(|a| a.split_whitespace())
        .find_map(|w| w.strip_prefix("xhcistage=").and_then(|v| v.parse().ok()))
        .unwrap_or(3)
}
