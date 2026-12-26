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
    let phys = device.regs.first().map(|r| r.0).unwrap_or(0);
    let name = format!("platform-{phys:x}_xhci");
    common::setup_logging("usb", "host", &name, common::output_level(), common::file_level());

    // NVIDIA Tegra194 XUSB: power, pads, clocks, FPCI and the falcon firmware first (the xHCI registers do not
    // respond before that). The firmware is not part of the image: it is copied onto the running root. So that
    // boot does not wait for it, readiness is reported at once and the firmware is waited for (up to 30 min,
    // logged every minute); a firmware or bring-up failure ends the daemon with an error line.
    let mut daemon = Some(daemon);
    #[cfg(target_arch = "aarch64")]
    if device.compatible.iter().any(|c| c == "nvidia,tegra194-xusb") {
        // The Jetson's USB storage is read-only for now, whatever the kernel env says: the USB class drivers
        // spawned from here (usbscsid) get an EMPTY write allow-list, so every write is refused (EROFS). Only
        // nvmed keeps the p6 entry. Set while still single-threaded, before the spawner helper starts.
        unsafe { std::env::set_var("DISK_WRITE_ALLOW", "") };
        // Interrupts work here: do not run the 5 ms fallback timer just because a keyboard waits for a key.
        xhci::irq_reactor::set_quiet_idle(true);
        log::info!("xhcid: Tegra194 USB storage is read-only: DISK_WRITE_ALLOW forced empty for the USB class drivers");
        daemon.take().expect("daemon").ready();
        let fw = std::env::var("XUSB_FIRMWARE").unwrap_or_else(|_| xusbprobe::DEFAULT_FIRMWARE.to_string());
        let start = std::time::Instant::now();
        let mut last = 0u64;
        while !std::path::Path::new(&fw).exists() {
            let waited = start.elapsed().as_secs();
            if waited >= 1800 {
                log::error!("xhcid: Tegra194 XUSB firmware {fw} never appeared; giving up (USB stays off)");
                std::process::exit(1);
            }
            if waited / 60 != last || waited == 0 {
                last = waited / 60;
                log::warn!("xhcid: Tegra194 XUSB firmware {fw} missing; waiting for it to be copied onto the root ({waited} s)");
            }
            std::thread::sleep(std::time::Duration::from_secs(2));
        }
        // let a copy in progress finish
        std::thread::sleep(std::time::Duration::from_secs(1));
        if let Err(err) = xusbprobe::bring_up(&fw) {
            log::error!("xhcid: Tegra194 XUSB bring-up failed: {err}");
            std::process::exit(1);
        }
    }
    let address = unsafe { device.map_reg(0) }.expect("xhcid: map registers") as usize;
    let is_fsl_dwc3 = device
        .compatible
        .iter()
        .any(|c| c == "fsl,ls1046a-dwc3" || c == "fsl,ls1028a-dwc3");
    if is_fsl_dwc3 || device.compatible.iter().any(|c| c == "snps,dwc3") {
        unsafe { dwc3::init_host(address, is_fsl_dwc3) };
    }
    // DWC3 lists host/peripheral/otg/wakeup interrupts; the first is the host's.
    let (irq_file, interrupt_method) = if std::path::Path::new("/etc/xhcid-polling").exists() {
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

    let cap = unsafe { &mut *(address as *mut xhci::CapabilityRegs) };
    let csz = cap.csz();
    // `daemon` is None when readiness was already reported (Tegra194 above).
    let go = move |d: daemon::Daemon| -> ! {
        if csz {
            run::<{ xhci::CONTEXT_64 }>(d, name, address, irq_file, interrupt_method, None)
        } else {
            run::<{ xhci::CONTEXT_32 }>(d, name, address, irq_file, interrupt_method, None)
        }
    };
    match daemon {
        Some(d) => go(d),
        None => daemon::Daemon::new_unsupervised(go),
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
