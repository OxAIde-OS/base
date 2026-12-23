//! dwc2d: Synopsys DesignWare USB 2.0 OTG host controller (Raspberry Pi 3 and others), started by hwd for the
//! devicetree node. Serves the same `usb.*` scheme as xhcid.

use std::sync::Arc;

use redox_scheme::scheme::register_sync_scheme;
use redox_scheme::Socket;
use scheme_utils::Blocking;

mod hw;
mod scheme;
mod usbdev;

const SCHEME_WORKERS: usize = 16;

fn serve(socket: Arc<Socket>, dwc: Arc<scheme::Dwc2>) -> ! {
    let mut handler = Blocking::new(socket, 1);
    let mut scheme = &*dwc;
    loop {
        if let Err(err) = handler.process_requests_nonblocking(&mut scheme) {
            panic!("dwc2d: failed to process requests: {err}")
        }
    }
}

fn daemon(daemon: daemon::Daemon) -> ! {
    let device = dt_interface::DtDevice::from_env().expect("dwc2d: no HWD_DT_PATH");
    let phys = device.regs.first().map(|r| r.0).unwrap_or(0);
    let name = format!("platform-{phys:x}_dwc2");
    common::setup_logging("usb", "host", &name, common::output_level(), common::file_level());
    log::info!("dwc2d: {} at {:#x}", device.path, phys);

    // While still single-threaded: start the driver-spawning helper (see xhcid's spawner.rs).
    xhcid_interface::spawner::init("/etc/dwc2d-spawner");

    let base = unsafe { device.map_reg(0) }.expect("dwc2d: map registers");
    let mut hw = hw::Hw::new(base);
    if let Err(err) = hw.init() {
        log::error!("dwc2d: controller init failed: {err}");
        daemon.ready();
        std::process::exit(1);
    }

    let scheme_name = format!("usb.{name}");
    let socket = Arc::new(Socket::create().expect("dwc2d: failed to create usb scheme"));
    let dwc = scheme::Dwc2::new(hw, scheme_name.clone());
    register_sync_scheme(&socket, &scheme_name, &mut &*dwc).expect("dwc2d: failed to register scheme");
    daemon.ready();

    {
        let dwc = Arc::clone(&dwc);
        std::thread::Builder::new().name("dwc2-port".into()).spawn(move || dwc.watch_root_port()).expect("dwc2d: port thread");
    }
    for i in 1..SCHEME_WORKERS {
        let (socket, dwc) = (Arc::clone(&socket), Arc::clone(&dwc));
        std::thread::Builder::new().name(format!("dwc2-req-{i}")).spawn(move || serve(socket, dwc)).expect("dwc2d: worker");
    }
    serve(socket, dwc)
}

fn main() {
    // Driver-spawning helper (see xhcid's spawner.rs); must run before anything else.
    if std::env::args().nth(1).as_deref() == Some("--spawner") {
        xhcid_interface::spawner::run_helper();
    }
    common::init();
    daemon::Daemon::new(daemon);
}
