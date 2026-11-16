//! SD card driver for SDHCI 3.0 host controllers on devicetree platforms
//! (Zynq UltraScale+ Arasan, BCM2711 emmc2). Started by hwd from the initfs
//! so the root filesystem can be on the card. Serves `disk.sdhci-<addr>`.

use std::process;

use driver_block::{DiskScheme, ExecutorTrait, TrivialExecutor};
use dt_interface::{DtDevice, Tree};
use event::{EventFlags, RawEventQueue};

mod sdhci;

fn daemon(daemon: daemon::Daemon) -> ! {
    common::setup_logging("disk", "sdhci", "sdhcid", common::output_level(), common::file_level());

    let device = DtDevice::from_env().expect("sdhcid: not started by hwd (no HWD_DT_PATH)");
    let dt_clock = dt_interface::read_dtb().ok().and_then(|dtb| {
        let tree = Tree::parse(&dtb).ok()?;
        let node = tree.find_path(&device.path)?;
        tree.prop_u32(node, "clock-frequency")
    });
    let base = unsafe { device.map_reg(0) }.expect("sdhcid: map registers");
    let addr = device.regs.first().map(|r| r.0).unwrap_or(0);

    // Without the interrupt the driver polls (and keeps a core busy).
    let irq = match device.open_irq(0).map_err(|e| e.to_string()).and_then(|f| {
        sdhci::IrqWait::new(f).map_err(|e| format!("{}: irq wait: {e}", device.path))
    }) {
        Ok(irq) => Some(irq),
        Err(err) => {
            log::warn!("sdhcid: {err}; polling");
            None
        }
    };
    log::info!("sdhcid: {}: {}", device.path, if irq.is_some() { "interrupt driven" } else { "polled" });

    let card = match sdhci::Sdhci::new(base, dt_clock, irq) {
        Ok(card) => card,
        Err(err) => {
            log::error!("sdhcid: {}: no usable card: {}", device.path, err);
            daemon.ready();
            process::exit(0);
        }
    };

    let mut scheme = DiskScheme::new(
        Some(daemon),
        format!("disk.sdhci-{addr:x}"),
        [(0u32, card)].into_iter().collect(),
        &TrivialExecutor,
    );

    let event_queue = RawEventQueue::new().expect("sdhcid: event queue");
    event_queue
        .subscribe(scheme.event_handle().raw(), 0, EventFlags::READ)
        .expect("sdhcid: subscribe to scheme events");

    libredox::call::setrens(0, 0).expect("sdhcid: enter null namespace");

    for event in event_queue {
        let event = event.expect("sdhcid: event");
        if event.fd == scheme.event_handle().raw() {
            TrivialExecutor.block_on(scheme.tick()).expect("sdhcid: scheme tick");
        }
    }
    process::exit(0);
}

fn main() {
    common::init();
    daemon::Daemon::new(daemon);
}
