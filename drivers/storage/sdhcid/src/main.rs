//! SD card driver for SDHCI 3.0 host controllers on devicetree platforms
//! (Zynq UltraScale+ Arasan, BCM2711 emmc2). Started by hwd from the initfs
//! so the root filesystem can be on the card. Serves `disk.sdhci-<addr>`.

use std::process;

use driver_block::{DiskScheme, ExecutorTrait, TrivialExecutor};
use dt_interface::{DtDevice, Tree};
use event::{EventFlags, RawEventQueue};

mod barrier;
mod sdhci;

fn daemon(daemon: daemon::Daemon) -> ! {
    common::setup_logging("disk", "sdhci", "sdhcid", common::output_level(), common::file_level());

    let device = DtDevice::from_env().expect("sdhcid: not started by hwd (no HWD_DT_PATH)");
    // BCM2711 emmc2: its bus maps DMA through dma-ranges (bus 0xc0000000 =
    // CPU 0, 1 GiB only; read on a Pi 4 Rev 1.1). sdhcid's ADMA2 hands the
    // controller CPU physical addresses from anywhere in RAM, so use PIO
    // there until DMA addresses are translated through dma-ranges.
    if device.compatible.iter().any(|c| c == "brcm,bcm2711-emmc2") {
        log::info!("sdhcid: {}: bcm2711 emmc2, DMA limited by dma-ranges: PIO", device.path);
        // Single-threaded here, before anything reads the environment.
        unsafe { std::env::set_var("SDHCI_PIO", "1") };
    }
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
            // Not a memory card. An SDIO card (Wi-Fi module)? Identify it.
            match sdhci::Sdhci::probe_sdio(base, dt_clock) {
                Ok(id) => {
                    log::info!(
                        "sdhcid: {}: SDIO card, {} function(s), CCCR rev {:#x}, SDIO rev {:#x}, manufacturer/card {}",
                        device.path,
                        id.functions,
                        id.cccr_rev & 0xF,
                        id.sdio_rev,
                        id.manfid.map_or("unknown".to_string(), |(m, c)| format!("{m:#06x}:{c:#06x}"))
                    );
                    if id.manfid == Some((0x0296, 0x5347)) {
                        log::info!("sdhcid: {}: Microchip WILC detected; launching wilcd", device.path);
                        let wilcd_bin = if std::path::Path::new("/scheme/initfs/lib/drivers/wilcd").exists() {
                            "/scheme/initfs/lib/drivers/wilcd"
                        } else if std::path::Path::new("/usr/lib/drivers/wilcd").exists() {
                            "/usr/lib/drivers/wilcd"
                        } else {
                            "wilcd"
                        };

                        let notify_fd = daemon.into_raw_fd();
                        // Keep the readiness pipe open across exec. libc's fcntl, not the
                        // raw syscall: relibc maps POSIX fds through its file table.
                        if unsafe { libc::fcntl(notify_fd, libc::F_SETFD, 0) } == -1 {
                            log::error!("sdhcid: cannot pass INIT_NOTIFY to wilcd: {}", std::io::Error::last_os_error());
                        }

                        use std::os::unix::process::CommandExt;
                        let mut cmd = process::Command::new(wilcd_bin);
                        cmd.env("INIT_NOTIFY", format!("{notify_fd}"));
                        let err = cmd.exec();
                        log::error!("sdhcid: failed to exec {wilcd_bin}: {err}");
                        let _ = syscall::write(notify_fd as usize, &[0]);
                        process::exit(1);
                    }
                }
                Err(sdio) => log::error!(
                    "sdhcid: {}: no usable card: {} (not SDIO either: {})",
                    device.path,
                    err,
                    sdio
                ),
            }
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
