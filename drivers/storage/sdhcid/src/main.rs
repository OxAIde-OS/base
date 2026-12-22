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
    // Freescale/NXP eSDHC (e.g. LS1046A): 32-bit DMA host while DRAM extends
    // above 4 GiB (e.g. 0x8_8000_0000..0x8_ffff_ffff), so use PIO until DMA
    // bounce buffers are guaranteed < 4 GiB.
    if device.compatible.iter().any(|c| c == "fsl,ls1046a-esdhc" || c == "fsl,esdhc") {
        log::info!("sdhcid: {}: FSL eSDHC (32-bit DMA limit with >4 GiB RAM): PIO", device.path);
        unsafe { std::env::set_var("SDHCI_PIO", "1") };
    }
    let is_bcm2835 = device
        .compatible
        .iter()
        .any(|c| c == "brcm,bcm2835-sdhci" || c == "brcm,bcm2835-mmc");
    if is_bcm2835 {
        log::info!("sdhcid: {}: BCM2835 SDHCI controller detected (Pi 4 Wi-Fi)", device.path);
        // Single-threaded here, before anything reads the environment.
        unsafe { std::env::set_var("SDHCI_PIO", "1") };

        // Pinmux & pull check for GPIO 34-39 (ALT3, pin 34 none, 35-39 pull-up)
        // BCM2711 GPIO register block is at CPU address 0xfe200000. Only the BCM2711 Wi-Fi SDIO controller (regs at
        // 0xfe300000) needs this: on the BCM2837 (Pi 3, regs at 0x3f300000) the firmware/U-Boot already muxed the SD
        // pins and 0xfe200000 does not exist.
        let is_bcm2711_regs = device.regs.first().map(|r| r.0 >= 0xfe00_0000).unwrap_or(false);
        if is_bcm2711_regs { unsafe {
            if let Ok(gpio_ptr) = common::physmap(
                0xfe200000,
                0x1000,
                common::Prot::RW,
                common::MemoryType::DeviceMemory,
            ) {
                // physmap returns *mut (), so cast to *mut u8 for correct byte-offset arithmetic
                let gpio_base = gpio_ptr as *mut u8;
                let gpfsel3 = gpio_base.add(0x0c) as *mut u32;
                let pup_pdn2 = gpio_base.add(0xec) as *mut u32;
                let before_fsel3 = std::ptr::read_volatile(gpfsel3);
                let before_pup = std::ptr::read_volatile(pup_pdn2);
                log::info!(
                    "sdhcid: rpi4 gpio: before GPFSEL3={before_fsel3:#010x}, PUP_PDN_CNTRL2={before_pup:#010x}"
                );

                // GPIO 34..=39: set to ALT3 (0b111)
                let mut new_fsel3 = before_fsel3;
                for pin in 34..=39 {
                    let shift = (pin - 30) * 3;
                    new_fsel3 &= !(0b111 << shift);
                    new_fsel3 |= 0b111 << shift;
                }
                std::ptr::write_volatile(gpfsel3, new_fsel3);

                // GPIO 34: CLK -> no pull (00)
                // GPIO 35..=39: CMD, DAT0..3 -> pull-up (01)
                let mut new_pup = before_pup;
                let shift34 = (34 - 32) * 2;
                new_pup &= !(0b11 << shift34);
                for pin in 35..=39 {
                    let shift = (pin - 32) * 2;
                    new_pup &= !(0b11 << shift);
                    new_pup |= 0b01 << shift;
                }
                std::ptr::write_volatile(pup_pdn2, new_pup);

                let after_fsel3 = std::ptr::read_volatile(gpfsel3);
                let after_pup = std::ptr::read_volatile(pup_pdn2);
                log::info!(
                    "sdhcid: rpi4 gpio: after GPFSEL3={after_fsel3:#010x}, PUP_PDN_CNTRL2={after_pup:#010x}"
                );
                let _ = libredox::call::munmap(gpio_ptr as *mut (), 0x1000);
            } else {
                log::warn!("sdhcid: failed to map BCM2711 GPIO registers at 0xfe200000");
            }
        } }
    }
    let dt_clock = dt_interface::read_dtb().ok().and_then(|dtb| {
        let tree = Tree::parse(&dtb).ok()?;
        let node = tree.find_path(&device.path)?;
        tree.prop_u32(node, "clock-frequency")
    });
    let base = unsafe { device.map_reg(0) }.expect("sdhcid: map registers");
    let addr = device.regs.first().map(|r| r.0).unwrap_or(0);

    // Without the interrupt the driver polls (and keeps a core busy).
    // BCM2711: emmc (Wi-Fi) shares GIC SPI 126 with emmc2 (root SD), and
    // devicetree IRQs are exclusive: leave the line to the root card and
    // poll the Wi-Fi controller.
    let irq = if is_bcm2835 {
        log::info!("sdhcid: {}: interrupt line shared with emmc2, polling", device.path);
        None
    } else { match device.open_irq(0).map_err(|e| e.to_string()).and_then(|f| {
        sdhci::IrqWait::new(f).map_err(|e| format!("{}: irq wait: {e}", device.path))
    }) {
        Ok(irq) => Some(irq),
        Err(err) => {
            log::warn!("sdhcid: {err}; polling");
            None
        }
    } };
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
                        if let Ok(dtb) = dt_interface::read_dtb() {
                            if let Ok(tree) = Tree::parse(&dtb) {
                                if let Some(n) = tree.find_path(&device.path) {
                                    let children = &tree.nodes[n].children;
                                    if children.is_empty() {
                                        log::info!("sdhcid: {}: node has no child nodes in DT (no wifi/wilc child node)", device.path);
                                    } else {
                                        for &c in children {
                                            log::info!("sdhcid: {}: child node '{}':", device.path, tree.nodes[c].name);
                                            for (pname, pval) in &tree.nodes[c].props {
                                                log::info!("sdhcid:   prop '{pname}': {} bytes", pval.len());
                                            }
                                        }
                                    }
                                }
                            }
                        }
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
                    } else if id.manfid.map(|(m, _)| m) == Some(0x02d0) {
                        log::info!(
                            "sdhcid: {}: Broadcom/Cypress Wi-Fi detected (manfid {:?}); launching bwfmd",
                            device.path,
                            id.manfid
                        );
                        let bwfmd_bin = if std::path::Path::new("/scheme/initfs/lib/drivers/bwfmd").exists() {
                            "/scheme/initfs/lib/drivers/bwfmd"
                        } else if std::path::Path::new("/usr/lib/drivers/bwfmd").exists() {
                            "/usr/lib/drivers/bwfmd"
                        } else {
                            "bwfmd"
                        };

                        let notify_fd = daemon.into_raw_fd();
                        if unsafe { libc::fcntl(notify_fd, libc::F_SETFD, 0) } == -1 {
                            log::error!("sdhcid: cannot pass INIT_NOTIFY to bwfmd: {}", std::io::Error::last_os_error());
                        }

                        use std::os::unix::process::CommandExt;
                        let mut cmd = process::Command::new(bwfmd_bin);
                        cmd.env("INIT_NOTIFY", format!("{notify_fd}"));
                        if let Ok(val) = std::env::var("SDIO_1BIT") {
                            cmd.env("SDIO_1BIT", val);
                        }
                        if let Ok(val) = std::env::var("SDHCI_1BIT") {
                            cmd.env("SDHCI_1BIT", val);
                        }
                        let err = cmd.exec();
                        log::error!("sdhcid: failed to exec {bwfmd_bin}: {err}");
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
