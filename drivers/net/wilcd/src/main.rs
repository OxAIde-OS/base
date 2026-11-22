//! Microchip ATWILC1000/3000 SDIO Wi-Fi driver daemon.
//!
//! Milestone 1: SDIO bring-up, chip ID identification, firmware download, and execution.

use std::env;
use std::path::{Path, PathBuf};
use std::process;
use std::thread;
use std::time::Duration;

use dt_interface::{DtDevice, Tree};
use sdhcid::sdhci::{IrqWait, Sdhci};

mod fw;
mod regs;
mod scan;
mod transport;
mod wid;

use crate::regs::ChipModel;

fn find_firmware(chip: ChipModel, explicit_path: Option<&str>) -> Option<PathBuf> {
    if let Some(path) = explicit_path {
        let p = PathBuf::from(path);
        if p.exists() {
            return Some(p);
        }
        log::warn!("wilcd: explicitly specified firmware path does not exist: {path}");
    }

    if let Ok(path) = env::var("WILC_FW") {
        let p = PathBuf::from(path);
        if p.exists() {
            return Some(p);
        }
    }

    let candidates: &[&str] = match chip {
        ChipModel::Wilc3000(_) => &[
            "/usr/lib/firmware/mchp/wilc3000_wifi_firmware.bin",
            "/usr/lib/firmware/atmel/wilc3000_wifi_firmware.bin",
            "/lib/firmware/atmel/wilc3000_wifi_firmware.bin",
            "/usr/lib/firmware/wilc3000_wifi_firmware.bin",
            "/scheme/initfs/lib/firmware/wilc3000_wifi_firmware.bin",
        ],
        ChipModel::Wilc1000(_) => &[
            "/usr/lib/firmware/mchp/wilc1000_wifi_firmware.bin",
            "/usr/lib/firmware/atmel/wilc1000_wifi_firmware.bin",
            "/lib/firmware/atmel/wilc1000_wifi_firmware.bin",
            "/usr/lib/firmware/wilc1000_wifi_firmware.bin",
            "/scheme/initfs/lib/firmware/wilc1000_wifi_firmware.bin",
        ],
    };

    for &path in candidates {
        let p = Path::new(path);
        if p.exists() {
            return Some(p.to_path_buf());
        }
    }

    None
}

fn chip_wakeup(sdhci: &mut Sdhci) -> Result<(), syscall::Error> {
    log::info!("wilcd: performing chip wakeup and clock stabilization handshake...");

    let f0_init = sdhci.cmd52_read(0, regs::WILC_SDIO_WAKEUP_REG).unwrap_or(0);
    let f1_init = sdhci.cmd52_read(0, regs::WILC1000_CLK_STATUS_REG).unwrap_or(0);
    log::info!(
        "wilcd: initial power state: 0xF0={:#04x}, 0xF1={:#04x}",
        f0_init, f1_init
    );

    let mut awake = false;
    for trial in 1..=5 {
        // Assert wakeup bit in 0xF0 (bit 0)
        if let Err(err) = sdhci.cmd52_write(0, regs::WILC_SDIO_WAKEUP_REG, f0_init | regs::WILC_SDIO_WAKEUP_BIT) {
            log::warn!("wilcd: wakeup write (trial {trial}) failed: {err}");
        }

        // Check clock status: poll for up to 10 ms (1 ms per poll)
        for poll in 1..=10 {
            thread::sleep(Duration::from_millis(1));
            let r_f0 = sdhci.cmd52_read(0, regs::WILC3000_CLK_STATUS_REG).unwrap_or(0);
            let r_f1 = sdhci.cmd52_read(0, regs::WILC1000_CLK_STATUS_REG).unwrap_or(0);

            let clk_3000 = (r_f0 & regs::WILC3000_CLK_STATUS_BIT) != 0;
            let clk_1000 = (r_f1 & regs::WILC1000_CLK_STATUS_BIT) != 0;

            log::debug!(
                "wilcd: wakeup trial {trial}, poll {poll}: 0xF0={:#04x} (clk_3000={clk_3000}), 0xF1={:#04x} (clk_1000={clk_1000})",
                r_f0, r_f1
            );

            if clk_3000 || clk_1000 {
                log::info!(
                    "wilcd: chip awake and clock stable (trial {trial}, poll {poll}): 0xF0={:#04x} (clk_3000={clk_3000}), 0xF1={:#04x} (clk_1000={clk_1000})",
                    r_f0, r_f1
                );
                awake = true;
                break;
            }
        }

        if awake {
            break;
        }

        log::warn!("wilcd: clock still OFF after trial {trial}, pulsing wakeup bit...");
        let _ = sdhci.cmd52_write(0, regs::WILC_SDIO_WAKEUP_REG, f0_init & !regs::WILC_SDIO_WAKEUP_BIT);
        thread::sleep(Duration::from_millis(5));
    }

    if !awake {
        log::warn!("wilcd: clock status bit not set after 5 trials, proceeding anyway with chip probe");
    }

    // Ensure Function 1 CSA is enabled after wakeup
    if let Err(err) = sdhci.wilc_enable_csa() {
        log::warn!("wilcd: failed to re-enable CSA after wakeup: {err}");
    }

    Ok(())
}

fn daemon(daemon: daemon::Daemon) -> ! {
    common::setup_logging("net", "wilc", "wilcd", common::output_level(), common::file_level());
    log::info!("wilcd: starting Microchip WILC SDIO Wi-Fi driver (Milestone 2: Scan)");

    let device = DtDevice::from_env().expect("wilcd: not started by hwd (no HWD_DT_PATH)");
    let dt_clock = dt_interface::read_dtb().ok().and_then(|dtb| {
        let tree = Tree::parse(&dtb).ok()?;
        let node = tree.find_path(&device.path)?;
        tree.prop_u32(node, "clock-frequency")
    });

    let base = unsafe { device.map_reg(0) }.expect("wilcd: failed to map SDHCI registers");

    let irq = match device.open_irq(0).map_err(|e| e.to_string()).and_then(|f| {
        IrqWait::new(f).map_err(|e| format!("{}: irq wait: {e}", device.path))
    }) {
        Ok(irq) => Some(irq),
        Err(err) => {
            log::warn!("wilcd: {err}; using polled mode");
            None
        }
    };
    log::info!(
        "wilcd: {}: {}",
        device.path,
        if irq.is_some() { "interrupt driven" } else { "polled" }
    );

    // 1. Initialize SDHCI controller and SDIO bus to transfer state
    let mut sdhci = match Sdhci::init_sdio(base, dt_clock, irq) {
        Ok(sdhci) => sdhci,
        Err(err) => {
            log::error!("wilcd: failed to initialize SDIO interface: {err}");
            daemon.ready();
            process::exit(1);
        }
    };

    // 2. Wake up chip and clock
    let _ = chip_wakeup(&mut sdhci);

    // 3. Read Chip ID
    let chip_id_3000 = sdhci.wilc_read_reg(regs::WILC3000_CHIP_ID_REG);
    let chip = match chip_id_3000 {
        Ok(id) if ChipModel::from_id(id).is_some() => ChipModel::from_id(id).unwrap(),
        Ok(id) => {
            log::warn!("wilcd: 0x3B0000 read {id:#010x}, trying 0x1000");
            match sdhci.wilc_read_reg(regs::WILC1000_CHIP_ID_REG) {
                Ok(id2) if ChipModel::from_id(id2).is_some() => ChipModel::from_id(id2).unwrap(),
                Ok(id2) => {
                    log::error!("wilcd: unrecognized chip id (0x3B0000={id:#010x}, 0x1000={id2:#010x})");
                    daemon.ready();
                    process::exit(1);
                }
                Err(err) => {
                    log::error!("wilcd: failed to read WILC1000 chip id: {err}");
                    daemon.ready();
                    process::exit(1);
                }
            }
        }
        Err(err) => {
            log::warn!("wilcd: 0x3B0000 read failed: {err}; trying 0x1000");
            let chip_id_1000 = sdhci.wilc_read_reg(regs::WILC1000_CHIP_ID_REG);
            match chip_id_1000 {
                Ok(id) if ChipModel::from_id(id).is_some() => ChipModel::from_id(id).unwrap(),
                Ok(id) => {
                    log::error!("wilcd: unrecognized chip id: {id:#010x}");
                    daemon.ready();
                    process::exit(1);
                }
                Err(err) => {
                    log::error!("wilcd: failed to read chip id: {err}");
                    daemon.ready();
                    process::exit(1);
                }
            }
        }
    };

    log::info!(
        "wilcd: detected {} (hardware chip ID {:#010x})",
        chip.name(),
        chip.raw_id()
    );

    daemon.ready();

    // 4. Locate firmware binary
    // wilcd starts from the initfs, before the root filesystem with the
    // firmware is mounted: report ready now so boot continues, then wait for
    // the firmware file to appear.
    let explicit_fw = env::args().nth(1);
    let fw_path = match (0..120).find_map(|i| {
        if i > 0 {
            thread::sleep(Duration::from_secs(1));
        }
        find_firmware(chip, explicit_fw.as_deref())
    }) {
        Some(p) => p,
        None => {
            log::error!(
                "wilcd: firmware file for {} not found on rootfs or initfs",
                chip.name()
            );
            process::exit(1);
        }
    };

    let fw_bytes = match std::fs::read(&fw_path) {
        Ok(bytes) => bytes,
        Err(err) => {
            log::error!("wilcd: failed to read firmware from {}: {err}", fw_path.display());
            process::exit(1);
        }
    };
    log::info!(
        "wilcd: loaded firmware file {} ({} bytes)",
        fw_path.display(),
        fw_bytes.len()
    );

    // 5. Download firmware into chip SRAM
    let stats = match fw::download_firmware(&mut sdhci, chip, &fw_bytes) {
        Ok(s) => s,
        Err(err) => {
            log::error!("wilcd: firmware download failed: {err}");
            process::exit(1);
        }
    };
    log::info!(
        "wilcd: downloaded {} bytes ({} sections) in {:?}",
        stats.total_bytes,
        stats.sections,
        stats.elapsed
    );

    // 6. Start firmware execution and verify it runs
    if let Err(err) = fw::start_firmware(&mut sdhci, chip, Duration::from_secs(5)) {
        log::error!("wilcd: firmware startup failed: {err}");
        process::exit(1);
    }

    log::info!(
        "wilcd: M1 complete: {} firmware running successfully",
        chip.name()
    );

    // 7. Milestone 2: Execute Wi-Fi channel scan and log discovered networks
    match scan::run_scan(&mut sdhci, chip) {
        Ok(res) => {
            log::info!(
                "wilcd: M2 complete: scan successful: discovered {} network(s) across {} channel(s)",
                res.network_count,
                res.channels.len()
            );
        }
        Err(err) => {
            log::error!("wilcd: M2 FAILED: scan sequence failed: {err}");
        }
    }

    // Loop waiting for events / subsequent milestone functionality
    loop {
        thread::park();
    }
}

fn main() {
    common::init();
    daemon::Daemon::new(daemon);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_chip_model_detection() {
        assert_eq!(
            ChipModel::from_id(0x0030_00D0),
            Some(ChipModel::Wilc3000(0x0030_00D0))
        );
        assert_eq!(
            ChipModel::Wilc3000(0x0030_00D0).doorbell_reg(),
            0x0000_10B8
        );
        assert_eq!(
            ChipModel::from_id(0x0010_03A0),
            Some(ChipModel::Wilc1000(0x0010_03A0))
        );
        assert_eq!(
            ChipModel::Wilc1000(0x0010_03A0).doorbell_reg(),
            0x0000_10A8
        );
        assert_eq!(ChipModel::from_id(0x1234_5678), None);
    }

    #[test]
    fn test_parse_firmware_headers() {
        let mut sample = Vec::new();
        // Section 1: addr 0x60000, size 4
        sample.extend_from_slice(&0x0006_0000u32.to_le_bytes());
        sample.extend_from_slice(&4u32.to_le_bytes());
        sample.extend_from_slice(&[0x11, 0x22, 0x33, 0x44]);

        // Section 2: addr 0x30068, size 2
        sample.extend_from_slice(&0x0003_0068u32.to_le_bytes());
        sample.extend_from_slice(&2u32.to_le_bytes());
        sample.extend_from_slice(&[0xaa, 0xbb]);

        let sections = fw::parse_firmware(&sample).expect("parse sections");
        assert_eq!(sections.len(), 2);
        assert_eq!(sections[0].addr, 0x0006_0000);
        assert_eq!(sections[0].data, &[0x11, 0x22, 0x33, 0x44]);
        assert_eq!(sections[1].addr, 0x0003_0068);
        assert_eq!(sections[1].data, &[0xaa, 0xbb]);
    }
}
