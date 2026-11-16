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

fn daemon(daemon: daemon::Daemon) -> ! {
    common::setup_logging("net", "wilc", "wilcd", common::output_level(), common::file_level());
    log::info!("wilcd: starting Microchip WILC SDIO Wi-Fi driver (Milestone 1)");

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
    if let Err(err) = sdhci.cmd52_write(0, regs::WILC_SDIO_WAKEUP_REG, 1) {
        log::warn!("wilcd: wakeup write returned: {err}");
    }
    thread::sleep(Duration::from_millis(5));

    // 3. Read Chip ID
    let chip_id_3000 = sdhci.wilc_read_reg(regs::WILC3000_CHIP_ID_REG);
    let chip = match chip_id_3000 {
        Ok(id) if ChipModel::from_id(id).is_some() => ChipModel::from_id(id).unwrap(),
        _ => {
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
    let stats = match fw::download_firmware(&mut sdhci, &fw_bytes) {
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
    if let Err(err) = fw::start_firmware(&mut sdhci, chip, Duration::from_secs(2)) {
        log::error!("wilcd: firmware startup failed: {err}");
        process::exit(1);
    }

    log::info!(
        "wilcd: M1 complete: {} firmware running successfully",
        chip.name()
    );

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
            ChipModel::from_id(0x0010_03A0),
            Some(ChipModel::Wilc1000(0x0010_03A0))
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
