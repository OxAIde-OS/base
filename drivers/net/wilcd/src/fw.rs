//! Firmware parser, loader, and execution for Microchip WILC wireless chips.

use std::thread;
use std::time::{Duration, Instant};

use sdhcid::sdhci::Sdhci;
use syscall::{Error, Result, EIO, EINVAL, ETIMEDOUT};

use crate::regs::*;

pub struct FirmwareSection<'a> {
    pub addr: u32,
    pub data: &'a [u8],
}

pub struct FwStats {
    pub total_bytes: usize,
    pub sections: usize,
    pub elapsed: Duration,
}

/// Parse a WILC firmware binary composed of concatenated sections:
/// `[addr: u32_le, size: u32_le, data: [u8; size]]`.
pub fn parse_firmware(buf: &[u8]) -> Result<Vec<FirmwareSection<'_>>> {
    let mut sections = Vec::new();
    let mut offset = 0;

    while offset < buf.len() {
        if offset + 8 > buf.len() {
            log::error!("wilcd: truncated firmware section header at offset {offset}");
            return Err(Error::new(EINVAL));
        }

        let addr = u32::from_le_bytes(buf[offset..offset + 4].try_into().unwrap());
        let size = u32::from_le_bytes(buf[offset + 4..offset + 8].try_into().unwrap()) as usize;
        offset += 8;

        if offset + size > buf.len() {
            log::error!(
                "wilcd: truncated firmware section payload: addr {addr:#010x}, expected {size} bytes, file ends at {}",
                buf.len()
            );
            return Err(Error::new(EINVAL));
        }

        sections.push(FirmwareSection {
            addr,
            data: &buf[offset..offset + size],
        });
        offset += size;
    }

    Ok(sections)
}

/// Hold the Wi-Fi CPU in reset, write each firmware section to internal SRAM,
/// and verify download completion.
pub fn download_firmware(sdhci: &mut Sdhci, fw_bytes: &[u8]) -> Result<FwStats> {
    let start_time = Instant::now();
    let sections = parse_firmware(fw_bytes)?;
    log::info!(
        "wilcd: parsed firmware image ({} bytes in {} sections)",
        fw_bytes.len(),
        sections.len()
    );

    // 1. Assert CPU reset (clear bit 10 of WILC_GLB_RESET_0)
    let mut reset_val = sdhci.wilc_read_reg(WILC_GLB_RESET_0)?;
    reset_val &= !GLB_RESET_0_CPU_RESET;
    sdhci.wilc_write_reg(WILC_GLB_RESET_0, reset_val)?;

    let check_reset = sdhci.wilc_read_reg(WILC_GLB_RESET_0)?;
    if (check_reset & GLB_RESET_0_CPU_RESET) != 0 {
        log::error!("wilcd: failed to hold Wi-Fi CPU in reset (status {check_reset:#010x})");
        return Err(Error::new(EIO));
    }
    log::info!("wilcd: Wi-Fi CPU held in reset for firmware loading");

    // 2. Download sections to chip memory
    let mut total_payload = 0;
    for (i, sec) in sections.iter().enumerate() {
        log::info!(
            "wilcd: writing section {}/{}: addr {:#010x}, size {} bytes",
            i + 1,
            sections.len(),
            sec.addr,
            sec.data.len()
        );
        sdhci.wilc_write_block(sec.addr, sec.data)?;
        total_payload += sec.data.len();
    }

    let elapsed = start_time.elapsed();
    log::info!(
        "wilcd: firmware download complete: {total_payload} bytes in {} sections ({:?})",
        sections.len(),
        elapsed
    );

    Ok(FwStats {
        total_bytes: total_payload,
        sections: sections.len(),
        elapsed,
    })
}

/// Configure VMM, release CPU reset, and wait for firmware initialization.
pub fn start_firmware(sdhci: &mut Sdhci, chip: ChipModel, timeout: Duration) -> Result<()> {
    // 1. Configure VMM core for SDIO
    sdhci.wilc_write_reg(WILC_VMM_CORE_CFG, VMM_CORE_CFG_SDIO)?;
    log::info!("wilcd: configured VMM core register for SDIO");

    // 2. Release CPU reset (set bit 10 of WILC_GLB_RESET_0)
    let mut reset_val = sdhci.wilc_read_reg(WILC_GLB_RESET_0)?;
    reset_val |= GLB_RESET_0_CPU_RESET;
    sdhci.wilc_write_reg(WILC_GLB_RESET_0, reset_val)?;
    log::info!("wilcd: released Wi-Fi CPU reset; starting firmware execution");

    // 3. Wait for firmware to signal ready
    let irq_reg = chip.irq_reg();
    let start = Instant::now();
    loop {
        let irq = sdhci.cmd52_read(1, irq_reg)?;
        let sz_lo = sdhci.cmd52_read(1, WILC_SDIO_DATA_SZ_LO)?;
        let sz_hi = sdhci.cmd52_read(1, WILC_SDIO_DATA_SZ_HI)?;
        let data_sz = (sz_lo as u16) | ((sz_hi as u16) << 8);

        if irq != 0 || data_sz != 0 {
            log::info!(
                "wilcd: firmware signaled ready! IRQ flags {irq:#04x}, data size {data_sz} bytes ({:?} after start)",
                start.elapsed()
            );

            // Acknowledge/clear interrupt flags if present
            if irq != 0 {
                let _ = sdhci.cmd52_write(1, irq_reg, irq);
            }
            return Ok(());
        }

        if start.elapsed() >= timeout {
            log::error!(
                "wilcd: firmware start timed out after {:?} (IRQ reg {irq:#04x}, data size {data_sz})",
                timeout
            );
            return Err(Error::new(ETIMEDOUT));
        }

        thread::sleep(Duration::from_millis(10));
    }
}
