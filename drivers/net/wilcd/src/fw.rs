//! Firmware parser, loader, and execution for Microchip WILC wireless chips.

use std::collections::BTreeSet;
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

    // 3. Verify download: read back sample words from each section across boundaries
    for (i, sec) in sections.iter().enumerate() {
        let nwords = sec.data.len() / 4;
        if nwords == 0 {
            continue;
        }

        let mut sample_words = BTreeSet::new();

        // (a) Head words: first 4 words
        for w in 0..4.min(nwords) {
            sample_words.insert(w);
        }

        // (b) Middle words around mid-point
        let mid = nwords / 2;
        if mid >= 2 && mid + 2 < nwords {
            for w in (mid - 2)..=(mid + 2) {
                sample_words.insert(w);
            }
        }

        // (c) Block boundaries: sample words across 512-byte block boundaries
        let full_blocks = sec.data.len() / 512;
        for b in 1..=full_blocks {
            if b <= 4 || b % 16 == 0 || b + 2 >= full_blocks {
                let w_boundary = b * 512 / 4;
                if w_boundary > 0 && w_boundary < nwords {
                    sample_words.insert(w_boundary - 1); // last word of block (b-1)
                    sample_words.insert(w_boundary);     // first word of block b
                }
            }
        }

        // (d) Boundary between full blocks and tail remainder, plus mid-tail
        let rem_bytes = sec.data.len() % 512;
        if rem_bytes > 0 && full_blocks > 0 {
            let tail_start_w = full_blocks * 512 / 4;
            if tail_start_w < nwords {
                sample_words.insert(tail_start_w); // first word of tail
            }
            let tail_mid_w = tail_start_w + (rem_bytes / 8);
            if tail_mid_w < nwords {
                sample_words.insert(tail_mid_w);   // middle of tail
            }
        }

        // (e) Tail words: last 4 words of section
        if nwords >= 4 {
            for w in (nwords - 4)..nwords {
                sample_words.insert(w);
            }
        }

        // Verify all collected sample words
        let sample_count = sample_words.len();
        for &w in &sample_words {
            let offset = w * 4;
            let expected = u32::from_le_bytes(sec.data[offset..offset + 4].try_into().unwrap());
            let actual = sdhci.wilc_read_reg(sec.addr + offset as u32)?;
            if actual != expected {
                log::error!(
                    "wilcd: verification mismatch at section {} word {} (offset {:#010x}, addr {:#010x}): expected {expected:#010x}, got {actual:#010x}",
                    i + 1,
                    w,
                    offset,
                    sec.addr + offset as u32
                );
                return Err(Error::new(EIO));
            }
        }

        log::info!(
            "wilcd: section {}/{} verified (addr {:#010x}, {} sample words match across blocks and tail)",
            i + 1,
            sections.len(),
            sec.addr,
            sample_count
        );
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

    // 3. Settle delay: allow the internal CPU and buses to initialize
    thread::sleep(Duration::from_millis(10));

    // Verify CPU reset bit and Function 0 wakeup status
    match sdhci.wilc_read_reg(WILC_GLB_RESET_0) {
        Ok(v) => log::info!("wilcd: post-reset WILC_GLB_RESET_0 status: {v:#010x}"),
        Err(e) => log::warn!("wilcd: reading post-reset WILC_GLB_RESET_0 failed: {e}"),
    }

    match sdhci.cmd52_read(0, WILC_SDIO_WAKEUP_REG) {
        Ok(f0) => {
            log::info!("wilcd: post-reset Function 0 wakeup reg 0xF0={f0:#04x}");
            if (f0 & WILC_SDIO_WAKEUP_BIT) == 0 {
                log::warn!("wilcd: wakeup bit cleared after reset; re-asserting...");
                let _ = sdhci.cmd52_write(0, WILC_SDIO_WAKEUP_REG, f0 | WILC_SDIO_WAKEUP_BIT);
            }
        }
        Err(err) => {
            log::warn!("wilcd: post-reset 0xF0 read failed: {err}");
        }
    }

    // 4. Polling loop with retry window
    let irq_reg = chip.irq_reg();
    let irq_mask = chip.irq_mask();
    let start = Instant::now();
    let mut poll_count: u32 = 0;
    let mut last_log = Instant::now();
    let mut last_periodic = Instant::now();

    loop {
        poll_count += 1;

        // Poll Function 1 IRQ register (0xFE on WILC3000, 0xF7 on WILC1000)
        let irq_res = sdhci.cmd52_read(1, irq_reg);

        // Poll Function 0 data size registers (0xF2 low, 0xF3 high)
        let sz_lo_res = sdhci.cmd52_read(0, WILC_SDIO_DATA_SZ_LO);
        let sz_hi_res = sdhci.cmd52_read(0, WILC_SDIO_DATA_SZ_HI);

        let mut read_failed = false;

        let irq = match irq_res {
            Ok(v) => v & irq_mask,
            Err(err) => {
                read_failed = true;
                if last_log.elapsed() >= Duration::from_millis(500) {
                    log::warn!(
                        "wilcd: CMD52 read fn 1:{irq_reg:#04x} failed during startup polling: {err}"
                    );
                }
                0
            }
        };

        let sz_lo = match sz_lo_res {
            Ok(v) => v,
            Err(err) => {
                read_failed = true;
                if last_log.elapsed() >= Duration::from_millis(500) {
                    log::warn!(
                        "wilcd: CMD52 read fn 0:{WILC_SDIO_DATA_SZ_LO:#04x} failed during startup polling: {err}"
                    );
                }
                0
            }
        };

        let sz_hi = match sz_hi_res {
            Ok(v) => v,
            Err(err) => {
                read_failed = true;
                if last_log.elapsed() >= Duration::from_millis(500) {
                    log::warn!(
                        "wilcd: CMD52 read fn 0:{WILC_SDIO_DATA_SZ_HI:#04x} failed during startup polling: {err}"
                    );
                }
                0
            }
        };

        if read_failed {
            if last_log.elapsed() >= Duration::from_millis(500) {
                last_log = Instant::now();
            }
            sdhci.reset_and_abort(1);
        } else {
            let data_sz = (sz_lo as u16) | (((sz_hi & 0x7F) as u16) << 8);

            if irq != 0 || data_sz != 0 {
                log::info!(
                    "wilcd: firmware signaled ready! IRQ flags {irq:#04x}, data size {data_sz} bytes ({:?} after start, {} polls)",
                    start.elapsed(),
                    poll_count
                );

                // Acknowledge/clear interrupt flags on Function 1 if present
                if irq != 0 {
                    if let Err(e) = sdhci.cmd52_write(1, irq_reg, irq) {
                        log::warn!("wilcd: acknowledging IRQ flags {irq:#04x} failed: {e}");
                    }
                }
                return Ok(());
            }

            if last_periodic.elapsed() >= Duration::from_secs(1) {
                last_periodic = Instant::now();
                log::info!(
                    "wilcd: startup polling ({:?} elapsed, {} polls): IRQ={irq:#04x}, data_sz={data_sz}",
                    start.elapsed(),
                    poll_count
                );
            }
        }

        if start.elapsed() >= timeout {
            log::error!(
                "wilcd: firmware start timed out after {:?} ({} polls)",
                timeout,
                poll_count
            );
            return Err(Error::new(ETIMEDOUT));
        }

        thread::sleep(Duration::from_millis(10));
    }
}
