//! Firmware parser, loader, and execution for Microchip WILC wireless chips.
//!
//! Reference: Microchip Harmony 3 wireless_wifi / ASF under Microchip Software License
//! Agreement (SLA) and Microchip ATWILC hardware documentation.

use std::collections::BTreeSet;
use std::thread;
use std::time::{Duration, Instant};

use sdhcid::sdhci::Sdhci;
use syscall::{Error, Result, EIO, EINVAL, ETIMEDOUT};

use crate::regs::{self, *};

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

/// Initialize Cortus processor boot registers and reset multiplexer.
/// Reference: Microchip Harmony 3 wireless_wifi (wilc_wlan.c `init_chip`)
pub fn init_chip(sdhci: &mut Sdhci, chip: ChipModel) -> Result<()> {
    // 1. Select software Cortus reset multiplexer (0x1118 bit 0 = 1)
    let mux_val = sdhci.wilc_read_reg(WILC_CORTUS_RESET_MUX_SEL).unwrap_or(0);
    sdhci.wilc_write_reg(WILC_CORTUS_RESET_MUX_SEL, mux_val | WILC_CORTUS_RESET_MUX_SEL_BIT)?;
    let mux_rb = sdhci.wilc_read_reg(WILC_CORTUS_RESET_MUX_SEL).unwrap_or(0);
    log::info!("wilcd: configured Cortus reset mux 0x1118: {mux_val:#010x} -> {mux_rb:#010x}");

    // 2. Set Cortus boot register to boot from IRAM (0xC0000 = 0x71)
    sdhci.wilc_write_reg(WILC_CORTUS_BOOT_REGISTER, WILC_CORTUS_BOOT_FROM_IRAM)?;
    let boot_rb = sdhci.wilc_read_reg(WILC_CORTUS_BOOT_REGISTER).unwrap_or(0);
    log::info!("wilcd: configured Cortus boot reg 0xC0000: {boot_rb:#010x}");

    // 3. Reset NMI_STATE_REG (0x108C = 0) per DS70005353C Table 10-2 Step 5
    let _ = sdhci.wilc_write_reg(WILC_NMI_STATE_REG, 0);

    // 4. For WILC3000, configure secondary boot register and read Boot ROM status
    if chip.is_wilc3000() {
        sdhci.wilc_write_reg(WILC3000_CORTUS_BOOT_REGISTER_2, WILC_CORTUS_BOOT_FROM_IRAM)?;
        let boot2_rb = sdhci.wilc_read_reg(WILC3000_CORTUS_BOOT_REGISTER_2).unwrap_or(0);
        let bootrom_stat = sdhci.wilc_read_reg(WILC3000_BOOTROM_STATUS).unwrap_or(0);
        log::info!("wilcd: WILC3000 secondary boot reg 0x4F0000={boot2_rb:#010x}, Boot ROM status 0x207AC={bootrom_stat:#010x}");
    }

    Ok(())
}

/// Hold the Wi-Fi CPU in reset, write each firmware section to internal SRAM,
/// and verify download completion.
pub fn download_firmware(sdhci: &mut Sdhci, chip: ChipModel, fw_bytes: &[u8]) -> Result<FwStats> {
    let start_time = Instant::now();
    let sections = parse_firmware(fw_bytes)?;
    log::info!(
        "wilcd: parsed firmware image ({} bytes in {} sections)",
        fw_bytes.len(),
        sections.len()
    );

    // 0. Initialize Cortus boot registers and reset multiplexer
    init_chip(sdhci, chip)?;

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
    log::info!("wilcd: configured VMM core register for SDIO (0x150014 = {VMM_CORE_CFG_SDIO:#010x})");

    // 2. Re-arm Cortus boot registers and reset multiplexer
    init_chip(sdhci, chip)?;

    // 3. Chip-specific pre-reset configurations (Harmony 3 / Microchip reference):
    if chip.is_wilc3000() {
        // Sleep clock source RTC in WILC_GP_REG_1 (0x14A0)
        sdhci.wilc_write_reg(WILC_GP_REG_1, WILC_HAVE_SLEEP_CLK_SRC_RTC)?;
        log::info!("wilcd: configured WILC_GP_REG_1 (0x14A0) = {WILC_HAVE_SLEEP_CLK_SRC_RTC:#010x}");

        // Disable power sequencer in WILC_MISC (0x1428 bit 8)
        let misc_before = sdhci.wilc_read_reg(WILC_MISC).unwrap_or(0);
        let misc_after = misc_before & !WILC_MISC_PWR_SEQ_DIS;
        sdhci.wilc_write_reg(WILC_MISC, misc_after)?;
        let misc_readback = sdhci.wilc_read_reg(WILC_MISC).unwrap_or(0);
        log::info!("wilcd: disabled power sequencer in WILC_MISC (0x1428): {misc_before:#010x} -> {misc_readback:#010x}");

        // Enable chip interrupts in WILC_INTR_ENABLE (0x1A00 bits 27..31)
        let intr_before = sdhci.wilc_read_reg(WILC_INTR_ENABLE).unwrap_or(0);
        let intr_after = intr_before | (0x1F << 27);
        sdhci.wilc_write_reg(WILC_INTR_ENABLE, intr_after)?;
        let intr_readback = sdhci.wilc_read_reg(WILC_INTR_ENABLE).unwrap_or(0);
        log::info!("wilcd: enabled interrupts in WILC_INTR_ENABLE (0x1A00): {intr_before:#010x} -> {intr_readback:#010x}");
    }

    // 4. Clear stale IRQ flags BEFORE releasing CPU reset
    let irq_reg = chip.irq_reg();
    let pre_fe = sdhci.cmd52_read(1, irq_reg).unwrap_or(0xFF);
    let pre_04 = sdhci.cmd52_read(1, 0x04).unwrap_or(0xFF);
    log::info!("wilcd: pre-reset IRQ state: Fn1 {irq_reg:#04x}={pre_fe:#04x}, 0x04={pre_04:#04x}");
    if pre_fe != 0 {
        let _ = sdhci.cmd52_write(1, irq_reg, 0x00);
        let post_pre_fe = sdhci.cmd52_read(1, irq_reg).unwrap_or(0xFF);
        log::info!("wilcd: cleared pre-reset stale IRQ flags: {pre_fe:#04x} -> {post_pre_fe:#04x}");
    }
    let _ = sdhci.cmd52_read(0, WILC_SDIO_DATA_SZ_LO);
    let _ = sdhci.cmd52_read(0, WILC_SDIO_DATA_SZ_HI);

    // 5. Clean pulse and release CPU reset (clear bit 10, then set bit 10 of WILC_GLB_RESET_0)
    let mut reset_val = sdhci.wilc_read_reg(WILC_GLB_RESET_0)?;
    reset_val &= !GLB_RESET_0_CPU_RESET;
    sdhci.wilc_write_reg(WILC_GLB_RESET_0, reset_val)?;
    thread::sleep(Duration::from_millis(1));

    reset_val |= GLB_RESET_0_CPU_RESET;
    sdhci.wilc_write_reg(WILC_GLB_RESET_0, reset_val)?;
    log::info!("wilcd: pulsed and released Wi-Fi CPU reset; starting firmware execution");

    // 6. Re-assert Cortus boot registers immediately after release
    let _ = sdhci.wilc_write_reg(WILC_CORTUS_BOOT_REGISTER, WILC_CORTUS_BOOT_FROM_IRAM);
    if chip.is_wilc3000() {
        let _ = sdhci.wilc_write_reg(WILC3000_CORTUS_BOOT_REGISTER_2, WILC_CORTUS_BOOT_FROM_IRAM);
    }

    // 7. Settle delay: allow the internal CPU to jump from Boot ROM to downloaded firmware and start RTOS
    thread::sleep(Duration::from_millis(50));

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

    // 8. Notify host wakeup
    let notify_reg = chip.host_wakeup_notify_reg();
    let _ = sdhci.wilc_write_reg(notify_reg, 1);
    log::info!("wilcd: host wakeup notified on {notify_reg:#06x}");

    // 9. Diagnostic Pre-Poll State Snapshot
    let d_reset = sdhci.wilc_read_reg(WILC_GLB_RESET_0).unwrap_or(0);
    let d_gp0 = sdhci.wilc_read_reg(WILC_GP_REG_0).unwrap_or(0);
    let d_gp1 = sdhci.wilc_read_reg(WILC_GP_REG_1).unwrap_or(0);
    let d_bootrom = if chip.is_wilc3000() {
        sdhci.wilc_read_reg(WILC3000_BOOTROM_STATUS).unwrap_or(0)
    } else {
        0
    };
    let d_boot1 = sdhci.wilc_read_reg(WILC_CORTUS_BOOT_REGISTER).unwrap_or(0);
    let d_boot2 = if chip.is_wilc3000() {
        sdhci.wilc_read_reg(WILC3000_CORTUS_BOOT_REGISTER_2).unwrap_or(0)
    } else {
        0
    };
    let d_vmm_stat = sdhci.wilc_read_reg(WILC_VMM_TBL_STATUS).unwrap_or(0);
    let d_vmm_ctl = sdhci.wilc_read_reg(WILC_VMM_CORE_CTL).unwrap_or(0);
    let d_nmi_state = sdhci.wilc_read_reg(WILC_NMI_STATE_REG).unwrap_or(0);
    let d_fn1_fe = sdhci.cmd52_read(1, irq_reg).unwrap_or(0xFF);
    let d_fn1_04 = sdhci.cmd52_read(1, 0x04).unwrap_or(0xFF);
    log::warn!(
        "wilcd: DIAG PRE-POLL SNAPSHOT: RESET={d_reset:#010x}, BOOTROM={d_bootrom:#010x}, BOOT_C0000={d_boot1:#010x}, BOOT_4F0000={d_boot2:#010x}, GP0={d_gp0:#010x}, GP1={d_gp1:#010x}, VMM_CTL={d_vmm_ctl:#010x}, VMM_STAT={d_vmm_stat:#010x}, NMI_STATE={d_nmi_state:#010x}, Fn1: FE={d_fn1_fe:#04x}, 04={d_fn1_04:#04x}"
    );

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
                let byte_count = (data_sz as usize) * 4;
                log::info!(
                    "wilcd: firmware signaled ready! IRQ flags {irq:#04x}, data size {data_sz} words ({byte_count} bytes) ({:?} after start, {} polls)",
                    start.elapsed(),
                    poll_count
                );

                // Drain and log any startup data packet from Function 1 FIFO
                if data_sz > 0 {
                    let vmm_ctrl_reg = chip.vmm_tbl_ctrl_reg();
                    let rx_vmm_val = chip.enable_rx_vmm_val();
                    let _ = sdhci.cmd52_write(0, vmm_ctrl_reg, rx_vmm_val);
                    let mut startup_buf = vec![0u8; byte_count];
                    let read_res = sdhci.cmd53_read(1, 0, true, &mut startup_buf);
                    let _ = sdhci.cmd52_write(0, vmm_ctrl_reg, 0x00);
                    match read_res {
                        Ok(()) => {
                            log::info!(
                                "wilcd: read startup packet ({} words / {} bytes): {:02x?}",
                                data_sz,
                                byte_count,
                                &startup_buf[..32.min(startup_buf.len())]
                            );
                            let chunks = crate::transport::parse_rx_chunks(&startup_buf);
                            for (ci, chunk) in chunks.iter().enumerate() {
                                log::info!(
                                    "wilcd: startup chunk #{ci}: msg_type={:#04x} ('{}'), msg_id={}, len={}",
                                    chunk.msg_type,
                                    chunk.msg_type as char,
                                    chunk.msg_id,
                                    chunk.payload.len()
                                );
                            }
                        }
                        Err(err) => {
                            log::warn!("wilcd: reading startup packet failed: {err}");
                        }
                    }
                }

                // Acknowledge/clear interrupt flags if present
                if irq != 0 {
                    if chip.is_wilc3000() {
                        // Method 3 (confirmed on board): Function 1 0xFE write 0x00
                        let _ = sdhci.cmd52_write(1, irq_reg, 0x00);
                        let post = sdhci.cmd52_read(1, irq_reg).unwrap_or(0xFF);
                        log::info!("wilcd: IRQ flags cleared via Function 1 write 0x00: {irq:#04x} -> {post:#04x}");
                    } else {
                        let _ = sdhci.cmd52_write(0, regs::WILC1000_SDIO_VMM_TBL_CTRL_REG, irq);
                        let post = sdhci.cmd52_read(1, irq_reg).unwrap_or(0xFF);
                        log::info!("wilcd: verified IRQ flags ack: {irq:#04x} -> {post:#04x}");
                    }
                }

                // Drain Function 0 data size registers
                let _ = sdhci.cmd52_read(0, WILC_SDIO_DATA_SZ_LO);
                let _ = sdhci.cmd52_read(0, WILC_SDIO_DATA_SZ_HI);

                // Post-startup verification & host wakeup notify
                if chip.is_wilc3000() {
                    let post_misc = sdhci.wilc_read_reg(WILC_MISC).unwrap_or(0);
                    if (post_misc & WILC_MISC_PWR_SEQ_DIS) != 0 {
                        log::warn!("wilcd: power sequencer bit re-asserted ({post_misc:#010x}), clearing...");
                        let _ = sdhci.wilc_write_reg(WILC_MISC, post_misc & !WILC_MISC_PWR_SEQ_DIS);
                    }
                    let post_intr = sdhci.wilc_read_reg(WILC_INTR_ENABLE).unwrap_or(0);
                    if (post_intr & (0x1F << 27)) != (0x1F << 27) {
                        let _ = sdhci.wilc_write_reg(WILC_INTR_ENABLE, post_intr | (0x1F << 27));
                    }
                    let notify_reg = chip.host_wakeup_notify_reg();
                    let _ = sdhci.wilc_write_reg(notify_reg, 1);

                    // Settle delay for firmware internal RTOS and memory pool initialization
                    thread::sleep(Duration::from_millis(20));

                    // Diagnostic check of post-startup firmware state
                    let glb_reset = sdhci.wilc_read_reg(WILC_GLB_RESET_0).unwrap_or(0);
                    let gp_reg0 = sdhci.wilc_read_reg(WILC_GP_REG_0).unwrap_or(0);
                    let gp_reg1 = sdhci.wilc_read_reg(WILC_GP_REG_1).unwrap_or(0);
                    let bootrom_status = if chip.is_wilc3000() {
                        sdhci.wilc_read_reg(WILC3000_BOOTROM_STATUS).unwrap_or(0)
                    } else {
                        0
                    };
                    let vmm_status = sdhci.wilc_read_reg(regs::WILC_VMM_TBL_STATUS).unwrap_or(0);
                    let vmm_core = sdhci.wilc_read_reg(regs::WILC_VMM_CORE_CTL).unwrap_or(0);
                    let nmi_state = sdhci.wilc_read_reg(WILC_NMI_STATE_REG).unwrap_or(0);
                    let init_finished = nmi_state == WILC_M2M_FINISH_INIT_STATE;
                    let fn1_stat = sdhci.cmd52_read(1, irq_reg).unwrap_or(0xFF);
                    let fn1_04 = sdhci.cmd52_read(1, 0x04).unwrap_or(0xFF);

                    log::info!(
                        "wilcd: post-startup sync: MISC={post_misc:#010x}, INTR={post_intr:#010x}, notified {notify_reg:#06x}; state: RESET={glb_reset:#010x}, BOOTROM={bootrom_status:#010x}, NMI_STATE={nmi_state:#010x} (init_finished={init_finished}), GP0={gp_reg0:#010x}, GP1={gp_reg1:#010x}, VMM_CTL={vmm_core:#010x}, VMM_STAT={vmm_status:#010x}, Fn1: FE={fn1_stat:#04x}, 04={fn1_04:#04x}"
                    );

                    // Drain any pending packets that arrived during post-startup sync
                    let drained = crate::transport::drain_rx(sdhci, chip);
                    if drained > 0 {
                        log::info!("wilcd: post-startup sync drained {drained} additional packet(s)");
                    }

                    // Acknowledge any remaining interrupt flags
                    let post_stat = sdhci.cmd52_read(1, irq_reg).unwrap_or(0xFF);
                    if post_stat != 0 && post_stat != 0xFF {
                        let _ = sdhci.cmd52_write(1, irq_reg, 0x00);
                        let post_fe = sdhci.cmd52_read(1, irq_reg).unwrap_or(0xFF);
                        log::info!("wilcd: post-startup sync cleared Fn1 0xFE: {post_stat:#04x} -> {post_fe:#04x}");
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
