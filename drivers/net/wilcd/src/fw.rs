//! Firmware parser, loader, and execution for Microchip WILC wireless chips.
//!
//! Reference: Microchip Harmony 3 wireless_wifi / ASF under Microchip Software License
//! Agreement (SLA) and Microchip ATWILC hardware documentation.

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

/// Initialize Cortus processor boot registers and reset multiplexer.
/// Reference: Microchip ATWILC1000/ATWILC3000 Baremetal Software Design Guide (DS70005353C)
/// Section 10.1 Table 10-1 / Table 10-2 and Harmony 3 wireless_wifi (wilc_wlan.c `init_chip`).
pub fn init_chip(sdhci: &mut Sdhci, chip: ChipModel) -> Result<()> {
    // Step 2 (Table 10-2): Select software Cortus reset multiplexer (0x1118 bit 0 = 1)
    let mux_val = sdhci.wilc_read_reg(WILC_CORTUS_RESET_MUX_SEL).unwrap_or(0);
    sdhci.wilc_write_reg(WILC_CORTUS_RESET_MUX_SEL, mux_val | WILC_CORTUS_RESET_MUX_SEL_BIT)?;
    let mux_rb = sdhci.wilc_read_reg(WILC_CORTUS_RESET_MUX_SEL).unwrap_or(0);
    log::info!("wilcd: configured Cortus reset mux 0x1118: {mux_val:#010x} -> {mux_rb:#010x}");

    // Step 3 (Table 10-2): Hold Wi-Fi CPU in reset (clear bit 10 of NMI_GLB_RESET_0 0x1400)
    let mut glb_reset = sdhci.wilc_read_reg(WILC_GLB_RESET_0).unwrap_or(0);
    glb_reset &= !GLB_RESET_0_CPU_RESET;
    sdhci.wilc_write_reg(WILC_GLB_RESET_0, glb_reset)?;
    let glb_rb = sdhci.wilc_read_reg(WILC_GLB_RESET_0).unwrap_or(0);
    log::info!("wilcd: Wi-Fi CPU held in reset: 0x1400 = {glb_rb:#010x}");

    // Step 4 (Table 10-2): Set Cortus boot register to boot from IRAM (0xC0000 = 0x71)
    sdhci.wilc_write_reg(WILC_CORTUS_BOOT_REGISTER, WILC_CORTUS_BOOT_FROM_IRAM)?;
    let boot_rb = sdhci.wilc_read_reg(WILC_CORTUS_BOOT_REGISTER).unwrap_or(0);
    log::info!("wilcd: configured Cortus boot reg 0xC0000: {boot_rb:#010x}");

    // Step 5 (Table 10-2): Reset NMI_STATE_REG (0x108C = 0)
    let _ = sdhci.wilc_write_reg(WILC_NMI_STATE_REG, 0);

    // Steps 10-12 (Table 10-2): For WILC3000 dual-core architecture, configure BT CPU
    if chip.is_wilc3000() {
        // Step 10: Set MUX to enable BT CPU reset from GLOBAL RESET register (0x3B0090 = 1)
        let _ = sdhci.wilc_write_reg(WILC3000_BT_RESET_MUX_SEL, WILC3000_BT_RESET_MUX_SEL_BIT);
        let bt_mux_rb = sdhci.wilc_read_reg(WILC3000_BT_RESET_MUX_SEL).unwrap_or(0);

        // Step 11: Disable BT CPU (clear bit 2 in 0x3B0400)
        let mut bt_reset = sdhci.wilc_read_reg(WILC3000_BT_RESET_REG).unwrap_or(0);
        bt_reset &= !WILC3000_BT_RESET_BIT;
        let _ = sdhci.wilc_write_reg(WILC3000_BT_RESET_REG, bt_reset);
        let bt_reset_rb = sdhci.wilc_read_reg(WILC3000_BT_RESET_REG).unwrap_or(0);

        // Step 12: Disable BT boot ROM (0x4F0000 = 0x71)
        sdhci.wilc_write_reg(WILC3000_CORTUS_BOOT_REGISTER_2, WILC_CORTUS_BOOT_FROM_IRAM)?;
        let boot2_rb = sdhci.wilc_read_reg(WILC3000_CORTUS_BOOT_REGISTER_2).unwrap_or(0);

        let bootrom_stat = sdhci.wilc_read_reg(WILC3000_BOOTROM_STATUS).unwrap_or(0);
        log::info!(
            "wilcd: WILC3000 BT subsystem: MUX 0x3B0090={bt_mux_rb:#010x}, RESET 0x3B0400={bt_reset_rb:#010x}, BOOT 0x4F0000={boot2_rb:#010x}, Boot ROM status 0x207AC={bootrom_stat:#010x}"
        );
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

fn dump_words_around_34e58(sdhci: &mut Sdhci, tag: &str) {
    let addrs: [u32; 11] = [
        0x0003_4E40, 0x0003_4E44, 0x0003_4E48, 0x0003_4E4C,
        0x0003_4E50, 0x0003_4E54, 0x0003_4E58, 0x0003_4E5C,
        0x0003_4E60, 0x0003_4E64, 0x0003_4E68,
    ];
    let mut dumps = Vec::with_capacity(addrs.len());
    for &addr in &addrs {
        let val = sdhci.wilc_read_reg(addr).unwrap_or(0xDEAD_BEEF);
        if addr == 0x0003_4E58 {
            dumps.push(format!("{addr:#010x}={val:#010x} (expected 0x0000cbdc)"));
        } else {
            dumps.push(format!("{addr:#010x}={val:#010x}"));
        }
    }
    log::info!("wilcd: {tag} words around 0x34e58: [{}]", dumps.join(", "));
}

/// Configure VMM, release CPU reset, verify SRAM readback, and poll for firmware initialization.
/// Reference: Microchip ATWILC1000/ATWILC3000 Baremetal Software Design Guide (DS70005353C)
/// Section 10.1 Table 10-1 / Table 10-2 and Harmony 3 wireless_wifi (wilc_wlan.c).
pub fn start_firmware(
    sdhci: &mut Sdhci,
    chip: ChipModel,
    fw_bytes: &[u8],
    timeout: Duration,
) -> Result<()> {
    let sections = parse_firmware(fw_bytes)?;

    // Step 7 (Table 10-2): Configure VMM core for SDIO bus (0x150014 = 0x08)
    sdhci.wilc_write_reg(WILC_VMM_CORE_CFG, VMM_CORE_CFG_SDIO)?;
    log::info!("wilcd: configured VMM core register for SDIO (0x150014 = {VMM_CORE_CFG_SDIO:#010x})");

    // Re-arm Cortus boot registers and reset multiplexer
    init_chip(sdhci, chip)?;

    // Chip-specific pre-reset configurations (Harmony 3 / Microchip reference):
    if chip.is_wilc3000() {
        // Sleep clock source RTC in WILC_GP_REG_1 (0x14A0 bit 2 = 1)
        sdhci.wilc_write_reg(WILC_GP_REG_1, WILC_HAVE_SLEEP_CLK_SRC_RTC)?;
        log::info!("wilcd: configured WILC_GP_REG_1 (0x14A0) = {WILC_HAVE_SLEEP_CLK_SRC_RTC:#010x}");

        // Disable power sequencer in WILC_MISC (0x1428 bit 8)
        let misc_before = sdhci.wilc_read_reg(WILC_MISC).unwrap_or(0);
        let misc_after = misc_before & !WILC_MISC_PWR_SEQ_DIS;
        sdhci.wilc_write_reg(WILC_MISC, misc_after)?;
        let misc_readback = sdhci.wilc_read_reg(WILC_MISC).unwrap_or(0);
        log::info!("wilcd: disabled power sequencer in WILC_MISC (0x1428): {misc_before:#010x} -> {misc_readback:#010x}");

        // Step 15 (Table 10-2): Set MUX to enable IRQN pin output (NMI_PIN_MUX_0 0x1408 bit 8)
        let pin_mux = sdhci.wilc_read_reg(WILC_PIN_MUX_0).unwrap_or(0);
        let _ = sdhci.wilc_write_reg(WILC_PIN_MUX_0, pin_mux | (1 << 8));

        // Step 16 (Table 10-2): Enable interrupts in WILC_INTR_ENABLE (0x1A00 bit 16 and bits 27..31)
        let intr_before = sdhci.wilc_read_reg(WILC_INTR_ENABLE).unwrap_or(0);
        let intr_after = intr_before | (1 << 16) | (0x1F << 27);
        sdhci.wilc_write_reg(WILC_INTR_ENABLE, intr_after)?;
        let intr_readback = sdhci.wilc_read_reg(WILC_INTR_ENABLE).unwrap_or(0);
        log::info!("wilcd: enabled interrupts in WILC_INTR_ENABLE (0x1A00): {intr_before:#010x} -> {intr_readback:#010x}");
    }

    // Clear stale IRQ flags BEFORE releasing CPU reset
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

    // Re-assert Boot registers before release
    let _ = sdhci.wilc_write_reg(WILC_CORTUS_BOOT_REGISTER, WILC_CORTUS_BOOT_FROM_IRAM);
    if chip.is_wilc3000() {
        let _ = sdhci.wilc_write_reg(WILC3000_CORTUS_BOOT_REGISTER_2, WILC_CORTUS_BOOT_FROM_IRAM);
    }

    // PRE-RELEASE VERIFICATION OF BOTH SECTIONS (ABORT ON MISMATCH)
    // User instruction: "Rev12: verify both sections BEFORE release (abort on mismatch there)"
    log::info!("wilcd: verifying firmware sections in chip SRAM BEFORE CPU release...");
    for (i, sec) in sections.iter().enumerate() {
        let nwords = sec.data.len() / 4;
        if nwords < 8 {
            continue;
        }

        let mid = nwords / 2;
        let sample_indices: [(usize, &'static str); 12] = [
            (0, "start[0]"),
            (1, "start[1]"),
            (2, "start[2]"),
            (3, "start[3]"),
            (mid - 2, "mid[-2]"),
            (mid - 1, "mid[-1]"),
            (mid, "mid[0]"),
            (mid + 1, "mid[+1]"),
            (nwords - 4, "end[-4]"),
            (nwords - 3, "end[-3]"),
            (nwords - 2, "end[-2]"),
            (nwords - 1, "end[-1]"),
        ];

        for (w, tag) in sample_indices {
            let offset = w * 4;
            let addr = sec.addr + offset as u32;
            let expected = u32::from_le_bytes(sec.data[offset..offset + 4].try_into().unwrap());
            let actual = sdhci.wilc_read_reg(addr)?;
            if actual != expected {
                log::error!(
                    "wilcd: PRE-RELEASE VERIFICATION FAILED: section {} at {} (addr {addr:#010x}): expected {expected:#010x}, readback {actual:#010x}",
                    i + 1,
                    tag
                );
                return Err(Error::new(EIO));
            }
        }
        log::info!(
            "wilcd: pre-release verification PASSED for section {}/{} (addr {:#010x}, {} bytes): start/mid/end words intact in SRAM",
            i + 1,
            sections.len(),
            sec.addr,
            sec.data.len()
        );
    }

    // Dump words around 0x34e58 BEFORE release
    dump_words_around_34e58(sdhci, "PRE-RELEASE");

    // Step 8 (Table 10-2): Clean pulse and release Wi-Fi CPU reset (clear bit 10, then set bit 10 of WILC_GLB_RESET_0)
    let mut reset_val = sdhci.wilc_read_reg(WILC_GLB_RESET_0)?;
    reset_val &= !GLB_RESET_0_CPU_RESET;
    sdhci.wilc_write_reg(WILC_GLB_RESET_0, reset_val)?;
    thread::sleep(Duration::from_millis(1));

    reset_val |= GLB_RESET_0_CPU_RESET;
    sdhci.wilc_write_reg(WILC_GLB_RESET_0, reset_val)?;
    log::info!("wilcd: pulsed and released Wi-Fi CPU reset (0x1400 bit 10 = 1)");

    // Step 14 (Table 10-2): Release BT CPU reset (0x3B0400 bit 2 = 1)
    if chip.is_wilc3000() {
        let mut bt_reset = sdhci.wilc_read_reg(WILC3000_BT_RESET_REG).unwrap_or(0);
        bt_reset |= WILC3000_BT_RESET_BIT;
        let _ = sdhci.wilc_write_reg(WILC3000_BT_RESET_REG, bt_reset);
        log::info!("wilcd: released BT CPU reset (0x3B0400 bit 2 = 1)");
    }

    // Re-assert Cortus boot registers immediately after release
    let _ = sdhci.wilc_write_reg(WILC_CORTUS_BOOT_REGISTER, WILC_CORTUS_BOOT_FROM_IRAM);
    if chip.is_wilc3000() {
        let _ = sdhci.wilc_write_reg(WILC3000_CORTUS_BOOT_REGISTER_2, WILC_CORTUS_BOOT_FROM_IRAM);
    }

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

    // Notify host wakeup
    let notify_reg = chip.host_wakeup_notify_reg();
    let _ = sdhci.wilc_write_reg(notify_reg, 1);
    log::info!("wilcd: host wakeup notified on {notify_reg:#06x}");

    // Dump words around 0x34e58 AFTER release
    dump_words_around_34e58(sdhci, "POST-RELEASE");

    // POST-RELEASE MEMORY READBACK INSPECTION
    // User instruction: "after release only log differences (don't abort)"
    log::info!("wilcd: inspecting SRAM sections post-release (logging differences without aborting)...");
    for (i, sec) in sections.iter().enumerate() {
        let nwords = sec.data.len() / 4;
        if nwords < 8 {
            continue;
        }

        let mid = nwords / 2;
        let sample_indices: [(usize, &'static str); 12] = [
            (0, "start[0]"),
            (1, "start[1]"),
            (2, "start[2]"),
            (3, "start[3]"),
            (mid - 2, "mid[-2]"),
            (mid - 1, "mid[-1]"),
            (mid, "mid[0]"),
            (mid + 1, "mid[+1]"),
            (nwords - 4, "end[-4]"),
            (nwords - 3, "end[-3]"),
            (nwords - 2, "end[-2]"),
            (nwords - 1, "end[-1]"),
        ];

        let mut diff_count = 0;
        let mut sample_summaries = Vec::new();
        for (w, tag) in sample_indices {
            let offset = w * 4;
            let addr = sec.addr + offset as u32;
            let expected = u32::from_le_bytes(sec.data[offset..offset + 4].try_into().unwrap());
            let actual = sdhci.wilc_read_reg(addr).unwrap_or(0xDEAD_BEEF);
            if actual != expected {
                diff_count += 1;
                log::info!(
                    "wilcd: POST-RELEASE SRAM CHANGE OBSERVED: section {} at {} (addr {addr:#010x}): image={expected:#010x}, readback={actual:#010x} (active CPU modification)",
                    i + 1,
                    tag
                );
            } else {
                sample_summaries.push(format!("{tag}={actual:#010x}"));
            }
        }

        if diff_count == 0 {
            log::info!(
                "wilcd: post-release section {}/{} (addr {:#010x}, {} bytes): all sample words intact (samples: {})",
                i + 1,
                sections.len(),
                sec.addr,
                sec.data.len(),
                sample_summaries[..3.min(sample_summaries.len())].join(", ")
            );
        } else {
            log::info!(
                "wilcd: post-release section {}/{} (addr {:#010x}): {diff_count} word(s) modified post-release; proceeding with startup polling",
                i + 1,
                sections.len(),
                sec.addr
            );
        }
    }

    // STATUS POLLING LOOP
    // User instruction: "then run the 2 s poll of 0x207AC / 0x150044 (every 50 ms) and log it"
    log::info!("wilcd: starting post-release status polling (50 ms interval for {:?})...", timeout);

    let loop_start = Instant::now();
    let poll_interval = Duration::from_millis(50);
    let mut poll_idx: u32 = 0;
    let mut firmware_running = false;

    while loop_start.elapsed() < timeout {
        poll_idx += 1;
        let iter_start = Instant::now();

        let bootrom = if chip.is_wilc3000() {
            sdhci.wilc_read_reg(WILC3000_BOOTROM_STATUS).unwrap_or(0xDEAD_BEEF)
        } else {
            0
        };
        let vmm_stat = sdhci.wilc_read_reg(WILC_VMM_TBL_STATUS).unwrap_or(0xDEAD_BEEF);
        let nmi_state = sdhci.wilc_read_reg(WILC_NMI_STATE_REG).unwrap_or(0xDEAD_BEEF);
        let glb_reset = sdhci.wilc_read_reg(WILC_GLB_RESET_0).unwrap_or(0xDEAD_BEEF);
        let fn1_fe = sdhci.cmd52_read(1, irq_reg).unwrap_or(0xFF);
        let sz_lo = sdhci.cmd52_read(0, WILC_SDIO_DATA_SZ_LO).unwrap_or(0);
        let sz_hi = sdhci.cmd52_read(0, WILC_SDIO_DATA_SZ_HI).unwrap_or(0);
        let data_sz = (sz_lo as u16) | (((sz_hi & 0x7F) as u16) << 8);

        log::info!(
            "wilcd: post-release poll #{poll_idx:02} (+{:?}): BOOTROM 0x207AC={bootrom:#010x}, VMM_STAT 0x150044={vmm_stat:#010x}, NMI_STATE 0x108C={nmi_state:#010x}, RESET 0x1400={glb_reset:#010x}, Fn1 FE={fn1_fe:#04x}, data_sz={data_sz}",
            loop_start.elapsed()
        );

        // Success condition:
        // 1. Boot ROM status register 0x207AC has left 0x0D (Boot ROM wait state)
        // OR
        // 2. VMM table status register 0x150044 is non-zero
        // OR
        // 3. NMI_STATE_REG is non-zero (M2M_FINISH_INIT_STATE = 0x02532636)
        let bootrom_left_rom = chip.is_wilc3000() && bootrom != 0x0D && bootrom != 0xDEAD_BEEF;
        let vmm_stat_changed = vmm_stat != 0 && vmm_stat != 0xDEAD_BEEF;
        let nmi_state_ready = nmi_state == WILC_M2M_FINISH_INIT_STATE || (nmi_state != 0 && nmi_state != 0xDEAD_BEEF);

        if bootrom_left_rom || vmm_stat_changed || nmi_state_ready {
            log::info!(
                "wilcd: FIRMWARE RUNNING CONFIRMED! Boot transition observed at poll #{poll_idx} (+{:?}): BOOTROM={bootrom:#010x} (left 0x0D: {bootrom_left_rom}), VMM_STAT={vmm_stat:#010x} (changed: {vmm_stat_changed}), NMI_STATE={nmi_state:#010x} (ready: {nmi_state_ready})",
                loop_start.elapsed()
            );
            firmware_running = true;

            // Drain any pending packet from Function 1 FIFO if present
            let drained = crate::transport::drain_rx(sdhci, chip);
            if drained > 0 {
                log::info!("wilcd: post-transition drained {drained} packet(s)");
            }

            // Acknowledge interrupt flags
            let post_fe = sdhci.cmd52_read(1, irq_reg).unwrap_or(0xFF);
            if post_fe != 0 && post_fe != 0xFF {
                let _ = sdhci.cmd52_write(1, irq_reg, 0x00);
            }
            break;
        }

        // Maintain 50 ms loop cadence
        let elapsed_in_iter = iter_start.elapsed();
        if elapsed_in_iter < poll_interval {
            thread::sleep(poll_interval - elapsed_in_iter);
        }
    }

    if !firmware_running {
        log::error!(
            "wilcd: M1 FAILED: after {:?} post-release polling ({poll_idx} polls), BOOTROM 0x207AC remained 0x0D and VMM_STAT 0x150044 remained 0x00000000 (firmware still trapped in Boot ROM)",
            timeout
        );
        return Err(Error::new(ETIMEDOUT));
    }

    Ok(())
}
