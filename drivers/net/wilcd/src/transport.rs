//! ATWILC1000/3000 SDIO Function 1 Packet Transport & VMM Control.
//!
//! Handles Virtual Memory Manager (VMM) buffer negotiation, command packet transmission,
//! interrupt status polling, and packet reception over SDIO Function 1.
//!
//! Reference: Microchip Harmony 3 wireless_wifi driver and WILC hardware specification
//! under Microchip Software License Agreement (SLA).

use std::collections::BTreeMap;
use std::thread;
use std::time::{Duration, Instant};

use sdhcid::sdhci::Sdhci;
use syscall::{Error, Result, EBADMSG, ETIMEDOUT};

use crate::regs::{self, ChipModel};
use crate::wid::{
    self, MSG_TYPE_CONFIG_REPLY, MSG_TYPE_NETWORK_INFO, MSG_TYPE_SCAN_COMPLETE, MSG_TYPE_STATUS_INFO,
};

/// Ensure the chip is awake, clocks are running, and notify the firmware.
pub fn chip_wakeup(sdhci: &mut Sdhci, chip: ChipModel) -> Result<()> {
    // 1. Read Function 0 0xF0
    let f0 = sdhci.cmd52_read(0, regs::WILC_SDIO_WAKEUP_REG)?;
    if (f0 & regs::WILC_SDIO_WAKEUP_BIT) == 0 {
        sdhci.cmd52_write(0, regs::WILC_SDIO_WAKEUP_REG, f0 | regs::WILC_SDIO_WAKEUP_BIT)?;
    }

    // 2. Poll clock status bit (0xF0 bit 4 on WILC3000, 0xF1 bit 0 on WILC1000)
    let clk_reg = match chip {
        ChipModel::Wilc3000(_) => regs::WILC3000_CLK_STATUS_REG,
        ChipModel::Wilc1000(_) => regs::WILC1000_CLK_STATUS_REG,
    };
    let clk_bit = match chip {
        ChipModel::Wilc3000(_) => regs::WILC3000_CLK_STATUS_BIT,
        ChipModel::Wilc1000(_) => regs::WILC1000_CLK_STATUS_BIT,
    };

    let start = Instant::now();
    let mut clk_stable = false;
    while start.elapsed() < Duration::from_millis(50) {
        let val = sdhci.cmd52_read(0, clk_reg).unwrap_or(0);
        if (val & clk_bit) != 0 {
            clk_stable = true;
            break;
        }
        thread::sleep(Duration::from_millis(1));
    }

    if !clk_stable {
        log::warn!("wilcd: chip clock stabilization timed out on {:#04x}", clk_reg);
    }

    // 3. Notify host awake via internal peripheral register
    let notify_reg = chip.host_wakeup_notify_reg();
    sdhci.wilc_write_reg(notify_reg, 1)?;

    // 4. Ensure Function 0 VMM Table Control is 0x00 so CSA registers work
    let vmm_ctrl = chip.vmm_tbl_ctrl_reg();
    let cur_vmm = sdhci.cmd52_read(0, vmm_ctrl).unwrap_or(0);
    if cur_vmm != 0 {
        let _ = sdhci.cmd52_write(0, vmm_ctrl, 0x00);
    }

    Ok(())
}

/// Permit chip to enter sleep state when bus operations are complete.
#[allow(dead_code)]
pub fn chip_allow_sleep(sdhci: &mut Sdhci, chip: ChipModel) -> Result<()> {
    // 1. Notify firmware host is going to sleep
    let sleep_reg = chip.host_sleep_notify_reg();
    let _ = sdhci.wilc_write_reg(sleep_reg, 1);

    // 2. Clear wakeup bit in Function 0 0xF0
    let f0 = sdhci.cmd52_read(0, regs::WILC_SDIO_WAKEUP_REG).unwrap_or(0);
    let _ = sdhci.cmd52_write(0, regs::WILC_SDIO_WAKEUP_REG, f0 & !regs::WILC_SDIO_WAKEUP_BIT);

    Ok(())
}

/// A parsed packet chunk received from the WILC chip.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RxChunk {
    pub is_cfg: bool,
    pub msg_type: u8,
    pub msg_id: u8,
    pub payload: Vec<u8>,
}

/// Acknowledge and clear interrupt flags across Function 0, Function 1, or AHB registers.
pub fn clear_irq_flags(sdhci: &mut Sdhci, chip: ChipModel, irq: u8) -> Result<()> {
    if irq == 0 {
        return Ok(());
    }
    let irq_reg = chip.irq_reg();
    if chip.is_wilc3000() {
        // Method 3 (confirmed on board): Function 1 0xFE write 0x00
        sdhci.cmd52_write(1, irq_reg, 0x00)?;
    } else {
        let _ = sdhci.cmd52_write(0, regs::WILC1000_SDIO_VMM_TBL_CTRL_REG, irq);
    }
    Ok(())
}

/// Transmit a configuration or data packet via the WILC VMM protocol.
pub fn vmm_tx_packet(sdhci: &mut Sdhci, chip: ChipModel, buf: &[u8]) -> Result<()> {
    if buf.is_empty() {
        return Ok(());
    }

    // Ensure chip is awake before bus transactions
    chip_wakeup(sdhci, chip)?;

    // 1. Packet framing:
    // For config packets, the payload is placed at ETH_CONFIG_PKT_HDR_OFFSET (76 bytes).
    // The 4-byte chunk header at offset 0 encodes:
    //   Bit 31: 1 (WILC_CFG_PKT)
    //   Bits 15..30: payload size (buf.len())
    //   Bits 0..10: total chunk length aligned to 4 bytes (vmm_sz)
    let payload_len = buf.len() as u32;
    let vmm_sz = ((regs::ETH_CONFIG_PKT_HDR_OFFSET as u32 + payload_len + 3) & !3) as usize;
    let is_cfg: u32 = 1;
    let header: u32 = (is_cfg << 31) | (payload_len << 15) | ((vmm_sz as u32) & 0x7FF);

    let mut txb = vec![0u8; vmm_sz];
    txb[0..4].copy_from_slice(&header.to_le_bytes());
    txb[regs::ETH_CONFIG_PKT_HDR_OFFSET..regs::ETH_CONFIG_PKT_HDR_OFFSET + buf.len()]
        .copy_from_slice(buf);

    // 2. Build VMM table entry:
    // Bits 0..9: word count (vmm_sz / 4)
    // Bit 10: config packet flag (1 << 10)
    let words = (vmm_sz / 4) as u32;
    let vmm_entry = words | (1 << 10);

    // SOURCED FACT: Write TX VMM table to WILC_VMM_TX_TBL_BASE (0x0015_0400).
    // Source: Microchip Harmony 3 wireless_wifi (wlan.h `#define WILC_VMM_TX_TBL_BASE 0x150400`).
    // Note: 0x000D_0000 is WILC_AHB_SHARE_MEM_BASE / WILC_VMM_TBL_RX_SHADOW_BASE (RX shadow).
    // We write both the TX table base (0x150400) and the shared SRAM base (0xD0000) for safety.
    sdhci.wilc_write_reg(regs::WILC_VMM_TX_TBL_BASE, vmm_entry)?;
    sdhci.wilc_write_reg(regs::WILC_VMM_TX_TBL_BASE + 4, 0)?;

    sdhci.wilc_write_reg(regs::WILC_AHB_SHARE_MEM_BASE, vmm_entry)?;
    sdhci.wilc_write_reg(regs::WILC_AHB_SHARE_MEM_BASE + 4, 0)?;

    let vmm_ctrl_reg = chip.vmm_tbl_ctrl_reg();
    let tx_vmm_val = chip.enable_tx_vmm_val();

    // SOURCED FACT: Ensure Function 0 VMM Table Control is 0x00 during the handshake.
    // Setting EN_VMM (bit 2) redirects SDIO DMA to Function 1 and disables the CSA window
    // (0x10C..0x10F), causing all internal register reads to return 0x00000000.
    // 0xF1 is only enabled immediately before CMD53 and restored to 0x00 immediately after.
    sdhci.cmd52_write(0, vmm_ctrl_reg, 0x00)?;

    // 3. Initiate SOURCED VMM Handshake with firmware:
    // Source: Microchip Harmony 3 wireless_wifi (wilc_wlan.c in wilc_wlan_handle_txq):
    //   For ATWILC1000:
    //     1. Request buffer credits: write 0x0000_0002 to WILC_HOST_VMM_CTL (0x1078)
    //     2. Poll WILC_HOST_VMM_CTL until bit 2 (valid) is set: entries = (reg >> 3) & 0x3F
    //     3. Acknowledge/clear: write 0x0000_0000 to WILC_HOST_VMM_CTL (0x1078)
    //   For ATWILC3000:
    //     1. Reset WILC_HOST_VMM_CTL (0x1078) to 0x0000_0000
    //     2. Interrupt Cortus processor via WILC3000_INTERRUPT_CORTUS_0 (0x10B8) = 1
    //     3. Poll WILC3000_INTERRUPT_CORTUS_0 until firmware clears it to 0
    //     4. Read granted buffer entries from WILC_HOST_VMM_CTL (0x1078): entries = (reg >> 3) & 0x3F

    // DIAGNOSTIC SNAPSHOT BEFORE HANDSHAKE (Attempt 1, warn level)
    let rb_150400 = sdhci.wilc_read_reg(regs::WILC_VMM_TX_TBL_BASE).unwrap_or(0xDEAD_BEEF);
    let rb_d0000 = sdhci.wilc_read_reg(regs::WILC_AHB_SHARE_MEM_BASE).unwrap_or(0xDEAD_BEEF);
    let f0 = sdhci.cmd52_read(0, regs::WILC_SDIO_WAKEUP_REG).unwrap_or(0xFF);
    let f1 = sdhci.cmd52_read(0, vmm_ctrl_reg).unwrap_or(0xFF);
    let fn1_fe = sdhci.cmd52_read(1, chip.irq_reg()).unwrap_or(0xFF);
    let r_106c = sdhci.wilc_read_reg(regs::WILC_HOST_TX_CTRL).unwrap_or(0xDEAD_BEEF);
    let r_1078_pre = sdhci.wilc_read_reg(regs::WILC_HOST_VMM_CTL).unwrap_or(0xDEAD_BEEF);
    let r_10c0 = sdhci.wilc_read_reg(chip.host_wakeup_notify_reg()).unwrap_or(0xDEAD_BEEF);
    let r_150000 = sdhci.wilc_read_reg(regs::WILC_VMM_CORE_CTL).unwrap_or(0xDEAD_BEEF);
    let r_150044 = sdhci.wilc_read_reg(regs::WILC_VMM_TBL_STATUS).unwrap_or(0xDEAD_BEEF);

    log::warn!(
        "wilcd: DIAG PRE-HANDSHAKE: wrote 0x150400={vmm_entry:#010x}, 0xD0000={vmm_entry:#010x}; readback 0x150400={rb_150400:#010x}, 0xD0000={rb_d0000:#010x}; 1078_pre={r_1078_pre:#010x}, 106C={r_106c:#010x}, 10C0={r_10c0:#010x}; Fn0: F0={f0:#04x}, F1={f1:#04x}; Fn1: FE={fn1_fe:#04x}; VMM: 150000={r_150000:#010x}, 150044={r_150044:#010x}"
    );

    let max_retries = 5;
    let mut attempt = 0;
    let mut entries = 0;
    let mut granted = false;

    while attempt < max_retries {
        attempt += 1;

        if chip.is_wilc3000() {
            // SOURCED FACT (WILC3000 VMM Handshake):
            // Reference: Microchip Harmony 3 wireless_wifi (wilc_wlan.c in wilc_wlan_handle_txq):
            //   For ATWILC3000:
            //   1. Reset WILC_HOST_VMM_CTL (0x1078) to 0x0000_0000
            //   2. Signal Cortus processor via WILC3000_INTERRUPT_CORTUS_0 (0x10B8) = 1
            //   3. Poll WILC3000_INTERRUPT_CORTUS_0 until firmware clears it to 0
            //   4. Read granted buffer entries from WILC_HOST_VMM_CTL (0x1078):
            //      entries = (reg >> 3) & 0x3F
            sdhci.wilc_write_reg(regs::WILC_HOST_VMM_CTL, 0x0000_0000)?;

            let cortus_db = chip.interrupt_cortus_0_reg();
            sdhci.wilc_write_reg(cortus_db, 1)?;

            let poll_start = Instant::now();
            let poll_timeout = Duration::from_millis(50);
            let mut poll_count = 0;
            let mut db_cleared = false;

            while poll_start.elapsed() < poll_timeout {
                poll_count += 1;
                let db_val = sdhci.wilc_read_reg(cortus_db).unwrap_or(1);
                if db_val == 0 {
                    db_cleared = true;
                    let vmm_ctl = sdhci.wilc_read_reg(regs::WILC_HOST_VMM_CTL).unwrap_or(0);
                    entries = (vmm_ctl >> 3) & 0x3F;
                    granted = entries > 0 || (vmm_ctl & 0x4) != 0;
                    log::info!(
                        "wilcd: WILC3000 VMM doorbell acked (attempt {attempt}, poll {poll_count}, in {:?}): CORTUS_0=0, HOST_VMM_CTL={vmm_ctl:#010x} -> entries={entries}",
                        poll_start.elapsed()
                    );
                    break;
                }
                thread::sleep(Duration::from_millis(1));
            }

            if !db_cleared {
                let db_val = sdhci.wilc_read_reg(cortus_db).unwrap_or(0xDEAD_BEEF);
                let vmm_ctl = sdhci.wilc_read_reg(regs::WILC_HOST_VMM_CTL).unwrap_or(0xDEAD_BEEF);
                log::warn!(
                    "wilcd: DIAG POST-HANDSHAKE attempt {attempt}/{max_retries} (polls={poll_count}): CORTUS_0(0x10B8)={db_val:#010x}, HOST_VMM_CTL={vmm_ctl:#010x}"
                );
            }
        } else {
            // SOURCED FACT (WILC1000 VMM Handshake):
            // Reference: Microchip Harmony 3 wireless_wifi (wilc_wlan.c in wilc_wlan_handle_txq):
            //   For ATWILC1000:
            //   1. Request buffer credits: write 0x0000_0002 to WILC_HOST_VMM_CTL (0x1078)
            //   2. Poll WILC_HOST_VMM_CTL until bit 2 (valid) is set:
            //      entries = (reg >> 3) & 0x3F
            sdhci.wilc_write_reg(regs::WILC_HOST_VMM_CTL, 0x0000_0002)?;

            let poll_start = Instant::now();
            let poll_timeout = Duration::from_millis(50);
            let mut poll_count = 0;
            let mut last_vmm_val = 0;

            while poll_start.elapsed() < poll_timeout {
                poll_count += 1;
                last_vmm_val = sdhci.wilc_read_reg(regs::WILC_HOST_VMM_CTL).unwrap_or(0);

                if (last_vmm_val >> 2) & 1 != 0 || ((last_vmm_val >> 3) & 0x3F) > 0 {
                    entries = (last_vmm_val >> 3) & 0x3F;
                    granted = true;
                    break;
                }
                thread::sleep(Duration::from_millis(1));
            }

            let _ = sdhci.wilc_write_reg(regs::WILC_HOST_VMM_CTL, 0x0000_0000);

            log::warn!(
                "wilcd: DIAG POST-HANDSHAKE attempt {attempt}/{max_retries} (granted={granted}, polls={poll_count}): HOST_VMM_CTL={last_vmm_val:#010x} -> entries={entries}"
            );
        }

        if granted && entries > 0 {
            break;
        }

        thread::sleep(Duration::from_millis(10));
    }

    if entries == 0 {
        // Fallback for configuration packets: if firmware in Full-MAC offload mode
        // accepts packets without explicit credit grant, log warning and proceed with 1 entry.
        log::warn!(
            "wilcd: VMM credit negotiation returned 0 entries after {max_retries} attempts; proceeding with fallback 1 entry"
        );
        entries = 1;
    }

    log::info!("wilcd: VMM grant: {entries} entries available; sending {vmm_sz} bytes via Function 1");

    // 4. Enable SDIO Function 0 VMM table control register strictly for CMD53 write
    sdhci.cmd52_write(0, vmm_ctrl_reg, tx_vmm_val)?;

    // 5. Transfer packet chunk to Function 1 address 0
    let tx_res = sdhci.cmd53_write(1, 0, true, &txb);

    // CRITICAL: Immediately clear Function 0 VMM Table Control back to 0x00
    // so CSA window (0x10C..0x10F) is restored for all subsequent AHB register access!
    let _ = sdhci.cmd52_write(0, vmm_ctrl_reg, 0x00);

    // Clear HOST_VMM_CTL back to 0
    let _ = sdhci.wilc_write_reg(regs::WILC_HOST_VMM_CTL, 0x0000_0000);

    tx_res?;
    log::info!(
        "wilcd: transmitted {} bytes (payload {} bytes) to Function 1 port",
        txb.len(),
        payload_len
    );

    Ok(())
}

/// Check and receive a pending packet from the WILC chip over SDIO Function 1.
pub fn rx_packet(sdhci: &mut Sdhci, chip: ChipModel) -> Result<Option<Vec<u8>>> {
    let irq_reg = chip.irq_reg();
    let irq_mask = chip.irq_mask();

    // Check Function 1 interrupt flags
    let irq = match sdhci.cmd52_read(1, irq_reg) {
        Ok(v) => v & irq_mask,
        Err(err) => {
            log::warn!("wilcd: read fn 1:{irq_reg:#04x} failed: {err}");
            return Err(err);
        }
    };

    // In SDIO architecture, packet reception is strictly interrupt-driven:
    // If no interrupt is asserted on Function 1 (irq == 0), no incoming packet is pending.
    // Latched values in Function 0 0xF2/0xF3 must never be treated as an active packet when irq == 0.
    if irq == 0 {
        return Ok(None);
    }

    // Check pending DMA packet size on Function 0 registers 0xF2 and 0xF3
    let sz_lo = sdhci.cmd52_read(0, regs::WILC_SDIO_DATA_SZ_LO)? as usize;
    let sz_hi = (sdhci.cmd52_read(0, regs::WILC_SDIO_DATA_SZ_HI)? & 0x7F) as usize;
    let mut word_count = sz_lo | (sz_hi << 8);

    if word_count == 0 {
        // Fallback check on WILC_HOST_RX_CTRL (0x1080) for packet word count
        let rx_ctrl = sdhci.wilc_read_reg(regs::WILC_HOST_RX_CTRL).unwrap_or(0);
        let rx_words = (rx_ctrl >> 2) & 0x7FF;
        if rx_words > 0 {
            word_count = rx_words as usize;
            log::info!("wilcd: RX packet size from WILC_HOST_RX_CTRL (0x1080): {word_count} words");
        }
    }

    if word_count == 0 {
        // Clear interrupt flag if set without data (e.g. status/credit notification)
        let _ = clear_irq_flags(sdhci, chip, irq);
        let _ = sdhci.cmd52_read(0, regs::WILC_SDIO_DATA_SZ_LO);
        let _ = sdhci.cmd52_read(0, regs::WILC_SDIO_DATA_SZ_HI);
        return Ok(None);
    }

    let byte_count = word_count * 4;
    log::info!("wilcd: reading RX packet: {word_count} words ({byte_count} bytes), IRQ={irq:#04x}");

    // Configure SDIO Function 0 VMM table control register strictly for CMD53 read
    let vmm_ctrl_reg = chip.vmm_tbl_ctrl_reg();
    let rx_vmm_val = chip.enable_rx_vmm_val();
    sdhci.cmd52_write(0, vmm_ctrl_reg, rx_vmm_val)?;

    let mut buf = vec![0u8; byte_count];
    let rx_res = sdhci.cmd53_read(1, 0, true, &mut buf);

    // CRITICAL: Immediately clear Function 0 VMM Table Control back to 0x00
    // so CSA window (0x10C..0x10F) is restored for all subsequent AHB register access!
    let _ = sdhci.cmd52_write(0, vmm_ctrl_reg, 0x00);

    rx_res?;

    // Acknowledge interrupt flags after reading packet
    let _ = clear_irq_flags(sdhci, chip, irq);

    log::info!(
        "wilcd: received RX packet ({} words / {} bytes, IRQ={irq:#04x}): {:02x?}",
        word_count,
        byte_count,
        &buf[..32.min(buf.len())]
    );

    Ok(Some(buf))
}

/// Drain any pending packets from the chip's receive queue with strict bounds.
pub fn drain_rx(sdhci: &mut Sdhci, chip: ChipModel) -> usize {
    let mut count = 0;
    let max_drain = 5;
    let start = Instant::now();
    let timeout = Duration::from_millis(100);

    while count < max_drain && start.elapsed() < timeout {
        match rx_packet(sdhci, chip) {
            Ok(Some(buf)) => {
                count += 1;
                log::info!(
                    "wilcd: drained startup packet #{count} ({} bytes): {:02x?}",
                    buf.len(),
                    &buf[..32.min(buf.len())]
                );
            }
            Ok(None) => break,
            Err(e) => {
                log::warn!("wilcd: drain_rx error: {e}");
                break;
            }
        }
        thread::sleep(Duration::from_millis(5));
    }

    if count >= max_drain {
        log::warn!("wilcd: drain_rx reached limit of {max_drain} packets; proceeding");
    }
    count
}

/// Parse aggregated packet chunks from a raw SDIO receive buffer.
pub fn parse_rx_chunks(buf: &[u8]) -> Vec<RxChunk> {
    let mut chunks = Vec::new();
    let mut offset = 0;

    while offset + 4 <= buf.len() {
        let header = u32::from_le_bytes(buf[offset..offset + 4].try_into().unwrap());
        let is_cfg = (header >> 31) & 1 != 0;
        let pkt_offset = ((header >> 22) & 0x1FF) as usize;
        let tp_len = ((header >> 11) & 0x7FF) as usize;
        let pkt_len = (header & 0x7FF) as usize;

        if tp_len == 0 || pkt_len == 0 {
            break;
        }

        // Candidate payload locations:
        // 1. If pkt_offset is specified (>= 4 and < tp_len), check offset + pkt_offset
        // 2. Check ETH_CONFIG_PKT_HDR_OFFSET (76)
        // 3. Fallback to offset + 4
        let candidate_offsets = [
            if pkt_offset >= 4 && pkt_offset < tp_len {
                Some(offset + pkt_offset)
            } else {
                None
            },
            if offset + regs::ETH_CONFIG_PKT_HDR_OFFSET < buf.len() {
                Some(offset + regs::ETH_CONFIG_PKT_HDR_OFFSET)
            } else {
                None
            },
            Some(offset + 4),
        ];

        let mut found_payload = None;
        for cand in candidate_offsets.into_iter().flatten() {
            if cand + 2 <= buf.len() {
                let mtype = buf[cand];
                if mtype == MSG_TYPE_CONFIG_REPLY
                    || mtype == MSG_TYPE_STATUS_INFO
                    || mtype == MSG_TYPE_NETWORK_INFO
                    || mtype == MSG_TYPE_SCAN_COMPLETE
                {
                    found_payload = Some(cand);
                    break;
                }
            }
        }

        let payload_start = found_payload.unwrap_or(if pkt_offset >= 4 && pkt_offset < tp_len {
            offset + pkt_offset
        } else {
            offset + 4
        });
        let payload_end = (payload_start + pkt_len).min(buf.len());

        if payload_start < buf.len() && payload_start < payload_end {
            let payload = &buf[payload_start..payload_end];
            if payload.len() >= 2 {
                chunks.push(RxChunk {
                    is_cfg,
                    msg_type: payload[0],
                    msg_id: payload[1],
                    payload: payload.to_vec(),
                });
            }
        }

        offset += tp_len;
    }

    chunks
}

/// Send a WID command and wait for matching Configuration Reply ('R').
pub fn send_cmd_wait_resp(
    sdhci: &mut Sdhci,
    chip: ChipModel,
    cmd_bytes: &[u8],
    expected_seq: u8,
    timeout: Duration,
) -> Result<BTreeMap<u16, Vec<u8>>> {
    vmm_tx_packet(sdhci, chip, cmd_bytes)?;

    let start = Instant::now();
    let mut last_log = Instant::now();
    let mut poll_count: u32 = 0;

    while start.elapsed() < timeout {
        poll_count += 1;
        if let Some(rx_buf) = rx_packet(sdhci, chip)? {
            let chunks = parse_rx_chunks(&rx_buf);
            for chunk in chunks {
                if chunk.msg_type == MSG_TYPE_CONFIG_REPLY && chunk.msg_id == expected_seq {
                    if chunk.payload.len() >= 4 {
                        log::info!(
                            "wilcd: received config reply for seq {expected_seq} in {:?} ({} polls)",
                            start.elapsed(),
                            poll_count
                        );
                        return wid::parse_response_wids(&chunk.payload[4..]);
                    } else {
                        return Err(Error::new(EBADMSG));
                    }
                } else {
                    log::info!(
                        "wilcd: received non-matching packet while waiting for seq {expected_seq}: msg_type={:#04x} ('{}'), msg_id={}",
                        chunk.msg_type,
                        chunk.msg_type as char,
                        chunk.msg_id
                    );
                }
            }
        }

        if last_log.elapsed() >= Duration::from_millis(500) {
            last_log = Instant::now();
            log::info!(
                "wilcd: waiting for config reply seq {expected_seq} ({:?} elapsed, {} polls)...",
                start.elapsed(),
                poll_count
            );
        }

        thread::sleep(Duration::from_millis(5));
    }

    log::error!(
        "wilcd: command sequence {expected_seq} response timed out after {timeout:?} ({poll_count} polls)"
    );
    Err(Error::new(ETIMEDOUT))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_tx_chunk_framing() {
        let payload = [b'Q', 1, 0, 0, 0x01, 0x30, 0, 0];
        let payload_len = payload.len() as u32;
        let vmm_sz = ((regs::ETH_CONFIG_PKT_HDR_OFFSET as u32 + payload_len + 3) & !3) as usize;
        let is_cfg = 1u32;
        let header = (is_cfg << 31) | (payload_len << 15) | ((vmm_sz as u32) & 0x7FF);

        assert_eq!(vmm_sz, 84);
        assert_eq!((header >> 31) & 1, 1);
        assert_eq!((header >> 15) & 0xFFFF, 8);
        assert_eq!(header & 0x7FF, 84);
    }

    #[test]
    fn test_parse_rx_chunk_header() {
        let mut buf = Vec::new();

        // 4-byte header:
        // is_cfg = 1 (bit 31)
        // pkt_offset = 4 (bits 22..30: 4 << 22)
        // tp_len = 16 (bits 11..21: 16 << 11)
        // pkt_len = 8 (bits 0..10: 8)
        let header: u32 = (1 << 31) | (4 << 22) | (16 << 11) | 8;
        buf.extend_from_slice(&header.to_le_bytes());

        // Payload (8 bytes):
        // msg_type = 'R' (0x52), msg_id = 1
        // padding: 2 bytes
        // WID element: WID_STATUS (0x0005), val = 1
        buf.extend_from_slice(&[b'R', 1, 0, 0, 0x05, 0x00, 1, 0]);

        // Padding to tp_len = 16
        buf.extend_from_slice(&[0u8; 4]);

        let chunks = parse_rx_chunks(&buf);
        assert_eq!(chunks.len(), 1);
        assert_eq!(chunks[0].is_cfg, true);
        assert_eq!(chunks[0].msg_type, b'R');
        assert_eq!(chunks[0].msg_id, 1);
        assert_eq!(chunks[0].payload, vec![b'R', 1, 0, 0, 0x05, 0x00, 1, 0]);
    }

    #[test]
    fn test_parse_rx_chunk_header_at_offset_76() {
        let mut buf = vec![0u8; 96];

        // 4-byte header:
        // is_cfg = 1 (bit 31)
        // pkt_offset = 76 (bits 22..30: 76 << 22)
        // tp_len = 96 (bits 11..21: 96 << 11)
        // pkt_len = 8 (bits 0..10: 8)
        let header: u32 = (1 << 31) | (76 << 22) | (96 << 11) | 8;
        buf[0..4].copy_from_slice(&header.to_le_bytes());

        // Payload at offset 76 (8 bytes):
        // msg_type = 'R' (0x52), msg_id = 2, padding: 2 bytes, WID element
        buf[76..84].copy_from_slice(&[b'R', 2, 0, 0, 0x05, 0x00, 1, 0]);

        let chunks = parse_rx_chunks(&buf);
        assert_eq!(chunks.len(), 1);
        assert_eq!(chunks[0].is_cfg, true);
        assert_eq!(chunks[0].msg_type, b'R');
        assert_eq!(chunks[0].msg_id, 2);
        assert_eq!(chunks[0].payload, vec![b'R', 2, 0, 0, 0x05, 0x00, 1, 0]);
    }
}
