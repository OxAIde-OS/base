/*
 * Atmel WILC3000 802.11 b/g/n and Bluetooth Combo driver
 *
 * Copyright (c) 2015 Atmel Corporation
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

//! Atmel/Microchip WILC1000/3000 SDIO Function 1 Packet Transport & VMM Protocol.
//!
//! Sourced strictly from Atmel WILC3000 Linux driver release v11.3:
//!   - `at_pwr_dev_main.c`: `chip_wakeup`, `chip_allow_sleep`, `acquire_bus`, `release_bus` (lines 724-830)
//!   - `linux_wlan.c`: `linux_wlan_start_firmware`, `linux_wlan_mac_indicate` (lines 569-587, 921-956)
//!   - `wilc_wlan.c`: `wilc_wlan_handle_txq` (lines 975-1200)
//!   - `wilc_wlan.c`: `wilc_wlan_handle_rxq` (lines 1240-1300, 1349-1410)
//!   - `wilc_wlan_cfg.c`: `wilc_wlan_parse_info_frame` (lines 355-370)
//!   - `wilc_sdio.c`: `sdio_read_size`, `sdio_read_int`, `sdio_clear_int_ext` (lines 702-790, 923-980)

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicU8, Ordering};
use std::thread;
use std::time::{Duration, Instant};

static NEXT_SEQ: AtomicU8 = AtomicU8::new(1);

/// Allocate a strictly incrementing sequence number (1..=255) for configuration packets.
pub fn alloc_seq() -> u8 {
    let s = NEXT_SEQ.fetch_add(1, Ordering::SeqCst);
    if s == 0 {
        NEXT_SEQ.fetch_add(1, Ordering::SeqCst);
        1
    } else {
        s
    }
}

use sdhcid::sdhci::Sdhci;
use crate::bus::Bus;
use syscall::{Error, Result, EBADMSG, EBUSY, ETIMEDOUT};

use crate::regs::{self, ChipModel};
use crate::wid::{self, MSG_TYPE_CONFIG_REPLY, MSG_TYPE_STATUS_INFO};

/// Wake up the chip and wait for clock stabilization.
/// Sourced strictly from Atmel v11.3 `at_pwr_dev_main.c:748-810` (`chip_wakeup`).
pub fn chip_wakeup(sdhci: &mut Sdhci, chip: ChipModel) -> Result<()> {
    let clk_bit = match chip {
        ChipModel::Wilc3000(_) => regs::WILC3000_CLK_STATUS_BIT, // 1 << 4 = 0x10
        ChipModel::Wilc1000(_) => regs::WILC1000_CLK_STATUS_BIT, // 1 << 0 = 0x01
    };

    let f0 = sdhci.bus_cmd52_read(0, regs::WILC_SDIO_WAKEUP_REG).unwrap_or(0);
    let mut wake_seq_trials = 5;
    let mut clk_stable = false;

    while wake_seq_trials > 0 {
        wake_seq_trials -= 1;
        // 1. Assert wakeup bit in Function 0 0xF0 (bit 0)
        sdhci.bus_cmd52_write(0, regs::WILC_SDIO_WAKEUP_REG, f0 | regs::WILC_SDIO_WAKEUP_BIT)?;

        // 2. Poll clock status bit
        let mut clk_status = sdhci.bus_cmd52_read(0, regs::WILC_SDIO_WAKEUP_REG).unwrap_or(0);
        let mut trials = 0;
        while (clk_status & clk_bit) == 0 && trials < 3 {
            trials += 1;
            thread::sleep(Duration::from_millis(1));
            clk_status = sdhci.bus_cmd52_read(0, regs::WILC_SDIO_WAKEUP_REG).unwrap_or(0);
        }

        if (clk_status & clk_bit) != 0 {
            clk_stable = true;
            break;
        }

        // If clocks still OFF, reset wakeup bit to introduce a new edge on the next loop
        let _ = sdhci.bus_cmd52_write(0, regs::WILC_SDIO_WAKEUP_REG, f0 & !regs::WILC_SDIO_WAKEUP_BIT);
        thread::sleep(Duration::from_millis(1));
    }

    if !clk_stable {
        let f0_rb = sdhci.bus_cmd52_read(0, regs::WILC_SDIO_WAKEUP_REG).unwrap_or(0xFF);
        log::warn!("wilcd: chip_wakeup clock stabilization failed (0xF0={f0_rb:#04x})");
    }

    // Function 0 0xF1 is NOT touched here: the Linux trace never writes 0xF1 <= 0 (only 0x05
    // before a TX and 0x06 before an RX read), and clearing it disarms RX/VMM.

    Ok(())
}

/// Allow the chip to sleep by clearing bit 0 of Function 0 0xF0.
/// Sourced strictly from Atmel v11.3 `at_pwr_dev_main.c:724-745` (`chip_allow_sleep`).
pub fn chip_allow_sleep(sdhci: &mut Sdhci, _chip: ChipModel) -> Result<()> {
    let f0 = sdhci.bus_cmd52_read(0, regs::WILC_SDIO_WAKEUP_REG).unwrap_or(0);
    if (f0 & regs::WILC_SDIO_WAKEUP_BIT) != 0 {
        sdhci.bus_cmd52_write(0, regs::WILC_SDIO_WAKEUP_REG, f0 & !regs::WILC_SDIO_WAKEUP_BIT)?;
    }
    Ok(())
}

/// Bracket SDIO bus transactions: wake chip and ensure clocks running.
/// Sourced from Atmel v11.3 `at_pwr_dev_main.c:812-820` (`acquire_bus`).
#[inline]
pub fn acquire_bus(sdhci: &mut Sdhci, chip: ChipModel) -> Result<()> {
    chip_wakeup(sdhci, chip)
}

/// Bracket SDIO bus transactions: allow chip to enter low-power sleep.
/// Sourced from Atmel v11.3 `at_pwr_dev_main.c:822-830` (`release_bus`).
#[inline]
pub fn release_bus(sdhci: &mut Sdhci, chip: ChipModel) -> Result<()> {
    chip_allow_sleep(sdhci, chip)
}

/// Chunks that arrived while a command reply was awaited (EAPOL msg 1/4, 'I' status, 'N', ...).
/// Consumers (handshake / adapter) take them with `take_stash` so nothing is lost.
static STASH: std::sync::Mutex<Vec<RxChunk>> = std::sync::Mutex::new(Vec::new());

pub fn stash_chunk(c: RxChunk) {
    if let Ok(mut s) = STASH.lock() {
        if s.len() < 64 {
            s.push(c);
        }
    }
}

pub fn take_stash() -> Vec<RxChunk> {
    STASH.lock().map(|mut s| std::mem::take(&mut *s)).unwrap_or_default()
}

/// A parsed packet chunk received from the WILC chip.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RxChunk {
    pub is_cfg: bool,
    pub msg_type: u8,
    pub msg_id: u8,
    pub payload: Vec<u8>,
}

/// Transmit a configuration packet via the Atmel VMM protocol.
/// Sourced strictly from v11.3 `wilc_wlan.c:975-1200` (`wilc_wlan_handle_txq`).
pub fn vmm_tx_packet(sdhci: &mut Sdhci, chip: ChipModel, buf: &[u8]) -> Result<()> {
    if buf.is_empty() {
        return Ok(());
    }

    // Step 1: Ensure chip is awake before bus transactions (acquire_bus)
    acquire_bus(sdhci, chip)?;

    let res = (|| -> Result<()> {
        // Step 2: Packet framing (wilc_wlan.c lines 1116-1152)
        let payload_len = buf.len() as u32;
        let vmm_sz = ((regs::ETH_CONFIG_PKT_HDR_OFFSET as u32 + payload_len + 3) & !3) as usize;
        let is_cfg: u32 = 1;
        let header: u32 = (is_cfg << 31) | (payload_len << 15) | ((vmm_sz as u32) & 0x7FF);

        let mut txb = vec![0u8; vmm_sz];
        txb[0..4].copy_from_slice(&header.to_le_bytes());
        // Queue number 2 (best effort) at bytes 4..8 in config packets too (Linux capture: every fn1 write has 02 00 00 00).
        txb[4..8].copy_from_slice(&2u32.to_le_bytes());
        txb[regs::ETH_CONFIG_PKT_HDR_OFFSET..regs::ETH_CONFIG_PKT_HDR_OFFSET + buf.len()]
            .copy_from_slice(buf);

        // Step 3: Wait for WILC_HOST_TX_CTRL bit 0 == 0 (wilc_wlan.c lines 975-1006)
        let tx_ctrl_start = Instant::now();
        let mut tx_ctrl_ready = false;
        while tx_ctrl_start.elapsed() < Duration::from_millis(50) {
            let tx_ctrl = sdhci.bus_wilc_read_reg(regs::WILC_HOST_TX_CTRL).unwrap_or(0xFFFF_FFFF);
            if (tx_ctrl & 0x1) == 0 {
                tx_ctrl_ready = true;
                break;
            }
            thread::sleep(Duration::from_millis(1));
        }
        if !tx_ctrl_ready {
            log::warn!("wilcd: WILC_HOST_TX_CTRL bit 0 not 0 after 50 ms; forcing 0");
            let _ = sdhci.bus_wilc_write_reg(regs::WILC_HOST_TX_CTRL, 0);
        }

        // Step 4: Build VMM table entry: (vmm_sz / 4) | (1 << 10) for config packet
        let words = (vmm_sz / 4) as u32;
        let vmm_entry = words | (1 << 10);

        // Step 5: Write VMM table to WILC_VMM_TBL_RX_SHADOW_BASE (0x000D_0000) with hif_block_tx
        let mut table_bytes = [0u8; 8];
        table_bytes[0..4].copy_from_slice(&vmm_entry.to_le_bytes());
        table_bytes[4..8].copy_from_slice(&0u32.to_le_bytes());
        sdhci.wilc_write_block(regs::WILC_VMM_TBL_RX_SHADOW_BASE, &table_bytes)?;

        let rb_d0000 = sdhci.bus_wilc_read_reg(regs::WILC_VMM_TBL_RX_SHADOW_BASE).unwrap_or(0);
        log::debug!(
            "wilcd: wrote VMM table to 0xD0000: entry={vmm_entry:#010x} (readback {rb_d0000:#010x})"
        );

        // Step 6: Clear WILC_HOST_VMM_CTL (0x1078) to 0 (wilc_wlan.c line 1023)
        sdhci.bus_wilc_write_reg(regs::WILC_HOST_VMM_CTL, 0x0000_0000)?;

        // Step 7: Interrupt firmware via WILC_INTERRUPT_CORTUS_0 (0x10A8) = 1 (wilc_wlan.c line 1030)
        sdhci.bus_wilc_write_reg(regs::WILC_INTERRUPT_CORTUS_0, 1)?;
        log::debug!("wilcd: signaled firmware via CORTUS_0 (0x10A8 = 1)");

        // Step 8: Poll WILC_INTERRUPT_CORTUS_0 (0x10A8) until 0 (wilc_wlan.c lines 1038-1054)
        let poll_start = Instant::now();
        let poll_timeout = Duration::from_millis(200);
        let mut db_cleared = false;
        let mut entries = 0;
        let mut poll_count = 0;

        while poll_start.elapsed() < poll_timeout {
            poll_count += 1;
            let db_val = sdhci.bus_wilc_read_reg(regs::WILC_INTERRUPT_CORTUS_0).unwrap_or(1);
            if db_val == 0 {
                db_cleared = true;
                let vmm_ctl = sdhci.bus_wilc_read_reg(regs::WILC_HOST_VMM_CTL).unwrap_or(0);
                entries = (vmm_ctl >> 3) & 0x3F;
                log::debug!(
                    "wilcd: CORTUS_0 cleared in {:?} (poll {poll_count}): HOST_VMM_CTL={vmm_ctl:#010x} -> entries={entries}",
                    poll_start.elapsed()
                );
                break;
            }
            thread::sleep(Duration::from_millis(1));
        }

        if !db_cleared {
            let db_val = sdhci.bus_wilc_read_reg(regs::WILC_INTERRUPT_CORTUS_0).unwrap_or(0xDEAD_BEEF);
            let vmm_ctl = sdhci.bus_wilc_read_reg(regs::WILC_HOST_VMM_CTL).unwrap_or(0xDEAD_BEEF);
            log::warn!(
                "wilcd: VMM doorbell not cleared in 200 ms: CORTUS_0(0x10A8)={db_val:#010x}, HOST_VMM_CTL={vmm_ctl:#010x}; attempting send with 1 entry fallback"
            );
            entries = 1;
        }

        if entries == 0 {
            entries = 1;
        }

        log::debug!("wilcd: VMM ready to transmit {vmm_sz} bytes ({entries} chip buffer entries available)");

        // Step 9: Enable VMM TX DMA mode on Function 0 (0xF1 = 0x05)
        sdhci.bus_cmd52_write(0, regs::WILC_SDIO_VMM_TBL_CTRL_REG, regs::WILC3000_ENABLE_TX_VMM)?;

        // Step 10: Transfer packet via CMD53 to Function 1 Port 0 (wilc_wlan.c line 1189)
        let tx_res = crate::bus::fn1_write(sdhci, &txb);

        // (Linux never writes 0xF1 <= 0 after a transfer, so neither do we.)

        tx_res?;
        log::debug!("wilcd: transmitted {vmm_sz} bytes (payload {payload_len} bytes) to Function 1 port 0");

        Ok(())
    })();

    // Always release bus allowing chip to sleep
    let _ = release_bus(sdhci, chip);
    res
}

/// Receive a packet from Function 1 if one is pending.
/// Sourced strictly from v11.3 `wilc_sdio.c:702-760` and `wilc_wlan.c:1349-1410`.
pub fn rx_packet(sdhci: &mut Sdhci, chip: ChipModel) -> Result<Option<Vec<u8>>> {
    acquire_bus(sdhci, chip)?;

    let res = (|| -> Result<Option<Vec<u8>>> {
        // 1. Order of the two status reads. The size register keeps the size of the PREVIOUS packet while
        //    idle, and a poll (unlike Linux, which only looks after the card interrupt fired) can read the
        //    stale size and then see the flag of a NEW, differently sized packet: reading the stale length
        //    leaves the chip's RX DMA out of step (suspected cause of the RX stall during sustained RX).
        //    So the flag (Fn1 0x04) is read FIRST and the size only when the flag is set.
        //    /etc/net/wilc-rxorder = size-first restores the old order (Linux trace order).
        use std::sync::atomic::Ordering::Relaxed;
        let size_first = *SIZE_FIRST.get_or_init(|| {
            std::fs::read_to_string("/etc/net/wilc-rxorder").map(|t| t.trim() == "size-first").unwrap_or(false)
        });
        let read_size = |sdhci: &mut Sdhci| -> Result<u32> {
            let lo = sdhci.bus_cmd52_read(0, regs::WILC_SDIO_DATA_SZ_LO)?;
            let hi = sdhci.bus_cmd52_read(0, regs::WILC_SDIO_DATA_SZ_HI)?;
            Ok((lo as u32) | ((hi as u32) << 8))
        };
        let (mut word_count, irq);
        if size_first {
            word_count = read_size(sdhci)?;
            irq = sdhci.bus_cmd52_read(1, regs::WILC_SDIO_EXT_IRQ_FLAG_REG).unwrap_or(0);
        } else {
            irq = sdhci.bus_cmd52_read(1, regs::WILC_SDIO_EXT_IRQ_FLAG_REG).unwrap_or(0);
            word_count = if (irq & 1) != 0 { read_size(sdhci)? } else { 0 };
        }

        {
            RX_POLLS.fetch_add(1, Relaxed);
            if word_count != 0 || (irq & 1) != 0 {
                RX_LAST_SIZE.store(word_count, Relaxed);
            }
            RX_LAST_FLAG.store(irq as u32, Relaxed);
            if (irq & 1) == 0 {
                if word_count == 0 {
                    RX_IDLE.fetch_add(1, Relaxed);
                } else {
                    RX_FLAG0_SIZE.fetch_add(1, Relaxed);
                }
            }
        }
        // Linux reads only when the size is non-zero AND the DATA_INT flag (Fn1 0x04 bit 0) is set.
        if (irq & 1) == 0 {
            return Ok(None);
        }

        // Retry reading size if interrupt bit is set but size is zero (wilc_wlan.c:1366-1377)
        if word_count == 0 {
            for _ in 0..10 {
                let lo = sdhci.bus_cmd52_read(0, regs::WILC_SDIO_DATA_SZ_LO)?;
                let hi = sdhci.bus_cmd52_read(0, regs::WILC_SDIO_DATA_SZ_HI)?;
                word_count = (lo as u32) | ((hi as u32) << 8);
                if word_count > 0 {
                    break;
                }
                thread::sleep(Duration::from_millis(1));
            }
        }

        if word_count == 0 {
            return Ok(None);
        }

        let byte_count = (word_count & 0x7FFF) * 4;
        if byte_count > 512 {
            static LARGE_NOTES: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
            if LARGE_NOTES.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 40 {
                crate::bus::note(&format!("rx_packet: large packet {byte_count} bytes ({word_count} words), reading"));
            }
        }

        // 3. Enable VMM RX mode: write ENABLE_RX_VMM (0x06) to Function 0 0xF1 (wilc_wlan.c line 1402)
        sdhci.bus_cmd52_write(0, regs::WILC_SDIO_VMM_TBL_CTRL_REG, regs::WILC3000_ENABLE_RX_VMM)?;

        let mut buf = vec![0u8; byte_count as usize];
        let rx_res = crate::bus::fn1_read(sdhci, &mut buf);
        rx_log_push(format!(
            "{:?} words {word_count} bytes {byte_count} flag {irq:#04x} -> {}",
            std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_millis()).unwrap_or(0),
            if rx_res.is_ok() { "ok".to_string() } else { format!("ERR {:?}", rx_res.as_ref().err()) }
        ));



        rx_res?;

        // Guard against a stuck size register re-delivering the same buffer. The WHOLE buffer is
        // compared (config replies of equal size differ only in the sequence id deep inside, so a
        // header-only comparison produced false positives in step 5).
        {
            if let Ok(mut g) = RX_REPEAT.lock() {
                if g.0 == buf {
                    g.1 += 1;
                } else {
                    g.0 = buf.clone();
                    g.1 = 1;
                }
                if g.1 >= 3 {
                    if g.1 == 3 {
                        log::error!(
                            "wilcd: RX: identical {word_count}-word packet read {} times in a row (stale size register?); ignoring it",
                            g.1
                        );
                    }
                    return Ok(None);
                }
            }
        }

        log::debug!(
            "wilcd: received RX packet ({} words / {} bytes, IRQ={irq:#04x})",
            word_count,
            byte_count
        );

        Ok(Some(buf))
    })();

    let _ = release_bus(sdhci, chip);
    res
}

static SIZE_FIRST: std::sync::OnceLock<bool> = std::sync::OnceLock::new();

/// Last 64 actual RX reads (time, words, flag, result) for post-mortem dumps into the notes file.
static RX_LOG: std::sync::Mutex<std::collections::VecDeque<String>> = std::sync::Mutex::new(std::collections::VecDeque::new());

fn rx_log_push(line: String) {
    if let Ok(mut g) = RX_LOG.lock() {
        if g.len() >= 64 {
            g.pop_front();
        }
        g.push_back(line);
    }
}

/// Write the recent RX read history to the notes file (called when the chip stops answering).
pub fn dump_rx_log(why: &str) {
    let lines: Vec<String> = RX_LOG.lock().map(|g| g.iter().cloned().collect()).unwrap_or_default();
    crate::bus::note(&format!("RX read history ({why}): {} entries follow", lines.len()));
    for l in lines {
        crate::bus::note(&format!("  rx: {l}"));
    }
}

/// RX polling statistics for the STATS line.
pub static RX_POLLS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
pub static RX_IDLE: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
/// Polls that saw a non-zero size but a clear DATA_INT flag (the packet is NOT read).
pub static RX_FLAG0_SIZE: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
pub static RX_LAST_SIZE: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
pub static RX_LAST_FLAG: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

/// (whole last RX buffer, repeat count), for the stale-read guard.
static RX_REPEAT: std::sync::Mutex<(Vec<u8>, u32)> = std::sync::Mutex::new((Vec::new(), 0));

/// Diagnostic: (Function 1 interrupt flag byte, pending RX size in words) without reading data.
pub fn rx_status(sdhci: &mut Sdhci, chip: ChipModel) -> (u8, u32) {
    let _ = acquire_bus(sdhci, chip);
    let lo = sdhci.bus_cmd52_read(0, regs::WILC_SDIO_DATA_SZ_LO).unwrap_or(0xff);
    let hi = sdhci.bus_cmd52_read(0, regs::WILC_SDIO_DATA_SZ_HI).unwrap_or(0xff);
    let irq = sdhci.bus_cmd52_read(1, regs::WILC_SDIO_EXT_IRQ_FLAG_REG).unwrap_or(0xff);
    let _ = release_bus(sdhci, chip);
    (irq, (lo as u32) | ((hi as u32) << 8))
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

/// Parse raw Function 1 received buffer into discrete chunks.
/// Sourced strictly from v11.3 `wilc_wlan.c:1240-1300` (`wilc_wlan_handle_rxq`).
pub fn parse_rx_chunks(buf: &[u8]) -> Vec<RxChunk> {
    let mut chunks = Vec::new();
    let mut offset = 0;

    while offset + 4 <= buf.len() {
        let header = u32::from_le_bytes(buf[offset..offset + 4].try_into().unwrap());
        if header == 0 || header == 0xFFFF_FFFF {
            break;
        }

        let is_cfg = ((header >> 31) & 1) != 0;
        let pkt_offset = ((header >> 22) & 0x1FF) as usize;
        let tp_len = ((header >> 11) & 0x7FF) as usize;
        let pkt_len = (header & 0x7FF) as usize;

        if pkt_len == 0 || tp_len == 0 {
            break;
        }

        log::debug!(
            "wilcd: rx chunk @ offset {offset}: header={header:#010x} is_cfg={is_cfg} pkt_offset={pkt_offset} tp_len={tp_len} pkt_len={pkt_len}"
        );

        if offset + tp_len > buf.len() {
            log::warn!(
                "wilcd: chunk header at offset {offset}: tp_len {tp_len} > buf.len {} (pkt_len {pkt_len}, pkt_offset {pkt_offset})",
                buf.len()
            );
        }

        let frame_start = offset + pkt_offset;
        if frame_start >= buf.len() {
            log::warn!("wilcd: frame_start {frame_start} >= buf.len {}", buf.len());
            break;
        }

        if is_cfg {
            // Config frame header per wilc_wlan_cfg.c:480-505 & wilc_wlan.c:1952:
            // byte 0: msg_type ('R', 'I', 'N', 'S')
            // byte 1: msg_id (seq)
            // bytes 2..4: msg_len (u16 little-endian: total config frame length INCLUDING the 4-byte header)
            if frame_start + 4 <= buf.len() {
                let msg_type = buf[frame_start];
                let msg_id = buf[frame_start + 1];
                let msg_len = u16::from_le_bytes([buf[frame_start + 2], buf[frame_start + 3]]) as usize;
                let needed_len = msg_len.max(4);

                // Available bytes in this transfer chunk (or whole buffer if tp_len > buf.len)
                let chunk_limit = if tp_len > pkt_offset && offset + tp_len <= buf.len() {
                    offset + tp_len
                } else {
                    buf.len()
                };
                let avail_len = chunk_limit.saturating_sub(frame_start);

                // Extend pkt_len if msg_len indicates more data was transferred than pkt_len
                // (e.g. multi-packet response where DMA header reports initial fragment pkt_len)
                let actual_len = if needed_len > pkt_len && avail_len > pkt_len {
                    let ext = needed_len.min(avail_len);
                    log::debug!(
                        "wilcd: rx cfg chunk extended: pkt_len={pkt_len} -> {ext} (needed_len={needed_len}, avail={avail_len})"
                    );
                    ext
                } else {
                    pkt_len.min(avail_len)
                };

                let frame_end = frame_start + actual_len;
                let frame = &buf[frame_start..frame_end];

                // HARD PRIVACY: Log at most first 8 bytes of config frame (may contain SSIDs/keys further in)
                let sample_len = frame.len().min(8);
                log::debug!(
                    "wilcd: rx cfg chunk: type={msg_type:#04x} ('{}'), id={msg_id}, msg_len={msg_len}, actual_len={actual_len}, first {sample_len} bytes: {:02x?}",
                    msg_type as char,
                    &frame[..sample_len]
                );

                if needed_len > actual_len {
                    log::debug!(
                        "wilcd: rx cfg chunk: needs {needed_len} bytes, received {actual_len} bytes in chunk (continuation needed: {} bytes remaining)",
                        needed_len - actual_len
                    );
                }

                chunks.push(RxChunk {
                    is_cfg: true,
                    msg_type,
                    msg_id,
                    payload: frame.to_vec(),
                });
            } else {
                log::warn!("wilcd: insufficient bytes for config frame header at {frame_start}");
            }
        } else {
            // Data packet: Ethernet frame begins at offset + pkt_offset per wilc_wlan.c:1276 & linux_wlan.c:2262
            let frame_end = (frame_start + pkt_len).min(buf.len());
            let frame = &buf[frame_start..frame_end];
            let sample_len = frame.len().min(8);
            log::debug!(
                "wilcd: rx data chunk: actual_len={}, first {sample_len} bytes: {:02x?}",
                frame.len(),
                &frame[..sample_len]
            );
            chunks.push(RxChunk {
                is_cfg: false,
                msg_type: 0,
                msg_id: 0,
                payload: frame.to_vec(),
            });
        }

        if tp_len == 0 {
            break;
        }
        offset += tp_len;
    }

    chunks
}

/// Wait up to `timeout` for the firmware's asynchronous MAC status indication (WID_STATUS).
///
/// IRQ variant decision (sourced from v11.3 Makefile):
///   `CONFIG_WILC3000_HW_OOB_INTR` only adds `-DWILC_SDIO_IRQ_GPIO` when set (default n).
///   Ultra96-V2 DT node `mmc@ff170000` has no child node and no `irq-gpio` property.
///   Therefore: **in-band SDIO IRQ** is the correct variant.
///
/// Per-poll diagnostic: reads Fn0 0xF2 (sz_lo), Fn0 0xF3 (sz_hi), and Fn1 0x04 (IRQ flags).
///   - Fn0 0xF2/0xF3 = DMA word count (in-band `sdio_read_size`, wilc_sdio.c:702-725)
///   - Fn1 0x04 = IRQ flag register (in-band `sdio_read_int`, wilc_sdio.c:750-760):
///       bit0=DATA_INT, bit2=INT_1, bit3=INT_2, bit4=INT_3, bit5=INT_4, bit6=INT_5
///
/// Sourced strictly from Atmel v11.3:
///   - `linux_wlan.c:921-956` (`linux_wlan_start_firmware`)
///   - `linux_wlan.c:569-587` (`linux_wlan_mac_indicate`)
///   - `wilc_wlan_cfg.c:355-370` (`wilc_wlan_parse_info_frame`)
pub fn wait_mac_ready(sdhci: &mut Sdhci, chip: ChipModel, timeout: Duration) -> Result<u8> {
    log::info!(
        "wilcd: waiting for firmware MAC status indication (up to {:?})...",
        timeout
    );
    log::info!(
        "wilcd: IRQ variant decision: in-band SDIO IRQ (reference Makefile default: CONFIG_WILC3000_HW_OOB_INTR=n; Ultra96 DT mmc@ff170000 has no irq-gpio)"
    );
    let start = Instant::now();
    let mut poll_count = 0;

    while start.elapsed() < timeout {
        poll_count += 1;

        // Bracket register access with chip_wakeup / chip_allow_sleep
        acquire_bus(sdhci, chip)?;

        // Diagnostic registers per v11.3 reference:
        let r1400 = sdhci.bus_wilc_read_reg(regs::WILC_GLB_RESET_0).unwrap_or(0xFFFF_FFFF);
        let r14a0 = sdhci.bus_wilc_read_reg(regs::WILC_GP_REG_1).unwrap_or(0xFFFF_FFFF);
        let r1428 = sdhci.bus_wilc_read_reg(regs::WILC_MISC).unwrap_or(0xFFFF_FFFF);
        let r149c = sdhci.bus_wilc_read_reg(regs::WILC_GP_REG_0).unwrap_or(0xFFFF_FFFF);
        let r207ac = sdhci.bus_wilc_read_reg(regs::WILC_BOOTROM_STS).unwrap_or(0xFFFF_FFFF);
        let r10a8 = sdhci.bus_wilc_read_reg(regs::WILC_INTERRUPT_CORTUS_0).unwrap_or(0xFFFF_FFFF);
        let r1118 = sdhci.bus_wilc_read_reg(regs::WILC_CORTUS_RESET_MUX).unwrap_or(0xFFFF_FFFF);

        // Read in-band IRQ status: Function 1 0x04 (wilc_sdio.c non-GPIO sdio_read_int)
        let fn1_irq = sdhci.bus_cmd52_read(1, regs::WILC_SDIO_EXT_IRQ_FLAG_REG).unwrap_or(0xFF);
        // Read out-of-band GPIO-variant IRQ status: Function 0 0xFE (wilc_sdio.c GPIO sdio_read_int)
        let fn0_fe = sdhci.bus_cmd52_read(0, regs::WILC3000_SDIO_IRQ_REG).unwrap_or(0xFF);
        // Read DMA word count: Function 0 0xF2 (sz_lo), 0xF3 (sz_hi)
        let sz_lo = sdhci.bus_cmd52_read(0, regs::WILC_SDIO_DATA_SZ_LO).unwrap_or(0xFF);
        let sz_hi = sdhci.bus_cmd52_read(0, regs::WILC_SDIO_DATA_SZ_HI).unwrap_or(0xFF);
        let word_count = (sz_lo as u32) | ((sz_hi as u32) << 8);

        // Memory sample to see if CPU has executed and modified code/data RAM
        let c0 = sdhci.bus_wilc_read_reg(0x60000).unwrap_or(0);
        let d0 = sdhci.bus_wilc_read_reg(0x30068).unwrap_or(0);

        log::info!(
            "wilcd: poll #{poll_count} ({:?}): 0x1400={r1400:#010x} 0x14A0={r14a0:#010x} 0x1428={r1428:#010x} 0x149C={r149c:#010x} 0x207AC={r207ac:#010x} 0x10A8={r10a8:#010x} 0x1118={r1118:#010x} | Fn1:0x04={fn1_irq:#04x} Fn0:0xFE={fn0_fe:#04x} sz={sz_lo:#04x}/{sz_hi:#04x}({word_count}) | mem: [0x60000]={c0:#010x} [0x30068]={d0:#010x}",
            start.elapsed()
        );

        let rx_buf_opt = if (fn1_irq & 1) != 0 && word_count > 0 {
            let byte_count = (word_count & 0x7FFF) * 4;
            // Enable VMM RX mode: write ENABLE_RX_VMM (0x06) to Function 0 0xF1 (wilc_wlan.c line 1402)
            sdhci.bus_cmd52_write(0, regs::WILC_SDIO_VMM_TBL_CTRL_REG, regs::WILC3000_ENABLE_RX_VMM)?;
            let mut buf = vec![0u8; byte_count as usize];
            let rx_res = crate::bus::fn1_read(sdhci, &mut buf);

            match rx_res {
                Ok(()) => Some(buf),
                Err(e) => {
                    log::warn!("wilcd: CMD53 read error: {e}");
                    None
                }
            }
        } else {
            None
        };

        release_bus(sdhci, chip)?;

        if let Some(rx_buf) = rx_buf_opt {
            let chunks = parse_rx_chunks(&rx_buf);
            for chunk in chunks {
                if chunk.msg_type == MSG_TYPE_STATUS_INFO {
                    if chunk.payload.len() >= 8 {
                        let wid_id = u16::from_le_bytes([chunk.payload[4], chunk.payload[5]]);
                        let status_len = chunk.payload[6];
                        let status_val = chunk.payload[7];
                        if wid_id == wid::WID_STATUS {
                            log::info!(
                                "wilcd: firmware MAC status indication received in {:?} (poll {poll_count}): WID_STATUS={status_val} (0=READY, len={status_len})",
                                start.elapsed()
                            );
                            return Ok(status_val);
                        } else {
                            log::info!(
                                "wilcd: received info message with WID {wid_id:#06x}, len {status_len}: {status_val:#04x}"
                            );
                        }
                    }
                } else {
                    log::info!(
                        "wilcd: received non-status packet during startup wait: msg_type={:#04x} ('{}'), msg_id={}, len={}",
                        chunk.msg_type,
                        chunk.msg_type as char,
                        chunk.msg_id,
                        chunk.payload.len()
                    );
                }
            }
        }
        thread::sleep(Duration::from_millis(50));
    }

    log::error!("wilcd: firmware MAC status indication timed out after {timeout:?} ({poll_count} polls)");
    Err(Error::new(ETIMEDOUT))
}

/// Perform a clean chip deinit on failure/exit to avoid wedging the card across reboots.
///
/// Without this, the chip is left in 4-bit SDIO + PMU sleep mode; subsequent Linux boots
/// (which send 1-bit CMD0/CMD5) fail with `mmc1: error -110 whilst initialising SDIO card`.
///
/// Sourced strictly from Atmel v11.3:
///   - `wilc_wlan.c:1850-1856` (`wilc_wlan_stop`): write reference reset bitmask to `WILC_GLB_RESET_0`,
///     then halt CPU via clearing bit 10
///   - `wilc_sdio.c:485-502` (`sdio_deinit`): CCCR 0x06 write 0x08 (RES = SDIO card reset)
pub fn deinit_chip(sdhci: &mut Sdhci, chip: ChipModel) {
    log::info!("wilcd: deinit_chip: halting CPU and resetting SDIO card to avoid wedge");

    // 1. Wake chip so we can write registers (acquire_bus)
    let _ = acquire_bus(sdhci, chip);

    // 2. Reference driver hardware reset sequence on WILC_GLB_RESET_0 (wilc_wlan_stop lines 1850-1856):
    //    Reset the chip while maintaining bus state before clearing CPU reset bit.
    let reset_bits = (1 << 0) | (1 << 2) | (1 << 3) | (1 << 8) | (1 << 9) |
                     (1 << 20) | (1 << 26) | (1 << 29) | (1 << 30) | (1 << 31);
    let _ = sdhci.bus_wilc_write_reg(regs::WILC_GLB_RESET_0, reset_bits);
    let _ = sdhci.bus_wilc_write_reg(regs::WILC_GLB_RESET_0, !(1 << 10));
    let rb = sdhci.bus_wilc_read_reg(regs::WILC_GLB_RESET_0).unwrap_or(0);
    log::info!("wilcd: deinit_chip: hardware reset & CPU halted: 0x1400 = {rb:#010x}");

    // 3. Clear 0xF0 and 0xF1 to fully disarm wakeup BEFORE card reset
    let _ = sdhci.bus_cmd52_write(0, regs::WILC_SDIO_WAKEUP_REG, 0x00);
    let _ = sdhci.bus_cmd52_write(0, regs::WILC_SDIO_VMM_TBL_CTRL_REG, 0x00);
    log::info!("wilcd: deinit_chip: cleared 0xF0 and 0xF1 wakeup registers");

    // 4. Release bus allowing sleep
    let _ = release_bus(sdhci, chip);

    // 5. SDIO card soft reset via CCCR 0x06 bit 3 (RES) LAST — sdio_deinit (wilc_sdio.c:485-502)
    //    This resets bus width to 1-bit, disables functions, restores card to power-on state.
    //    The card may not reply to this write; result is ignored per reference.
    //    After this write, the card is unselected and in 1-bit state so no further CMD52 writes succeed.
    let _ = sdhci.bus_cmd52_write(0, 0x06, 0x08);
    log::info!("wilcd: deinit_chip: SDIO card reset via CCCR 0x06 = 0x08 (RES)");

    log::info!("wilcd: deinit_chip: done; card is now in 1-bit power-on state");
}

/// Transmit a standard 802.3 Ethernet data packet via the Atmel VMM protocol.
/// Sourced strictly from v11.3 `wilc_wlan.c:1114-1152` (`wilc_wlan_handle_txq`).
pub fn vmm_tx_data_packet(
    sdhci: &mut Sdhci,
    chip: ChipModel,
    buf: &[u8],
    bssid: &[u8; 6],
) -> Result<()> {
    if buf.is_empty() {
        return Ok(());
    }

    acquire_bus(sdhci, chip)?;

    let res = (|| -> Result<()> {
        let payload_len = buf.len() as u32;
        let buffer_offset = regs::ETH_ETHERNET_HDR_OFFSET; // 34 bytes
        let vmm_sz = ((buffer_offset as u32 + payload_len + 3) & !3) as usize;
        let is_cfg: u32 = 0;
        let header: u32 = (is_cfg << 31) | (payload_len << 15) | ((vmm_sz as u32) & 0x7FF);

        let mut txb = vec![0u8; vmm_sz];
        txb[0..4].copy_from_slice(&header.to_le_bytes());
        // Priority / WMM queue number (v11.3 wilc_wlan.c:37: AC_VO_Q=0, AC_VI_Q=1, AC_BE_Q=2, AC_BK_Q=3):
        // best effort. (Earlier steps sent 0 = voice queue.)
        txb[4..8].copy_from_slice(&2u32.to_le_bytes());
        // Target BSSID at offset 8..14
        txb[8..14].copy_from_slice(bssid);
        // Ethernet frame at offset 34
        txb[buffer_offset..buffer_offset + buf.len()].copy_from_slice(buf);

        // Wait for WILC_HOST_TX_CTRL bit 0 == 0
        let tx_ctrl_start = Instant::now();
        let mut tx_ctrl_ready = false;
        while tx_ctrl_start.elapsed() < Duration::from_millis(50) {
            let tx_ctrl = sdhci.bus_wilc_read_reg(regs::WILC_HOST_TX_CTRL).unwrap_or(0xFFFF_FFFF);
            if (tx_ctrl & 0x1) == 0 {
                tx_ctrl_ready = true;
                break;
            }
            thread::sleep(Duration::from_millis(1));
        }

        if !tx_ctrl_ready {
            log::warn!("wilcd: WILC_HOST_TX_CTRL bit 0 still set before data TX");
        }

        let vmm_entry = (vmm_sz as u32 / 4) & 0x3FF;
        sdhci.bus_wilc_write_reg(regs::WILC_VMM_TBL_RX_SHADOW_BASE, vmm_entry)?;
        sdhci.bus_wilc_write_reg(regs::WILC_HOST_VMM_CTL, 0)?;
        sdhci.bus_wilc_write_reg(regs::WILC_INTERRUPT_CORTUS_0, 1)?;

        let cortus_start = Instant::now();
        let mut cortus_cleared = false;
        while cortus_start.elapsed() < Duration::from_millis(50) {
            let val = sdhci.bus_wilc_read_reg(regs::WILC_INTERRUPT_CORTUS_0).unwrap_or(1);
            if val == 0 {
                cortus_cleared = true;
                break;
            }
            thread::sleep(Duration::from_millis(1));
        }

        if !cortus_cleared {
            log::error!("wilcd: CORTUS_0 not cleared by firmware during data TX");
            return Err(Error::new(ETIMEDOUT));
        }

        let host_vmm = sdhci.bus_wilc_read_reg(regs::WILC_HOST_VMM_CTL)?;
        let entries = (host_vmm >> 3) & 0x1F;
        if entries == 0 {
            log::warn!("wilcd: data TX: HOST_VMM_CTL reports 0 entries");
            return Err(Error::new(EBUSY));
        }

        sdhci.bus_cmd52_write(0, regs::WILC_SDIO_VMM_TBL_CTRL_REG, regs::WILC3000_ENABLE_TX_VMM)?;
        let tx_res = crate::bus::fn1_write(sdhci, &txb);
        tx_res?;

        Ok(())
    })();

    let _ = release_bus(sdhci, chip);
    res
}

/// Send a configuration command frame and wait for matching response WIDs (preserving all WIDs in order).
pub fn send_cmd_wait_resp_list(
    sdhci: &mut Sdhci,
    chip: ChipModel,
    cmd_bytes: &[u8],
    expected_seq: u8,
    timeout: Duration,
) -> Result<Vec<(u16, Vec<u8>)>> {
    vmm_tx_packet(sdhci, chip, cmd_bytes)?;

    let start = Instant::now();
    let mut last_log = Instant::now();
    let mut poll_count: u32 = 0;
    let mut accumulated_payload: Vec<u8> = Vec::new();
    let mut expected_total_len: usize = 0;

    while start.elapsed() < timeout {
        poll_count += 1;
        if let Some(rx_buf) = rx_packet(sdhci, chip)? {
            let chunks = parse_rx_chunks(&rx_buf);
            for chunk in chunks {
                if chunk.msg_type == MSG_TYPE_CONFIG_REPLY && chunk.msg_id == expected_seq {
                    if chunk.payload.len() >= 4 {
                        let msg_len = u16::from_le_bytes([chunk.payload[2], chunk.payload[3]]) as usize;
                        let needed_total = msg_len.max(4);
                        if expected_total_len == 0 {
                            expected_total_len = needed_total;
                            accumulated_payload = chunk.payload.clone();
                        } else {
                            // Continuation chunk: append WID data
                            accumulated_payload.extend_from_slice(&chunk.payload[4..]);
                        }

                        log::info!(
                            "wilcd: received config reply for seq {expected_seq} in {:?} ({} polls): accumulated {}/{} bytes",
                            start.elapsed(),
                            poll_count,
                            accumulated_payload.len(),
                            expected_total_len
                        );

                        if accumulated_payload.len() >= expected_total_len {
                            // HARD PRIVACY: Never log config replies that could contain keys/passphrases (e.g. seq 8)
                            // Log at most first 8 bytes of reply payload
                            if expected_seq != 8 {
                                let sample_len = accumulated_payload[4..].len().min(8);
                                log::info!(
                                    "wilcd: reply seq {expected_seq} payload ({} bytes): first {sample_len} bytes: {:02x?}",
                                    accumulated_payload[4..].len(),
                                    &accumulated_payload[4..4 + sample_len]
                                );
                            }
                            return wid::parse_response_wids_list(&accumulated_payload[4..]);
                        }
                    } else {
                        return Err(Error::new(EBADMSG));
                    }
                } else {
                    log::debug!(
                        "wilcd: received non-matching packet while waiting for seq {expected_seq}: is_cfg={}, msg_type={:#04x} ('{}'), msg_id={}, len={} (stashed)",
                        chunk.is_cfg,
                        chunk.msg_type,
                        chunk.msg_type as char,
                        chunk.msg_id,
                        chunk.payload.len()
                    );
                    stash_chunk(chunk);
                }
            }
        }

        // If we have some accumulated payload and waited 100ms without new chunks, return what we have
        if !accumulated_payload.is_empty() && start.elapsed() > Duration::from_millis(100) && accumulated_payload.len() >= 4 {
            log::info!(
                "wilcd: completing seq {expected_seq} with {}/{} bytes accumulated",
                accumulated_payload.len(),
                expected_total_len
            );
            if expected_seq != 8 {
                let sample_len = accumulated_payload[4..].len().min(8);
                log::info!(
                    "wilcd: reply seq {expected_seq} payload ({} bytes): first {sample_len} bytes: {:02x?}",
                    accumulated_payload[4..].len(),
                    &accumulated_payload[4..4 + sample_len]
                );
            }
            return wid::parse_response_wids_list(&accumulated_payload[4..]);
        }

        if last_log.elapsed() >= Duration::from_millis(500) {
            last_log = Instant::now();
            log::debug!(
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

/// Send a configuration command frame and wait for matching response WIDs.
pub fn send_cmd_wait_resp(
    sdhci: &mut Sdhci,
    chip: ChipModel,
    cmd_bytes: &[u8],
    expected_seq: u8,
    timeout: Duration,
) -> Result<BTreeMap<u16, Vec<u8>>> {
    let list = send_cmd_wait_resp_list(sdhci, chip, cmd_bytes, expected_seq, timeout)?;
    let mut map = BTreeMap::new();
    for (wid, val) in list {
        map.insert(wid, val);
    }
    Ok(map)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_parse_rx_chunks_status_info() {
        let is_cfg: u32 = 1;
        let pkt_offset: u32 = 4;
        let tp_len: u32 = 24;
        let pkt_len: u32 = 12;
        let header = (is_cfg << 31) | (pkt_offset << 22) | (tp_len << 11) | pkt_len;

        let mut buf = vec![0u8; tp_len as usize];
        buf[0..4].copy_from_slice(&header.to_le_bytes());

        // At buf[offset + pkt_offset] = buf[4..16]:
        buf[4] = b'I';
        buf[5] = 0;
        buf[6..8].copy_from_slice(&8u16.to_le_bytes());
        buf[8..10].copy_from_slice(&wid::WID_STATUS.to_le_bytes());
        buf[10] = 1;
        buf[11] = 0; // READY

        let chunks = parse_rx_chunks(&buf);
        assert_eq!(chunks.len(), 1);
        assert!(chunks[0].is_cfg);
        assert_eq!(chunks[0].msg_type, b'I');
        assert_eq!(chunks[0].payload.len(), 12);
        assert_eq!(chunks[0].payload[0], b'I');
        let wid_id = u16::from_le_bytes([chunks[0].payload[4], chunks[0].payload[5]]);
        assert_eq!(wid_id, wid::WID_STATUS);
        assert_eq!(chunks[0].payload[7], 0);
    }

    #[test]
    fn test_parse_rx_chunks_config_reply() {
        let is_cfg: u32 = 1;
        let pkt_offset: u32 = 4;
        let tp_len: u32 = 32;
        let pkt_len: u32 = 16;
        let header = (is_cfg << 31) | (pkt_offset << 22) | (tp_len << 11) | pkt_len;

        let mut buf = vec![0u8; tp_len as usize];
        buf[0..4].copy_from_slice(&header.to_le_bytes());

        // At buf[4..20]:
        buf[4] = b'R';
        buf[5] = 1; // seq 1
        buf[6..8].copy_from_slice(&12u16.to_le_bytes());
        buf[8..10].copy_from_slice(&wid::WID_FIRMWARE_VERSION.to_le_bytes());
        buf[10..12].copy_from_slice(&4u16.to_le_bytes());
        buf[12..16].copy_from_slice(b"11.3");

        let chunks = parse_rx_chunks(&buf);
        assert_eq!(chunks.len(), 1);
        assert!(chunks[0].is_cfg);
        assert_eq!(chunks[0].msg_type, b'R');
        assert_eq!(chunks[0].msg_id, 1);

        let wids = wid::parse_response_wids(&chunks[0].payload[4..]).expect("parse wids");
        assert_eq!(wids.get(&wid::WID_FIRMWARE_VERSION), Some(&b"11.3".to_vec()));
    }

    #[test]
    fn test_parse_rx_chunks_extended_len() {
        // Test site-survey response where DMA header reports pkt_len = 8,
        // but msg_len = 52 (total frame length) and total transferred chunk tp_len = 56 bytes.
        let is_cfg: u32 = 1;
        let pkt_offset: u32 = 4;
        let tp_len: u32 = 56;
        let pkt_len: u32 = 8; // Firmware reported short pkt_len
        let header = (is_cfg << 31) | (pkt_offset << 22) | (tp_len << 11) | pkt_len;

        let mut buf = vec![0u8; tp_len as usize];
        buf[0..4].copy_from_slice(&header.to_le_bytes());

        // At buf[4..56]:
        buf[4] = b'R';
        buf[5] = 10; // seq 10
        buf[6..8].copy_from_slice(&52u16.to_le_bytes()); // total msg_len = 52
        // Fill WID data at buf[8..56]
        buf[8..10].copy_from_slice(&wid::WID_NETWORK_INFO.to_le_bytes());
        buf[10..12].copy_from_slice(&44u16.to_le_bytes());
        buf[12] = 0xce; // RSSI: -50 dBm
        buf[13..56].fill(0xaa); // 43 bytes beacon body

        let chunks = parse_rx_chunks(&buf);
        assert_eq!(chunks.len(), 1);
        assert!(chunks[0].is_cfg);
        assert_eq!(chunks[0].msg_type, b'R');
        assert_eq!(chunks[0].msg_id, 10);
        // Verify pkt_len was extended from 8 to 52 per msg_len
        assert_eq!(chunks[0].payload.len(), 52);
    }
}
