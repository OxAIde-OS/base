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

    // Write VMM table (entry 0 + terminating entry 0) to shared AHB memory (0x000D_0000)
    sdhci.wilc_write_reg(regs::WILC_AHB_SHARE_MEM_BASE, vmm_entry)?;
    sdhci.wilc_write_reg(regs::WILC_AHB_SHARE_MEM_BASE + 4, 0)?;

    // Note: Do NOT assert Function 0 VMM table control (e.g. 0xF1) before the handshake.
    // In Harmony 3 / Microchip reference, 0xF1 is only asserted immediately before CMD53 write.
    let vmm_ctrl_reg = chip.vmm_tbl_ctrl_reg();
    let tx_vmm_val = chip.enable_tx_vmm_val();

    // 3. Initiate handshake with firmware
    let mut entries = 0;
    let timeout = Duration::from_millis(500);
    let start = Instant::now();

    if chip.is_wilc3000() {
        let max_retries = 10;
        let mut attempt = 0;

        while attempt < max_retries {
            attempt += 1;

            // Strategy variation across retry attempts:
            // Attempt 1: write 0 to HOST_VMM_CTL (reference WILC3000 flow)
            // Attempt 2: write 0x02 to HOST_VMM_CTL (standard VMM trigger code)
            // Attempt 3: write vmm_entry to HOST_VMM_CTL
            // Attempt 4: write words to HOST_VMM_CTL
            // Attempt 5: write 0 to HOST_VMM_CTL + write words to WILC_VMM_TBL0_SIZE (0x15000C)
            // Attempt 6: write 0x02 to HOST_VMM_CTL + write vmm_entry to WILC_VMM_TBL0_SIZE (0x15000C)
            // Attempt 7: write 0x01 to HOST_VMM_CTL
            // Attempt 8+: write 0 to HOST_VMM_CTL with extended delay
            let ctl_val = match attempt {
                1 => 0x0000_0000,
                2 => 0x0000_0002,
                3 => vmm_entry,
                4 => words,
                5 => {
                    let _ = sdhci.wilc_write_reg(regs::WILC_VMM_TBL0_SIZE, words);
                    0x0000_0000
                }
                6 => {
                    let _ = sdhci.wilc_write_reg(regs::WILC_VMM_TBL0_SIZE, vmm_entry);
                    0x0000_0002
                }
                7 => 0x0000_0001,
                _ => 0x0000_0000,
            };

            sdhci.wilc_write_reg(regs::WILC_HOST_VMM_CTL, ctl_val)?;

            // DIAGNOSTIC SNAPSHOT BEFORE DOORBELL (Attempt 1 only, at warn level)
            if attempt == 1 {
                let rb_d0000 = sdhci.wilc_read_reg(regs::WILC_AHB_SHARE_MEM_BASE).unwrap_or(0xDEAD_BEEF);
                let rb_d0004 = sdhci.wilc_read_reg(regs::WILC_AHB_SHARE_MEM_BASE + 4).unwrap_or(0xDEAD_BEEF);
                let f0 = sdhci.cmd52_read(0, regs::WILC_SDIO_WAKEUP_REG).unwrap_or(0xFF);
                let f1 = sdhci.cmd52_read(0, regs::WILC3000_SDIO_VMM_TBL_CTRL_REG).unwrap_or(0xFF);
                let f2 = sdhci.cmd52_read(0, regs::WILC_SDIO_DATA_SZ_LO).unwrap_or(0xFF);
                let f3 = sdhci.cmd52_read(0, regs::WILC_SDIO_DATA_SZ_HI).unwrap_or(0xFF);
                let fn1_04 = sdhci.cmd52_read(1, 0x04).unwrap_or(0xFF);
                let fn1_fe = sdhci.cmd52_read(1, regs::WILC3000_SDIO_IRQ_REG).unwrap_or(0xFF);
                let r_1050 = sdhci.wilc_read_reg(0x1050).unwrap_or(0xDEAD_BEEF);
                let r_1054 = sdhci.wilc_read_reg(0x1054).unwrap_or(0xDEAD_BEEF);
                let r_1058 = sdhci.wilc_read_reg(0x1058).unwrap_or(0xDEAD_BEEF);
                let r_105c = sdhci.wilc_read_reg(0x105C).unwrap_or(0xDEAD_BEEF);
                let r_1060 = sdhci.wilc_read_reg(0x1060).unwrap_or(0xDEAD_BEEF);
                let r_106c = sdhci.wilc_read_reg(regs::WILC_HOST_TX_CTRL).unwrap_or(0xDEAD_BEEF);
                let r_1070 = sdhci.wilc_read_reg(regs::WILC_HOST_RX_CTRL_0).unwrap_or(0xDEAD_BEEF);
                let r_1074 = sdhci.wilc_read_reg(regs::WILC_HOST_RX_CTRL_1).unwrap_or(0xDEAD_BEEF);
                let r_1078 = sdhci.wilc_read_reg(regs::WILC_HOST_VMM_CTL).unwrap_or(0xDEAD_BEEF);
                let r_1080 = sdhci.wilc_read_reg(regs::WILC_HOST_RX_CTRL).unwrap_or(0xDEAD_BEEF);
                let r_10a8 = sdhci.wilc_read_reg(regs::WILC_INTERRUPT_CORTUS_0).unwrap_or(0xDEAD_BEEF);
                let r_10c0 = sdhci.wilc_read_reg(regs::WILC3000_HOST_WAKEUP_NOTIFY).unwrap_or(0xDEAD_BEEF);
                let r_1400 = sdhci.wilc_read_reg(regs::WILC_GLB_RESET_0).unwrap_or(0xDEAD_BEEF);
                let r_14a0 = sdhci.wilc_read_reg(regs::WILC_GP_REG_1).unwrap_or(0xDEAD_BEEF);
                let r_150000 = sdhci.wilc_read_reg(regs::WILC_VMM_CORE_CTL).unwrap_or(0xDEAD_BEEF);
                let r_150004 = sdhci.wilc_read_reg(regs::WILC_VMM_TBL_CTL).unwrap_or(0xDEAD_BEEF);
                let r_15000c = sdhci.wilc_read_reg(regs::WILC_VMM_TBL0_SIZE).unwrap_or(0xDEAD_BEEF);
                let r_150014 = sdhci.wilc_read_reg(regs::WILC_VMM_CORE_CFG).unwrap_or(0xDEAD_BEEF);
                let r_150044 = sdhci.wilc_read_reg(regs::WILC_VMM_TBL_STATUS).unwrap_or(0xDEAD_BEEF);

                log::warn!(
                    "wilcd: DIAG PRE-DOORBELL: wrote 0xD0000={vmm_entry:#010x}, 1078={ctl_val:#010x}; readback 0xD0000={rb_d0000:#010x}, 0xD0004={rb_d0004:#010x}; Fn0: F0={f0:#04x}, F1={f1:#04x}, F2={f2:#04x}, F3={f3:#04x}; Fn1: 04={fn1_04:#04x}, FE={fn1_fe:#04x}; TBL_RANGE: 1050={r_1050:#010x}, 1054={r_1054:#010x}, 1058={r_1058:#010x}, 105C={r_105c:#010x}, 1060={r_1060:#010x}; PERIPH: 106C={r_106c:#010x}, 1070={r_1070:#010x}, 1074={r_1074:#010x}, 1078={r_1078:#010x}, 1080={r_1080:#010x}, 10A8={r_10a8:#010x}, 10C0={r_10c0:#010x}; MISC: 1400={r_1400:#010x}, 14A0={r_14a0:#010x}; VMM: 150000={r_150000:#010x}, 150004={r_150004:#010x}, 15000C={r_15000c:#010x}, 150014={r_150014:#010x}, 150044={r_150044:#010x}"
                );
            }

            // Ring Cortus processor doorbell to trigger VMM processing
            sdhci.wilc_write_reg(regs::WILC_INTERRUPT_CORTUS_0, 1)?;

            // Poll WILC_INTERRUPT_CORTUS_0 until firmware clears it back to 0
            let mut cleared = false;
            let mut poll_count = 0;
            let db_start = Instant::now();
            while db_start.elapsed() < timeout {
                poll_count += 1;
                let cortus = sdhci
                    .wilc_read_reg(regs::WILC_INTERRUPT_CORTUS_0)
                    .unwrap_or(0xFFFF_FFFF);
                if cortus == 0 {
                    cleared = true;
                    break;
                }
                thread::sleep(Duration::from_millis(1));
            }

            if !cleared {
                log::warn!("wilcd: VMM doorbell timeout on attempt {attempt}/10");
                return Err(Error::new(ETIMEDOUT));
            }

            // Poll HOST_VMM_CTL for response
            let mut vmm_valid = false;
            let mut vmm_reg = 0;
            let vmm_poll_start = Instant::now();
            while vmm_poll_start.elapsed() < Duration::from_millis(50) {
                vmm_reg = sdhci.wilc_read_reg(regs::WILC_HOST_VMM_CTL)?;
                if (vmm_reg >> 2) & 1 != 0 || ((vmm_reg >> 3) & 0x3F) > 0 {
                    vmm_valid = (vmm_reg >> 2) & 1 != 0;
                    break;
                }
                thread::sleep(Duration::from_millis(1));
            }

            entries = (vmm_reg >> 3) & 0x3F;

            // DIAGNOSTIC SNAPSHOT POST-DOORBELL (Attempt 1 only, at warn level)
            if attempt == 1 {
                let post_d0000 = sdhci.wilc_read_reg(regs::WILC_AHB_SHARE_MEM_BASE).unwrap_or(0xDEAD_BEEF);
                let post_d0004 = sdhci.wilc_read_reg(regs::WILC_AHB_SHARE_MEM_BASE + 4).unwrap_or(0xDEAD_BEEF);
                let post_1050 = sdhci.wilc_read_reg(0x1050).unwrap_or(0xDEAD_BEEF);
                let post_1054 = sdhci.wilc_read_reg(0x1054).unwrap_or(0xDEAD_BEEF);
                let post_1058 = sdhci.wilc_read_reg(0x1058).unwrap_or(0xDEAD_BEEF);
                let post_105c = sdhci.wilc_read_reg(0x105C).unwrap_or(0xDEAD_BEEF);
                let post_1060 = sdhci.wilc_read_reg(0x1060).unwrap_or(0xDEAD_BEEF);
                let post_106c = sdhci.wilc_read_reg(regs::WILC_HOST_TX_CTRL).unwrap_or(0xDEAD_BEEF);
                let post_1070 = sdhci.wilc_read_reg(regs::WILC_HOST_RX_CTRL_0).unwrap_or(0xDEAD_BEEF);
                let post_1074 = sdhci.wilc_read_reg(regs::WILC_HOST_RX_CTRL_1).unwrap_or(0xDEAD_BEEF);
                let post_1080 = sdhci.wilc_read_reg(regs::WILC_HOST_RX_CTRL).unwrap_or(0xDEAD_BEEF);
                let post_150000 = sdhci.wilc_read_reg(regs::WILC_VMM_CORE_CTL).unwrap_or(0xDEAD_BEEF);
                let post_150004 = sdhci.wilc_read_reg(regs::WILC_VMM_TBL_CTL).unwrap_or(0xDEAD_BEEF);
                let post_15000c = sdhci.wilc_read_reg(regs::WILC_VMM_TBL0_SIZE).unwrap_or(0xDEAD_BEEF);
                let post_150044 = sdhci.wilc_read_reg(regs::WILC_VMM_TBL_STATUS).unwrap_or(0xDEAD_BEEF);
                let post_f0 = sdhci.cmd52_read(0, regs::WILC_SDIO_WAKEUP_REG).unwrap_or(0xFF);
                let post_f1 = sdhci.cmd52_read(0, regs::WILC3000_SDIO_VMM_TBL_CTRL_REG).unwrap_or(0xFF);
                let post_fn1_fe = sdhci.cmd52_read(1, regs::WILC3000_SDIO_IRQ_REG).unwrap_or(0xFF);
                let post_fn1_04 = sdhci.cmd52_read(1, 0x04).unwrap_or(0xFF);

                log::warn!(
                    "wilcd: DIAG POST-DOORBELL (polls={poll_count}): 1078(HOST_VMM_CTL)={vmm_reg:#010x} (valid={vmm_valid}, entries={entries}); TBL_RANGE: 1050={post_1050:#010x}, 1054={post_1054:#010x}, 1058={post_1058:#010x}, 105C={post_105c:#010x}, 1060={post_1060:#010x}; 106C={post_106c:#010x}, 1070={post_1070:#010x}, 1074={post_1074:#010x}, 1080={post_1080:#010x}; 0xD0000={post_d0000:#010x}, 0xD0004={post_d0004:#010x}; Fn0: F0={post_f0:#04x}, F1={post_f1:#04x}; Fn1: 04={post_fn1_04:#04x}, FE={post_fn1_fe:#04x}; VMM: 150000={post_150000:#010x}, 150004={post_150004:#010x}, 15000C={post_15000c:#010x}, 150044={post_150044:#010x}"
                );
            }

            log::info!(
                "wilcd: VMM handshake attempt {attempt}/{max_retries}: ctl_val={ctl_val:#010x}, CORTUS_0 cleared (polls={poll_count}), HOST_VMM_CTL={vmm_reg:#010x} (valid={vmm_valid}, entries={entries})"
            );

            // Also check alternate locations for granted entries if HOST_VMM_CTL is 0:
            if entries == 0 {
                // Check if shared memory 0xD0000 was written back by firmware with granted entries:
                let sm_vmm = sdhci.wilc_read_reg(regs::WILC_AHB_SHARE_MEM_BASE).unwrap_or(0);
                if sm_vmm != vmm_entry && sm_vmm != 0 {
                    let alt_entries = (sm_vmm >> 3) & 0x3F;
                    if alt_entries > 0 {
                        log::info!("wilcd: detected granted entries in shared memory 0xD0000: {alt_entries} (val={sm_vmm:#010x})");
                        entries = alt_entries;
                    }
                }
                if entries == 0 {
                    let r1050 = sdhci.wilc_read_reg(0x1050).unwrap_or(0);
                    let e1050 = (r1050 >> 3) & 0x3F;
                    if e1050 > 0 && ((r1050 >> 2) & 1 != 0) {
                        log::info!("wilcd: detected granted entries in 0x1050: {e1050} (val={r1050:#010x})");
                        entries = e1050;
                    }
                }
                if entries == 0 {
                    let r150044 = sdhci.wilc_read_reg(regs::WILC_VMM_TBL_STATUS).unwrap_or(0);
                    let e150044 = (r150044 >> 3) & 0x3F;
                    if e150044 > 0 {
                        log::info!("wilcd: detected granted entries in VMM_TBL_STATUS 0x150044: {e150044} (val={r150044:#010x})");
                        entries = e150044;
                    }
                }
            }

            if entries > 0 {
                break;
            }

            // Reset bit 0 in WILC_HOST_TX_CTRL (0x106C) and delay before retry
            let tx_ctrl = sdhci.wilc_read_reg(regs::WILC_HOST_TX_CTRL).unwrap_or(0);
            let _ = sdhci.wilc_write_reg(regs::WILC_HOST_TX_CTRL, tx_ctrl & !1);
            thread::sleep(Duration::from_millis(20));
        }

        if entries == 0 {
            log::error!(
                "wilcd: VMM transmission failed: 0 buffer entries available after {max_retries} attempts"
            );
            return Err(Error::new(syscall::EBUSY));
        }
    } else {
        // WILC1000 Handshake Sequence:
        let pre_vmm = sdhci.wilc_read_reg(regs::WILC_HOST_VMM_CTL).unwrap_or(0xDEAD_BEEF);
        sdhci.wilc_write_reg(regs::WILC_HOST_VMM_CTL, 0x02)?;

        let mut ready = false;
        let mut poll_count = 0;
        let mut last_vmm = 0;
        while start.elapsed() < timeout {
            poll_count += 1;
            last_vmm = match sdhci.wilc_read_reg(regs::WILC_HOST_VMM_CTL) {
                Ok(v) => v,
                Err(e) => {
                    log::warn!("wilcd: reading HOST_VMM_CTL failed: {e}");
                    0
                }
            };
            if (last_vmm >> 2) & 0x1 != 0 {
                entries = (last_vmm >> 3) & 0x3F;
                ready = true;
                break;
            }
            thread::sleep(Duration::from_millis(1));
        }

        if !ready {
            let f0 = sdhci.cmd52_read(0, regs::WILC_SDIO_WAKEUP_REG).unwrap_or(0);
            log::warn!(
                "wilcd: VMM transmission handshake timed out on HOST_VMM_CTL after {:?} (polls={poll_count}, HOST_VMM_CTL: {pre_vmm:#010x} -> {last_vmm:#010x}, 0xF0={f0:#04x})",
                start.elapsed()
            );
            return Err(Error::new(ETIMEDOUT));
        }

        if entries == 0 {
            log::warn!("wilcd: VMM transmission returned 0 available entries");
            return Err(Error::new(syscall::EBUSY));
        }
    }

    // 5. Ensure SDIO Function 0 VMM table control register is set before CMD53 write
    sdhci.cmd52_write(0, vmm_ctrl_reg, tx_vmm_val)?;

    // 6. Transfer packet chunk to Function 1 address 0
    sdhci.cmd53_write(1, 0, true, &txb)?;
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

    // Check pending DMA packet size on Function 0 registers 0xF2 and 0xF3
    let sz_lo = sdhci.cmd52_read(0, regs::WILC_SDIO_DATA_SZ_LO)? as usize;
    let sz_hi = (sdhci.cmd52_read(0, regs::WILC_SDIO_DATA_SZ_HI)? & 0x7F) as usize;
    let word_count = sz_lo | (sz_hi << 8);

    if irq == 0 && word_count == 0 {
        return Ok(None);
    }

    if word_count == 0 {
        // Clear interrupt flag if set without data
        if irq != 0 {
            let _ = clear_irq_flags(sdhci, chip, irq);
        }
        let _ = sdhci.cmd52_read(0, regs::WILC_SDIO_DATA_SZ_LO);
        let _ = sdhci.cmd52_read(0, regs::WILC_SDIO_DATA_SZ_HI);
        return Ok(None);
    }

    let byte_count = word_count * 4;
    log::debug!("wilcd: reading RX packet: {word_count} words ({byte_count} bytes), IRQ={irq:#04x}");

    // Configure SDIO Function 0 VMM table control register before CMD53 read
    let vmm_ctrl_reg = chip.vmm_tbl_ctrl_reg();
    let rx_vmm_val = chip.enable_rx_vmm_val();
    sdhci.cmd52_write(0, vmm_ctrl_reg, rx_vmm_val)?;

    let mut buf = vec![0u8; byte_count];
    sdhci.cmd53_read(1, 0, true, &mut buf)?;

    // Acknowledge interrupt flags after reading packet
    if irq != 0 {
        let _ = clear_irq_flags(sdhci, chip, irq);
    }

    Ok(Some(buf))
}

/// Drain any pending packets from the chip's receive queue.
pub fn drain_rx(sdhci: &mut Sdhci, chip: ChipModel) -> usize {
    let mut count = 0;
    while let Ok(Some(_)) = rx_packet(sdhci, chip) {
        count += 1;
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
    while start.elapsed() < timeout {
        if let Some(rx_buf) = rx_packet(sdhci, chip)? {
            let chunks = parse_rx_chunks(&rx_buf);
            for chunk in chunks {
                if chunk.msg_type == MSG_TYPE_CONFIG_REPLY && chunk.msg_id == expected_seq {
                    if chunk.payload.len() >= 4 {
                        return wid::parse_response_wids(&chunk.payload[4..]);
                    } else {
                        return Err(Error::new(EBADMSG));
                    }
                }
            }
        }
        thread::sleep(Duration::from_millis(5));
    }

    log::error!("wilcd: command sequence {expected_seq} response timed out after {timeout:?}");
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
