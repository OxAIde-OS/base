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

//! Register definitions for Atmel/Microchip WILC1000 and WILC3000 SDIO chips.
//!
//! Sourced from Atmel WILC3000 Linux driver release v11.3 (wilc_wlan.h, wilc_sdio.c).

#![allow(dead_code)]

// Internal AHB registers (accessed via Function 0 CSA window 0x10C..0x10E + 0x10F)
pub const WILC3000_CHIP_ID_REG: u32 = 0x003B_0000;
pub const WILC1000_CHIP_ID_REG: u32 = 0x0000_1000;

pub const WILC_PERIPH_REG_BASE: u32 = 0x0000_1000;
pub const WILC_GLB_RESET_0: u32 = WILC_PERIPH_REG_BASE + 0x400; // 0x1400
pub const GLB_RESET_0_CPU_RESET: u32 = 1 << 10;

pub const WILC_PIN_MUX_0: u32 = WILC_PERIPH_REG_BASE + 0x408; // 0x1408
pub const WILC_MISC: u32 = WILC_PERIPH_REG_BASE + 0x428;      // 0x1428
pub const WILC_MISC_PWR_SEQ_DIS: u32 = 1 << 8;

pub const WILC_GP_REG_0: u32 = 0x0000_149C;
pub const WILC_GP_REG_1: u32 = 0x0000_14A0;
// v11.3 default build defines only WILC_HAVE_USE_PMU (wilc_wlan.h line 140)
pub const WILC_HAVE_USE_PMU: u32 = 1 << 1; // 0x02

// Cortus Reset and Boot Control registers (wilc_wlan.c lines 2083-2134: init_chip)
pub const WILC_CORTUS_RESET_MUX: u32 = 0x0000_1118; // Cortus reset register control (bit 0)
pub const WILC3000_BT_BOOT_ROM: u32 = 0x003B_0090;  // BT boot ROM avoid / reset control (bit 0)
pub const WILC_BOOTROM_STS: u32 = 0x0002_07AC;      // Bootrom status
pub const WILC_WIFI_BOOT_VEC: u32 = 0x000C_0000;    // Wi-Fi Cortus reset vector / trap
pub const WILC_BT_BOOT_VEC: u32 = 0x004F_0000;      // BT Cortus reset vector / trap
pub const WILC_CORTUS_TRAP_INST: u32 = 0x71;        // Branch instruction trap (0x71)

// Host TX / RX / VMM Control registers
pub const WILC_HOST_TX_CTRL: u32 = WILC_PERIPH_REG_BASE + 0x6C; // 0x106C
pub const WILC_HOST_RX_CTRL_0: u32 = WILC_PERIPH_REG_BASE + 0x70; // 0x1070
pub const WILC_HOST_RX_CTRL_1: u32 = WILC_PERIPH_REG_BASE + 0x74; // 0x1074
pub const WILC_HOST_VMM_CTL: u32 = WILC_PERIPH_REG_BASE + 0x78;   // 0x1078
pub const WILC_HOST_RX_CTRL: u32 = WILC_PERIPH_REG_BASE + 0x80;   // 0x1080
pub const WILC_HOST_RX_EXTRA_SIZE: u32 = WILC_PERIPH_REG_BASE + 0x84; // 0x1084
pub const WILC_HOST_TX_CTRL_1: u32 = WILC_PERIPH_REG_BASE + 0x88; // 0x1088

// Cortus Processor Interrupt Doorbell Register (wilc_wlan.h line 84)
// SOURCED FACT: Both WILC1000 and WILC3000 use 0x10A8.
// Note: 0x10B8 is chip_sleep_manually (manual sleep interrupt host_interrupt_4) - NEVER write it!
pub const WILC_INTERRUPT_CORTUS_0: u32 = WILC_PERIPH_REG_BASE + 0xA8; // 0x10A8

// Host Sleep / Wakeup Notification registers (wilc_wlan.c lines 728, 734)
pub const WILC_HOST_SLEEP_NOTIFY: u32 = WILC_PERIPH_REG_BASE + 0xBC;  // 0x10BC
pub const WILC_HOST_WAKEUP_NOTIFY: u32 = WILC_PERIPH_REG_BASE + 0xC0; // 0x10C0

// VMM Core registers (wilc_wlan.h lines 96-104)
pub const WILC_VMM_BASE: u32 = 0x0015_0000;
pub const WILC_VMM_CORE_CTL: u32 = WILC_VMM_BASE;          // 0x150000
pub const WILC_VMM_TBL_CTL: u32 = WILC_VMM_BASE + 0x04;    // 0x150004
pub const WILC_VMM_TBL_ENTRY: u32 = WILC_VMM_BASE + 0x08;  // 0x150008
pub const WILC_VMM_TBL0_SIZE: u32 = WILC_VMM_BASE + 0x0C;  // 0x15000C
pub const WILC_VMM_TO_HOST_SIZE: u32 = WILC_VMM_BASE + 0x10; // 0x150010
pub const WILC_VMM_CORE_CFG: u32 = WILC_VMM_BASE + 0x14;   // 0x150014
pub const VMM_CORE_CFG_SDIO: u32 = 1 << 3; // 0x08
pub const WILC_VMM_TBL_ACTIVE: u32 = WILC_VMM_BASE + 0x40; // 0x150040
pub const WILC_VMM_TBL_STATUS: u32 = WILC_VMM_BASE + 0x44; // 0x150044

// Transmit and Receive VMM Table Base Addresses (wilc_wlan.h lines 94-95, 120)
pub const WILC_VMM_TX_TBL_BASE: u32 = 0x0015_0400;
pub const WILC_VMM_RX_TBL_BASE: u32 = 0x0015_0500;
pub const WILC_AHB_SHARE_MEM_BASE: u32 = 0x000D_0000;
pub const WILC_VMM_TBL_RX_SHADOW_BASE: u32 = WILC_AHB_SHARE_MEM_BASE; // 0x000D_0000

// Configuration packet header offset in transmission buffers (Ethernet + IP + UDP framing offset)
pub const ETH_CONFIG_PKT_HDR_OFFSET: usize = 76;
// Ethernet packet header offset for normal data frames (wilc_wlan.h:43-47)
pub const ETH_ETHERNET_HDR_OFFSET: usize = 34;

// SDIO Function 0 Vendor-Unique registers (accessed directly via CMD52 on Function 0)
pub const WILC_SDIO_WAKEUP_REG: u32 = 0xF0;
pub const WILC_SDIO_WAKEUP_BIT: u8 = 1 << 0;

pub const WILC3000_CLK_STATUS_REG: u32 = 0xF0;
pub const WILC3000_CLK_STATUS_BIT: u8 = 1 << 4;

pub const WILC1000_CLK_STATUS_REG: u32 = 0xF1;
pub const WILC1000_CLK_STATUS_BIT: u8 = 1 << 0;

// SDIO Function 0 VMM Table Control Register (wilc_sdio.c lines 820-827, 930-938)
pub const WILC_SDIO_VMM_TBL_CTRL_REG: u32 = 0xF1;
pub const WILC3000_ENABLE_TX_VMM: u8 = (1 << 0) | (1 << 2); // SEL_VMM_TBL0 | EN_VMM = 0x05
pub const WILC3000_ENABLE_RX_VMM: u8 = (1 << 1) | (1 << 2); // SEL_VMM_TBL1 | EN_VMM = 0x06

pub const WILC_SDIO_DATA_SZ_LO: u32 = 0xF2;
pub const WILC_SDIO_DATA_SZ_HI: u32 = 0xF3;

// SDIO Function 1 Interrupt & Status registers
pub const WILC_SDIO_EXT_IRQ_FLAG_REG: u32 = 0x04; // Function 1 register 0x04 (in-band IRQ flags)
pub const WILC3000_SDIO_IRQ_REG: u32 = 0xFE;
pub const WILC1000_SDIO_IRQ_REG: u32 = 0xF7;

// Firmware MAC Status Indication constants (wilc_wlan_if.h lines 41-43)
pub const WILC_MAC_STATUS_INIT: i32 = -1;
pub const WILC_MAC_STATUS_READY: u8 = 0;
pub const WILC_MAC_STATUS_CONNECT: u8 = 1;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChipModel {
    Wilc1000(u32),
    Wilc3000(u32),
}

impl ChipModel {
    pub fn from_id(id: u32) -> Option<Self> {
        if (id & 0xFFFF_0000) == 0x0030_0000 {
            Some(ChipModel::Wilc3000(id))
        } else if (id & 0xFFF0_0000) == 0x0010_0000 {
            Some(ChipModel::Wilc1000(id))
        } else {
            None
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            ChipModel::Wilc1000(_) => "ATWILC1000",
            ChipModel::Wilc3000(_) => "ATWILC3000",
        }
    }

    pub fn raw_id(self) -> u32 {
        match self {
            ChipModel::Wilc1000(id) | ChipModel::Wilc3000(id) => id,
        }
    }

    pub fn chip_id(self) -> u32 {
        self.raw_id()
    }

    pub fn is_wilc1000(self) -> bool {
        matches!(self, ChipModel::Wilc1000(_))
    }

    pub fn is_wilc3000(self) -> bool {
        matches!(self, ChipModel::Wilc3000(_))
    }

    pub fn irq_reg(self) -> u32 {
        match self {
            ChipModel::Wilc1000(_) => WILC1000_SDIO_IRQ_REG,
            ChipModel::Wilc3000(_) => WILC3000_SDIO_IRQ_REG,
        }
    }

    pub fn irq_mask(self) -> u8 {
        match self {
            ChipModel::Wilc1000(_) => 0x1F,
            ChipModel::Wilc3000(_) => 0x0F,
        }
    }

    pub fn doorbell_reg(self) -> u32 {
        WILC_INTERRUPT_CORTUS_0 // 0x0000_10A8 for both chips
    }

    pub fn interrupt_cortus_0_reg(self) -> u32 {
        WILC_INTERRUPT_CORTUS_0 // 0x0000_10A8 for both chips
    }

    pub fn host_wakeup_notify_reg(self) -> u32 {
        WILC_HOST_WAKEUP_NOTIFY // 0x0000_10C0
    }

    pub fn host_sleep_notify_reg(self) -> u32 {
        WILC_HOST_SLEEP_NOTIFY // 0x0000_10BC
    }

    pub fn vmm_tbl_ctrl_reg(self) -> u32 {
        WILC_SDIO_VMM_TBL_CTRL_REG // 0xF1
    }

    pub fn enable_tx_vmm_val(self) -> u8 {
        WILC3000_ENABLE_TX_VMM // 0x05
    }

    pub fn enable_rx_vmm_val(self) -> u8 {
        WILC3000_ENABLE_RX_VMM // 0x06
    }
}
