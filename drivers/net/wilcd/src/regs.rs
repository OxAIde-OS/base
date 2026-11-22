//! Register definitions for Microchip WILC1000 and WILC3000 SDIO chips.
//!
//! Sources: Microchip WILC hardware documentation and Harmony 3 / ASF reference
//! under Microchip Software License Agreement (SLA).

// Internal AHB registers (accessed via CSA 0x10C..0x10E + CMD53 to 0x10F)
pub const WILC3000_CHIP_ID_REG: u32 = 0x003B_0000;
pub const WILC1000_CHIP_ID_REG: u32 = 0x0000_1000;

pub const WILC_GLB_RESET_0: u32 = 0x0000_1400;
pub const GLB_RESET_0_CPU_RESET: u32 = 1 << 10;

// Cortus Processor Boot & Reset Multiplexer Registers
// Sources: Microchip Harmony 3 wireless_wifi / ASF under Microchip SLA (wlan.h / wilc_wlan.c)
pub const WILC_CORTUS_RESET_MUX_SEL: u32 = 0x0000_1118;
pub const WILC_CORTUS_RESET_MUX_SEL_BIT: u32 = 1 << 0;

pub const WILC_CORTUS_BOOT_REGISTER: u32 = 0x000C_0000;
pub const WILC3000_CORTUS_BOOT_REGISTER_2: u32 = 0x004F_0000;
pub const WILC_CORTUS_BOOT_FROM_IRAM: u32 = 0x71;

pub const WILC3000_BOOTROM_STATUS: u32 = 0x0002_07AC;
pub const WILC_GP_REG_0: u32 = 0x0000_149C;

// ATWILC3000 Bluetooth Cortus Subsystem & Reset Registers
// Source: Microchip DS70005353C Section 10.1.2 Table 10-2 (Steps 10, 11, 14)
pub const WILC3000_BT_RESET_MUX_SEL: u32 = 0x003B_0090;
pub const WILC3000_BT_RESET_MUX_SEL_BIT: u32 = 1 << 0;

pub const WILC3000_BT_RESET_REG: u32 = 0x003B_0400;
pub const WILC3000_BT_RESET_BIT: u32 = 1 << 2;

#[allow(dead_code)]
pub const WILC_PIN_MUX_0: u32 = 0x0000_1408;

pub const WILC_MISC: u32 = 0x0000_1428;
pub const WILC_MISC_PWR_SEQ_DIS: u32 = 1 << 8;

pub const WILC_GP_REG_1: u32 = 0x0000_14A0;
#[allow(dead_code)]
pub const WILC_HAVE_SDIO_IRQ_GPIO: u32 = 1 << 0;
pub const WILC_HAVE_SLEEP_CLK_SRC_RTC: u32 = 1 << 2;

#[allow(dead_code)]
pub const WILC_INTR_REG_BASE: u32 = 0x0000_1A00;
pub const WILC_INTR_ENABLE: u32 = 0x0000_1A00;
#[allow(dead_code)]
pub const WILC_INTR2_ENABLE: u32 = 0x0000_1A04;
#[allow(dead_code)]
pub const WILC_INTR_POLARITY: u32 = 0x0000_1A10;
#[allow(dead_code)]
pub const WILC_INTR_TYPE: u32 = 0x0000_1A20;
#[allow(dead_code)]
pub const WILC_INTR_CLEAR: u32 = 0x0000_1A30;
#[allow(dead_code)]
pub const WILC_INTR_STATUS: u32 = 0x0000_1A40;

pub const WILC_VMM_CORE_CFG: u32 = 0x0015_0014;
pub const VMM_CORE_CFG_SDIO: u32 = 1 << 3;

// VMM Core registers (base 0x0015_0000)
// Source: Microchip Harmony 3 wireless_wifi (wlan.h line `#define WILC_VMM_BASE 0x150000`)
pub const WILC_VMM_CORE_CTL: u32 = 0x0015_0000;
#[allow(dead_code)]
pub const WILC_VMM_TBL_CTL: u32 = 0x0015_0004;
#[allow(dead_code)]
pub const WILC_VMM_TBL_ENTRY: u32 = 0x0015_0008;
#[allow(dead_code)]
pub const WILC_VMM_TBL0_SIZE: u32 = 0x0015_000C;
#[allow(dead_code)]
pub const WILC_VMM_TO_HOST_SIZE: u32 = 0x0015_0010;
#[allow(dead_code)]
pub const WILC_VMM_TBL_ACTIVE: u32 = 0x0015_0040;
pub const WILC_VMM_TBL_STATUS: u32 = 0x0015_0044;

// Transmit and Receive VMM Table Base Addresses
// Source: Microchip Harmony 3 wireless_wifi (wlan.h `#define WILC_VMM_TX_TBL_BASE 0x150400`)
pub const WILC_VMM_TX_TBL_BASE: u32 = 0x0015_0400;
#[allow(dead_code)]
pub const WILC_VMM_RX_TBL_BASE: u32 = 0x0015_0500;

// AHB Shared Memory Base for VMM Table / RX Shadow Table
// Source: Microchip Harmony 3 wireless_wifi (wlan.h `#define WILC_AHB_SHARE_MEM_BASE 0xd0000`,
// `#define WILC_VMM_TBL_RX_SHADOW_BASE WILC_AHB_SHARE_MEM_BASE`)
pub const WILC_AHB_SHARE_MEM_BASE: u32 = 0x000D_0000;

// Host VMM Control, TX Control, RX Control (internal AHB peripheral registers accessed via CSA)
// Source: Microchip Harmony 3 wireless_wifi (wlan.h line `#define WILC_HOST_VMM_CTL (WILC_PERIPH_REG_BASE + 0x78)`)
pub const WILC_HOST_TX_CTRL: u32 = 0x0000_106C;
#[allow(dead_code)]
pub const WILC_HOST_RX_CTRL_0: u32 = 0x0000_1070;
#[allow(dead_code)]
pub const WILC_HOST_RX_CTRL_1: u32 = 0x0000_1074;
pub const WILC_HOST_VMM_CTL: u32 = 0x0000_1078;
pub const WILC_HOST_RX_CTRL: u32 = 0x0000_1080;
#[allow(dead_code)]
pub const WILC_HOST_RX_EXTRA_SIZE: u32 = 0x0000_1084;

// NMI State Register & Magic Boot Initialization State
// Source: Microchip ATWILC1000/ATWILC3000 Baremetal Software Design Guide (DS70005353C) Section 10.1 & Table 10-2
pub const WILC_NMI_STATE_REG: u32 = 0x0000_108C;
pub const WILC_M2M_FINISH_INIT_STATE: u32 = 0x0253_2636;

// Cortus Processor Interrupt registers (Legacy/Diagnostic).
// AUDIT NOTE FOR REV8: Un-sourced in the VMM transmission path. The Harmony 3 / ASF
// driver NEVER writes to or polls 0x10A8 / 0x10B8 during VMM buffer negotiation.
// Firmware does not clear these registers; polling them caused 500 ms timeouts in rev2-rev7.
#[allow(dead_code)]
pub const WILC1000_INTERRUPT_CORTUS_0: u32 = 0x0000_10A8;
#[allow(dead_code)]
pub const WILC3000_INTERRUPT_CORTUS_0: u32 = 0x0000_10B8;
#[allow(dead_code)]
pub const WILC_INTERRUPT_CORTUS_0: u32 = 0x0000_10A8;

/// Configuration packet header offset in transmission buffers (Ethernet + IP + UDP framing offset).
pub const ETH_CONFIG_PKT_HDR_OFFSET: usize = 76;

// Host Wakeup / Sleep Notification registers (internal AHB peripheral registers accessed via CSA)
// Source: Microchip ATWILC3000 Hardware Architecture & Power Management routines
pub const WILC3000_HOST_WAKEUP_NOTIFY: u32 = 0x0000_10C0;
pub const WILC3000_HOST_SLEEP_NOTIFY: u32 = 0x0000_10BC;
pub const WILC1000_HOST_WAKEUP_NOTIFY: u32 = 0x0000_10B0;
pub const WILC1000_HOST_SLEEP_NOTIFY: u32 = 0x0000_10AC;

// SDIO Function 0 Vendor-Unique registers (accessed directly via CMD52 on Function 0)
pub const WILC_SDIO_WAKEUP_REG: u32 = 0xF0;
pub const WILC_SDIO_WAKEUP_BIT: u8 = 1 << 0;

pub const WILC3000_CLK_STATUS_REG: u32 = 0xF0;
pub const WILC3000_CLK_STATUS_BIT: u8 = 1 << 4;

pub const WILC1000_CLK_STATUS_REG: u32 = 0xF1;
pub const WILC1000_CLK_STATUS_BIT: u8 = 1 << 0;

// SDIO Function 0 VMM Table Control Registers
pub const WILC3000_SDIO_VMM_TBL_CTRL_REG: u32 = 0xF1;
pub const WILC3000_ENABLE_TX_VMM: u8 = (1 << 0) | (1 << 2); // SEL_VMM_TBL0 | EN_VMM = 0x05
pub const WILC3000_ENABLE_RX_VMM: u8 = (1 << 1) | (1 << 2); // SEL_VMM_TBL1 | EN_VMM = 0x06

pub const WILC1000_SDIO_VMM_TBL_CTRL_REG: u32 = 0xF8;
pub const WILC1000_ENABLE_TX_VMM: u8 = (1 << 5) | (1 << 7); // SEL_VMM_TBL0 | EN_VMM = 0xA0
pub const WILC1000_ENABLE_RX_VMM: u8 = (1 << 6) | (1 << 7); // SEL_VMM_TBL1 | EN_VMM = 0xC0

pub const WILC_SDIO_DATA_SZ_LO: u32 = 0xF2;
pub const WILC_SDIO_DATA_SZ_HI: u32 = 0xF3;

// SDIO Function 1 Interrupt & Status registers (accessed directly via CMD52 on Function 1)
pub const WILC3000_SDIO_IRQ_REG: u32 = 0xFE;
pub const WILC1000_SDIO_IRQ_REG: u32 = 0xF7;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChipModel {
    Wilc1000(u32),
    Wilc3000(u32),
}

#[allow(dead_code)]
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
        match self {
            ChipModel::Wilc1000(_) => WILC1000_INTERRUPT_CORTUS_0,
            ChipModel::Wilc3000(_) => WILC3000_INTERRUPT_CORTUS_0,
        }
    }

    pub fn interrupt_cortus_0_reg(self) -> u32 {
        self.doorbell_reg()
    }

    pub fn host_wakeup_notify_reg(self) -> u32 {
        match self {
            ChipModel::Wilc1000(_) => WILC1000_HOST_WAKEUP_NOTIFY,
            ChipModel::Wilc3000(_) => WILC3000_HOST_WAKEUP_NOTIFY,
        }
    }

    pub fn host_sleep_notify_reg(self) -> u32 {
        match self {
            ChipModel::Wilc1000(_) => WILC1000_HOST_SLEEP_NOTIFY,
            ChipModel::Wilc3000(_) => WILC3000_HOST_SLEEP_NOTIFY,
        }
    }

    pub fn vmm_tbl_ctrl_reg(self) -> u32 {
        match self {
            ChipModel::Wilc1000(_) => WILC1000_SDIO_VMM_TBL_CTRL_REG,
            ChipModel::Wilc3000(_) => WILC3000_SDIO_VMM_TBL_CTRL_REG,
        }
    }

    pub fn enable_tx_vmm_val(self) -> u8 {
        match self {
            ChipModel::Wilc1000(_) => WILC1000_ENABLE_TX_VMM,
            ChipModel::Wilc3000(_) => WILC3000_ENABLE_TX_VMM,
        }
    }

    pub fn enable_rx_vmm_val(self) -> u8 {
        match self {
            ChipModel::Wilc1000(_) => WILC1000_ENABLE_RX_VMM,
            ChipModel::Wilc3000(_) => WILC3000_ENABLE_RX_VMM,
        }
    }
}
