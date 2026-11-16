//! Register definitions for Microchip WILC1000 and WILC3000 SDIO chips.
//!
//! Sources: Microchip WILC hardware documentation and Harmony 3 reference.

// Internal AHB registers (accessed via CSA 0x10C..0x10E + CMD53 to 0x10F)
pub const WILC3000_CHIP_ID_REG: u32 = 0x003B_0000;
pub const WILC1000_CHIP_ID_REG: u32 = 0x0000_1000;

pub const WILC_GLB_RESET_0: u32 = 0x0000_1400;
pub const GLB_RESET_0_CPU_RESET: u32 = 1 << 10;

pub const WILC_VMM_CORE_CFG: u32 = 0x0015_0014;
pub const VMM_CORE_CFG_SDIO: u32 = 1 << 3;

// SDIO Function 0 Vendor-Unique registers (accessed directly via CMD52 on Function 0)
pub const WILC_SDIO_WAKEUP_REG: u32 = 0xF0;
pub const WILC_SDIO_WAKEUP_BIT: u8 = 1 << 0;

pub const WILC3000_CLK_STATUS_REG: u32 = 0xF0;
pub const WILC3000_CLK_STATUS_BIT: u8 = 1 << 4;

pub const WILC1000_CLK_STATUS_REG: u32 = 0xF1;
pub const WILC1000_CLK_STATUS_BIT: u8 = 1 << 0;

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
}
