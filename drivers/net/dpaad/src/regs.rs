#![allow(dead_code)]
//! DPAA1 (BMan, QMan, FMan v3, mEMAC) hardware constants, descriptor layouts,
//! and big-endian conversion helpers.
//!
//! Hardware programming model derived from BSD-3-Clause DPDK DPAA PMD and
//! FreeBSD/Linux dual BSD-3-Clause DPAA sources.

// ---------------------------------------------------------------------------
// QMan CCSR registers (0x0188_0000, size 0x10000)
// ---------------------------------------------------------------------------
pub const QM_CCSR_REV3_QCSP_LIO_CFG_0: usize = 0x1000;
pub const QM_CCSR_REV3_QCSP_IO_CFG_0: usize = 0x1004;
pub const QM_CCSR_DCP_CFG_0: usize = 0x0300;
pub const QM_CCSR_DCP_CFG_1: usize = 0x0310;
pub const QM_CCSR_PFDR_FP_LWIT: usize = 0x0410;
pub const QM_CCSR_PFDR_CFG: usize = 0x0414;
pub const QM_CCSR_SFDR_CFG: usize = 0x0500;
pub const QM_CCSR_WQ_CS_CFG_BASE: usize = 0x0600;
pub const QM_CCSR_MCR: usize = 0x0b00;
pub const QM_CCSR_MCP_0: usize = 0x0b04;
pub const QM_CCSR_MCP_1: usize = 0x0b08;
pub const QM_CCSR_HID_CFG: usize = 0x0bf0;
pub const QM_CCSR_IP_REV_1: usize = 0x0bf8;
pub const QM_CCSR_FQD_BARE: usize = 0x0c00;
pub const QM_CCSR_FQD_BAR: usize = 0x0c04;
pub const QM_CCSR_FQD_AR: usize = 0x0c10;
pub const QM_CCSR_PFDR_BARE: usize = 0x0c20;
pub const QM_CCSR_PFDR_BAR: usize = 0x0c24;
pub const QM_CCSR_PFDR_AR: usize = 0x0c30;
pub const QM_CCSR_CI_SCHED_CFG: usize = 0x0d00;
pub const QM_CCSR_ERR_ISR: usize = 0x0e00;
pub const QM_CCSR_ERR_IER: usize = 0x0e04;

pub const QM_MEM_AR_EN: u32 = 1 << 31;
pub const QM_MCR_INIT_PFDR: u32 = 0x0100_0000;
pub const QM_EIRQ_PEBI: u32 = 0x0080_0000;
pub const QM_CI_SCHED_CFG_VAL: u32 = (1 << 31) | (4 << 24) | (3 << 8) | (2 << 4) | 2;
pub const QM_DCP_CFG_ED_REV3: u32 = 0x1000;

// ---------------------------------------------------------------------------
// BMan CCSR registers (0x0189_0000, size 0x10000)
// ---------------------------------------------------------------------------
pub const BM_CCSR_IP_REV_1: usize = 0x0bf8;
pub const BM_CCSR_FBPR_BARE: usize = 0x0c00;
pub const BM_CCSR_FBPR_BAR: usize = 0x0c04;
pub const BM_CCSR_FBPR_AR: usize = 0x0c10;
pub const BM_CCSR_ERR_ISR: usize = 0x0e00;
pub const BM_CCSR_ERR_IER: usize = 0x0e04;

// ---------------------------------------------------------------------------
// QMan SW portal offsets (CENA 0x5_0000_0000, CINH 0x5_0400_0000)
// ---------------------------------------------------------------------------
pub const QM_CL_EQCR: usize = 0x0000;
pub const QM_CL_DQRR: usize = 0x1000;
pub const QM_CL_MR: usize = 0x2000;
pub const QM_CL_EQCR_CI_CENA: usize = 0x3040;
pub const QM_CL_CR: usize = 0x3800;
pub const QM_CL_RR0: usize = 0x3900;

pub const QM_REG_EQCR_PI_CINH: usize = 0x3000;
pub const QM_REG_EQCR_CI_CINH: usize = 0x3040;
pub const QM_REG_EQCR_ITR: usize = 0x3080;
pub const QM_REG_DQRR_PI_CINH: usize = 0x3100;
pub const QM_REG_DQRR_CI_CINH: usize = 0x3140;
pub const QM_REG_DQRR_ITR: usize = 0x3180;
pub const QM_REG_DQRR_DCAP: usize = 0x31c0;
pub const QM_REG_DQRR_SDQCR: usize = 0x3200;
pub const QM_REG_DQRR_VDQCR: usize = 0x3240;
pub const QM_REG_DQRR_PDQCR: usize = 0x3280;
pub const QM_REG_MR_PI_CINH: usize = 0x3300;
pub const QM_REG_MR_CI_CINH: usize = 0x3340;
pub const QM_REG_MR_ITR: usize = 0x3380;
pub const QM_REG_CFG: usize = 0x3500;
pub const QM_REG_ISR: usize = 0x3600;
pub const QM_REG_IER: usize = 0x3640; // n=1 << 6 on ARM64
pub const QM_REG_ISDR: usize = 0x3680; // n=2 << 6 on ARM64
pub const QM_REG_IIR: usize = 0x36c0; // n=3 << 6 on ARM64
pub const QM_REG_ITPR: usize = 0x3740;

pub const QM_PIRQ_CCSCI: u32 = 0x0020_0000;
pub const QM_PIRQ_CSCI: u32 = 0x0010_0000;
pub const QM_PIRQ_EQCI: u32 = 0x0008_0000;
pub const QM_PIRQ_EQRI: u32 = 0x0004_0000;
pub const QM_PIRQ_DQRI: u32 = 0x0002_0000;
pub const QM_PIRQ_MRI: u32 = 0x0001_0000;
pub const QM_PIRQ_DQAVAIL: u32 = 0x0000_ffff;

pub const QM_EQCR_SIZE: usize = 8;
pub const QM_DQRR_SIZE: usize = 16;
pub const QM_MR_SIZE: usize = 8;

pub const QM_EQCR_VERB_VBIT: u8 = 0x80;
pub const QM_EQCR_VERB_CMD_ENQUEUE: u8 = 0x01;

pub const QM_DQRR_VERB_VBIT: u8 = 0x80;
pub const QM_DQRR_STAT_FD_VALID: u8 = 0x10;

pub const QM_MR_VERB_VBIT: u8 = 0x80;

pub const QM_MCC_VERB_VBIT: u8 = 0x80;
pub const QM_MCC_VERB_INITFQ_SCHED: u8 = 0x41;
pub const QM_MCC_VERB_QUERYFQ_NP: u8 = 0x45;
pub const QM_MCR_RESULT_OK: u8 = 0xf0;

pub const QM_INITFQ_WE_FQCTRL: u16 = 0x0020;
pub const QM_INITFQ_WE_DESTWQ: u16 = 0x0010;
pub const QM_INITFQ_WE_CONTEXTB: u16 = 0x0002;
pub const QM_INITFQ_WE_CONTEXTA: u16 = 0x0001;

pub const QM_FQCTRL_HOLDACTIVE: u16 = 0x0002;
pub const QM_FQCTRL_PREFERINCACHE: u16 = 0x0001;

pub const QM_SDQCR_COUNT_UPTO3: u32 = 0x2000_0000;
pub const QM_SDQCR_DEDICATED_PRECEDENCE: u32 = 0x1000_0000;
pub const QM_SDQCR_TYPE_PRIO_QOS: u32 = 0x0100_0000;
pub const QM_SDQCR_CHANNELS_DEDICATED: u32 = 0x0000_8000;
pub const fn qm_sdqcr_token(v: u8) -> u32 {
    (v as u32) << 16
}

// ---------------------------------------------------------------------------
// BMan SW portal offsets (CENA 0x5_0800_0000, CINH 0x5_0c00_0000)
// ---------------------------------------------------------------------------
pub const BM_CL_CR: usize = 0x0000;
pub const BM_CL_RR0: usize = 0x0100;
pub const BM_CL_RCR: usize = 0x1000;
pub const BM_CL_RCR_CI_CENA: usize = 0x3100;

pub const BM_REG_RCR_PI_CINH: usize = 0x3000;
pub const BM_REG_RCR_CI_CINH: usize = 0x3100;
pub const BM_REG_RCR_ITR: usize = 0x3200;
pub const BM_REG_CFG: usize = 0x3300;
pub const BM_REG_ISR: usize = 0x3e00;
pub const BM_REG_IER: usize = 0x3e40;
pub const BM_REG_ISDR: usize = 0x3e80;
pub const BM_REG_IIR: usize = 0x3ec0;

pub const BM_RCR_SIZE: usize = 8;
pub const BM_RCR_VERB_VBIT: u8 = 0x80;
pub const BM_RCR_VERB_CMD_BPID_SINGLE: u8 = 0x20;
pub const BM_MCC_VERB_VBIT: u8 = 0x80;
pub const BM_MCC_VERB_CMD_ACQUIRE: u8 = 0x10;
pub const BM_MCC_VERB_CMD_QUERY: u8 = 0x40;

// ---------------------------------------------------------------------------
// FMan v3H controller & port registers (relative to FMan base 0x01a0_0000)
// ---------------------------------------------------------------------------
pub const FM_BMI_OFF: usize = 0x0008_0000;
pub const FM_QMI_OFF: usize = 0x0008_0400;
pub const FM_KG_OFF: usize = 0x000c_1000;
pub const FM_DMA_OFF: usize = 0x000c_2000;
pub const FM_FPM_OFF: usize = 0x000c_3000;
pub const FM_IMEM_OFF: usize = 0x000c_4000;
pub const FM_HWP_OFF: usize = 0x000c_7000;
pub const FM_CGP_OFF: usize = 0x000d_b000;
pub const FM_MURAM_SIZE: usize = 0x0006_0000; // 384 KiB on FMan v3

// DMA sub-block (relative to FM_DMA_OFF)
pub const FM_DMA_SR: usize = 0x00;
pub const FM_DMA_MR: usize = 0x04;
pub const FM_DMA_TR: usize = 0x08;
pub const FM_DMA_HY: usize = 0x0c;
pub const FM_DMA_SETR: usize = 0x10;
pub const FM_DMA_TAH: usize = 0x14;
pub const FM_DMA_TAL: usize = 0x18;
pub const FM_DMA_TCID: usize = 0x1c;
pub const FM_DMA_WCR: usize = 0x20;
pub const FM_DMA_EBCR: usize = 0x24;

// FPM sub-block (relative to FM_FPM_OFF)
pub const FM_FPM_PRC: usize = 0x04;
pub const FM_FPM_MXD: usize = 0x0c;
pub const FM_FPM_DIST1: usize = 0x10;
pub const FM_FPM_DIST2: usize = 0x14;
pub const FM_FPM_RIE: usize = 0x1c;
pub const FM_FPM_TSC1: usize = 0x60;
pub const FM_FPM_TSC2: usize = 0x64;
pub const FM_FPM_RCR: usize = 0x70;
pub const FM_FPM_IP_REV_1: usize = 0xc4;
pub const FM_FPM_RSTC: usize = 0xcc;
pub const FM_FPM_EE: usize = 0xdc;
pub const FM_FPM_CEV_0: usize = 0xe0;

pub const FM_FPM_RSTC_FM_RESET: u32 = 0x8000_0000;
pub const FM_FPM_TS_CTL_EN: u32 = 0x8000_0000;

// IMEM sub-block (relative to FM_IMEM_OFF)
pub const FM_IRAM_IADD: usize = 0x00;
pub const FM_IRAM_IDATA: usize = 0x04;
pub const FM_IRAM_IADD_AIE: u32 = 0x8000_0000;

// BMI global (relative to FM_BMI_OFF)
pub const FM_BMI_INIT: usize = 0x00;
pub const FM_BMI_CFG1: usize = 0x04;
pub const FM_BMI_CFG2: usize = 0x08;
pub const FM_BMI_IEVR: usize = 0x20;
pub const FM_BMI_IER: usize = 0x24;
pub const FM_BMI_PP_BASE: usize = 0x104;
pub const FM_BMI_PFS_BASE: usize = 0x204;

// QMI global (relative to FM_QMI_OFF)
pub const FM_QMI_GC: usize = 0x00;
pub const FM_QMI_EIE: usize = 0x08;
pub const FM_QMI_EIEN: usize = 0x0c;
pub const FM_QMI_IE: usize = 0x14;
pub const FM_QMI_IEN: usize = 0x18;
pub const FM_QMI_GS: usize = 0x20;

// HWP global (relative to FM_HWP_OFF)
pub const FM_HWP_RPIMAC: usize = 0x0844;
pub const HWP_RPIMAC_PEN: u32 = 0x0000_0001;

// Port BMI/QMI/HWP (relative to port base 0x8c000 or 0xac000)
pub const PORT_BMI_OFF: usize = 0x0000;
pub const PORT_QMI_OFF: usize = 0x0400;
pub const PORT_HWP_OFF: usize = 0x0800;

// RX BMI registers
pub const RX_BMI_RCFG: usize = 0x00;
pub const RX_BMI_RST: usize = 0x04;
pub const RX_BMI_RDA: usize = 0x08;
pub const RX_BMI_RFP: usize = 0x0c;
pub const RX_BMI_RFED: usize = 0x10;
pub const RX_BMI_RICP: usize = 0x14;
pub const RX_BMI_RIM: usize = 0x18;
pub const RX_BMI_REBM: usize = 0x1c;
pub const RX_BMI_RFNE: usize = 0x20;
pub const RX_BMI_RFCA: usize = 0x24;
pub const RX_BMI_RFPNE: usize = 0x28;
pub const RX_BMI_RFQID: usize = 0x60;
pub const RX_BMI_REFQID: usize = 0x64;
pub const RX_BMI_RFSDM: usize = 0x68;
pub const RX_BMI_RFSEM: usize = 0x6c;
pub const RX_BMI_RFENE: usize = 0x70;
pub const RX_BMI_EBMPI_0: usize = 0x100;
pub const RX_BMI_MPD: usize = 0x180;
pub const RX_BMI_RFRC: usize = 0x204;

// TX BMI registers
pub const TX_BMI_TCFG: usize = 0x00;
pub const TX_BMI_TST: usize = 0x04;
pub const TX_BMI_TDA: usize = 0x08;
pub const TX_BMI_TFP: usize = 0x0c;
pub const TX_BMI_TFED: usize = 0x10;
pub const TX_BMI_TICP: usize = 0x14;
pub const TX_BMI_TFDNE: usize = 0x18;
pub const TX_BMI_TFCA: usize = 0x1c;
pub const TX_BMI_TCFQID: usize = 0x20;
pub const TX_BMI_TEFQID: usize = 0x24;
pub const TX_BMI_TFENE: usize = 0x28;
pub const TX_BMI_TFNE: usize = 0x70;
pub const TX_BMI_TFRC: usize = 0x204;

// Port QMI registers (relative to PORT_QMI_OFF)
pub const PORT_QMI_PNC: usize = 0x00;
pub const PORT_QMI_PNS: usize = 0x04;
pub const PORT_QMI_PNEN: usize = 0x1c;
pub const PORT_QMI_PNDN: usize = 0x2c;
pub const PORT_QMI_PNDC: usize = 0x30;

// Port HWP registers (relative to PORT_HWP_OFF)
pub const PORT_HWP_PCAC: usize = 0x3f8;
pub const HWP_PCAC_PSTOP: u32 = 0x0000_0001;
pub const HWP_PCAC_PSTAT: u32 = 0x0000_0100;

// NIA constants
pub const NIA_ORDER_RESTOR: u32 = 0x0080_0000;
pub const NIA_ENG_HWP: u32 = 0x0044_0000;
pub const NIA_ENG_BMI: u32 = 0x0050_0000;
pub const NIA_ENG_QMI_ENQ: u32 = 0x0054_0000;
pub const NIA_ENG_QMI_DEQ: u32 = 0x0058_0000;
pub const NIA_BMI_AC_ENQ_FRAME: u32 = 0x0000_0002;
pub const NIA_BMI_AC_RELEASE: u32 = 0x0000_00c0;
pub const NIA_BMI_AC_TX: u32 = 0x0000_0274;
pub const NIA_BMI_AC_TX_RELEASE: u32 = 0x0000_02c0;
pub const NIA_BMI_AC_FETCH_ALL_FRAME: u32 = 0x0000_020c;
pub const BMI_EBD_EN: u32 = 0x8000_0000;
pub const BMI_PORT_CFG_EN: u32 = 0x8000_0000;
pub const QMI_PORT_CFG_EN: u32 = 0x8000_0000;

// mEMAC registers (relative to MAC base 0xe8000)
pub const MEMAC_COMMAND_CONFIG: usize = 0x008;
pub const MEMAC_MAC_ADDR_0: usize = 0x00c;
pub const MEMAC_MAC_ADDR_1: usize = 0x010;
pub const MEMAC_MAXFRM: usize = 0x014;
pub const MEMAC_TX_FIFO_SECTIONS: usize = 0x020;
pub const MEMAC_IEVENT: usize = 0x040;
pub const MEMAC_TX_IPG_LENGTH: usize = 0x044;
pub const MEMAC_IMASK: usize = 0x04c;
pub const MEMAC_PAUSE_QUANTA_0: usize = 0x054;
pub const MEMAC_PAUSE_THRESH_0: usize = 0x064;
pub const MEMAC_IF_MODE: usize = 0x300;
pub const MEMAC_IF_STATUS: usize = 0x304;

pub const MEMAC_CMD_NO_LEN_CHK: u32 = 0x0002_0000;
pub const MEMAC_CMD_SW_RESET: u32 = 0x0000_1000;
pub const MEMAC_CMD_TX_PAD_EN: u32 = 0x0000_0800;
pub const MEMAC_CMD_PAUSE_IGNORE: u32 = 0x0000_0100;
pub const MEMAC_CMD_CRC_FWD: u32 = 0x0000_0040;
pub const MEMAC_CMD_PROMIS_EN: u32 = 0x0000_0010;
pub const MEMAC_CMD_RX_EN: u32 = 0x0000_0002;
pub const MEMAC_CMD_TX_EN: u32 = 0x0000_0001;

pub const MEMAC_IF_MODE_GMII: u32 = 0x0000_0002;
pub const MEMAC_IF_MODE_HD: u32 = 0x0000_0040;
pub const MEMAC_IF_MODE_1000: u32 = 0x0000_4000;
pub const MEMAC_IF_MODE_100: u32 = 0x0000_0000;
pub const MEMAC_IF_MODE_10: u32 = 0x0000_2000;

// mEMAC MDIO controller registers (relative to MDIO base e.g. 0xfd000, 0xeb000)
pub const MDIO_CFG: usize = 0x30;
pub const MDIO_CTRL: usize = 0x34;
pub const MDIO_DATA: usize = 0x38;
pub const MDIO_ADDR: usize = 0x3c;

pub const MDIO_CFG_CLK_DIV_MASK: u32 = 0x0080_ff80;
pub const MDIO_CFG_HOLD_MASK: u32 = 0x0000_001c;
pub const MDIO_CFG_READ_ERR: u32 = 0x0000_0002;
pub const MDIO_CFG_BSY: u32 = 0x0000_0001;
pub const MDIO_CTL_PHY_ADDR_SHIFT: u32 = 5;
pub const MDIO_CTL_READ: u32 = 0x0000_8000;
pub const MDIO_DATA_BSY: u32 = 0x8000_0000;

// ---------------------------------------------------------------------------
// Hardware Descriptor Structures (in-memory big-endian QMan/BMan formats)
// ---------------------------------------------------------------------------

/// 16-byte QMan Frame Descriptor stored in hardware big-endian byte order.
#[repr(C, align(8))]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct QmFdHw {
    pub opaque_addr_be: u64,
    pub opaque_be: u32,
    pub status_cmd_be: u32,
}

impl QmFdHw {
    /// Packs a contiguous frame descriptor into hardware big-endian format.
    pub fn contig(dd: u8, bpid: u8, addr: u64, offset: u16, len: u32, cmd: u32) -> Self {
        let opaque_addr =
            (((dd as u64) & 0x3) << 62) | ((bpid as u64) << 48) | (addr & 0x00ff_ffff_ffff);
        // Format = 0 (contig), offset in bits 28..20, length20 in bits 19..0
        let opaque = (((offset as u32) & 0x1ff) << 20) | (len & 0xfffff);
        Self {
            opaque_addr_be: opaque_addr.to_be(),
            opaque_be: opaque.to_be(),
            status_cmd_be: cmd.to_be(),
        }
    }

    pub fn addr(&self) -> u64 {
        u64::from_be(self.opaque_addr_be) & 0x00ff_ffff_ffff
    }

    pub fn bpid(&self) -> u8 {
        ((u64::from_be(self.opaque_addr_be) >> 48) & 0xff) as u8
    }

    pub fn format(&self) -> u8 {
        ((u32::from_be(self.opaque_be) >> 29) & 0x7) as u8
    }

    pub fn offset(&self) -> usize {
        ((u32::from_be(self.opaque_be) >> 20) & 0x1ff) as usize
    }

    pub fn length20(&self) -> usize {
        (u32::from_be(self.opaque_be) & 0xfffff) as usize
    }

    pub fn status(&self) -> u32 {
        u32::from_be(self.status_cmd_be)
    }
}

/// 64-byte QMan Enqueue Command Ring (EQCR) cache-line entry.
#[repr(C, align(64))]
#[derive(Clone, Copy, Debug)]
pub struct QmEqcrEntryHw {
    pub verb: u8,
    pub dca: u8,
    pub seqnum_be: u16,
    pub orp_be: u32,
    pub fqid_be: u32,
    pub tag_be: u32,
    pub fd: QmFdHw,
    pub reserved: [u8; 32],
}

/// 64-byte QMan Dequeue Response Ring (DQRR) cache-line entry.
#[repr(C, align(64))]
#[derive(Clone, Copy, Debug)]
pub struct QmDqrrEntryHw {
    pub verb: u8,
    pub stat: u8,
    pub seqnum_be: u16,
    pub tok: u8,
    pub reserved1: [u8; 3],
    pub fqid_be: u32,
    pub context_b_be: u32,
    pub fd: QmFdHw,
    pub reserved2: [u8; 32],
}

/// 44-byte FQD payload embedded inside `QM_MCC_VERB_INITFQ_*` and `QM_MCR_*`.
#[repr(C, packed)]
#[derive(Clone, Copy, Debug, Default)]
pub struct QmFqdHw {
    pub orpc: u8,
    pub cgid: u8,
    pub fq_ctrl_be: u16,
    pub dest_wq_be: u16,
    pub ics_cred_be: u16,
    pub td_oac_be: u16,
    pub context_b_be: u32,
    pub context_a_be: u64,
    pub oac_query: [u8; 2],
}

/// 64-byte QMan Management Command `INITFQ`.
#[repr(C, align(64))]
#[derive(Clone, Copy, Debug)]
pub struct QmMcInitFqHw {
    pub verb: u8,
    pub reserved0: u8,
    pub we_mask_be: u16,
    pub fqid_be: u32,
    pub count_be: u16,
    pub fqd: QmFqdHw,
    pub reserved1: [u8; 30],
}

/// 8-byte BMan Hardware Buffer Descriptor (big-endian).
#[repr(C, align(8))]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BmBufHw {
    pub opaque_be: u64,
}

impl BmBufHw {
    pub fn with_bpid(bpid: u8, addr: u64) -> Self {
        let v = ((bpid as u64) << 48) | (addr & 0x0000_ffff_ffff_ffff);
        Self {
            opaque_be: v.to_be(),
        }
    }

    pub fn addr(&self) -> u64 {
        u64::from_be(self.opaque_be) & 0x0000_ffff_ffff_ffff
    }
}

/// 64-byte BMan Release Command Ring (RCR) entry.
#[repr(C, align(64))]
#[derive(Clone, Copy, Debug)]
pub struct BmRcrEntryHw {
    pub raw: [u8; 64],
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::mem::{offset_of, size_of};

    #[test]
    fn descriptor_sizes_and_offsets() {
        assert_eq!(size_of::<QmFdHw>(), 16);
        assert_eq!(size_of::<QmEqcrEntryHw>(), 64);
        assert_eq!(offset_of!(QmEqcrEntryHw, fqid_be), 8);
        assert_eq!(offset_of!(QmEqcrEntryHw, fd), 16);
        assert_eq!(size_of::<QmDqrrEntryHw>(), 64);
        assert_eq!(offset_of!(QmDqrrEntryHw, fqid_be), 8);
        assert_eq!(offset_of!(QmDqrrEntryHw, fd), 16);
        assert_eq!(size_of::<QmFqdHw>(), 24);
        assert_eq!(size_of::<QmMcInitFqHw>(), 64);
        assert_eq!(offset_of!(QmMcInitFqHw, fqid_be), 4);
        assert_eq!(offset_of!(QmMcInitFqHw, fqd), 10);
        assert_eq!(size_of::<BmBufHw>(), 8);
        assert_eq!(size_of::<BmRcrEntryHw>(), 64);
    }

    #[test]
    fn fd_contig_roundtrip_high_addr() {
        // Test physical address above 4 GiB (e.g. 0x8_8123_4000)
        let phys = 0x8_8123_4000u64;
        let fd = QmFdHw::contig(0, 2, phys, 128, 1514, 0);
        assert_eq!(fd.addr(), phys);
        assert_eq!(fd.bpid(), 2);
        assert_eq!(fd.format(), 0);
        assert_eq!(fd.offset(), 128);
        assert_eq!(fd.length20(), 1514);
        assert_eq!(fd.status(), 0);

        let bytes = unsafe { core::slice::from_raw_parts(&fd as *const QmFdHw as *const u8, 16) };
        // Byte 1 must hold bpid=2, byte 3 holds top 8 bits of 40-bit addr (0x08).
        assert_eq!(bytes[1], 2);
        assert_eq!(bytes[3], 0x08);
        assert_eq!(bytes[4], 0x81);
        assert_eq!(bytes[5], 0x23);
        assert_eq!(bytes[6], 0x40);
        assert_eq!(bytes[7], 0x00);
    }

    #[test]
    fn bmbuf_roundtrip() {
        let phys = 0x8_9abc_def0u64;
        let b = BmBufHw::with_bpid(1, phys);
        assert_eq!(b.addr(), phys);
        let raw = b.opaque_be.to_ne_bytes();
        assert_eq!(raw[1], 1);
        assert_eq!(raw[2], 0x00);
        assert_eq!(raw[3], 0x08);
        assert_eq!(raw[4], 0x9a);
    }
}
