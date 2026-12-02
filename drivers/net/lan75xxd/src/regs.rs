//! Microchip LAN7500/LAN7505 registers, from OpenBSD's if_muereg.h
//! (ISC license, Copyright (c) 2018 Kevin Lo), plus the standard IEEE 802.3
//! clause 22/28/40 MII registers.

// Vendor requests: 32-bit register access, wIndex = register
pub const UR_WRITEREG: u8 = 0xa0;
pub const UR_READREG: u8 = 0xa1;

// EEPROM layout
pub const EE_IND_OFFSET: u32 = 0x00;
pub const EE_MAC_OFFSET: u32 = 0x01;
pub const EEPROM_INDICATOR: u8 = 0xa5;

// Registers
pub const INT_STATUS: u16 = 0x00c;
pub const HW_CFG: u16 = 0x010;
pub const PMT_CTL: u16 = 0x014;
pub const BURST_CAP: u16 = 0x034;
pub const BULK_IN_DELAY: u16 = 0x03c;
pub const E2P_CMD: u16 = 0x040;
pub const E2P_DATA: u16 = 0x044;
pub const RFE_CTL: u16 = 0x060;
pub const FCT_RX_CTL: u16 = 0x090;
pub const FCT_TX_CTL: u16 = 0x094;
/// Shared offset for both FIFO-end values (if_muereg.h); written in turn.
pub const FCT_FIFO_END: u16 = 0x098;
pub const FCT_FLOW: u16 = 0x0a0;
pub const MAC_CR: u16 = 0x100;
pub const MAC_RX: u16 = 0x104;
pub const MAC_TX: u16 = 0x108;
pub const FLOW: u16 = 0x10c;
pub const RX_ADDRH: u16 = 0x118;
pub const RX_ADDRL: u16 = 0x11c;
pub const MII_ACCESS: u16 = 0x120;
pub const MII_DATA: u16 = 0x124;
pub const ADDR_FILTX: u16 = 0x300;

// HW_CFG
pub const HW_CFG_LRST: u32 = 0x0000_0002;
pub const HW_CFG_BCE: u32 = 0x0000_0004;
pub const HW_CFG_MEF: u32 = 0x0000_0010;
pub const HW_CFG_BIR: u32 = 0x0000_0080;

// PMT_CTL
pub const PMT_CTL_PHY_RST: u32 = 0x0000_0010;
pub const PMT_CTL_READY: u32 = 0x0000_0080;

// E2P_CMD
pub const E2P_CMD_ADDR_MASK: u32 = 0x0000_01ff;
pub const E2P_CMD_READ: u32 = 0x0000_0000;
pub const E2P_CMD_TIMEOUT: u32 = 0x0000_0400;
pub const E2P_CMD_BUSY: u32 = 0x8000_0000;

// RFE_CTL
pub const RFE_CTL_PERFECT: u32 = 0x0000_0002;
pub const RFE_CTL_MULTICAST: u32 = 0x0000_0200;
pub const RFE_CTL_BROADCAST: u32 = 0x0000_0400;

pub const FCT_RX_CTL_EN: u32 = 0x8000_0000;
pub const FCT_TX_CTL_EN: u32 = 0x8000_0000;

// MAC_CR / MAC_RX / MAC_TX
pub const MAC_CR_AUTO_SPEED: u32 = 0x0000_0800;
pub const MAC_CR_AUTO_DUPLEX: u32 = 0x0000_1000;
pub const MAC_RX_RXEN: u32 = 0x0000_0001;
pub const MAC_RX_MAX_SIZE_MASK: u32 = 0x3fff_0000;
pub const MAC_RX_MAX_SIZE_SHIFT: u32 = 16;
pub const MAC_TX_TXEN: u32 = 0x0000_0001;

// FLOW
pub const FLOW_PAUSE_TIME: u32 = 0x0000_ffff;
pub const FLOW_RX_FCEN: u32 = 0x2000_0000;
pub const FLOW_TX_FCEN: u32 = 0x4000_0000;
/// FCT_FLOW threshold for the LAN7500 (if_mue.c)
pub const FCT_FLOW_THRESHOLD: u32 = 0x820;

// MII_ACCESS
pub const MII_ACCESS_READ: u32 = 0x0000_0000;
pub const MII_ACCESS_BUSY: u32 = 0x0000_0001;
pub const MII_ACCESS_WRITE: u32 = 0x0000_0002;
pub const MII_ACCESS_REGADDR_SHIFT: u32 = 6;
pub const MII_ACCESS_PHYADDR_SHIFT: u32 = 11;
pub const PHY_ADDR: u32 = 1;

pub const ADDR_FILTX_VALID: u32 = 0x8000_0000;

pub const DEFAULT_BULKIN_DELAY: u32 = 0x0000_0100; // was 0x2000 (~137 us hold-back); u96 fetch +4%, no ping change
/// Burst cap in 512-byte units: high speed / other
pub const BURST_MIN_BUFSZ: u32 = 37;
pub const BURST_MAX_BUFSZ: u32 = 129;

/// Largest Ethernet frame incl. FCS + VLAN tag
pub const ETHER_MAX_LEN: u32 = 1518 + 4;

// MII (IEEE 802.3)
pub const MII_BMCR: u32 = 0x00;
pub const MII_BMSR: u32 = 0x01;
pub const MII_ANAR: u32 = 0x04;
pub const MII_ANLPAR: u32 = 0x05;
pub const MII_100T2CR: u32 = 0x09; // 1000BASE-T control
pub const MII_100T2SR: u32 = 0x0a; // 1000BASE-T status

pub const BMCR_AUTOEN: u16 = 0x1000;
pub const BMCR_STARTNEG: u16 = 0x0200;
pub const BMSR_LINK: u16 = 0x0004;
pub const BMSR_ACOMP: u16 = 0x0020;

pub const ANAR_10: u16 = 0x0020;
pub const ANAR_10_FD: u16 = 0x0040;
pub const ANAR_TX: u16 = 0x0080;
pub const ANAR_TX_FD: u16 = 0x0100;
pub const ANAR_PAUSE: u16 = 0x0400;

pub const GTCR_ADV_1000TFDX: u16 = 0x0200;
pub const GTCR_ADV_1000THDX: u16 = 0x0100;
pub const GTSR_LP_1000TFDX: u16 = 0x0800;
pub const GTSR_LP_1000THDX: u16 = 0x0400;
