//! Register map of the J721E MCU CPSW2G ("CPSW NUSS"), the MDIO block and the control-module registers
//! used for the Ethernet port. Offsets: J721E TRM (CPSW2G chapter) and the DT of the board; the bring-up
//! sequence was cross-checked against U-Boot's am65-cpsw-nuss.c, cpsw_mdio.c and dp83867.c (GPL: facts only).

pub const CPSW_BASE: u64 = 0x4600_0000;
/// MCU control module: port 1 GMII select (RGMII = 2) and the MAC address efuse (lo @0, hi @4).
pub const GMII_SEL_PORT1: u64 = 0x40f0_4040;
pub const MAC_EFUSE: u64 = 0x40f0_0200;
pub const GMII_SEL_RGMII: u32 = 2;

// CPSW_NU sub-block (CPSW_BASE + 0x20000)
pub const NU: u64 = CPSW_BASE + 0x2_0000;
pub const NU_CTL: u64 = NU + 0x04;
pub const NU_STAT_PORT_EN: u64 = NU + 0x14;
pub const NU_PTYPE: u64 = NU + 0x18;
pub const CTL_P0_ENABLE: u32 = 1 << 2;
pub const CTL_P0_TX_CRC_REMOVE: u32 = 1 << 13;
pub const CTL_P0_RX_PAD: u32 = 1 << 14;

/// Port n register block (n = 0 is the host port).
pub const fn port(n: u64) -> u64 {
    NU + 0x1000 + n * 0x1000
}
pub const P0_FLOW_ID: u64 = 0x08;
pub const PN_RX_MAXLEN: u64 = 0x24;
pub const PN_SA_L: u64 = 0x308;
pub const PN_SA_H: u64 = 0x30c;
/// Ethernet MAC sliver of port n.
pub const fn macsl(n: u64) -> u64 {
    port(n) + 0x330
}
pub const MACSL_CTL: u64 = 0x0;
pub const MACSL_RESET: u64 = 0x8;
pub const MACSL_CTL_FULL_DUPLEX: u32 = 1 << 0;
pub const MACSL_CTL_GMII_EN: u32 = 1 << 5;
pub const MACSL_CTL_GIG: u32 = 1 << 7;
pub const MACSL_CTL_IFCTL_A: u32 = 1 << 15; // 100 Mb/s in RGMII
pub const MACSL_CTL_EXT_EN: u32 = 1 << 18; // 10 Mb/s in RGMII (in-band)

// ALE
pub const ALE: u64 = NU + 0x1e000;
pub const ALE_CTL: u64 = ALE + 0x08;
pub const ALE_CTL_ENABLE: u32 = 1 << 31;
pub const ALE_CTL_RESET_TABLE: u32 = 1 << 30;
pub const ALE_CTL_BYPASS: u32 = 1 << 4;
pub const fn ale_port_ctl(n: u64) -> u64 {
    ALE + 0x40 + 4 * n
}
pub const ALE_PORT_FORWARD: u32 = 3;
pub const ALE_PORT_MAC_ONLY: u32 = 1 << 11;
pub const ALE_THREADMAPDEF: u64 = ALE + 0x134;
pub const ALE_DEFTHREAD_EN: u32 = 1 << 15;

// MDIO (davinci)
pub const MDIO: u64 = CPSW_BASE + 0xf00;
pub const MDIO_CONTROL: u64 = MDIO + 0x04;
pub const MDIO_ALIVE: u64 = MDIO + 0x08;
pub const MDIO_USERACCESS0: u64 = MDIO + 0x80;
pub const MDIO_MANUAL_IF: u64 = MDIO + 0x30;
pub const MDIO_POLL: u64 = MDIO + 0x34;
pub const MDIO_POLL_EN: u64 = MDIO + 0x38;
/// POLL_REG: MANUALMODE (bit 31) and STATECHANGEMODE (bit 30). Manual mode is the errata i2329 workaround.
pub const MDIO_POLL_MANUAL: u32 = 1 << 31;
pub const MDIO_POLL_STATECHANGE: u32 = 1 << 30;
pub const MDIO_IDLE: u32 = 1 << 31;
pub const MDIO_ENABLE: u32 = 1 << 30;
pub const UA_GO: u32 = 1 << 31;
pub const UA_WRITE: u32 = 1 << 30;
pub const UA_ACK: u32 = 1 << 29;

// Clause 22 PHY registers and the DP83867 specifics
pub const MII_BMCR: u32 = 0x00;
pub const MII_PHYID1: u32 = 0x02;
pub const MII_PHYID2: u32 = 0x03;
pub const BMCR_RESET: u32 = 1 << 15;
pub const BMCR_ANENABLE: u32 = 1 << 12;
pub const BMCR_ANRESTART: u32 = 1 << 9;
pub const DP83867_PHYCTRL: u32 = 0x10;
pub const DP83867_PHYSTS: u32 = 0x11;
pub const DP83867_REGCR: u32 = 0x0d;
pub const DP83867_ADDAR: u32 = 0x0e;
pub const DP83867_DEVADDR: u32 = 0x1f;
pub const DP83867_RGMIICTL: u32 = 0x0032;
pub const DP83867_RGMIIDCTL: u32 = 0x0086;
pub const RGMII_TX_CLK_DELAY_EN: u32 = 1 << 1;
pub const RGMII_RX_CLK_DELAY_EN: u32 = 1 << 0;
pub const PHYCR_FIFO_DEPTH_SHIFT: u32 = 14;
pub const PHYCR_FIFO_DEPTH_MASK: u32 = 3 << 14;
pub const PHYCR_FORCE_LINK_GOOD: u32 = 1 << 10;

// Ring accelerator run-time registers (one 0x1000 page per ring)
pub const RING_RT: u64 = 0x2b80_0000;
pub const RING_DB: u64 = 0x10;
pub const RING_OCC: u64 = 0x18;
pub const RING_OCC_MASK: u32 = 0x1f_ffff;
// UDMAP channel run-time registers (one 0x1000 page per channel)
pub const TCHAN_RT: u64 = 0x2aa0_0000;
pub const RCHAN_RT: u64 = 0x2a80_0000;
pub const RT_CTL: u64 = 0x0;
pub const RT_PEER_EN: u64 = 0x220;
pub const CTL_EN: u32 = 1 << 31;
pub const PEER_ENABLE: u32 = 1 << 31;
/// UDMAP global configuration (readable from EL0): CAP2 gives the channel counts.
pub const UDMAP_GCFG: u64 = 0x285c_0000;

// ---- ring completion interrupts: main UDMASS interrupt aggregator (INTA, TI-SCI device 0xd1) and interrupt router ----
/// The MCU NAVSS rings raise their events in the main NAVSS INTA (DT: ringacc msi-parent = main_udmass_inta; TI's J721E
/// udma_soc.c uses the main INTA/INTR for MCU-domain-external cores).
pub const DEV_RINGACC: u32 = 0xeb;
pub const DEV_INTA: u32 = 0xd1;
pub const DEV_INTR: u32 = 0xd5;
/// Main NAVSS interrupt router configuration space.
pub const INTR_BASE: u64 = 0x310e_0000;
pub const INTA_BASE: u64 = 0x33d0_0000;
/// Resource Manager subtypes (TI tisci_resasg_types.h): virtual interrupts and global events of an INTA, outputs of an IR.
pub const SUBTYPE_IA_VINT: u32 = 0x0a;
pub const SUBTYPE_GLOBAL_EVENT_SEVT: u32 = 0x0d;
pub const SUBTYPE_IR_OUTPUT: u32 = 0x00;
/// Per virtual interrupt 0x1000 bytes of 64-bit registers (TI csl_intaggr): ENABLE_SET, ENABLE_CLEAR, STATUS_SET,
/// STATUS_CLEAR, STATUSM. Only the low word is used (32-bit kernel call): our status bits are 0 and 1.
pub const VINT_ENABLE_SET: u64 = 0x00;
pub const VINT_ENABLE_CLEAR: u64 = 0x08;
pub const VINT_STATUS_SET: u64 = 0x10;
pub const VINT_STATUS_CLEAR: u64 = 0x18;
pub const VINT_STATUSM: u64 = 0x20;
