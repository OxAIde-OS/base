//! GENET v5 register map.
//!
//! Register definitions derived from FreeBSD if_genetreg.h, BSD-2-Clause,
//! (c) 2020 Michael J Karels, (c) 2020 Jared McNeill (itself derived from
//! NetBSD's bcmgenetreg.h). Offsets are from the start of the GENET block.
#![allow(dead_code)]

pub const fn bit(n: u32) -> u32 {
    1 << n
}

pub const SYS_REV_CTRL: usize = 0x000;
pub const REV_MAJOR: u32 = 0x0f00_0000;
pub const REV_MAJOR_SHIFT: u32 = 24;
pub const REV_MAJOR_V5: u32 = 6;
pub const REV_MINOR: u32 = 0x000f_0000;
pub const REV_MINOR_SHIFT: u32 = 16;
pub const REV_PHY: u32 = 0xffff;
pub const SYS_PORT_CTRL: usize = 0x004;
pub const SYS_PORT_MODE_EXT_GPHY: u32 = 3;
pub const SYS_RBUF_FLUSH_CTRL: usize = 0x008;
pub const SYS_RBUF_FLUSH_RESET: u32 = bit(1);
pub const SYS_TBUF_FLUSH_CTRL: usize = 0x00c;
pub const EXT_RGMII_OOB_CTRL: usize = 0x08c;
pub const EXT_RGMII_OOB_ID_MODE_DISABLE: u32 = bit(16);
pub const EXT_RGMII_OOB_RGMII_MODE_EN: u32 = bit(6);
pub const EXT_RGMII_OOB_OOB_DISABLE: u32 = bit(5);
pub const EXT_RGMII_OOB_RGMII_LINK: u32 = bit(4);

pub const INTRL2_CPU_STAT: usize = 0x200;
pub const INTRL2_CPU_CLEAR: usize = 0x208;
pub const INTRL2_CPU_STAT_MASK: usize = 0x20c;
pub const INTRL2_CPU_SET_MASK: usize = 0x210;
pub const INTRL2_CPU_CLEAR_MASK: usize = 0x214;
pub const IRQ_MDIO_ERROR: u32 = bit(24);
pub const IRQ_MDIO_DONE: u32 = bit(23);
pub const IRQ_TXDMA_DONE: u32 = bit(16);
pub const IRQ_RXDMA_DONE: u32 = bit(13);

pub const RBUF_CTRL: usize = 0x300;
pub const RBUF_BAD_DIS: u32 = bit(2);
pub const RBUF_ALIGN_2B: u32 = bit(1);
pub const RBUF_64B_EN: u32 = bit(0);
pub const RBUF_CHECK_CTRL: usize = 0x314;
pub const RBUF_CHECK_CTRL_EN: u32 = bit(0);
pub const RBUF_CHECK_SKIP_FCS: u32 = bit(4);
pub const RBUF_TBUF_SIZE_CTRL: usize = 0x3b4;
pub const TBUF_CTRL: usize = 0x600;

pub const UMAC_CMD: usize = 0x808;
pub const UMAC_CMD_LCL_LOOP_EN: u32 = bit(15);
pub const UMAC_CMD_SW_RESET: u32 = bit(13);
/// Half duplex enable. Not in FreeBSD's header (it never programs duplex);
/// bit 10 of UMAC_CMD per the GENET UniMAC register description.
pub const UMAC_CMD_HD_EN: u32 = bit(10);
pub const UMAC_CMD_CRC_FWD: u32 = bit(6);
pub const UMAC_CMD_PROMISC: u32 = bit(4);
pub const UMAC_CMD_SPEED: u32 = 3 << 2;
pub const UMAC_CMD_SPEED_10: u32 = 0;
pub const UMAC_CMD_SPEED_100: u32 = 1 << 2;
pub const UMAC_CMD_SPEED_1000: u32 = 2 << 2;
pub const UMAC_CMD_RXEN: u32 = bit(1);
pub const UMAC_CMD_TXEN: u32 = bit(0);
pub const UMAC_MAC0: usize = 0x80c;
pub const UMAC_MAC1: usize = 0x810;
pub const UMAC_MAX_FRAME_LEN: usize = 0x814;
pub const UMAC_TX_FLUSH: usize = 0xb34;
pub const UMAC_MIB_CTRL: usize = 0xd80;
pub const UMAC_MIB_RESET_TX: u32 = bit(2);
pub const UMAC_MIB_RESET_RUNT: u32 = bit(1);
pub const UMAC_MIB_RESET_RX: u32 = bit(0);

pub const MDIO_CMD: usize = 0xe14;
pub const MDIO_START_BUSY: u32 = bit(29);
pub const MDIO_READ_FAILED: u32 = bit(28);
pub const MDIO_READ: u32 = bit(27);
pub const MDIO_WRITE: u32 = bit(26);
pub const MDIO_ADDR_SHIFT: u32 = 21;
pub const MDIO_REG_SHIFT: u32 = 16;
pub const MDIO_VAL_MASK: u32 = 0xffff;

pub const UMAC_MDF_CTRL: usize = 0xe50;
pub const fn umac_mdf_addr0(n: usize) -> usize {
    0xe54 + n * 0x8
}
pub const fn umac_mdf_addr1(n: usize) -> usize {
    0xe58 + n * 0x8
}
pub const MAX_MDF_FILTER: u32 = 17;

pub const DMA_DESC_COUNT: usize = 256;
pub const DMA_DESC_SIZE: usize = 12;
pub const DMA_DEFAULT_QUEUE: usize = 16;
pub const DMA_RING_SIZE: usize = 0x40;

pub const RX_BASE: usize = 0x2000;
pub const TX_BASE: usize = 0x4000;
pub const DMA_PROD_CONS_MASK: u32 = 0xffff;

pub const fn rx_ringbase(q: usize) -> usize {
    RX_BASE + 0xc00 + DMA_RING_SIZE * q
}
pub const fn rx_dma_write_ptr_lo(q: usize) -> usize {
    rx_ringbase(q)
}
pub const fn rx_dma_write_ptr_hi(q: usize) -> usize {
    rx_ringbase(q) + 0x04
}
pub const fn rx_dma_prod_index(q: usize) -> usize {
    rx_ringbase(q) + 0x08
}
pub const fn rx_dma_cons_index(q: usize) -> usize {
    rx_ringbase(q) + 0x0c
}
pub const fn rx_dma_ring_buf_size(q: usize) -> usize {
    rx_ringbase(q) + 0x10
}
pub const fn rx_dma_start_addr_lo(q: usize) -> usize {
    rx_ringbase(q) + 0x14
}
pub const fn rx_dma_start_addr_hi(q: usize) -> usize {
    rx_ringbase(q) + 0x18
}
pub const fn rx_dma_end_addr_lo(q: usize) -> usize {
    rx_ringbase(q) + 0x1c
}
pub const fn rx_dma_end_addr_hi(q: usize) -> usize {
    rx_ringbase(q) + 0x20
}
pub const fn rx_dma_xon_xoff_thres(q: usize) -> usize {
    rx_ringbase(q) + 0x28
}
pub const RX_DMA_XON_XOFF_THRES_LO_SHIFT: u32 = 16;
pub const fn rx_dma_read_ptr_lo(q: usize) -> usize {
    rx_ringbase(q) + 0x2c
}
pub const fn rx_dma_read_ptr_hi(q: usize) -> usize {
    rx_ringbase(q) + 0x30
}
pub const RING_BUF_SIZE_DESC_SHIFT: u32 = 16;
pub const RING_BUF_SIZE_BUF_LEN_MASK: u32 = 0xffff;

pub const fn tx_ringbase(q: usize) -> usize {
    TX_BASE + 0xc00 + DMA_RING_SIZE * q
}
pub const fn tx_dma_read_ptr_lo(q: usize) -> usize {
    tx_ringbase(q)
}
pub const fn tx_dma_read_ptr_hi(q: usize) -> usize {
    tx_ringbase(q) + 0x04
}
pub const fn tx_dma_cons_index(q: usize) -> usize {
    tx_ringbase(q) + 0x08
}
pub const fn tx_dma_prod_index(q: usize) -> usize {
    tx_ringbase(q) + 0x0c
}
pub const fn tx_dma_ring_buf_size(q: usize) -> usize {
    tx_ringbase(q) + 0x10
}
pub const fn tx_dma_start_addr_lo(q: usize) -> usize {
    tx_ringbase(q) + 0x14
}
pub const fn tx_dma_start_addr_hi(q: usize) -> usize {
    tx_ringbase(q) + 0x18
}
pub const fn tx_dma_end_addr_lo(q: usize) -> usize {
    tx_ringbase(q) + 0x1c
}
pub const fn tx_dma_end_addr_hi(q: usize) -> usize {
    tx_ringbase(q) + 0x20
}
pub const fn tx_dma_mbuf_done_thres(q: usize) -> usize {
    tx_ringbase(q) + 0x24
}
pub const fn tx_dma_flow_period(q: usize) -> usize {
    tx_ringbase(q) + 0x28
}
pub const fn tx_dma_write_ptr_lo(q: usize) -> usize {
    tx_ringbase(q) + 0x2c
}
pub const fn tx_dma_write_ptr_hi(q: usize) -> usize {
    tx_ringbase(q) + 0x30
}

// Descriptors live in register space (index = ring position).
pub const fn rx_desc_status(idx: usize) -> usize {
    RX_BASE + DMA_DESC_SIZE * idx
}
pub const RX_DESC_STATUS_BUFLEN_MASK: u32 = 0x0fff_0000;
pub const RX_DESC_STATUS_BUFLEN_SHIFT: u32 = 16;
pub const RX_DESC_STATUS_EOP: u32 = bit(14);
pub const RX_DESC_STATUS_SOP: u32 = bit(13);
pub const RX_DESC_STATUS_RX_ERROR: u32 = bit(2);
pub const fn rx_desc_address_lo(idx: usize) -> usize {
    RX_BASE + DMA_DESC_SIZE * idx + 0x04
}
pub const fn rx_desc_address_hi(idx: usize) -> usize {
    RX_BASE + DMA_DESC_SIZE * idx + 0x08
}

pub const fn tx_desc_status(idx: usize) -> usize {
    TX_BASE + DMA_DESC_SIZE * idx
}
pub const TX_DESC_STATUS_OWN: u32 = bit(15);
pub const TX_DESC_STATUS_EOP: u32 = bit(14);
pub const TX_DESC_STATUS_SOP: u32 = bit(13);
pub const TX_DESC_STATUS_CRC: u32 = bit(6);
pub const TX_DESC_STATUS_BUFLEN_SHIFT: u32 = 16;
pub const TX_DESC_STATUS_QTAG_MASK: u32 = 0x1f80;
pub const fn tx_desc_address_lo(idx: usize) -> usize {
    TX_BASE + DMA_DESC_SIZE * idx + 0x04
}
pub const fn tx_desc_address_hi(idx: usize) -> usize {
    TX_BASE + DMA_DESC_SIZE * idx + 0x08
}

pub const RX_DMA_RING_CFG: usize = RX_BASE + 0x1040;
pub const RX_DMA_CTRL: usize = RX_BASE + 0x1040 + 0x04;
pub const RX_SCB_BURST_SIZE: usize = RX_BASE + 0x1040 + 0x0c;
pub const TX_DMA_RING_CFG: usize = TX_BASE + 0x1040;
pub const TX_DMA_CTRL: usize = TX_BASE + 0x1040 + 0x04;
pub const TX_SCB_BURST_SIZE: usize = TX_BASE + 0x1040 + 0x0c;
pub const DMA_CTRL_EN: u32 = bit(0);
pub const fn dma_ctrl_rbuf_en(q: usize) -> u32 {
    1 << (q + 1)
}

// Standard MII registers (IEEE 802.3 clause 22).
pub const MII_BMCR: u16 = 0;
pub const MII_BMSR: u16 = 1;
pub const MII_PHYID1: u16 = 2;
pub const MII_PHYID2: u16 = 3;
pub const MII_ANAR: u16 = 4;
pub const MII_ANLPAR: u16 = 5;
pub const MII_CTRL1000: u16 = 9;
pub const MII_STAT1000: u16 = 10;
pub const BMCR_RESET: u16 = 1 << 15;
pub const BMCR_ANENABLE: u16 = 1 << 12;
pub const BMCR_ISOLATE: u16 = 1 << 10;
pub const BMCR_ANRESTART: u16 = 1 << 9;
pub const BMSR_LSTATUS: u16 = 1 << 2;
pub const BMSR_ANEGCOMPLETE: u16 = 1 << 5;
pub const ANAR_10HALF: u16 = 1 << 5;
pub const ANAR_10FULL: u16 = 1 << 6;
pub const ANAR_100HALF: u16 = 1 << 7;
pub const ANAR_100FULL: u16 = 1 << 8;
pub const ANAR_CSMA: u16 = 1;
pub const CTRL1000_FULL: u16 = 1 << 9;
pub const CTRL1000_HALF: u16 = 1 << 8;
pub const STAT1000_LP_FULL: u16 = 1 << 11;
pub const STAT1000_LP_HALF: u16 = 1 << 10;
