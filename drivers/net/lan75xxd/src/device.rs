//! Control-path programming of the Microchip LAN7500/LAN7505.
//!
//! Register access, init sequence and filter setup follow OpenBSD's mue(4)
//! (sys/dev/usb/if_mue.c: mue_csr_read/write, mue_miibus_*, mue_chip_init,
//! mue_set_macaddr, mue_iff, mue_miibus_statchg), ISC license, Copyright (c)
//! 2018 Kevin Lo. Link resolution uses the standard IEEE 802.3 MII
//! registers, as in axged. The two "undocumented FIFO size" writes of
//! mue_chip_init are left out: if_muereg.h defines both at the same offset,
//! so the chip defaults are kept instead.

use std::thread;
use std::time::Duration;

use xhcid_interface::{
    DeviceReqData, PortReqRecipient, PortReqTy, XhciClientHandle, XhciClientHandleError,
};

use crate::regs::*;

type Result<T> = std::result::Result<T, XhciClientHandleError>;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Speed {
    Mbps10,
    Mbps100,
    Mbps1000,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Link {
    pub speed: Speed,
    pub full_duplex: bool,
    pub pause: bool,
}

pub struct Lan75xx {
    handle: XhciClientHandle,
    /// Attached at USB high speed (480 Mbit/s); picks the burst cap.
    high_speed: bool,
}

fn timeout() -> XhciClientHandleError {
    XhciClientHandleError::InvalidResponse(xhcid_interface::Invalid("register poll timed out"))
}

impl Lan75xx {
    pub fn new(handle: XhciClientHandle, high_speed: bool) -> Self {
        Self { handle, high_speed }
    }

    pub fn csr_read(&self, reg: u16) -> Result<u32> {
        let mut b = [0u8; 4];
        self.handle.device_request(
            PortReqTy::Vendor,
            PortReqRecipient::Device,
            UR_READREG,
            0,
            reg,
            DeviceReqData::In(&mut b),
        )?;
        Ok(u32::from_le_bytes(b))
    }

    pub fn csr_write(&self, reg: u16, val: u32) -> Result<()> {
        self.handle.device_request(
            PortReqTy::Vendor,
            PortReqRecipient::Device,
            UR_WRITEREG,
            0,
            reg,
            DeviceReqData::Out(&val.to_le_bytes()),
        )
    }

    fn set_bits(&self, reg: u16, bits: u32) -> Result<()> {
        let v = self.csr_read(reg)?;
        self.csr_write(reg, v | bits)
    }

    fn clear_bits(&self, reg: u16, bits: u32) -> Result<()> {
        let v = self.csr_read(reg)?;
        self.csr_write(reg, v & !bits)
    }

    fn mii_wait(&self) -> Result<()> {
        for _ in 0..100 {
            if self.csr_read(MII_ACCESS)? & MII_ACCESS_BUSY == 0 {
                return Ok(());
            }
            thread::sleep(Duration::from_micros(50));
        }
        Err(timeout())
    }

    fn phy_read(&self, reg: u32) -> Result<u16> {
        self.mii_wait()?;
        self.csr_write(
            MII_ACCESS,
            MII_ACCESS_READ
                | MII_ACCESS_BUSY
                | (reg << MII_ACCESS_REGADDR_SHIFT)
                | (PHY_ADDR << MII_ACCESS_PHYADDR_SHIFT),
        )?;
        self.mii_wait()?;
        Ok(self.csr_read(MII_DATA)? as u16)
    }

    fn phy_write(&self, reg: u32, val: u16) -> Result<()> {
        self.mii_wait()?;
        self.csr_write(MII_DATA, u32::from(val))?;
        self.csr_write(
            MII_ACCESS,
            MII_ACCESS_WRITE
                | MII_ACCESS_BUSY
                | (reg << MII_ACCESS_REGADDR_SHIFT)
                | (PHY_ADDR << MII_ACCESS_PHYADDR_SHIFT),
        )?;
        self.mii_wait()
    }

    fn eeprom_byte(&self, addr: u32) -> Result<u8> {
        for _ in 0..100 {
            if self.csr_read(E2P_CMD)? & E2P_CMD_BUSY == 0 {
                break;
            }
            thread::sleep(Duration::from_micros(50));
        }
        self.csr_write(E2P_CMD, E2P_CMD_READ | E2P_CMD_BUSY | (addr & E2P_CMD_ADDR_MASK))?;
        for _ in 0..100 {
            let v = self.csr_read(E2P_CMD)?;
            if v & E2P_CMD_TIMEOUT != 0 {
                return Err(timeout());
            }
            if v & E2P_CMD_BUSY == 0 {
                return Ok(self.csr_read(E2P_DATA)? as u8);
            }
            thread::sleep(Duration::from_micros(50));
        }
        Err(timeout())
    }

    /// The station address: EEPROM if programmed, else whatever the MAC
    /// address registers hold, else a locally administered fallback.
    fn station_address(&self) -> [u8; 6] {
        if let Ok(EEPROM_INDICATOR) = self.eeprom_byte(EE_IND_OFFSET) {
            let mut mac = [0u8; 6];
            if (0..6).all(|i| match self.eeprom_byte(EE_MAC_OFFSET + i as u32) {
                Ok(b) => {
                    mac[i] = b;
                    true
                }
                Err(_) => false,
            }) && mac != [0; 6]
                && mac != [0xff; 6]
            {
                return mac;
            }
        }
        if let (Ok(lo), Ok(hi)) = (self.csr_read(RX_ADDRL), self.csr_read(RX_ADDRH)) {
            let mac = [lo as u8, (lo >> 8) as u8, (lo >> 16) as u8, (lo >> 24) as u8, hi as u8, (hi >> 8) as u8];
            if mac != [0; 6] && mac != [0xff; 6] && mac[0] & 1 == 0 {
                return mac;
            }
        }
        log::warn!("no MAC address in EEPROM or registers, using a fixed local one");
        [0x02, 0x75, 0x00, 0x00, 0x00, 0x01]
    }

    /// mue_chip_init for the LAN7500.
    fn chip_init(&self) -> Result<()> {
        let mut ready = false;
        for _ in 0..100 {
            if self.csr_read(PMT_CTL)? & PMT_CTL_READY != 0 {
                ready = true;
                break;
            }
            thread::sleep(Duration::from_millis(1));
        }
        if !ready {
            log::error!("timeout waiting for device ready");
            return Err(timeout());
        }

        // Lite software reset
        self.set_bits(HW_CFG, HW_CFG_LRST)?;
        let mut done = false;
        for _ in 0..1000 {
            thread::sleep(Duration::from_millis(1));
            if self.csr_read(HW_CFG)? & HW_CFG_LRST == 0 {
                done = true;
                break;
            }
        }
        if !done {
            log::error!("timeout on lite software reset");
            return Err(timeout());
        }

        // NAK bulk-in when there's nothing to send
        self.set_bits(HW_CFG, HW_CFG_BIR)?;
        self.csr_write(
            BURST_CAP,
            if self.high_speed { BURST_MIN_BUFSZ } else { BURST_MAX_BUFSZ },
        )?;
        self.csr_write(BULK_IN_DELAY, DEFAULT_BULKIN_DELAY)?;
        self.set_bits(HW_CFG, HW_CFG_BCE | HW_CFG_MEF)?;

        self.csr_write(INT_STATUS, 0xffff_ffff)?;
        self.csr_write(FCT_FLOW, 0)?;
        self.csr_write(FLOW, 0)?;

        // Reset the PHY
        self.set_bits(PMT_CTL, PMT_CTL_PHY_RST)?;
        let mut done = false;
        for _ in 0..100 {
            let v = self.csr_read(PMT_CTL)?;
            if v & PMT_CTL_PHY_RST == 0 && v & PMT_CTL_READY != 0 {
                done = true;
                break;
            }
            thread::sleep(Duration::from_millis(10));
        }
        if !done {
            log::error!("timeout waiting for PHY reset");
            return Err(timeout());
        }

        // Let the MAC follow the PHY's speed and duplex
        self.set_bits(MAC_CR, MAC_CR_AUTO_SPEED | MAC_CR_AUTO_DUPLEX)?;

        self.set_bits(MAC_TX, MAC_TX_TXEN)?;
        self.set_bits(FCT_TX_CTL, FCT_TX_CTL_EN)?;

        // Maximum frame size, then RX on
        self.clear_bits(MAC_RX, MAC_RX_RXEN)?;
        let rx = self.csr_read(MAC_RX)? & !MAC_RX_MAX_SIZE_MASK;
        self.csr_write(MAC_RX, rx | ((ETHER_MAX_LEN << MAC_RX_MAX_SIZE_SHIFT) & MAC_RX_MAX_SIZE_MASK))?;
        self.set_bits(MAC_RX, MAC_RX_RXEN)?;
        self.set_bits(FCT_RX_CTL, FCT_RX_CTL_EN)?;
        Ok(())
    }

    /// Full bring-up. Returns the station MAC address.
    pub fn init(&self) -> Result<[u8; 6]> {
        let mac = self.station_address();
        self.chip_init()?;

        // mue_set_macaddr: receive address and perfect filter slot 0
        let lo = u32::from(mac[0])
            | u32::from(mac[1]) << 8
            | u32::from(mac[2]) << 16
            | u32::from(mac[3]) << 24;
        let hi = u32::from(mac[4]) | u32::from(mac[5]) << 8;
        self.csr_write(RX_ADDRL, lo)?;
        self.csr_write(ADDR_FILTX + 4, lo)?;
        self.csr_write(RX_ADDRH, hi)?;
        self.csr_write(ADDR_FILTX, hi | ADDR_FILTX_VALID)?;

        // Our address, broadcast and all multicast (IPv6 ND, mDNS)
        let rfe = self.csr_read(RFE_CTL)? & !(RFE_CTL_PERFECT | RFE_CTL_MULTICAST);
        self.csr_write(RFE_CTL, rfe | RFE_CTL_PERFECT | RFE_CTL_BROADCAST | RFE_CTL_MULTICAST)?;

        // Advertise everything and (re)start autonegotiation.
        self.phy_write(MII_ANAR, ANAR_10 | ANAR_10_FD | ANAR_TX | ANAR_TX_FD | ANAR_PAUSE | 0x0001)?;
        self.phy_write(MII_100T2CR, GTCR_ADV_1000TFDX | GTCR_ADV_1000THDX)?;
        self.phy_write(MII_BMCR, BMCR_AUTOEN | BMCR_STARTNEG)?;
        Ok(mac)
    }

    /// Read the current link state from the PHY.
    pub fn poll_link(&self) -> Result<Option<Link>> {
        // BMSR link bit is latched low; read twice for the current state.
        let _ = self.phy_read(MII_BMSR)?;
        let bmsr = self.phy_read(MII_BMSR)?;
        if bmsr & BMSR_LINK == 0 || bmsr & BMSR_ACOMP == 0 {
            return Ok(None);
        }
        let gtcr = self.phy_read(MII_100T2CR)?;
        let gtsr = self.phy_read(MII_100T2SR)?;
        let anar = self.phy_read(MII_ANAR)?;
        let anlpar = self.phy_read(MII_ANLPAR)?;
        let common = anar & anlpar;
        let (speed, full_duplex) = if gtcr & GTCR_ADV_1000TFDX != 0 && gtsr & GTSR_LP_1000TFDX != 0 {
            (Speed::Mbps1000, true)
        } else if gtcr & GTCR_ADV_1000THDX != 0 && gtsr & GTSR_LP_1000THDX != 0 {
            (Speed::Mbps1000, false)
        } else if common & ANAR_TX_FD != 0 {
            (Speed::Mbps100, true)
        } else if common & ANAR_TX != 0 {
            (Speed::Mbps100, false)
        } else if common & ANAR_10_FD != 0 {
            (Speed::Mbps10, true)
        } else {
            (Speed::Mbps10, false)
        };
        Ok(Some(Link { speed, full_duplex, pause: full_duplex && common & ANAR_PAUSE != 0 }))
    }

    /// Flow control for a new link (mue_miibus_statchg). Speed and duplex
    /// follow the PHY automatically (MAC_CR auto speed/duplex).
    pub fn apply_link(&self, link: Link) -> Result<()> {
        let (threshold, flow) = if link.pause {
            (FCT_FLOW_THRESHOLD, FLOW_TX_FCEN | FLOW_RX_FCEN | FLOW_PAUSE_TIME)
        } else {
            (0, 0)
        };
        // The threshold must be set before flow control is enabled.
        self.csr_write(FCT_FLOW, threshold)?;
        self.csr_write(FLOW, flow)
    }
}
