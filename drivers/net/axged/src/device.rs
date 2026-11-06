//! Control-path programming of the AX88178A/179/179A.
//!
//! Init sequence and register usage follow FreeBSD's if_axge.c
//! (axge_chip_init, axge_init, axge_rxfilter, axge_miibus_statchg),
//! BSD-2-Clause, Copyright (c) 2013-2014 Kevin Lo. Link resolution uses the
//! standard IEEE 802.3 clause 22/28/40 MII registers, as FreeBSD's generic
//! ukphy does, instead of a PHY-specific status register.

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

pub struct Axge {
    handle: XhciClientHandle,
    /// bcdDevice >= 0x0200 on an AX88179 means AX88179A.
    is_179a: bool,
}

impl Axge {
    pub fn new(handle: XhciClientHandle, product: u16, bcd_device: u16) -> Self {
        Self {
            handle,
            is_179a: product == 0x1790 && bcd_device >= 0x0200,
        }
    }

    fn read(&self, cmd: u8, value: u16, index: u16, buf: &mut [u8]) -> Result<()> {
        self.handle.device_request(
            PortReqTy::Vendor,
            PortReqRecipient::Device,
            cmd,
            value,
            index,
            DeviceReqData::In(buf),
        )
    }

    fn write(&self, cmd: u8, value: u16, index: u16, buf: &[u8]) -> Result<()> {
        self.handle.device_request(
            PortReqTy::Vendor,
            PortReqRecipient::Device,
            cmd,
            value,
            index,
            DeviceReqData::Out(buf),
        )
    }

    // MAC registers: wValue = register, wIndex = access width in bytes.
    pub fn mac_read(&self, reg: u16, buf: &mut [u8]) -> Result<()> {
        self.read(ACCESS_MAC, reg, buf.len() as u16, buf)
    }
    pub fn mac_write(&self, reg: u16, buf: &[u8]) -> Result<()> {
        self.write(ACCESS_MAC, reg, buf.len() as u16, buf)
    }
    fn mac_read1(&self, reg: u16) -> Result<u8> {
        let mut b = [0u8; 1];
        self.mac_read(reg, &mut b)?;
        Ok(b[0])
    }
    fn mac_write1(&self, reg: u16, val: u8) -> Result<()> {
        self.mac_write(reg, &[val])
    }
    fn mac_write2(&self, reg: u16, val: u16) -> Result<()> {
        self.mac_write(reg, &val.to_le_bytes())
    }

    // PHY registers: wValue = PHY address, wIndex = MII register.
    fn phy_read(&self, reg: u16) -> Result<u16> {
        let mut b = [0u8; 2];
        self.read(ACCESS_PHY, PHY_ADDR, reg, &mut b)?;
        Ok(u16::from_le_bytes(b))
    }
    fn phy_write(&self, reg: u16, val: u16) -> Result<()> {
        self.write(ACCESS_PHY, PHY_ADDR, reg, &val.to_le_bytes())
    }

    /// Power up the PHY and select clocks (axge_chip_init).
    fn chip_init(&self) -> Result<()> {
        self.mac_write2(EPPRCR, 0)?;
        self.mac_write2(EPPRCR, EPPRCR_IPRL)?;
        thread::sleep(Duration::from_millis(250));
        self.mac_write1(CLK_SELECT, CLK_SELECT_ACS | CLK_SELECT_BCS)?;
        thread::sleep(Duration::from_millis(100));

        if self.is_179a {
            // Force the AX88179A into the 178A/179-compatible framing mode.
            if let Err(err) = self.write(FW_MODE, FW_MODE_178A179, 1, &[0]) {
                log::warn!("failed to set AX88179A compat firmware mode: {}", err);
            }
        }
        Ok(())
    }

    /// Full bring-up. Returns the station MAC address.
    pub fn init(&self) -> Result<[u8; 6]> {
        self.chip_init()?;

        let mut mac = [0u8; 6];
        self.mac_read(NIDR, &mut mac)?;
        // Write it back so the filter uses it (axge_init does the same).
        self.mac_write(NIDR, &mac)?;

        self.mac_write1(PWLLR, 0x34)?;
        self.mac_write1(PWLHR, 0x52)?;

        // No checksum offload: smoltcp computes checksums itself.
        self.mac_write1(CTCR, 0)?;
        self.mac_write1(CRCR, 0)?;

        // Accept unicast, broadcast and all multicast (needed for IPv6 ND).
        self.mac_write2(
            RCR,
            RCR_DROP_CRCERR | RCR_START | RCR_ACPT_BCAST | RCR_ACPT_ALL_MCAST,
        )?;

        // Disable wake-on-LAN.
        self.mac_write1(MMSR, 0)?;
        let _ = self.mac_read1(MMSR)?;

        // Default medium and a conservative RX aggregation size until the
        // link is resolved.
        self.mac_write2(MSR, MSR_GM | MSR_FD | MSR_RFC | MSR_TFC | MSR_RE)?;
        self.mac_write(RX_BULKIN_QCTRL, &BULK_SIZE[0])?;

        // Advertise everything and (re)start autonegotiation.
        self.phy_write(
            MII_ANAR,
            ANAR_10 | ANAR_10_FD | ANAR_TX | ANAR_TX_FD | ANAR_PAUSE | 0x0001,
        )?;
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

        let (speed, full_duplex) =
            if gtcr & GTCR_ADV_1000TFDX != 0 && gtsr & GTSR_LP_1000TFDX != 0 {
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

        Ok(Some(Link {
            speed,
            full_duplex,
            pause: full_duplex && common & ANAR_PAUSE != 0,
        }))
    }

    /// Program medium and RX aggregation for a new link (axge_miibus_statchg).
    pub fn apply_link(&self, link: Link) -> Result<()> {
        let usb = self.mac_read1(PLSR)?;
        let fast_usb = usb & (PLSR_USB_SS | PLSR_USB_HS) != 0;

        let mut msr = MSR_RE;
        if link.full_duplex {
            msr |= MSR_FD;
            if link.pause {
                msr |= MSR_TFC | MSR_RFC;
            }
        }
        let bulk = match link.speed {
            Speed::Mbps1000 => {
                msr |= MSR_GM | MSR_EN_125MHZ;
                if usb & PLSR_USB_SS != 0 {
                    0
                } else if usb & PLSR_USB_HS != 0 {
                    1
                } else {
                    3
                }
            }
            Speed::Mbps100 => {
                msr |= MSR_PS;
                if fast_usb {
                    2
                } else {
                    3
                }
            }
            Speed::Mbps10 => 3,
        };

        self.mac_write(RX_BULKIN_QCTRL, &BULK_SIZE[bulk])?;
        self.mac_write2(MSR, msr)?;
        Ok(())
    }
}
