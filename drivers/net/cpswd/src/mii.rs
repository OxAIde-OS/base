//! MDIO controller and the DP83867 PHY. All register accesses go through the kernel's batched MMIO call.

use std::time::{Duration, Instant};

use crate::regs::*;
use crate::Regs;

const TIMEOUT: Duration = Duration::from_millis(500);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Link {
    pub speed: u32,
    pub full: bool,
}

pub struct Mii<'a> {
    pub regs: &'a Regs,
    pub phy: u32,
}

impl Mii<'_> {
    /// Enable the controller with a ~1 MHz MDC from the 333 MHz functional clock.
    pub fn enable(&self) -> Result<(), String> {
        self.dump("before enable");
        let div = 333_333_333u32 / 1_000_000 - 1;
        self.regs.wr(MDIO_CONTROL, div | MDIO_ENABLE);
        let t = Instant::now();
        while self.regs.rd(MDIO_CONTROL) & MDIO_IDLE != 0 {
            if t.elapsed() > TIMEOUT {
                return Err("MDIO controller did not leave idle".into());
            }
            std::thread::yield_now();
        }
        std::thread::sleep(Duration::from_millis(2));
        self.dump("after enable");
        Ok(())
    }

    /// Bring-up trail: the MDIO registers, printed on stderr (and the log).
    pub fn dump(&self, what: &str) {
        let r = |o: u64| self.regs.rd(MDIO + o);
        let s = format!(
            "cpswd: MDIO {what}: version {:#x} control {:#x} alive {:#x} link {:#x} useraccess0 {:#x} physel0 {:#x} poll {:#x} poll_en {:#x} useraccess1 {:#x}",
            r(0x0), r(0x4), r(0x8), r(0xc), r(0x80), r(0x84), r(0x34), r(0x38), r(0x88)
        );
        eprintln!("{s}");
        log::info!("{s}");
    }

    fn wait_go(&self) -> Result<u32, String> {
        let t = Instant::now();
        let mut polls = 0u32;
        loop {
            let v = self.regs.rd(MDIO_USERACCESS0);
            if v & UA_GO == 0 {
                return Ok(v);
            }
            polls += 1;
            if t.elapsed() > TIMEOUT {
                self.dump(&format!("transaction timeout after {polls} polls, last useraccess {v:#x}"));
                return Err("MDIO transaction timed out".into());
            }
            std::thread::yield_now();
        }
    }

    pub fn read(&self, reg: u32) -> Result<u32, String> {
        self.wait_go().map_err(|e| format!("{e} (before the read of register {reg:#x})"))?;
        self.regs.wr(MDIO_USERACCESS0, UA_GO | (reg << 21) | (self.phy << 16));
        let v = self.wait_go().map_err(|e| format!("{e} (after the read of register {reg:#x})"))?;
        if v & UA_ACK == 0 {
            return Err(format!("PHY {} register {reg:#x}: no acknowledge", self.phy));
        }
        Ok(v & 0xffff)
    }

    pub fn write(&self, reg: u32, val: u32) -> Result<(), String> {
        self.wait_go()?;
        self.regs.wr(MDIO_USERACCESS0, UA_GO | UA_WRITE | (reg << 21) | (self.phy << 16) | (val & 0xffff));
        self.wait_go().map(|_| ())
    }

    /// DP83867 extended register through REGCR/ADDAR (clause 22 access to MMD 0x1f).
    fn ext_read(&self, reg: u32) -> Result<u32, String> {
        self.write(DP83867_REGCR, DP83867_DEVADDR)?;
        self.write(DP83867_ADDAR, reg)?;
        self.write(DP83867_REGCR, 0x4000 | DP83867_DEVADDR)?;
        self.read(DP83867_ADDAR)
    }

    fn ext_write(&self, reg: u32, val: u32) -> Result<(), String> {
        self.write(DP83867_REGCR, DP83867_DEVADDR)?;
        self.write(DP83867_ADDAR, reg)?;
        self.write(DP83867_REGCR, 0x4000 | DP83867_DEVADDR)?;
        self.write(DP83867_ADDAR, val)
    }

    /// Reset, RGMII delays (the SoC adds the TX delay itself, so the PHY gets only the RX delay: the DT says
    /// `rgmii-id`, the MAC side takes the TX half), FIFO depth, autonegotiation.
    pub fn init(&self, rx_delay: u32, tx_delay: u32, fifo_depth: u32) -> Result<(u32, u32), String> {
        let ids = (self.read(MII_PHYID1)?, self.read(MII_PHYID2)?);
        self.write(MII_BMCR, BMCR_RESET)?;
        let t = Instant::now();
        while self.read(MII_BMCR)? & BMCR_RESET != 0 {
            if t.elapsed() > Duration::from_millis(500) {
                return Err("PHY reset did not complete".into());
            }
            std::thread::yield_now();
        }
        let mut ctrl = self.read(DP83867_PHYCTRL)?;
        ctrl &= !(PHYCR_FIFO_DEPTH_MASK | PHYCR_FORCE_LINK_GOOD);
        ctrl |= fifo_depth << PHYCR_FIFO_DEPTH_SHIFT;
        self.write(DP83867_PHYCTRL, ctrl)?;
        let mut rgmii = self.ext_read(DP83867_RGMIICTL)?;
        rgmii &= !(RGMII_TX_CLK_DELAY_EN | RGMII_RX_CLK_DELAY_EN);
        rgmii |= RGMII_RX_CLK_DELAY_EN;
        self.ext_write(DP83867_RGMIICTL, rgmii)?;
        self.ext_write(DP83867_RGMIIDCTL, rx_delay | (tx_delay << 4))?;
        self.write(MII_BMCR, BMCR_ANENABLE | BMCR_ANRESTART)?;
        Ok(ids)
    }

    /// Resolved link from the PHY status register (speed bits 15:14, duplex 13, resolved 11, link 10).
    pub fn link(&self) -> Result<Option<Link>, String> {
        let s = self.read(DP83867_PHYSTS)?;
        if s & (1 << 10) == 0 || s & (1 << 11) == 0 {
            return Ok(None);
        }
        let speed = match (s >> 14) & 3 {
            2 => 1000,
            1 => 100,
            _ => 10,
        };
        Ok(Some(Link { speed, full: s & (1 << 13) != 0 }))
    }
}
