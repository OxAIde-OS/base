// Manual-mode MDIO register usage derived from TI's MCU+ SDK MDIO CSL (csl_mdio.c, cslr_mdio.h):
//
// (C) Copyright 2018, Texas Instruments, Inc.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
//   Redistributions of source code must retain the above copyright
//   notice, this list of conditions and the following disclaimer.
//
//   Redistributions in binary form must reproduce the above copyright
//   notice, this list of conditions and the following disclaimer in the
//   documentation and/or other materials provided with the
//   distribution.
//
//   Neither the name of Texas Instruments Incorporated nor the names of
//   its contributors may be used to endorse or promote products derived
//   from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
// A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
// OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
// SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
// LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
// DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
// THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

//! MDIO controller (manual / bit-banged mode, errata i2329) and the DP83867 PHY. Register layout and the manual-mode
//! pin bits: TI MCU+ SDK (BSD-3-Clause) csl_mdio.c / cslr_mdio.h V4, Copyright (C) Texas Instruments Incorporated;
//! the clause 22 frame format is IEEE 802.3. Register accesses are plain EL0 MMIO.

use std::time::{Duration, Instant};

use crate::regs::*;
use crate::Regs;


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
    /// Manual (bit-banged) MDIO: the state machine stays off (errata i2329, MDIO interface corruption; U-Boot
    /// leaves the block in this mode and the user-access register then never completes). The clause 22 frames
    /// are generated on MANUAL_IF_REG (MDIO pin, output enable, MDC); MDC ends up around 0.5-1 MHz.
    pub fn enable(&self) -> Result<(), String> {
        self.dump("before enable");
        let poll = self.regs.rd(MDIO_POLL);
        if poll & MDIO_POLL_MANUAL == 0 {
            self.regs.wr(MDIO_POLL, poll | MDIO_POLL_MANUAL | MDIO_POLL_STATECHANGE);
        }
        // The state machine must not run: clear ENABLE, keep the divider.
        let ctl = self.regs.rd(MDIO_CONTROL);
        if ctl & MDIO_ENABLE != 0 {
            self.regs.wr(MDIO_CONTROL, ctl & !MDIO_ENABLE);
        }
        self.pins(true, true, false);
        self.dump("manual mode");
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

    /// MANUAL_IF_REG: bit 0 MDIO data out (read: the pin), bit 1 output enable, bit 2 MDC.
    fn pins(&self, data: bool, oe: bool, clk: bool) {
        self.regs.wr(MDIO_MANUAL_IF, u32::from(data) | u32::from(oe) << 1 | u32::from(clk) << 2);
    }

    /// Master drives one bit: set up with MDC low, then raise MDC (the PHY samples on the rising edge).
    fn send_bit(&self, v: bool) {
        self.pins(v, true, false);
        self.pins(v, true, true);
    }

    /// Master samples one bit: output released, MDC low then high, sample after the rising edge.
    fn get_bit(&self) -> bool {
        self.pins(false, false, false);
        self.pins(false, false, true);
        self.regs.rd(MDIO_MANUAL_IF) & 1 != 0
    }

    fn send_bits(&self, v: u32, n: u32) {
        for i in (0..n).rev() {
            self.send_bit((v >> i) & 1 != 0);
        }
    }

    pub fn read(&self, reg: u32) -> Result<u32, String> {
        self.send_bits(0xffff_ffff, 32); // preamble
        self.send_bits(0b01, 2); // start
        self.send_bits(0b10, 2); // read
        self.send_bits(self.phy, 5);
        self.send_bits(reg, 5);
        // Turnaround: the PHY takes over the line and drives 0 in the second bit.
        self.get_bit();
        let ta = self.get_bit();
        let mut v = 0u32;
        for _ in 0..16 {
            v = (v << 1) | u32::from(self.get_bit());
        }
        self.get_bit(); // idle clock, line released
        self.pins(true, false, false);
        if ta {
            return Err(format!("PHY {} register {reg:#x}: no response (the line stayed high)", self.phy));
        }
        Ok(v)
    }

    pub fn write(&self, reg: u32, val: u32) -> Result<(), String> {
        self.send_bits(0xffff_ffff, 32); // preamble
        self.send_bits(0b01, 2); // start
        self.send_bits(0b01, 2); // write
        self.send_bits(self.phy, 5);
        self.send_bits(reg, 5);
        self.send_bits(0b10, 2); // turnaround
        self.send_bits(val & 0xffff, 16);
        self.pins(true, false, false);
        Ok(())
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
