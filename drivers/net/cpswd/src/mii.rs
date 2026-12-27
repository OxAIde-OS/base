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
    pub pin: std::cell::Cell<(bool, bool, bool)>,
}

const HALF_CYCLE_NS: u64 = 500;

impl Mii<'_> {
    /// Manual (bit-banged) MDIO, errata i2329 (the state machine does not run user accesses; U-Boot leaves
    /// POLL_REG.MANUALMODE set). As TI's manual-mode open: clear the poll-enable mask (bit 31 stays set) and
    /// make sure MANUALMODE (+ STATECHANGEMODE) is set; CONTROL is left alone (ENABLE only as a fallback, see
    /// `init_with_fallback`). The clause 22 frames are generated on MANUAL_IF_REG.
    pub fn enable(&self) -> Result<(), String> {
        self.dump("before enable");
        self.regs.wr(MDIO_POLL_EN, 1 << 31);
        let poll = self.regs.rd(MDIO_POLL);
        self.regs.wr(MDIO_POLL, poll | MDIO_POLL_MANUAL | MDIO_POLL_STATECHANGE);
        self.set_pins(false, true, false);
        self.dump("manual mode");
        Ok(())
    }

    /// Fallback seen in one TI source version: also set CONTROL.ENABLE (divider kept).
    pub fn enable_state_machine(&self) {
        let ctl = self.regs.rd(MDIO_CONTROL);
        self.regs.wr(MDIO_CONTROL, ctl | MDIO_ENABLE);
        self.dump("CONTROL.ENABLE set");
    }

    /// Bring-up trail: the MDIO registers, printed on stderr (and the log). Diagnostic: only with the marker
    /// file /etc/cpswd-diag.
    pub fn dump(&self, what: &str) {
        if !std::path::Path::new("/etc/cpswd-diag").exists() {
            return;
        }
        let r = |o: u64| self.regs.rd(MDIO + o);
        let s = format!(
            "cpswd: MDIO {what}: version {:#x} control {:#x} alive {:#x} link {:#x} useraccess0 {:#x} physel0 {:#x} poll {:#x} poll_en {:#x} useraccess1 {:#x}",
            r(0x0), r(0x4), r(0x8), r(0xc), r(0x80), r(0x84), r(0x34), r(0x38), r(0x88)
        );
        eprintln!("{s}");
        log::info!("{s}");
    }

    /// MANUAL_IF_REG: bit 0 MDIO data out (read: the pin), bit 1 output enable, bit 2 MDC. The register is read
    /// back after each write so that it has landed before the delay starts.
    fn set_pins(&self, data: bool, oe: bool, clk: bool) {
        self.pin.set((data, oe, clk));
        self.regs.wr(MDIO_MANUAL_IF, u32::from(data) | u32::from(oe) << 1 | u32::from(clk) << 2);
        let _ = self.regs.rd(MDIO_MANUAL_IF);
    }
    fn mdo(&self, v: bool) {
        let (_, oe, clk) = self.pin.get();
        self.set_pins(v, oe, clk);
    }
    fn oe(&self, v: bool) {
        let (d, _, clk) = self.pin.get();
        self.set_pins(d, v, clk);
    }
    fn mdclk(&self, v: bool) {
        let (d, oe, _) = self.pin.get();
        self.set_pins(d, oe, v);
    }
    fn mdi(&self) -> bool {
        self.regs.rd(MDIO_MANUAL_IF) & 1 != 0
    }

    /// At least this long per half MDC cycle (TI's driver uses 500 kHz: 1 us per half cycle at 1 MHz).
    fn delay(&self) {
        let t = Instant::now();
        while t.elapsed() < Duration::from_nanos(HALF_CYCLE_NS) {
            std::hint::spin_loop();
        }
    }

    fn toggle(&self) {
        self.mdclk(false);
        self.delay();
        self.mdclk(true);
        self.delay();
    }

    /// MSB first, `n` bits: set MDO, then one MDC cycle per bit.
    fn field(&self, v: u32, n: u32) {
        for i in (0..n).rev() {
            self.mdo((v >> i) & 1 != 0);
            self.toggle();
        }
    }

    pub fn read(&self, reg: u32) -> Result<u32, String> {
        self.mdclk(false);
        self.oe(true);
        self.field(0xffff_ffff, 32); // preamble
        self.field(0b0110, 4); // start 01, read 10
        self.field(self.phy, 5);
        self.field(reg, 5);
        self.oe(false); // turnaround
        self.toggle();
        let ack = self.mdi();
        self.toggle();
        let mut v = 0u32;
        if !ack {
            for _ in 0..16 {
                v = (v << 1) | u32::from(self.mdi());
                self.toggle();
            }
        } else {
            for _ in 0..16 {
                self.toggle();
            }
        }
        for _ in 0..3 {
            self.mdclk(false);
        }
        self.toggle();
        if ack {
            return Err(format!("PHY {} register {reg:#x}: no ACK (the line stayed high)", self.phy));
        }
        Ok(v)
    }

    pub fn write(&self, reg: u32, val: u32) -> Result<(), String> {
        self.mdclk(false);
        self.oe(true);
        self.field(0xffff_ffff, 32); // preamble
        self.field(0b0101, 4); // start 01, write 01
        self.field(self.phy, 5);
        self.field(reg, 5);
        self.mdo(true); // turnaround 10
        self.toggle();
        self.mdo(false);
        self.toggle();
        self.field(val & 0xffff, 16);
        self.oe(false);
        for _ in 0..3 {
            self.mdclk(false);
        }
        self.toggle();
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
