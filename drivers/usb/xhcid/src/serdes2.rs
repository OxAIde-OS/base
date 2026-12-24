//! SERDES2 (usb1 SuperSpeed lane) bring-up; see the header of `serdes2_tables.rs` for the staging
//! (`xhciserdes=N`) and the sources of the register values. Every step is logged before it is
//! executed, so a bus hang shows which access caused it.

use crate::serdes2_tables::{CMN, LANE_STRIDE, LN_NO_SSC, W};
use std::io::Write;
use std::time::Duration;

const SERDES_DEV: u32 = 294; // TI-SCI device id of wiz@5020000 (J721E SERDES2)
const BASE: usize = 0x5020000;
const LANE: u32 = 1; // phy@1 in the DT: lane 1 of this Sierra carries USB3

// WIZ_CONFIG block of the Sierra wrapper (register facts: TI cslr_wiz16b4m4cs.h)
const MOD_VER: u32 = 0x400;
const SERDES_CTRL: u32 = 0x404;
const SERDES_TOP_CTRL: u32 = 0x408;
const SERDES_RST: u32 = 0x40c;
const SERDES_CORE_STATUS: u32 = 0x414;
const LANE_CTRL: u32 = 0x480; // + 0x40 * lane: bit31 P0 enable, 23:22 FULLRT div
const LANE_STATUS: u32 = 0x48c; // + 0x40 * lane: bit0 lane OK

/// TOP_CTRL as U-Boot leaves it: CMN refclk div for 100 MHz, internal refclk mode (TI CSL values).
const EXPECT_TOP_CTRL: u32 = 0x9a00_0000;

// MAIN_CTRL_MMR lane select for SERDES2 lane 1 (DT: scm-conf mux-controller@4080 entry 5 = offset 0x24).
const CTRL_MMR: usize = 0x100000;
const SERDES2_LN1_CTRL: usize = 0x40a4;

pub fn bootarg(name: &str) -> Option<u32> {
    let dtb = dt_interface::read_dtb().ok()?;
    let tree = dt_interface::Tree::parse(&dtb).ok()?;
    let chosen = tree.find_path("/chosen")?;
    let key = format!("{name}=");
    tree.strings(chosen, "bootargs")
        .iter()
        .flat_map(|a| a.split_whitespace())
        .find_map(|w| w.strip_prefix(key.as_str()).and_then(|v| v.parse().ok()))
}

fn put(path: &str, cmd: &str) -> Result<(), String> {
    let mut f = std::fs::OpenOptions::new().write(true).open(path).map_err(|e| format!("{path}: {e}"))?;
    f.write_all(cmd.as_bytes()).map_err(|e| format!("{path} <- {cmd}: {e}"))
}

fn get(path: &str) -> String {
    std::fs::read_to_string(path).map(|s| s.trim().to_string()).unwrap_or_else(|e| format!("<{e}>"))
}

struct Regs {
    base: *mut u8,
}

impl Regs {
    fn rd(&self, off: u32) -> u32 {
        unsafe { std::ptr::read_volatile(self.base.add(off as usize) as *const u32) }
    }
    fn wr(&self, off: u32, v: u32) {
        unsafe { std::ptr::write_volatile(self.base.add(off as usize) as *mut u32, v) }
    }
    /// Read-modify-write of bits msb..lsb (TI's CSL_FINSR).
    fn finsr(&self, off: u32, msb: u32, lsb: u32, val: u32) {
        let width = msb - lsb + 1;
        let mask = if width == 32 { u32::MAX } else { ((1u32 << width) - 1) << lsb };
        let v = (self.rd(off) & !mask) | ((val << lsb) & mask);
        self.wr(off, v);
    }
    fn table(&self, t: &[W], lane_add: u32) {
        for w in t {
            self.finsr(w.off + lane_add, w.msb, w.lsb, w.val);
        }
    }
}

fn map(addr: usize, len: usize) -> Result<*mut u8, String> {
    unsafe { common::physmap(addr, len, common::Prot::RW, common::MemoryType::DeviceMemory) }
        .map(|p| p as *mut u8)
        .map_err(|e| format!("physmap {addr:#x}: {e}"))
}

/// Returns Ok(true) if the SERDES was brought up (the wrapper may then run with USB3 enabled).
pub fn run(stage: u32) -> Result<bool, String> {
    // 255 = automatic (no bootarg): do the minimal lane enable (stage 3) only if the registers show
    // the state U-Boot leaves behind, otherwise change nothing.
    let auto = stage == 255;
    let stage = if auto { 3 } else { stage };
    if stage == 0 {
        return Ok(false);
    }
    log::info!("serdes2: stage {stage}: TI-SCI power and clocks (dev {SERDES_DEV})");
    put(&format!("/scheme/tisci/dev/{SERDES_DEV}"), "on")?;
    // DT assigned-clocks: core_ref_clk (clk 11) parent clk 15, ext_ref (clk 0) parent clk 4.
    put(&format!("/scheme/tisci/clk/{SERDES_DEV}/11"), "parent 15")?;
    put(&format!("/scheme/tisci/clk/{SERDES_DEV}/0"), "parent 4")?;
    put(&format!("/scheme/tisci/clk/{SERDES_DEV}/11"), "enable")?;
    for p in [format!("/scheme/tisci/dev/{SERDES_DEV}"), format!("/scheme/tisci/clk/{SERDES_DEV}/11"), format!("/scheme/tisci/clk/{SERDES_DEV}/15")] {
        log::info!("serdes2: {p}: {}", get(&p));
    }
    if stage == 1 {
        return Ok(false);
    }

    log::info!("serdes2: mapping {BASE:#x}");
    let r = Regs { base: map(BASE, 0x10000)? };
    for (name, off) in [("MOD_VER", MOD_VER), ("SERDES_CTRL", SERDES_CTRL), ("SERDES_TOP_CTRL", SERDES_TOP_CTRL), ("SERDES_RST", SERDES_RST), ("CORE_STATUS", SERDES_CORE_STATUS)] {
        log::info!("serdes2: reading {name} at {:#x}", BASE + off as usize);
        log::info!("serdes2: {name} = {:#010x}", r.rd(off));
    }
    for (name, off) in [("LANE_CTRL", LANE_CTRL + 0x40 * LANE), ("LANE_STATUS", LANE_STATUS + 0x40 * LANE)] {
        log::info!("serdes2: reading {name} (lane {LANE}) at {:#x}", BASE + off as usize);
        log::info!("serdes2: {name} = {:#010x}", r.rd(off));
    }
    if stage == 2 {
        // Read-only stage: if the firmware (U-Boot) left the lane up, let the wrapper run SuperSpeed.
        let ok = r.rd(LANE_STATUS + 0x40 * LANE) & 1 != 0 && r.rd(SERDES_RST) >> 31 != 0;
        log::info!("serdes2: stage 2 verdict: lane left up by firmware = {ok}");
        return Ok(ok);
    }

    // ---- stage 3: minimal write: only enable lane P0 and the pipe clock divider ----
    if stage == 3 {
        if auto {
            let (top, rst) = (r.rd(SERDES_TOP_CTRL), r.rd(SERDES_RST));
            if top != EXPECT_TOP_CTRL || rst >> 31 == 0 {
                log::warn!("serdes2: auto: unexpected state (TOP_CTRL {top:#010x}, RST {rst:#010x}), not touching the lane: USB2 only");
                return Ok(false);
            }
            if r.rd(LANE_STATUS + 0x40 * LANE) & 1 != 0 {
                log::info!("serdes2: auto: lane already OK, nothing to write");
                return Ok(true);
            }
        }
        log::info!("serdes2: WRITE (stage 3): lane {LANE} P0 enable + 125 MHz pipe divider, nothing else");
        r.finsr(LANE_CTRL + 0x40 * LANE, 31, 31, 1);
        r.finsr(LANE_CTRL + 0x40 * LANE, 23, 22, 0x2);
        for i in 0..100 {
            std::thread::sleep(Duration::from_millis(10));
            let st = r.rd(LANE_STATUS + 0x40 * LANE);
            if st & 1 != 0 || i == 99 {
                log::info!(
                    "serdes2: stage 3 done after {} ms: LANE_CTRL {:#010x} LANE_STATUS {st:#010x} RST {:#010x} CORE_STATUS {:#010x}",
                    (i + 1) * 10,
                    r.rd(LANE_CTRL + 0x40 * LANE),
                    r.rd(SERDES_RST),
                    r.rd(SERDES_CORE_STATUS)
                );
                return Ok(st & 1 != 0);
            }
        }
        return Ok(false);
    }

    // ---- stage 4: full init (TI tables) ----
    let delay = |us: u64| std::thread::sleep(Duration::from_micros(us.max(1000)));
    log::info!("serdes2: WRITE 1/6: PHY power-on reset pulse (SERDES_CTRL bit 31)");
    r.finsr(SERDES_CTRL, 31, 31, 1);
    delay(1000);
    r.finsr(SERDES_CTRL, 31, 31, 0);

    log::info!("serdes2: WRITE 2/6: lane select SERDES2_LN1_CTRL[1:0] = 2 (USB3) in MAIN_CTRL_MMR");
    let ctrl = Regs { base: map(CTRL_MMR, 0x10000)? };
    log::info!("serdes2: reading SERDES2_LN1_CTRL at {:#x}", CTRL_MMR + SERDES2_LN1_CTRL);
    let before = ctrl.rd(SERDES2_LN1_CTRL as u32);
    log::info!("serdes2: SERDES2_LN1_CTRL = {before:#010x}");
    ctrl.finsr(SERDES2_LN1_CTRL as u32, 1, 0, 2);
    log::info!("serdes2: SERDES2_LN1_CTRL now {:#010x}", ctrl.rd(SERDES2_LN1_CTRL as u32));

    log::info!("serdes2: WRITE 3/6: reference clock, internal 100 MHz (TOP_CTRL, RST)");
    r.finsr(SERDES_TOP_CTRL, 27, 26, 0x2); // PMA_CMN_REFCLK_DIG_DIV for 100 MHz
    r.finsr(SERDES_TOP_CTRL, 29, 28, 0x1); // PMA_CMN_REFCLK_INT_MODE, >= 100 MHz
    r.finsr(SERDES_RST, 25, 24, 0x1); // REFCLK_DIG_SEL = pma_cmn_refclk_int
    r.finsr(SERDES_RST, 28, 28, 0x1); // PLL0_REFCLK_SEL internal
    r.finsr(SERDES_RST, 29, 29, 0x1); // PLL1_REFCLK_SEL internal
    delay(1000); // CSL waits 1 us before the CMN registers

    log::info!("serdes2: WRITE 4/6: TI USB3 tables (CMN {} writes, lane {LANE} {} writes)", CMN.len(), LN_NO_SSC.len());
    r.table(CMN, 0);
    r.table(LN_NO_SSC, LANE_STRIDE * LANE);

    log::info!("serdes2: WRITE 5/6: lane {LANE} enable (P0) and 125 MHz pipe clock divider");
    r.finsr(LANE_CTRL + 0x40 * LANE, 31, 31, 1);
    r.finsr(LANE_CTRL + 0x40 * LANE, 23, 22, 0x2);

    log::info!("serdes2: WRITE 6/6: release PHY reset (SERDES_RST bit 31)");
    r.finsr(SERDES_RST, 31, 31, 1);
    delay(2000);
    for i in 0..50 {
        let st = r.rd(LANE_STATUS + 0x40 * LANE);
        if st & 1 != 0 || i == 49 {
            log::info!(
                "serdes2: done: RST {:#010x} CORE_STATUS {:#010x} lane{LANE} status {st:#010x} (bit0 = lane OK)",
                r.rd(SERDES_RST),
                r.rd(SERDES_CORE_STATUS)
            );
            return Ok(st & 1 != 0);
        }
        delay(10_000);
    }
    Ok(false)
}
