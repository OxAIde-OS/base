//! Fan tachometer (read-only): the Tegra194 PWM tachometer block counts the period of the fan's tach signal.
//!
//! The firmware's live devicetree has no node for it; the L4T devicetree of the Xavier NX module
//! (p3668) names `tachometer@39c0000`, 0x10 bytes, clock 152, reset 95, 2 pulses per revolution. So the
//! block is only used on that board (the root compatible names p3668) or when the devicetree has a node
//! compatible `nvidia,pwm-tegra194-tachometer`.
//!
//! Register facts (from the public description of the block, own code): TACH0 at 0x0: bits 18:0 the period in
//! counter clocks of a capture window of N tach pulses, bit 24 overflow (the fan stalled), bits 26:25 log2(N)
//! (the window, 1/2/4/8 pulses). Period 0 or 0x7ffff is not a valid measurement. The counter runs on the tach
//! clock (about 1.0105 MHz when set up as Linux does). One revolution lasts `(period + 1) * pulses_per_rev /
//! (N * clock)` seconds, RPM = 60 / that.
//!
//! This stage never writes the block: the clock is turned on and the reset deasserted if they were off (the
//! registers must not be read otherwise), the window length is read back from TACH0 as it is, and a
//! stale overflow flag is only reported, not cleared. If the counter clock is not near 1.01 MHz the RPM is
//! reported as unreliable.

use dt_interface::Tree;
use std::fs;

const BASE: usize = 0x039c_0000;
const MAP_LEN: usize = 0x1000;
const CLK: u32 = 152;
const RST: u32 = 95;
/// Tach counter clock: 38.4 MHz / 38.
const TACH_CLK_HZ: u64 = 1_010_526;
const PULSES_PER_REV: u64 = 2;

const TACH0: usize = 0x0;
const TACH1: usize = 0x4;
const PERIOD_MASK: u32 = 0x7ffff;
const OVERFLOW: u32 = 1 << 24;
const WIN_SHIFT: u32 = 25;

pub struct Tach {
    regs: *const u32,
    clk_hz: u64,
    pulses_per_rev: u64,
}

/// One reading, for the log.
pub struct Reading {
    pub tach0: u32,
    pub tach1: u32,
    pub rpm: Option<u64>,
    pub note: &'static str,
}

fn bpmp(path: &str) -> Option<String> {
    fs::read_to_string(format!("/scheme/bpmp/{path}")).ok()
}

impl Tach {
    /// Find the tachometer for this board; None (with a log line) if it is not there or cannot be read.
    pub fn open(tree: &Tree) -> Option<Tach> {
        let root = tree.find_path("/")?;
        let board = tree.strings(root, "compatible");
        let (base, clk, rst, ppr) = if let Some(n) = find_by_compatible(tree, "nvidia,pwm-tegra194-tachometer") {
            let regs = tree.regs(n);
            let cells = |p: &str| -> Vec<u32> {
                tree.prop(n, p)
                    .map(|v| v.chunks_exact(4).map(|c| u32::from_be_bytes(c.try_into().unwrap())).collect())
                    .unwrap_or_default()
            };
            let (Some(&(b, _)), Some(&c), Some(&r)) = (regs.first(), cells("clocks").get(1), cells("resets").get(1))
            else {
                log::warn!("fand: tachometer node without reg/clocks/resets, no RPM");
                return None;
            };
            (b as usize, c, r, tree.prop_u32(n, "pulse-per-rev").unwrap_or(PULSES_PER_REV as u32) as u64)
        } else if board.iter().any(|c| c.contains("p3668")) {
            (BASE, CLK, RST, PULSES_PER_REV)
        } else {
            log::info!("fand: no tachometer for this board ({board:?}), no RPM");
            return None;
        };

        // The registers may only be read with the clock on and the block out of reset.
        let state = bpmp(&format!("clk/{clk}")).unwrap_or_default();
        log::info!("fand: tach clock {clk}: {}", state.trim());
        if !state.contains("enabled=1") {
            if let Err(e) = fs::write(format!("/scheme/bpmp/clk/{clk}"), "enable") {
                log::warn!("fand: tach clock enable failed ({e}), no RPM");
                return None;
            }
            if let Err(e) = fs::write(format!("/scheme/bpmp/reset/{rst}"), "deassert") {
                log::warn!("fand: tach reset deassert failed ({e}), no RPM");
                return None;
            }
        }
        // The tach counter must run at about 1.01 MHz (38.4 MHz / 38) for the period and RPM maths: ask BPMP for it,
        // once. The clock only feeds the tachometer block. The rate that results is read back and logged.
        let before = bpmp(&format!("clk/{clk}")).unwrap_or_default();
        let want = TACH_CLK_HZ;
        match fs::write(format!("/scheme/bpmp/clk/{clk}"), format!("rate {want}")) {
            Ok(()) => log::info!("fand: tach clock {clk}: asked for {want} Hz (was: {})", before.trim()),
            Err(e) => log::warn!("fand: tach clock {clk}: rate {want} refused ({e}); was: {}", before.trim()),
        }
        let clk_hz = bpmp(&format!("clk/{clk}"))
            .inspect(|s| log::info!("fand: tach clock {clk} now: {}", s.trim()))
            .and_then(|s| {
                s.split_whitespace().find_map(|w| w.strip_prefix("rate=").and_then(|v| v.parse::<u64>().ok()))
            })
            .unwrap_or(0);
        let regs = match unsafe { common::physmap(base, MAP_LEN, common::Prot::RO, common::MemoryType::DeviceMemory) } {
            Ok(p) => p as *const u32,
            Err(e) => {
                log::warn!("fand: tach registers {base:#x}: {e}, no RPM");
                return None;
            }
        };
        let t = Tach { regs, clk_hz, pulses_per_rev: ppr };
        let r = t.read();
        log::info!(
            "fand: tachometer at {base:#x}: clock {clk_hz} Hz, {ppr} pulses/rev, TACH0 {:#010x} TACH1 {:#010x} (window {} pulses)",
            r.tach0, r.tach1, 1u32 << ((r.tach0 >> WIN_SHIFT) & 3)
        );
        if !(900_000..=1_100_000).contains(&clk_hz) {
            log::warn!("fand: tach clock is {clk_hz} Hz, not about 1.01 MHz: RPM values are NOT reliable until it is set (the rate request above did not take)");
        }
        Some(t)
    }

    pub fn read(&self) -> Reading {
        let (tach0, tach1) = unsafe {
            (
                std::ptr::read_volatile(self.regs.add(TACH0 / 4)),
                std::ptr::read_volatile(self.regs.add(TACH1 / 4)),
            )
        };
        let period = (tach0 & PERIOD_MASK) as u64;
        let win = 1u64 << ((tach0 >> WIN_SHIFT) & 3);
        // Bit 24 (overflow) stays set after the counter ran out while the fan was off (board test: TACH0 0x0107ffff at duty 0,
        // then 0x010052e2 once it spun: bit 24 still set, the period valid, TACH1 about half the period = a square wave).
        // So a valid period is used whatever the flag says; the flag only means "stalled" when the period is saturated.
        let (rpm, note) = if period == 0 || period == PERIOD_MASK as u64 {
            if tach0 & OVERFLOW != 0 {
                (Some(0), "overflow and no period: fan stalled or no tach signal")
            } else {
                (None, "period 0/max: no valid measurement")
            }
        } else if self.clk_hz == 0 {
            (None, "tach clock rate unknown")
        } else {
            // seconds per revolution = (period + 1) * pulses_per_rev / (win * clk); rpm = 60 / that
            let rpm = 60 * win * self.clk_hz / ((period + 1) * self.pulses_per_rev);
            (
                Some(rpm),
                if !(900_000..=1_100_000).contains(&self.clk_hz) {
                    "clock off nominal, unreliable"
                } else if tach0 & OVERFLOW != 0 {
                    "overflow flag set (sticky), period valid"
                } else {
                    ""
                },
            )
        };
        Reading { tach0, tach1, rpm, note }
    }
}

/// The L4T name of the node; a live devicetree that has one uses it for the addresses.
fn find_by_compatible(tree: &Tree, compat: &str) -> Option<usize> {
    let n = tree.find_path("/tachometer@39c0000")?;
    tree.strings(n, "compatible").iter().any(|c| *c == compat).then_some(n)
}
