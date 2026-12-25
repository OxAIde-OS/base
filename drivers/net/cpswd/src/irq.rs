//! Ring completion interrupts: ring event (ringacc 0xeb, index = ring) -> global event of the main UDMASS INTA (0xd1) ->
//! virtual interrupt status bit -> interrupt router (0xd5) -> GIC SPI. TI-SCI RM_IRQ_SET builds the routes; the INTA
//! status registers are reached through the kernel call (they need privileged accesses like the other NAVSS windows).
//!
//! Everything is optional: any failing step returns an error and the daemon stays on its 2 ms poll. After set-up the
//! poll tick stays as a slow safety net (and counts what it finds that no interrupt reported).

use std::fs::File;
use std::io::{Read, Write};
use std::thread::sleep;
use std::time::Duration;

use dt_interface::Tree;
use navss_mmio::Op;

use crate::regs::*;
use crate::tisci::{self, Plan};
use crate::Regs;

/// Status bits of our virtual interrupt: 0 = RX completion ring, 1 = TX completion ring.
pub const BITS: u32 = 0b11;

pub struct Irq {
    pub file: File,
    vint: u32,
    /// vint register block
    base: u64,
    pub spi: u32,
    /// The rings whose events are routed.
    events: Vec<u32>,
}

fn irq_cmd(verb: &str, args: &str) -> Result<(), String> {
    tisci::put("/scheme/tisci/irq", &format!("{verb} {args}"))
}

/// J721E main NAVSS interrupt router: `ti,interrupt-ranges` as <output parent-SPI count>*, and the GIC phandle of the
/// control device tree. The parent values are GIC INTIDs (router output 10 -> INTID 74 = SPI cell 42; verified on the
/// board). U-Boot's control tree does not carry the router node, so this is the fallback.
const BUILTIN_RANGES: [u32; 9] = [0x00, 0x40, 0x40, 0x40, 0x1c0, 0x40, 0x80, 0x2a0, 0x40];
const BUILTIN_GIC: u32 = 1;

/// First output index and the GIC SPI cell (INTID - 32) it maps to, from the router's `ti,interrupt-ranges` (<out parent count>*).
fn gic_route(out_start: u32, out_num: u32) -> Result<(u32, u32, u32), String> {
    let mut cells = BUILTIN_RANGES.to_vec();
    let mut gic = BUILTIN_GIC;
    let from_dt = (|| -> Option<(Vec<u32>, u32)> {
        let dtb = dt_interface::read_dtb().ok()?;
        let tree = Tree::parse(&dtb).ok()?;
        let node = tree.find_path("/bus@100000/interrupt-controller@310e0000")?;
        let g = tree.prop_u32(node, "interrupt-parent")?;
        let r = tree.prop(node, "ti,interrupt-ranges")?;
        Some((r.chunks_exact(4).map(|c| u32::from_be_bytes([c[0], c[1], c[2], c[3]])).collect(), g))
    })();
    match from_dt {
        Some((c, g)) => {
            cells = c;
            gic = g;
        }
        None => log::info!("cpswd: using built-in J721E INTR map (no interrupt router node in the device tree)"),
    }
    for t in cells.chunks_exact(3) {
        let (base, parent, count) = (t[0], t[1], t[2]);
        for out in out_start..out_start + out_num {
            if out >= base && out < base + count {
                // The parent field is the GIC INTID (hardware interrupt number); the device tree SPI cell is INTID - 32.
                return Ok((out, parent + (out - base) - 32, gic));
            }
        }
    }
    Err(format!("no router output of {out_start}..+{out_num} is mapped to the GIC (ranges {cells:?})"))
}

/// Read-only view of the GIC distributor state of one SPI (diagnostic).
struct Gicd {
    p: *const u8,
    intid: usize,
}

impl Gicd {
    fn map(gic: u32, spi: u32) -> Option<Gicd> {
        let dtb = dt_interface::read_dtb().ok()?;
        let tree = Tree::parse(&dtb).ok()?;
        let node = tree.by_phandle(gic)?;
        let (addr, _) = *tree.regs(node).first()?;
        let p = unsafe { common::physmap(addr as usize, 0x10000, common::Prot::RO, common::MemoryType::DeviceMemory) }.ok()?;
        Some(Gicd { p: p as *const u8, intid: spi as usize + 32 })
    }
    fn rd(&self, off: usize) -> u32 {
        unsafe { std::ptr::read_volatile(self.p.add(off) as *const u32) }
    }
    /// Every pending SPI word (INTID 32..1023).
    fn pending_all(&self) -> Vec<u32> {
        (1..32).map(|w| self.rd(0x200 + 4 * w)).collect()
    }
    fn pending_diff(&self, before: &[u32], what: &str) {
        let now = self.pending_all();
        let mut changed = false;
        for (i, (b, n)) in before.iter().zip(&now).enumerate() {
            if b != n {
                changed = true;
                log::info!("cpswd: GICD ISPENDR word {} (INTID {}..) {what}: {b:#x} -> {n:#x}", i + 1, (i + 1) * 32);
            }
        }
        if !changed {
            log::info!("cpswd: GICD ISPENDR (all words) {what}: no change");
        }
    }
    fn dump(&self, what: &str) {
        let (w, b) = (self.intid / 32, self.intid % 32);
        let bit = |off: usize| (self.rd(off + 4 * w) >> b) & 1;
        let cfg = (self.rd(0xc00 + 4 * (self.intid / 16)) >> (2 * (self.intid % 16))) & 3;
        let r = self.intid * 8;
        log::info!(
            "cpswd: GICD INTID {} {what}: CTLR {:#x} ISENABLER {} ISPENDR {} ISACTIVER {} ICFGR {:#x} IROUTER {:#x}:{:#x}",
            self.intid,
            self.rd(0),
            bit(0x100),
            bit(0x200),
            bit(0x300),
            cfg,
            self.rd(0x6000 + r + 4),
            self.rd(0x6000 + r)
        );
    }
}

/// Optional (marker file /etc/cpswd-inta-el0-test): ONE EL0 read of the interrupt router's mux control of `out`
/// (cfg base + 4 + 4 * out: bit 16 INT_ENABLE, bits 8:0 input). Printed before the read too (an SError means the
/// router is not reachable from EL0).
fn intr_probe(out: u32, what: &str) {
    if !std::path::Path::new("/etc/cpswd-inta-el0-test").exists() {
        return;
    }
    let off = 4 + 4 * out as usize;
    let p = match unsafe { common::physmap(INTR_BASE as usize, 0x1000, common::Prot::RO, common::MemoryType::DeviceMemory) } {
        Ok(p) => p as *const u8,
        Err(e) => {
            log::warn!("cpswd: INTR EL0 probe: physmap {INTR_BASE:#x}: {e}");
            return;
        }
    };
    eprintln!("cpswd: INTR EL0 probe {what}: reading MUXCNTL_{out} at {:#x} from EL0", INTR_BASE + off as u64);
    let v = unsafe { std::ptr::read_volatile(p.add(off) as *const u32) };
    unsafe { std::arch::asm!("dsb sy", "isb") };
    eprintln!("cpswd: INTR EL0 probe {what}: MUXCNTL_{out} = {v:#x} (INT_ENABLE {}, input {})", (v >> 16) & 1, v & 0x1ff);
    log::info!("cpswd: INTR EL0 probe {what}: MUXCNTL_{out} = {v:#x} (INT_ENABLE {}, input {})", (v >> 16) & 1, v & 0x1ff);
}

/// Log the vint's real-time registers (low words): enable, raw status, masked status.
fn inta_dump(regs: &Regs, base: u64, vint: u32, what: &str) {
    let mut ops = [Op::read(base + VINT_ENABLE_SET), Op::read(base + VINT_STATUS_SET), Op::read(base + VINT_STATUSM)];
    regs.batch(&mut ops);
    log::info!(
        "cpswd: INTA vint {vint} {what}: ENABLE {:#x} STATUS {:#x} STATUSM {:#x}",
        ops[0].value,
        ops[1].value,
        ops[2].value
    );
}

/// Log what the Resource Manager gave this host in the interrupt aggregator and router (all subtypes), once.
fn probe() {
    for (dev, name) in [(DEV_INTA, "inta"), (DEV_INTR, "intr")] {
        for sub in 0..0x20 {
            if let Ok((s, n)) = tisci::range(dev, sub) {
                log::info!("cpswd: rm {name} {dev:#x} subtype {sub:#x}: start {s} num {n}");
            }
        }
    }
}

/// Optional (file /etc/cpswd-inta-el0-test): ONE EL0 read of the vint's masked-status register, printed before and
/// after, to learn whether the INTA registers need the kernel call at all (an SError here means yes). Run last, after
/// the interrupt set-up has been logged.
fn el0_probe(vint: u32) {
    if !std::path::Path::new("/etc/cpswd-inta-el0-test").exists() {
        return;
    }
    let phys = INTA_BASE + u64::from(vint) * 0x1000;
    let p = match unsafe { common::physmap(phys as usize, 0x1000, common::Prot::RW, common::MemoryType::DeviceMemory) } {
        Ok(p) => p as *const u8,
        Err(e) => {
            log::warn!("cpswd: INTA EL0 probe: physmap {phys:#x}: {e}");
            return;
        }
    };
    eprintln!("cpswd: INTA EL0 probe: reading STATUSM of vint {vint} at {:#x} from EL0", phys + VINT_STATUSM);
    let v = unsafe { std::ptr::read_volatile(p.add(VINT_STATUSM as usize) as *const u32) };
    unsafe { std::arch::asm!("dsb sy", "isb") };
    eprintln!("cpswd: INTA EL0 probe: STATUSM = {v:#x}: EL0 can read the INTA registers");
    log::info!("cpswd: INTA EL0 probe: STATUSM = {v:#x}: EL0 can read the INTA registers");
}

pub fn setup(regs: &Regs, plan: &Plan) -> Result<Irq, String> {
    probe();
    let (vint, _) = tisci::range(DEV_INTA, SUBTYPE_IA_VINT)?;
    let (event, nev) = tisci::range(DEV_INTA, SUBTYPE_GLOBAL_EVENT_SEVT)?;
    let (out0, outn) = tisci::range(DEV_INTR, SUBTYPE_IR_OUTPUT)?;
    if nev < 2 {
        return Err(format!("only {nev} global events"));
    }
    let (out, spi, gic) = gic_route(out0, outn)?;
    log::info!("cpswd: interrupt: vint {vint}, global events {event}/{}, router output {out} -> GIC SPI {spi} (phandle {gic})", event + 1);
    let base = INTA_BASE + u64::from(vint) * 0x1000;

    // The kernel interrupt first, so that a route that works is seen.
    let path = format!("/scheme/irq/phandle-{gic}/0,{spi},4");
    let mut file = File::create(&path).map_err(|e| format!("open {path}: {e}"))?;
    let gicd = Gicd::map(gic, spi);
    if let Some(g) = &gicd {
        g.dump("after open");
    }

    // Ring events -> global events -> status bits of the vint (event origin = the ring accelerator, index = ring).
    let mut events = Vec::new();
    let mut ev_cmds: Vec<String> = Vec::new();
    for (bit, ring) in [(0u32, plan.rings[3]), (1u32, plan.rings[1])] {
        let c = format!("src={DEV_RINGACC} idx={ring} ia={DEV_INTA} vint={vint} event={} bit={bit}", event + bit);
        if let Err(e) = irq_cmd("set", &c) {
            for r in &ev_cmds {
                let _ = irq_cmd("release", r);
            }
            return Err(format!("ring event ({c}): {e}"));
        }
        ev_cmds.push(c);
        events.push(ring);
        log::info!("cpswd: ring {ring} event {} -> vint {vint} bit {bit}", event + bit);
    }

    // vint -> router -> GIC. Mux message: src and dst are both the router (input = vint, output = host). Then
    // Linux-style (source = aggregator) and TI-style (core device as destination, sent with the first ring event).
    // Each candidate is tried by raising the virtual interrupt by hand.
    let candidates: [(String, Option<usize>); 1] = [(format!("src={DEV_INTR} idx={vint} dst={DEV_INTR} host={out}"), None)];
    inta_dump(regs, base, vint, "after the ring events");
    intr_probe(out, "before the mux call");
    let mut routed = false;
    let mut kept: Option<String> = None;
    for (n, (c, ev)) in candidates.iter().enumerate() {
        if let Err(e) = irq_cmd("set", c) {
            log::warn!("cpswd: route candidate {n} ({c}): {e}");
            continue;
        }
        log::info!("cpswd: route candidate {n} accepted by the firmware ({c}); testing with a software-raised vint");
        intr_probe(out, "after the mux call");
        regs.wr(base + VINT_ENABLE_SET, 1);
        let snap = gicd.as_ref().map(|g| g.pending_all());
        regs.wr(base + VINT_STATUS_SET, 1);
        if let (Some(g), Some(b)) = (&gicd, &snap) {
            sleep(Duration::from_millis(2));
            g.pending_diff(b, "2 ms after STATUS_SET");
        }
        inta_dump(regs, base, vint, "just after STATUS_SET");
        if let Some(g) = &gicd {
            g.dump("just after STATUS_SET");
        }
        let mut count = [0u8; 8];
        let mut got = false;
        for _ in 0..100 {
            if matches!(file.read(&mut count), Ok(8)) {
                got = true;
                break;
            }
            sleep(Duration::from_millis(1));
        }
        let st = regs.rd(base + VINT_STATUSM);
        inta_dump(regs, base, vint, "after the wait");
        if let Some(g) = &gicd {
            g.dump(if got { "after the interrupt" } else { "after 100 ms" });
            if let Some(b) = &snap {
                g.pending_diff(b, "after the wait");
            }
        }
        regs.wr(base + VINT_STATUS_CLEAR, 1);
        regs.wr(base + VINT_ENABLE_CLEAR, 1);
        if got {
            let _ = file.write(&count);
            log::info!("cpswd: route candidate {n} works: the software-raised vint reached the GIC (masked status {st:#x})");
            routed = true;
            break;
        }
        log::warn!("cpswd: route candidate {n}: no interrupt after 100 ms (masked status {st:#x}); route kept for the traffic test");
        kept = Some(c.clone());
    }
    if !routed {
        // Real ring events instead of a software STATUS_SET: the route stays programmed for 5 s of ordinary traffic.
        if let Some(c) = &kept {
            let snap = gicd.as_ref().map(|g| g.pending_all());
            regs.wr(base + VINT_STATUS_CLEAR, BITS);
            regs.wr(base + VINT_ENABLE_SET, BITS);
            let mut count = [0u8; 8];
            let mut irqs = 0u32;
            for _ in 0..500 {
                if matches!(file.read(&mut count), Ok(8)) {
                    irqs += 1;
                    let _ = file.write(&count);
                }
                sleep(Duration::from_millis(10));
            }
            inta_dump(regs, base, vint, "after 5 s of real traffic");
            if let Some(g) = &gicd {
                g.dump("after 5 s of real traffic");
                if let Some(b) = &snap {
                    g.pending_diff(b, "after 5 s of real traffic");
                }
            }
            log::info!("cpswd: kernel interrupts seen during the 5 s traffic test: {irqs}");
            regs.wr(base + VINT_ENABLE_CLEAR, BITS);
            regs.wr(base + VINT_STATUS_CLEAR, BITS);
            let _ = irq_cmd("release", c);
        }
        for r in &ev_cmds {
            let _ = irq_cmd("release", r);
        }
        return Err("no working vint -> GIC route".into());
    }
    regs.wr(base + VINT_STATUS_CLEAR, BITS);
    regs.wr(base + VINT_ENABLE_SET, BITS);
    el0_probe(vint);
    Ok(Irq { file, vint, base, spi, events })
}

impl Irq {
    /// Clear the status bits (before draining the rings; an event after this raises the interrupt again) and
    /// optionally read what was pending. Returns the masked status when `diag`.
    pub fn clear(&self, regs: &Regs, diag: bool) -> u32 {
        if diag {
            let mut ops = [Op::read(self.base + VINT_STATUSM), Op::write(self.base + VINT_STATUS_CLEAR, BITS)];
            regs.batch(&mut ops);
            ops[0].value
        } else {
            regs.wr(self.base + VINT_STATUS_CLEAR, BITS);
            0
        }
    }

    pub fn vint(&self) -> u32 {
        self.vint
    }
    pub fn events(&self) -> &[u32] {
        &self.events
    }
}
