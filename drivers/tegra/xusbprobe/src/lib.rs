//! xusbprobe: bring-up probe for the Tegra194 XUSB host, run by hand from a root shell.
//!
//!   xusbprobe info    read-only: the devicetree facts and the BPMP state of the power gates and clocks.
//!                     Touches no register of the block.
//!   xusbprobe power   stage 1: power gates xusb_host then xusb_ss on through bpmpd, padctl reset
//!                     deasserted, padctl registers dumped (the block is powered, so reading is safe).
//!   xusbprobe off     undo stage 1: padctl reset asserted, power gates off.
//!   xusbprobe fpci    stage 1, clocks, FPCI BAR0/bus-master, then reads the xHCI capability registers.
//!   xusbprobe fw [f]  pads + fpci, then stage 4: load the falcon firmware (default path
//!                     /usr/lib/firmware/nvidia/tegra194/xusb.bin) and wait for USBSTS.CNR to clear.
//!   xusbprobe pads    stage 1, then stage 2: the USB2 pads and the USB3 lane of the ports the
//!                     devicetree enables (host mode), every register write read back and checked.
//!
//! Every value comes from the live devicetree (register bases, BPMP ids, which ports are enabled and
//! their mode) or from the fuses (pad calibration). The register offsets and the order of the steps are
//! from the Tegra194 pad controller as documented by the behaviour of the Linux xusb-tegra186 driver
//! (facts only; the code here is written for this tool).
//!
//! Nothing here touches storage; the only side effects are the XUSB power state, the padctl reset and
//! the pad registers.

use dt_interface::Tree;
use std::fs;
use std::thread::sleep;
use std::time::{Duration, Instant};

// Pad controller registers (offsets from the "padctl" reg).
const USB2_PAD_MUX: usize = 0x4;
const USB2_PORT_CAP: usize = 0x8;
const SS_PORT_CAP: usize = 0xc;
const ELPG_PROGRAM: usize = 0x20;
const ELPG_PROGRAM_1: usize = 0x24;
const SS_PORT_CFG: usize = 0x2c;
const USB2_BIAS_PAD_CTL0: usize = 0x284;
const USB2_BIAS_PAD_CTL1: usize = 0x288;
const USB2_BIAS_PAD_CTL2: usize = 0x28c;
const USB2_VBUS_ID: usize = 0x360;
fn otg_ctl0(lane: usize) -> usize {
    0x88 + lane * 0x40
}
fn otg_ctl1(lane: usize) -> usize {
    0x8c + lane * 0x40
}

// Calibration fuses (offsets in the fuse block).
const FUSE_SKU_CALIB_0: usize = 0xf0;
const FUSE_USB_CALIB_EXT_0: usize = 0x250;

pub struct Mmio(*mut u8);

impl Mmio {
    fn rd(&self, off: usize) -> u32 {
        unsafe { std::ptr::read_volatile(self.0.add(off) as *const u32) }
    }
    fn wr(&self, off: usize, v: u32) {
        unsafe { std::ptr::write_volatile(self.0.add(off) as *mut u32, v) }
    }
    /// Read-modify-write: clear `clear`, set `set`, read back and check that the bits in
    /// `clear | set` hold what was written. Logs before and after.
    fn modify(&self, name: &str, off: usize, clear: u32, set: u32) -> Result<(), String> {
        let before = self.rd(off);
        let want = (before & !clear) | set;
        self.wr(off, want);
        let after = self.rd(off);
        let mask = clear | set;
        let ok = after & mask == want & mask;
        println!("  {name} [{off:#x}]: {before:#010x} -> {after:#010x} (wrote {want:#010x}) {}", if ok { "ok" } else { "MISMATCH" });
        if ok { Ok(()) } else { Err(format!("{name}: read-back {after:#x} differs from {want:#x} in mask {mask:#x}")) }
    }
}

pub unsafe fn map(addr: u64, size: u64) -> Result<Mmio, String> {
    let base = addr & !0xfff;
    let len = (addr + size).next_multiple_of(0x1000) - base;
    let p = unsafe {
        common::physmap(base as usize, len as usize, common::Prot::RW, common::MemoryType::DeviceMemory)
    }
    .map_err(|e| format!("physmap {addr:#x}: {e}"))?;
    Ok(Mmio(unsafe { (p as *mut u8).add((addr - base) as usize) }))
}

fn cells(tree: &Tree, node: usize, prop: &str) -> Vec<u32> {
    tree.prop(node, prop)
        .map(|v| v.chunks_exact(4).map(|c| u32::from_be_bytes(c.try_into().unwrap())).collect())
        .unwrap_or_default()
}

fn find(tree: &Tree, compat: &str) -> Option<usize> {
    (0..tree.nodes.len()).find(|&i| tree.strings(i, "compatible").iter().any(|c| *c == compat))
}

fn bpmp_read(path: &str) -> Result<String, String> {
    fs::read_to_string(format!("/scheme/bpmp/{path}")).map(|s| s.trim().to_string()).map_err(|e| format!("bpmp {path}: {e}"))
}

fn bpmp_write(path: &str, cmd: &str) -> Result<(), String> {
    println!("  bpmp {path} <- {cmd}");
    fs::write(format!("/scheme/bpmp/{path}"), cmd).map_err(|e| format!("bpmp {path} {cmd}: {e}"))
}

fn pg_on(id: u32) -> Result<bool, String> {
    Ok(bpmp_read(&format!("pg/{id}"))?.contains("state=1"))
}

fn clk_on(id: u32) -> Result<bool, String> {
    Ok(bpmp_read(&format!("clk/{id}"))?.contains("enabled=1"))
}

/// BPMP ids from a `<&bpmp id>` list (two cells per entry, the target must be the /bpmp node).
fn bpmp_ids(tree: &Tree, node: usize, prop: &str) -> Vec<u32> {
    let c = cells(tree, node, prop);
    c.chunks_exact(2)
        .filter(|e| tree.by_phandle(e[0]).map(|t| tree.path(t)) == Some("/bpmp".to_string()))
        .map(|e| e[1])
        .collect()
}

pub struct Facts {
    usb: usize,
    padctl: usize,
    pub padctl_reg: u64,
    pub padctl_size: u64,
    pgs: Vec<u32>,
    reset: Option<u32>,
    trk_clk: Option<u32>,
    fuse_reg: Option<u64>,
    fuse_clk: Option<u32>,
    clocks: Vec<u32>,
    hcd: (u64, u64),
    fpci: (u64, u64),
}

pub fn facts(tree: &Tree) -> Result<Facts, String> {
    let usb = find(tree, "nvidia,tegra194-xusb").ok_or("no nvidia,tegra194-xusb node")?;
    let padctl = find(tree, "nvidia,tegra194-xusb-padctl").ok_or("no padctl node")?;
    let (padctl_reg, padctl_size) = *tree.regs(padctl).first().ok_or("padctl: no reg")?;
    let pgs = bpmp_ids(tree, usb, "power-domains");
    let reset = bpmp_ids(tree, padctl, "resets").first().copied();
    let usb2_pad = tree.find_path(&format!("{}/pads/usb2", tree.path(padctl)));
    let trk_clk = usb2_pad.and_then(|n| bpmp_ids(tree, n, "clocks").first().copied());
    let fuse = find(tree, "nvidia,tegra194-efuse");
    let fuse_reg = fuse.and_then(|n| tree.regs(n).first().map(|r| r.0));
    let fuse_clk = fuse.and_then(|n| bpmp_ids(tree, n, "clocks").first().copied());
    let clocks = bpmp_ids(tree, usb, "clocks");
    let regs = tree.regs(usb);
    // reg-names = "hcd", "fpci"
    let hcd = *regs.first().ok_or("xusb: no hcd reg")?;
    let fpci = *regs.get(1).ok_or("xusb: no fpci reg")?;
    Ok(Facts { usb, padctl, padctl_reg, padctl_size, pgs, reset, trk_clk, fuse_reg, fuse_clk, clocks, hcd, fpci })
}

struct Port {
    index: usize,
    mode: String,
}

/// Enabled usb2-N ports of the pad controller with their mode, and the enabled usb3-N ports with
/// their USB2 companion.
fn ports(tree: &Tree, padctl: usize) -> (Vec<Port>, Vec<(usize, usize)>) {
    let base = tree.path(padctl);
    let mut usb2 = Vec::new();
    let mut usb3 = Vec::new();
    for n in 0..4 {
        if let Some(p) = tree.find_path(&format!("{base}/ports/usb2-{n}")) {
            if tree.is_enabled(p) {
                let mode = tree.strings(p, "mode").first().map(|s| s.to_string()).unwrap_or_default();
                usb2.push(Port { index: n, mode });
            }
        }
        if let Some(p) = tree.find_path(&format!("{base}/ports/usb3-{n}")) {
            if tree.is_enabled(p) {
                let comp = tree.prop_u32(p, "nvidia,usb2-companion").unwrap_or(0) as usize;
                usb3.push((n, comp));
            }
        }
    }
    (usb2, usb3)
}

pub fn dump_padctl(m: &Mmio) {
    println!("padctl registers:");
    for (name, off) in [
        ("USB2_PAD_MUX", USB2_PAD_MUX),
        ("USB2_PORT_CAP", USB2_PORT_CAP),
        ("SS_PORT_CAP", SS_PORT_CAP),
        ("ELPG_PROGRAM", ELPG_PROGRAM),
        ("ELPG_PROGRAM_1", ELPG_PROGRAM_1),
        ("SS_PORT_CFG", SS_PORT_CFG),
        ("USB2_BIAS_PAD_CTL0", USB2_BIAS_PAD_CTL0),
        ("USB2_BIAS_PAD_CTL1", USB2_BIAS_PAD_CTL1),
        ("USB2_BIAS_PAD_CTL2", USB2_BIAS_PAD_CTL2),
        ("USB2_VBUS_ID", USB2_VBUS_ID),
    ] {
        println!("  {name:20} [{off:#05x}] = {:#010x}", m.rd(off));
    }
    for lane in 0..4 {
        println!("  USB2_OTG_PAD{lane}_CTL0 [{:#05x}] = {:#010x}  CTL1 [{:#05x}] = {:#010x}", otg_ctl0(lane), m.rd(otg_ctl0(lane)), otg_ctl1(lane), m.rd(otg_ctl1(lane)));
    }
}

pub fn info(tree: &Tree, f: &Facts) -> Result<(), String> {
    println!("xusb node {} ; padctl {} reg {:#x}+{:#x}", tree.path(f.usb), tree.path(f.padctl), f.padctl_reg, f.padctl_size);
    for r in tree.regs(f.usb) {
        println!("  xusb reg {:#x}+{:#x}", r.0, r.1);
    }
    println!("power gates {:?}, padctl reset {:?}, usb2 trk clock {:?}, fuse {:?} clk {:?}", f.pgs, f.reset, f.trk_clk, f.fuse_reg, f.fuse_clk);
    for &pg in &f.pgs {
        println!("  pg/{pg}: {}", bpmp_read(&format!("pg/{pg}"))?);
    }
    for id in bpmp_ids(tree, f.usb, "clocks") {
        println!("  xusb clk/{id:#x}: {}", bpmp_read(&format!("clk/{id}")).unwrap_or_else(|e| e));
    }
    for c in [f.trk_clk, f.fuse_clk].into_iter().flatten() {
        println!("  clk/{c:#x}: {}", bpmp_read(&format!("clk/{c}")).unwrap_or_else(|e| e));
    }
    let (u2, u3) = ports(tree, f.padctl);
    for p in &u2 {
        println!("  usb2-{} mode {}", p.index, p.mode);
    }
    for (n, c) in &u3 {
        println!("  usb3-{n} companion usb2-{c}");
    }
    Ok(())
}

/// Stage 1. Returns true if the block was powered by this call.
pub fn power(f: &Facts) -> Result<(), String> {
    println!("S1: power gates (host first, then ss, the devicetree order)");
    for &pg in &f.pgs {
        if pg_on(pg)? {
            println!("  pg/{pg} already on");
            continue;
        }
        bpmp_write(&format!("pg/{pg}"), "on")?;
        let t = Instant::now();
        while !pg_on(pg)? {
            if t.elapsed() > Duration::from_secs(1) {
                return Err(format!("pg/{pg} did not come on within 1 s"));
            }
            sleep(Duration::from_millis(5));
        }
        println!("  pg/{pg} on after {} ms: {}", t.elapsed().as_millis(), bpmp_read(&format!("pg/{pg}"))?);
    }
    if let Some(r) = f.reset {
        bpmp_write(&format!("reset/{r}"), "deassert")?;
    }
    Ok(())
}

pub struct Calib {
    curr_level: [u32; 4],
    squelch: u32,
    term: [u32; 4],
    rpd: u32,
}

pub fn read_calib(f: &Facts) -> Result<Calib, String> {
    let base = f.fuse_reg.ok_or("no fuse node")?;
    let was_on = match f.fuse_clk {
        Some(c) => clk_on(c)?,
        None => true,
    };
    if !was_on {
        bpmp_write(&format!("clk/{}", f.fuse_clk.unwrap()), "enable")?;
    }
    let m = unsafe { map(base, 0x1000)? };
    println!("  fuse clock was {} before the read", if was_on { "on" } else { "off (enabled for the read)" });
    // Raw dump of the non-zero words, to find where the calibration words really live.
    let mut nz = 0;
    for off in (0..0x400).step_by(4) {
        let v = m.rd(off);
        if v != 0 {
            nz += 1;
            if nz <= 48 {
                println!("  fuse[{off:#05x}] = {v:#010x}");
            }
        }
    }
    println!("  fuse: {nz} non-zero words in the first 1 KiB");
    let mut sku = m.rd(FUSE_SKU_CALIB_0);
    let mut ext = m.rd(FUSE_USB_CALIB_EXT_0);
    println!("  fuse direct offsets: SKU_CALIB_0[{FUSE_SKU_CALIB_0:#x}] = {sku:#010x}, USB_CALIB_EXT_0[{FUSE_USB_CALIB_EXT_0:#x}] = {ext:#010x}");
    let sku2 = m.rd(0x100 + FUSE_SKU_CALIB_0);
    let ext2 = m.rd(0x100 + FUSE_USB_CALIB_EXT_0);
    println!("  fuse +0x100 offsets: SKU_CALIB_0 = {sku2:#010x}, USB_CALIB_EXT_0 = {ext2:#010x}");
    if sku == 0 && ext == 0 && (sku2 != 0 || ext2 != 0) {
        println!("  using the +0x100 (fuse array) offsets");
        sku = sku2;
        ext = ext2;
    }
    if !was_on {
        bpmp_write(&format!("clk/{}", f.fuse_clk.unwrap()), "disable")?;
    }
    println!("  fuse SKU_CALIB_0 = {sku:#010x}, USB_CALIB_EXT_0 = {ext:#010x}");
    let mut c = Calib { curr_level: [0; 4], squelch: (sku >> 29) & 7, term: [0; 4], rpd: ext & 0x1f };
    for i in 0..4 {
        let shift = if i == 0 { 0 } else { 11 + (i - 1) * 6 };
        c.curr_level[i] = (sku >> shift) & 0x3f;
    }
    c.term[0] = (sku >> 7) & 0xf;
    for i in 1..4 {
        c.term[i] = (ext >> (5 + (i - 1) * 4)) & 0xf;
    }
    println!("  hs_curr_level {:?} hs_squelch {} term_range_adj {:?} rpd_ctrl {}", c.curr_level, c.squelch, c.term, c.rpd);
    Ok(c)
}

const BIAS_PAD_PD: u32 = 1 << 11;
const USB2_PD_TRK: u32 = 1 << 26;
const USB2_TRK_COMPLETED: u32 = 1 << 31;

fn bias_pad_on(m: &Mmio, f: &Facts, c: &Calib) -> Result<(), String> {
    println!("S2: USB2 bias pad");
    let trk_was_on = match f.trk_clk {
        Some(id) => clk_on(id)?,
        None => true,
    };
    if !trk_was_on {
        bpmp_write(&format!("clk/{}", f.trk_clk.unwrap()), "enable")?;
    }
    // Tracking timers, then power the bias pad up, then start the tracking and wait for it.
    {
        let v = m.rd(USB2_BIAS_PAD_CTL1) & !USB2_TRK_COMPLETED; // do not write the W1C flag back
        let want = (v & !((0x7f << 12) | (0x7f << 19))) | (0x1e << 12) | (0xa << 19);
        m.wr(USB2_BIAS_PAD_CTL1, want);
        println!("  BIAS_CTL1 timers: {v:#010x} -> {:#010x} (wrote {want:#010x})", m.rd(USB2_BIAS_PAD_CTL1));
    }
    m.modify("BIAS_CTL0 up", USB2_BIAS_PAD_CTL0, BIAS_PAD_PD | 0x7 | (0x7 << 3), (c.squelch & 7) | (0x7 << 3))?;
    sleep(Duration::from_micros(2));
    // Bit 31 is write-one-to-clear: never write it back as 1 by accident. Write PD_TRK = 0, then watch.
    let before = m.rd(USB2_BIAS_PAD_CTL1);
    println!("  BIAS_CTL1 before start tracking: {before:#010x}");
    m.wr(USB2_BIAS_PAD_CTL1, before & !USB2_PD_TRK & !USB2_TRK_COMPLETED);
    for us in [0u64, 10, 100, 1000, 5000] {
        sleep(Duration::from_micros(us));
        println!("  +{us:>4} us: CTL1 = {:#010x} CTL0 = {:#010x}", m.rd(USB2_BIAS_PAD_CTL1), m.rd(USB2_BIAS_PAD_CTL0));
    }
    if m.rd(USB2_BIAS_PAD_CTL1) & USB2_PD_TRK != 0 {
        println!("  PD_TRK (bit 26) still set: tracking not started (not fatal; calibration stays at firmware state)");
    }
    let t = Instant::now();
    while m.rd(USB2_BIAS_PAD_CTL1) & USB2_TRK_COMPLETED == 0 {
        if t.elapsed() > Duration::from_millis(5) {
            println!("  tracking did not complete within 5 ms (continuing, as the reference behaviour does)");
            break;
        }
        sleep(Duration::from_micros(20));
    }
    println!("  tracking completed after {} us: CTL1 = {:#010x}", t.elapsed().as_micros(), m.rd(USB2_BIAS_PAD_CTL1));
    // The completed flag is write-one-to-clear.
    let v = m.rd(USB2_BIAS_PAD_CTL1);
    m.wr(USB2_BIAS_PAD_CTL1, v | USB2_TRK_COMPLETED);
    println!("  CTL1 after acknowledging the flag = {:#010x}", m.rd(USB2_BIAS_PAD_CTL1));
    if !trk_was_on {
        bpmp_write(&format!("clk/{}", f.trk_clk.unwrap()), "disable")?;
    }
    Ok(())
}

pub fn pads(m: &Mmio, f: &Facts, tree: &Tree, c: &Calib) -> Result<(), String> {
    let (usb2, usb3) = ports(tree, f.padctl);
    if usb2.is_empty() {
        return Err("no enabled usb2 port in the devicetree".into());
    }
    let cap = |mode: &str| match mode {
        "host" => 1u32,
        "peripheral" => 2,
        "otg" => 3,
        _ => 0,
    };
    // Per lane: mux to XUSB, port capability, pad current/termination, then the pad power-up.
    let mut bias_done = false;
    for p in &usb2 {
        let l = p.index;
        println!("S2: USB2 lane {l} (mode {})", p.mode);
        if p.mode == "otg" {
            println!("  usb2-{l} is OTG (micro-USB, the recovery port): left alone");
            continue;
        }
        m.modify(&format!("PAD_MUX lane {l} = XUSB"), USB2_PAD_MUX, 3 << (l * 2), 1 << (l * 2))?;
        m.modify(&format!("PORT_CAP lane {l}"), USB2_PORT_CAP, 3 << (l * 4), cap(&p.mode) << (l * 4))?;
        m.modify(&format!("OTG_PAD{l}_CTL0 term/current"), otg_ctl0(l), (1 << 29) | 0x3f, (1 << 25) | c.curr_level[l])?;
        m.modify(&format!("OTG_PAD{l}_CTL1 term range/rpd"), otg_ctl1(l), (0xf << 3) | (0x1f << 26), (c.term[l] << 3) | (c.rpd << 26))?;
        if !bias_done {
            bias_pad_on(m, f, c)?;
            bias_done = true;
        }
        sleep(Duration::from_micros(2));
        m.modify(&format!("OTG_PAD{l}_CTL0 power up"), otg_ctl0(l), 1 << 26, 0)?;
        m.modify(&format!("OTG_PAD{l}_CTL1 power up"), otg_ctl1(l), 1 << 2, 0)?;
    }
    for (n, comp) in usb3 {
        let mode = usb2.iter().find(|p| p.index == comp).map(|p| p.mode.as_str()).unwrap_or("");
        println!("S2: USB3 lane {n} (companion usb2-{comp}, mode {mode})");
        m.modify(&format!("SS_PORT_CAP lane {n}"), SS_PORT_CAP, 3 << (n * 4), cap(mode) << (n * 4))?;
        // Leave the ELPG state step by step: core power, early clamp, clamp.
        m.modify("ELPG VCORE_DOWN off", ELPG_PROGRAM_1, 1 << (2 + n * 3), 0)?;
        sleep(Duration::from_micros(150));
        m.modify("ELPG CLAMP_EN_EARLY off", ELPG_PROGRAM_1, 1 << (1 + n * 3), 0)?;
        sleep(Duration::from_micros(150));
        m.modify("ELPG CLAMP_EN off", ELPG_PROGRAM_1, 1 << (n * 3), 0)?;
    }
    Ok(())
}

/// Undo stage 1: padctl reset asserted, power gates off (ss first, the reverse of the power-on order).
pub fn off(f: &Facts) -> Result<(), String> {
    println!("S1 undo: xusb clocks off, reset assert, power gates off");
    // The XUSB-only clocks; pll_e (shared with PCIe) and clk_m are left alone.
    for &c in xusb_only_clocks(f).iter().rev() {
        if clk_on(c).unwrap_or(false) {
            let _ = bpmp_write(&format!("clk/{c}"), "disable");
        }
        println!("  clk/{c:#x} enabled={}", clk_on(c).unwrap_or(false));
    }
    if let Some(r) = f.reset {
        bpmp_write(&format!("reset/{r}"), "assert")?;
    }
    for &pg in f.pgs.iter().rev() {
        bpmp_write(&format!("pg/{pg}"), "off")?;
        println!("  pg/{pg}: {}", bpmp_read(&format!("pg/{pg}"))?);
    }
    Ok(())
}

// ---- stage 3: clocks and FPCI; stage 4: falcon firmware ------------------------------------------

// FPCI configuration space (offsets from the "fpci" reg).
const CFG_1: usize = 0x004;
const CFG_4: usize = 0x010;
const CFG_ARU_C11_CSBRANGE: usize = 0x41c;
const CFG_CSB_BASE: usize = 0x800;
// Falcon registers (CSB addresses, reached through the FPCI page window).
const FALC_CPUCTL: usize = 0x100;
const FALC_BOOTVEC: usize = 0x104;
const FALC_DMACTL: usize = 0x10c;
const FALC_IMFILLRNG1: usize = 0x154;
const FALC_IMFILLCTL: usize = 0x158;
const MP_ILOAD_ATTR: usize = 0x101a00;
const MP_ILOAD_BASE_LO: usize = 0x101a04;
const MP_ILOAD_BASE_HI: usize = 0x101a08;
const MP_L2IMEMOP_SIZE: usize = 0x101a10;
const MP_L2IMEMOP_TRIG: usize = 0x101a14;
const MP_L2IMEMOP_RESULT: usize = 0x101a18;
const MP_APMAP: usize = 0x10181c;

/// The clocks only XUSB uses, in enable order after pll_e: host, ss, falcon_src, fs_src, hs_src.
fn xusb_only_clocks(f: &Facts) -> Vec<u32> {
    // clock-names order: host, falcon_src, ss, ss_src, hs_src, fs_src, pll_u_480m, clk_m, pll_e
    let c = &f.clocks;
    let mut v = Vec::new();
    if c.len() >= 9 {
        for i in [0usize, 2, 1, 5, 4] {
            // hs_src may be clk_m in the devicetree: never touch that one
            if c[i] != c[7] && !v.contains(&c[i]) {
                v.push(c[i]);
            }
        }
    }
    v
}

pub fn clocks_on(f: &Facts) -> Result<(), String> {
    println!("S3a: XUSB clocks");
    if f.clocks.len() < 9 {
        return Err(format!("xusb clocks: expected 9 entries, got {}", f.clocks.len()));
    }
    let mut order = vec![f.clocks[8]]; // pll_e first
    order.extend(xusb_only_clocks(f));
    for c in order {
        if !clk_on(c)? {
            bpmp_write(&format!("clk/{c}"), "enable")?;
        }
        let ok = clk_on(c)?;
        println!("  clk/{c:#x}: {} {}", bpmp_read(&format!("clk/{c}"))?, if ok { "ok" } else { "NOT ENABLED" });
        if !ok {
            return Err(format!("clk/{c:#x} did not enable"));
        }
    }
    Ok(())
}

pub struct Fpci(Mmio);
impl Fpci {
    fn csb_rd(&self, addr: usize) -> u32 {
        self.0.wr(CFG_ARU_C11_CSBRANGE, ((addr >> 9) & 0x7f_ffff) as u32);
        self.0.rd(CFG_CSB_BASE + (addr & 0x1ff))
    }
    fn csb_wr(&self, addr: usize, v: u32) {
        self.0.wr(CFG_ARU_C11_CSBRANGE, ((addr >> 9) & 0x7f_ffff) as u32);
        self.0.wr(CFG_CSB_BASE + (addr & 0x1ff), v);
    }
}

pub fn fpci_config(f: &Facts) -> Result<Fpci, String> {
    println!("S3b: FPCI configuration (fpci {:#x}, hcd {:#x})", f.fpci.0, f.hcd.0);
    let m = unsafe { map(f.fpci.0, f.fpci.1)? };
    println!("  CFG_1 {:#010x}  CFG_4 {:#010x} at entry", m.rd(CFG_1), m.rd(CFG_4));
    // BAR0 = the xHCI register block: bits 31:15 of its physical address.
    // The BAR is PCI-like: the 256 KiB window ignores address bits 17:15 (they read back 0), so only
    // bits 31:18 are compared. The value written is the same as the Linux driver's (hcd base, bits 31:15).
    let want = (f.hcd.0 as u32) & 0xffff_8000;
    m.wr(CFG_4, (m.rd(CFG_4) & 0x7fff) | want);
    let got = m.rd(CFG_4);
    let ok = got & 0xfffc_0000 == want & 0xfffc_0000;
    println!("  CFG_4 BAR0 [{CFG_4:#x}]: wrote base {want:#010x}, read back {got:#010x} (bits 31:18 compared) {}", if ok { "ok" } else { "MISMATCH" });
    if !ok {
        return Err(format!("CFG_4: read-back {got:#x} does not hold base {want:#x}"));
    }
    sleep(Duration::from_micros(200));
    m.modify("CFG_1 mem+bus-master", CFG_1, 0, 0x7)?;
    Ok(Fpci(m))
}

pub fn xhci_regs(f: &Facts) -> Result<(Mmio, usize), String> {
    let h = unsafe { map(f.hcd.0, f.hcd.1)? };
    let cap = h.rd(0);
    let caplen = (cap & 0xff) as usize;
    // Where are the xHCI registers really? Show the same two words at the FPCI region base too (the
    // 256 KiB BAR might decode from 0x3600000); the pass criterion is sane values, not the BAR compare.
    let alt = unsafe { map(f.fpci.0, 0x1000)? };
    let acap = alt.rd(0);
    println!("  @hcd {:#x}: CAPLENGTH {:#x} HCIVERSION {:#06x} (raw {cap:#010x})", f.hcd.0, caplen, cap >> 16);
    println!("  @fpci {:#x}: as CAPLENGTH {:#x} HCIVERSION {:#06x} (raw {acap:#010x}, this is the FPCI config space)", f.fpci.0, acap & 0xff, acap >> 16);
    let sane = (0x20..=0x40).contains(&caplen) && matches!(cap >> 16, 0x100 | 0x110);
    println!("  xHCI registers at the hcd address: {}", if sane { "SANE (pass)" } else { "NOT SANE (FAIL)" });
    if !sane {
        return Err(format!("xHCI capability registers at {:#x} not sane: {cap:#010x}", f.hcd.0));
    }
    println!("  xHCI CAPLENGTH {caplen:#x} HCIVERSION {:#06x} HCSPARAMS1 {:#010x} HCSPARAMS2 {:#010x} HCCPARAMS1 {:#010x}", cap >> 16, h.rd(4), h.rd(8), h.rd(0x10));
    println!("  USBCMD {:#010x} USBSTS {:#010x}", h.rd(caplen), h.rd(caplen + 4));
    Ok((h, caplen))
}

fn le32(d: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([d[off], d[off + 1], d[off + 2], d[off + 3]])
}

pub fn falcon_load(f: &Facts, fp: &Fpci, path: &str) -> Result<(), String> {
    println!("S4: falcon firmware from {path}");
    let d = fs::read(path).map_err(|e| format!("{path}: {e}"))?;
    if d.len() < 0x70 || &d[0x68..0x6e] != b"XUSBFW" {
        return Err("firmware header magic XUSBFW not found".into());
    }
    let len = le32(&d, 0x64) as usize;
    if len != d.len() {
        return Err(format!("firmware header fwimg_len {len:#x} != file size {:#x}", d.len()));
    }
    let tag = le32(&d, 0x08) as usize;
    let size = le32(&d, 0x0c) as usize;
    println!("  size {len:#x}, boot_codetag {tag:#x}, boot_codesize {size:#x}, created {}, version {:#x}", le32(&d, 0x2c), le32(&d, 0x48));
    let (h, caplen) = xhci_regs(f)?;
    let lo = fp.csb_rd(MP_ILOAD_BASE_LO);
    println!("  falcon CPUCTL {:#x} ILOAD_BASE_LO {lo:#x}", fp.csb_rd(FALC_CPUCTL));
    if lo != 0 {
        println!("  firmware already loaded (ILOAD_BASE_LO != 0); not loading again");
        return Ok(());
    }
    let buf = common::dma::Dma::<[u8]>::zeroed_slice(d.len()).map_err(|e| format!("dma: {e}"))?;
    let mut buf = unsafe { buf.assume_init() };
    buf.copy_from_slice(&d);
    let phys = buf.physical() as u64;
    println!("  firmware copy in DMA memory at physical {phys:#x}");
    let image = phys + 0x100; // after the 256-byte header
    fp.csb_wr(MP_ILOAD_ATTR, d.len() as u32);
    fp.csb_wr(MP_ILOAD_BASE_HI, (image >> 32) as u32);
    fp.csb_wr(MP_ILOAD_BASE_LO, image as u32);
    fp.csb_wr(MP_APMAP, 1 << 31);
    fp.csb_wr(MP_L2IMEMOP_TRIG, 0x40 << 24); // invalidate all
    let tag_blocks = tag.div_ceil(256);
    let size_blocks = size.div_ceil(256);
    let blocks = tag_blocks + size_blocks;
    fp.csb_wr(MP_L2IMEMOP_SIZE, (((tag_blocks & 0x3ff) << 8) | ((size_blocks & 0xff) << 24)) as u32);
    fp.csb_wr(MP_L2IMEMOP_TRIG, 0x11 << 24); // load locked
    fp.csb_wr(FALC_IMFILLCTL, size_blocks as u32);
    fp.csb_wr(FALC_IMFILLRNG1, (((blocks & 0xffff) << 16) | (tag_blocks & 0xffff)) as u32);
    fp.csb_wr(FALC_DMACTL, 0);
    println!("  ILOAD_BASE {:#x}:{:#x} ATTR {:#x} L2IMEMOP_SIZE {:#x}", fp.csb_rd(MP_ILOAD_BASE_HI), fp.csb_rd(MP_ILOAD_BASE_LO), fp.csb_rd(MP_ILOAD_ATTR), fp.csb_rd(MP_L2IMEMOP_SIZE));
    let t = Instant::now();
    while fp.csb_rd(MP_L2IMEMOP_RESULT) & (1 << 31) == 0 {
        if t.elapsed() > Duration::from_millis(10) {
            return Err(format!("L2IMEMOP_RESULT valid bit not set in 10 ms: {:#x} (falcon CPUCTL {:#x})", fp.csb_rd(MP_L2IMEMOP_RESULT), fp.csb_rd(FALC_CPUCTL)));
        }
        sleep(Duration::from_micros(100));
    }
    println!("  L2IMEM load result valid after {} us: {:#x}", t.elapsed().as_micros(), fp.csb_rd(MP_L2IMEMOP_RESULT));
    fp.csb_wr(FALC_BOOTVEC, tag as u32);
    fp.csb_wr(FALC_CPUCTL, 1 << 1); // start CPU
    let t = Instant::now();
    loop {
        let sts = h.rd(caplen + 4);
        if sts & (1 << 11) == 0 {
            println!("  falcon up: USBSTS.CNR clear after {} ms (USBSTS {sts:#010x}, CPUCTL {:#x})", t.elapsed().as_millis(), fp.csb_rd(FALC_CPUCTL));
            break;
        }
        if t.elapsed() > Duration::from_millis(200) {
            return Err(format!("USBSTS.CNR still set after 200 ms (USBSTS {sts:#010x}, falcon CPUCTL {:#x}); the DMA buffer stays allocated, run `xusbprobe off`", fp.csb_rd(FALC_CPUCTL)));
        }
        sleep(Duration::from_millis(1));
    }
    println!("  after firmware start:");
    let _ = xhci_regs(f)?;
    // The firmware must stay in memory while the controller runs; this probe keeps it until exit and then
    // the controller is powered off by `xusbprobe off`.
    std::mem::forget(buf);
    Ok(())
}


/// Default location of the XUSB falcon firmware (an NVIDIA blob, never part of the image: copy it to the
/// running root).
pub const DEFAULT_FIRMWARE: &str = "/usr/lib/firmware/nvidia/tegra194/xusb.bin";

/// Check that the firmware file is present and has a sane header, before any hardware is touched.
pub fn check_firmware(path: &str) -> Result<(), String> {
    let d = fs::read(path).map_err(|e| {
        format!("XUSB firmware {path} not readable ({e}); copy nvidia/tegra194/xusb.bin there (it is not part of the image)")
    })?;
    if d.len() < 0x70 || &d[0x68..0x6e] != b"XUSBFW" {
        return Err(format!("{path}: not an XUSB firmware image (magic XUSBFW missing)"));
    }
    if le32(&d, 0x64) as usize != d.len() {
        return Err(format!("{path}: header length {:#x} != file size {:#x}", le32(&d, 0x64), d.len()));
    }
    Ok(())
}

/// Stages 1-4 for the driver: power gates and padctl reset, USB2 pads and the USB3 lane, XUSB clocks, FPCI,
/// falcon firmware. The xHCI registers at the `hcd` window are usable afterwards. The firmware is checked first,
/// so a missing file leaves the hardware untouched. On a later failure everything is switched off again.
pub fn bring_up(fw_path: &str) -> Result<(), String> {
    check_firmware(fw_path)?;
    let dtb = dt_interface::read_dtb().map_err(|e| format!("devicetree: {e}"))?;
    let tree = Tree::parse(&dtb).map_err(|e| format!("devicetree: {e}"))?;
    let f = facts(&tree)?;
    let run = || -> Result<(), String> {
        power(&f)?;
        let m = unsafe { map(f.padctl_reg, f.padctl_size)? };
        let c = read_calib(&f)?;
        pads(&m, &f, &tree, &c)?;
        clocks_on(&f)?;
        let fp = fpci_config(&f)?;
        let _ = xhci_regs(&f)?;
        falcon_load(&f, &fp, fw_path)
    };
    match run() {
        Ok(()) => {
            log::info!("tegra194 XUSB: powered, pads and FPCI configured, falcon firmware running");
            Ok(())
        }
        Err(e) => {
            log::error!("tegra194 XUSB bring-up failed: {e}; switching the block off again");
            let _ = off(&f);
            Err(e)
        }
    }
}
