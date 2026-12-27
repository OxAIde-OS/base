//! `udma-test`: run by hand on the AI-64, as root, after tiscid is up. Step 2 of the CPSW2G work:
//! configures one UDMAP TX channel, one RX channel with its flow and four rings (all through the
//! Resource Manager calls of tiscid), pairs the channels with the MCU CPSW2G PSI-L threads, enables
//! them, looks at the real-time registers, then tears everything down again. No packets are sent.
//!
//! usage: `udma-test [probe|cfg|cfg2|cfg3 [rt|proxy|fifo]|full] [tchan rchan flow]` (`cfg`: TI-SCI config + ring read-back + teardown, no RT access; default `probe`: power the devices and only READ the
//! capability, channel RT and ring RT registers, one by one with a trail on stderr; `full` does the whole set-up)
//!
//! (old usage line follows) `udma-test [tchan rchan flow]` (defaults 2 2 48: the A72 host's ranges on this board; the
//! completion rings are GP rings 96 and 97). Prints `UDMA-TEST RESULT: PASS` or `FAIL`.
//!
//! Register facts: J721E TRM (UDMAP and ring accelerator chapters); the channel enable/teardown
//! order and the ring doorbell/occupancy registers were cross-checked against U-Boot's `k3-udma.c`
//! and `k3-navss-ringacc.c` (GPL, facts only).
//! - UDMAP gcfg 0x285c0000: CAP2 @0x28 (tchan count bits 8:0, echan 17:9, rchan 26:18), CAP3 @0x2c (rflows 13:0)
//! - tchanrt 0x2aa00000 / rchanrt 0x2a800000, one 0x1000 page per channel: CTL @0x0 (EN b31, TDOWN b30,
//!   ERROR b0), PEER_RT_EN @0x220 (ENABLE b31, TEARDOWN b30)
//! - ringacc rt 0x2b800000, one 0x1000 page per ring: DB @0x10, OCC @0x18
//! - PSI-L thread ids on the MCU UDMAP: tchan n = 0x6000 + n (source), rchan n = (0x6000 + n) | 0x8000
//!   (destination); MCU CPSW2G: source thread 0x7000, destination thread 0xf000 (= 0x7000 | 0x8000)

use std::fs::OpenOptions;
use std::io::Write;
use std::ptr;
use std::thread::sleep;
use std::time::Duration;

use common::dma::Dma;

/// Unbuffered (stderr), so that a crash leaves a trail.
macro_rules! say {
    ($($a:tt)*) => {{ eprintln!($($a)*); }};
}

const GCFG: u64 = 0x285c_0000;
const TCHANRT: u64 = 0x2aa0_0000;
const RCHANRT: u64 = 0x2a80_0000;
const RINGRT: u64 = 0x2b80_0000;

const UDMA_PSIL_BASE: u32 = 0x6000;
const CPSW_SRC: u32 = 0x7000;
const CPSW_DST: u32 = 0xf000;

const RT_CTL: usize = 0x0;
const RT_PEER_EN: usize = 0x220;
const CTL_EN: u32 = 1 << 31;
const CTL_TDOWN: u32 = 1 << 30;
const PEER_ENABLE: u32 = 1 << 31;
const PEER_TDOWN: u32 = 1 << 30;
const RING_OCC: usize = 0x18;

const RING_COUNT: u32 = 16;
const RING_BYTES: u64 = 0x100; // 16 elements of 8 bytes, spaced 256 bytes apart in one DMA page
/// Host packet descriptor with EPIB and 16 bytes of PS data, 64-byte aligned: 128 bytes = 32 words.
const FETCH_WORDS: u32 = 32;

/// A mapped register page: the physical address is printed before every access, so that after a bus error
/// the last line on the console names the faulting address.
#[derive(Clone, Copy)]
struct Mmio {
    phys: u64,
    p: *mut u8,
}

fn map(addr: u64, size: u64) -> Result<Mmio, String> {
    let base = addr & !0xfff;
    let len = (addr + size).next_multiple_of(0x1000) - base;
    let p = unsafe { common::physmap(base as usize, len as usize, common::Prot::RW, common::MemoryType::DeviceMemory) }
        .map_err(|e| format!("physmap {addr:#x}: {e}"))?;
    Ok(Mmio { phys: addr, p: unsafe { (p as *mut u8).add((addr - base) as usize) } })
}

/// Register read with the address announced first, followed by a barrier (a bus error is then taken here).
fn rd(m: Mmio, off: usize) -> u32 {
    say!("  mmio read  {:#x}", m.phys + off as u64);
    rd_quiet(m, off)
}

/// The NAVSS run-time pages cannot be touched from EL0 (the interconnect rejects the unprivileged access with
/// an SError): such an `Mmio` has a null pointer and every access goes through the kernel's batched call.
fn kernel() -> &'static navss_mmio::Navss {
    static K: std::sync::OnceLock<navss_mmio::Navss> = std::sync::OnceLock::new();
    K.get_or_init(|| navss_mmio::Navss::open().expect("open /scheme/sys/navss_mmio (root, kernel with navss_mmio)"))
}
fn kmap(phys: u64) -> Mmio {
    Mmio { phys, p: ptr::null_mut() }
}
fn rd_quiet(m: Mmio, off: usize) -> u32 {
    if m.p.is_null() {
        return kernel().read(m.phys + off as u64).expect("navss_mmio read");
    }
    let v = unsafe { ptr::read_volatile(m.p.add(off) as *const u32) };
    unsafe { std::arch::asm!("dsb sy", "isb") };
    v
}
fn wr(m: Mmio, off: usize, v: u32) {
    say!("  mmio write {:#x} <- {v:#x}", m.phys + off as u64);
    if m.p.is_null() {
        kernel().write(m.phys + off as u64, v).expect("navss_mmio write");
        return;
    }
    unsafe {
        ptr::write_volatile(m.p.add(off) as *mut u32, v);
        std::arch::asm!("dsb sy", "isb");
    }
}

fn put(path: &str, cmd: &str) -> Result<(), String> {
    let mut f = OpenOptions::new().write(true).open(path).map_err(|e| format!("open {path}: {e}"))?;
    f.write_all(cmd.as_bytes()).map_err(|e| format!("{path} <- {cmd}: {e}"))
}

/// The MCU NAVSS (0xe8), ringacc (0xeb), UDMAP (0xec) and CPSW2G (0x12) TI-SCI devices. U-Boot leaves them
/// powered, but ExitBootServices-style hand-over may switch them off: on step 2's first run the first
/// UDMAP MMIO access ended in an asynchronous SError. Nothing is touched before all four report `hw=1`.
const DEVICES: [u32; 4] = [0xe8, 0xeb, 0xec, 0x12];

fn power_up() -> Result<(), String> {
    for id in DEVICES {
        let path = format!("/scheme/tisci/dev/{id}");
        say!("power: device {id:#x} before: {}", std::fs::read_to_string(&path).map(|t| t.trim().to_string()).unwrap_or_else(|e| e.to_string()));
        put(&path, "on")?;
    }
    for id in DEVICES {
        let path = format!("/scheme/tisci/dev/{id}");
        let mut state = String::new();
        for _ in 0..100 {
            state = std::fs::read_to_string(&path).map_err(|e| format!("{path}: {e}"))?;
            if state.contains("hw=1") {
                break;
            }
            sleep(Duration::from_millis(5));
        }
        say!("power: device {id:#x} after: {}", state.trim());
        if !state.contains("hw=1") {
            return Err(format!("device {id:#x} is not on ({}); not touching any register", state.trim()));
        }
    }
    // The CPSW2G functional clock (device 0x12, clock 0x16): needed for its PSI-L threads to answer.
    put("/scheme/tisci/clk/0x12/0x16", "enable")?;
    say!("power: cpsw fck: {}", std::fs::read_to_string("/scheme/tisci/clk/0x12/0x16").unwrap_or_default().trim());
    Ok(())
}

#[derive(Default)]
struct Done {
    rings: [bool; 4],
    tchan_cfg: bool,
    rchan_cfg: bool,
    flow: bool,
    pair_tx: bool,
    pair_rx: bool,
    tx_en: bool,
    rx_en: bool,
}

struct Ctx {
    tchan: u32,
    rchan: u32,
    flow: u32,
    rings: [u32; 4], // tx submit, tx completion, rx free (fdq), rx completion
    ring_phys: [u64; 4],
    tx_src: u32,
    rx_dst: u32,
}

fn wait_clear(p: Mmio, off: usize, mask: u32) -> bool {
    for _ in 0..200 {
        if rd_quiet(p, off) & mask == 0 {
            return true;
        }
        sleep(Duration::from_millis(1));
    }
    false
}


/// K3 firewall permission register: bits 0-3 secure priv W/R/C/D, 4-7 secure user, 8-11 non-secure priv,
/// 12-15 non-secure user; bits 16-23 priv-ID (layout as in U-Boot's k3-security.h, GPL: facts only).
fn decode_perm(p: u32) -> String {
    let mut out = format!("id {:#x}", (p >> 16) & 0xff);
    for (i, name) in ["S-priv", "S-user", "NS-priv", "NS-user"].iter().enumerate() {
        let n = (p >> (4 * i)) & 0xf;
        out.push_str(&format!(" {name}:{}{}{}{}", if n & 2 != 0 { "r" } else { "-" }, if n & 1 != 0 { "w" } else { "-" }, if n & 4 != 0 { "c" } else { "-" }, if n & 8 != 0 { "d" } else { "-" }));
    }
    out
}

fn hexval(t: &str) -> u64 {
    u64::from_str_radix(t.trim_start_matches("0x"), 16).unwrap_or(0)
}

/// One scan line -> (id, control, perms, start, end).
fn parse_fwl(line: &str) -> Option<(u32, u32, [u32; 3], u64, u64)> {
    let id = hexval(line.strip_prefix("fwl ")?.split(' ').next()?) as u32;
    let field = |k: &str| line.split(k).nth(1).map(|r| r.split(|c: char| c == ' ' || c == ',' || c == ']').next().unwrap_or("0"));
    let perm = line.split("perm=[").nth(1)?.split(']').next()?;
    let mut it = perm.split(',').map(hexval);
    Some((id, hexval(field("control=")?) as u32, [it.next()? as u32, it.next()? as u32, it.next()? as u32], hexval(field("start=")?), hexval(field("end=")?)))
}

fn fwl_scan() -> String {
    std::fs::read_to_string("/scheme/tisci/fwl/scan").unwrap_or_default()
}

/// Prints the firewalls whose entry changed between the two scans, plus every firewall whose range (the
/// scan values read as 16-byte units, as the 0x9ca/0x9cb entries suggest, and also literally) lies in the
/// MCU NAVSS channel/ring RT windows, decoded.
fn report_fwls(before: &str, after: &str) {
    let old: std::collections::HashMap<u32, &str> = before.lines().filter_map(|l| parse_fwl(l).map(|e| (e.0, l))).collect();
    let mut changed = 0;
    for l in after.lines() {
        let Some((id, ctl, perm, start, end)) = parse_fwl(l) else { continue };
        let diff = old.get(&id).map_or(true, |o| *o != l);
        let in_rt = |a: u64| (0x2a80_0000..0x2c00_0000).contains(&a);
        let rt = in_rt(start * 16) || in_rt(start);
        if diff || rt {
            changed += diff as u32;
            say!(
                "fwl {id:#x}{}: control {ctl:#x} start {start:#x} end {end:#x} (x16: {:#x}..{:#x}) perm0 [{}] perm1 [{}] perm2 [{}]",
                if diff { " CHANGED" } else { "" },
                start * 16,
                end * 16 + 15,
                decode_perm(perm[0]),
                decode_perm(perm[1]),
                decode_perm(perm[2])
            );
        }
    }
    say!("firewall entries changed by the configuration: {changed}");
}

fn setup(c: &Ctx, done: &mut Done, trt: Mmio, rrt: Mmio, ring_rt: &[Mmio; 4]) -> Result<(), String> {
    let fwl_before = fwl_scan();
    say!("firewall scan before the configuration: {} entries", fwl_before.lines().count());
    for i in 0..4 {
        put(
            &format!("/scheme/tisci/ring/{}", c.rings[i]),
            &format!("cfg addr={:#x} count={RING_COUNT} mode=0 size=1", c.ring_phys[i]),
        )?;
        done.rings[i] = true;
    }
    say!("rings configured through TI-SCI (all ACKed): {:?}", c.rings);
    put(&format!("/scheme/tisci/tchan/{}", c.tchan), &format!("cfg type=2 fetch={FETCH_WORDS} cq={}", c.rings[1]))?;
    done.tchan_cfg = true;
    put(
        &format!("/scheme/tisci/rchan/{}", c.rchan),
        &format!("cfg type=2 fetch={FETCH_WORDS} cq={} flow={}", c.rings[3], c.flow),
    )?;
    done.rchan_cfg = true;
    put(
        &format!("/scheme/tisci/flow/{}", c.flow),
        &format!("cfg dest={} fdq={} einfo=1 psinfo=1", c.rings[3], c.rings[2]),
    )?;
    done.flow = true;
    say!("tchan {} / rchan {} / flow {} configured", c.tchan, c.rchan, c.flow);
    put("/scheme/tisci/psil", &format!("pair src={:#x} dst={CPSW_DST:#x}", c.tx_src))?;
    done.pair_tx = true;
    put("/scheme/tisci/psil", &format!("pair src={CPSW_SRC:#x} dst={:#x}", c.rx_dst))?;
    done.pair_rx = true;
    say!("PSI-L paired: tx {:#x} -> {CPSW_DST:#x}, rx {CPSW_SRC:#x} -> {:#x}", c.tx_src, c.rx_dst);

    report_fwls(&fwl_before, &fwl_scan());
    if std::env::args().any(|a| a == "cfg2") {
        // Diagnostic: the same read that faults from EL0 (ring 2 OCC), done by the kernel at EL1 (through the kernel call sys:navss_mmio;
        // the same read that works at EL1). Left in as a diagnostic: it needs a kernel with navss_mmio.
        let addr = 0x2b80_0000u64 + 0x1000 * u64::from(c.rings[0]) + 0x18;
        say!("EL1 peek of {addr:#x} (ring {} OCC) via /scheme/sys/navss_mmio ...", c.rings[0]);
        let r = kernel().read(addr).map(|v| format!("{v:#x}")).unwrap_or_else(|e| format!("error {e}"));
        say!("EL1 peek result: {}", r.trim());
        let addr = 0x2aa0_0000u64 + 0x1000 * u64::from(c.tchan);
        say!("EL1 peek of {addr:#x} (tchanrt CTL) ...");
        let r = kernel().read(addr).map(|v| format!("{v:#x}")).unwrap_or_else(|e| format!("error {e}"));
        say!("EL1 peek result: {}", r.trim());
    }
    if std::env::args().any(|a| a == "cfg3") {
        // Which windows may EL0 use? EL1 peek first (sys:navss_mmio), then ONE EL0 read of the same word.
        let which = std::env::args().find(|a| ["rt", "proxy", "fifo"].contains(&a.as_str())).unwrap_or_else(|| "rt".into());
        let addr = match which.as_str() {
            "proxy" => 0x2a50_0000u64,
            "fifo" => 0x2b00_0000u64 + 0x1000 * u64::from(c.rings[0]),
            _ => 0x2b80_0000u64 + 0x1000 * u64::from(c.rings[0]) + 0x18,
        };
        say!("cfg3 [{which}]: EL1 peek of {addr:#x}");
        let r = kernel().read(addr).map(|v| format!("{v:#x}")).unwrap_or_else(|e| format!("error {e}"));
        say!("cfg3 [{which}]: EL1 peek result {}", r.trim());
        let m = map(addr & !0xfff, 0x1000)?;
        say!("cfg3 [{which}]: now ONE EL0 read of {addr:#x}");
        let v = rd(Mmio { phys: m.phys, p: m.p }, (addr & 0xfff) as usize);
        say!("cfg3 [{which}]: EL0 read OK: {v:#x}");
    }
    if args_cfg_only() {
        say!("cfg mode: TI-SCI configuration only, the RT pages are not touched");
        return Ok(());
    }
    // All TI-SCI configuration is done and ACKed; only now are the RT pages of exactly these rings and
    // channels touched (the Resource Manager opens their firewalls when it configures them).
    say!("step: all TI-SCI configuration ACKed; reading the RT pages of the configured rings and channels");
    for (i, r) in ring_rt.iter().enumerate() {
        say!("ring {} occupancy {}", c.rings[i], rd(*r, RING_OCC));
    }
    say!("tchanrt CTL {:#x} PEER {:#x}", rd(trt, RT_CTL), rd(trt, RT_PEER_EN));
    say!("rchanrt CTL {:#x} PEER {:#x}", rd(rrt, RT_CTL), rd(rrt, RT_PEER_EN));
    say!("step: enabling the channels");
    // Clear any stale state (as U-Boot's stop_hard), then enable: RX channel first, TX peer before TX channel.
    // One kernel call for the whole sequence (the writes are ordered; the kernel puts barriers around it).
    let mut seq = [
        navss_mmio::Op::write(trt.phys + RT_CTL as u64, 0),
        navss_mmio::Op::write(trt.phys + RT_PEER_EN as u64, 0),
        navss_mmio::Op::write(rrt.phys + RT_PEER_EN as u64, 0),
        navss_mmio::Op::write(rrt.phys + RT_CTL as u64, 0),
        navss_mmio::Op::write(rrt.phys + RT_CTL as u64, CTL_EN),
        navss_mmio::Op::write(rrt.phys + RT_PEER_EN as u64, PEER_ENABLE),
        navss_mmio::Op::write(trt.phys + RT_PEER_EN as u64, PEER_ENABLE),
        navss_mmio::Op::write(trt.phys + RT_CTL as u64, CTL_EN),
    ];
    done.rx_en = true;
    done.tx_en = true;
    kernel().batch(&mut seq).map_err(|e| format!("navss_mmio enable batch: {e}"))?;
    sleep(Duration::from_millis(100));
    let (tc, tp, rc, rp) = (rd_quiet(trt, RT_CTL), rd_quiet(trt, RT_PEER_EN), rd_quiet(rrt, RT_CTL), rd_quiet(rrt, RT_PEER_EN));
    say!("enabled: tchanrt CTL {tc:#x} PEER {tp:#x}, rchanrt CTL {rc:#x} PEER {rp:#x}");
    if tc & CTL_EN == 0 || rc & CTL_EN == 0 {
        return Err("a channel did not stay enabled".into());
    }
    if (tc | rc) & 1 != 0 {
        return Err("a channel reports the error bit".into());
    }
    for (i, r) in ring_rt.iter().enumerate() {
        say!("ring {} occupancy {}", c.rings[i], rd(*r, RING_OCC));
    }
    Ok(())
}

fn teardown(c: &Ctx, done: &Done, trt: Mmio, rrt: Mmio) -> bool {
    let mut ok = true;
    say!("step: teardown");
    if done.tx_en {
        wr(trt, RT_CTL, CTL_EN | CTL_TDOWN);
        let cleared = wait_clear(trt, RT_CTL, CTL_EN);
        say!("tx teardown: channel stopped {cleared}, peer {:#x}", rd_quiet(trt, RT_PEER_EN));
        ok &= cleared;
        wr(trt, RT_CTL, 0);
        wr(trt, RT_PEER_EN, 0);
    }
    if done.rx_en {
        wr(rrt, RT_PEER_EN, PEER_ENABLE | PEER_TDOWN);
        let cleared = wait_clear(rrt, RT_CTL, CTL_EN);
        say!("rx teardown: channel stopped {cleared}, peer {:#x}", rd_quiet(rrt, RT_PEER_EN));
        ok &= cleared;
        wr(rrt, RT_PEER_EN, 0);
        wr(rrt, RT_CTL, 0);
    }
    if done.pair_tx {
        if let Err(e) = put("/scheme/tisci/psil", &format!("unpair src={:#x} dst={CPSW_DST:#x}", c.tx_src)) {
            say!("unpair tx: {e}");
            ok = false;
        }
    }
    if done.pair_rx {
        if let Err(e) = put("/scheme/tisci/psil", &format!("unpair src={CPSW_SRC:#x} dst={:#x}", c.rx_dst)) {
            say!("unpair rx: {e}");
            ok = false;
        }
    }
    for i in 0..4 {
        if done.rings[i] {
            if let Err(e) = put(&format!("/scheme/tisci/ring/{}", c.rings[i]), "free") {
                say!("free ring {}: {e}", c.rings[i]);
                ok = false;
            }
        }
    }
    say!("teardown {}", if ok { "clean" } else { "NOT clean" });
    ok
}

fn args_full() -> bool {
    std::env::args().any(|a| a == "full" || a == "cfg" || a == "cfg2" || a == "cfg3")
}

/// `cfg`: everything through TI-SCI (config, read-back of the ring configuration, unpair, free) but no RT access.
fn args_cfg_only() -> bool {
    std::env::args().any(|a| a == "cfg" || a == "cfg2" || a == "cfg3")
}

fn run() -> Result<bool, String> {
    let args: Vec<u32> = std::env::args().skip(1).filter_map(|a| a.parse().ok()).collect();
    let (tchan, rchan, flow) = (
        args.first().copied().unwrap_or(2),
        args.get(1).copied().unwrap_or(2),
        args.get(2).copied().unwrap_or(48),
    );
    let host = std::fs::read_to_string("/scheme/tisci/host").map_err(|e| format!("tiscid not running: {e}"))?;
    say!("tiscid {}", host.trim());
    power_up()?;
    say!("step: reading the UDMAP capability registers");
    let gcfg = map(GCFG, 0x100)?;
    let (cap2, cap3) = (rd(gcfg, 0x28), rd(gcfg, 0x2c));
    let (tcnt, ecnt, rcnt) = (cap2 & 0x1ff, (cap2 >> 9) & 0x1ff, (cap2 >> 18) & 0x1ff);
    say!("UDMAP caps: tchan {tcnt}, echan {ecnt}, rchan {rcnt}, rflow {}", cap3 & 0x3fff);
    if tchan >= tcnt || rchan >= rcnt {
        return Err("channel index out of range".into());
    }
    // TX submit ring = the channel's own ring (tchan index); RX free descriptor ring = tchan + echan count + rchan.
    let rings = [tchan, 96, tcnt + ecnt + rchan, 97];
    say!("rings {rings:?}");
    if !args_full() {
        say!("probe done (only the UDMAP gcfg registers were read; the channel and ring RT pages are not touched);");
        say!("run `udma-test full` for the set-up");
        return Ok(true);
    }
    let dma = unsafe { Dma::<[u8; 4096]>::zeroed().map_err(|e| format!("dma: {e}"))?.assume_init() };
    let base = dma.physical() as u64;
    let ring_phys = [base, base + RING_BYTES, base + 2 * RING_BYTES, base + 3 * RING_BYTES];
    say!("rings {rings:?} memory {ring_phys:x?}");
    let trt = kmap(TCHANRT + tchan as u64 * 0x1000);
    let rrt = kmap(RCHANRT + rchan as u64 * 0x1000);
    let mut ring_rt = [trt; 4];
    for i in 0..4 {
        ring_rt[i] = kmap(RINGRT + rings[i] as u64 * 0x1000);
    }
    let c = Ctx {
        tchan,
        rchan,
        flow,
        rings,
        ring_phys,
        tx_src: UDMA_PSIL_BASE + tchan,
        rx_dst: (UDMA_PSIL_BASE + rchan) | 0x8000,
    };
    let mut done = Done::default();
    let r = setup(&c, &mut done, trt, rrt, &ring_rt);
    if let Err(e) = &r {
        say!("setup failed: {e}");
    }
    let clean = teardown(&c, &done, trt, rrt);
    drop(dma);
    Ok(r.is_ok() && clean)
}

fn main() {
    common::init();
    match run() {
        Ok(true) => say!("UDMA-TEST RESULT: PASS"),
        Ok(false) => say!("UDMA-TEST RESULT: FAIL"),
        Err(e) => say!("UDMA-TEST RESULT: FAIL ({e})"),
    }
}
