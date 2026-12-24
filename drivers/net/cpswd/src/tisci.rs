//! Power, Resource Manager and PSI-L set-up through tiscid (the same calls `udma-test` proved on the board).

use std::fs::OpenOptions;
use std::io::Write;
use std::thread::sleep;
use std::time::Duration;

/// MCU NAVSS, ringacc, UDMAP and CPSW2G TI-SCI devices.
const DEVICES: [u32; 4] = [0xe8, 0xeb, 0xec, 0x12];
const DEV_UDMAP: u32 = 0xec;
const DEV_RINGACC: u32 = 0xeb;
const CPSW_SRC: u32 = 0x7000;
const CPSW_DST: u32 = 0xf000;
const UDMA_PSIL_BASE: u32 = 0x6000;
/// Host packet descriptor with EPIB and 16 bytes of PS data: 128 bytes = 32 words.
const FETCH_WORDS: u32 = 32;

pub fn put(path: &str, cmd: &str) -> Result<(), String> {
    let mut f = OpenOptions::new().write(true).open(path).map_err(|e| format!("open {path}: {e}"))?;
    f.write_all(cmd.as_bytes()).map_err(|e| format!("{path} <- {cmd}: {e}"))
}

fn get(path: &str) -> Result<String, String> {
    std::fs::read_to_string(path).map(|t| t.trim().to_string()).map_err(|e| format!("{path}: {e}"))
}

/// First index of the range the Resource Manager gave this host for (device, subtype).
pub fn range(dev: u32, subtype: u32) -> Result<(u32, u32), String> {
    let t = get(&format!("/scheme/tisci/rm/{dev:#x}/{subtype:#x}"))?;
    let field = |k: &str| t.split(k).nth(1).and_then(|r| r.split_whitespace().next()).and_then(|v| v.parse::<u32>().ok());
    match (field("start="), field("num=")) {
        (Some(s), Some(n)) if n > 0 => Ok((s, n)),
        _ => Err(format!("no resources for device {dev:#x} subtype {subtype:#x} ({t})")),
    }
}

pub fn power_up() -> Result<(), String> {
    for id in DEVICES {
        put(&format!("/scheme/tisci/dev/{id}"), "on")?;
    }
    for id in DEVICES {
        let path = format!("/scheme/tisci/dev/{id}");
        let mut state = String::new();
        for _ in 0..200 {
            state = get(&path)?;
            if state.contains("hw=1") {
                break;
            }
            sleep(Duration::from_millis(5));
        }
        if !state.contains("hw=1") {
            return Err(format!("device {id:#x} did not power up ({state})"));
        }
    }
    put("/scheme/tisci/clk/0x12/0x16", "enable")
}

/// The resources and numbers one CPSW2G host port needs.
#[derive(Clone, Copy, Debug)]
pub struct Plan {
    pub tchan: u32,
    pub rchan: u32,
    pub flow: u32,
    /// TX submit, TX completion, RX free descriptor queue, RX completion.
    pub rings: [u32; 4],
}

impl Plan {
    pub fn new(tchan_cnt: u32, echan_cnt: u32) -> Result<Plan, String> {
        let (tchan, _) = range(DEV_UDMAP, 0x0d)?;
        let (rchan, _) = range(DEV_UDMAP, 0x0a)?;
        let (flow, _) = range(DEV_UDMAP, 0x00)?;
        let (gp, n) = range(DEV_RINGACC, 0x01)?;
        if n < 2 {
            return Err("need two general-purpose rings".into());
        }
        // The TX submit ring belongs to the channel; the RX free-descriptor ring of rchan n is ring tchan_cnt + echan_cnt + n.
        Ok(Plan { tchan, rchan, flow, rings: [tchan, gp, tchan_cnt + echan_cnt + rchan, gp + 1] })
    }

    pub fn tx_src(&self) -> u32 {
        UDMA_PSIL_BASE + self.tchan
    }
    pub fn rx_dst(&self) -> u32 {
        (UDMA_PSIL_BASE + self.rchan) | 0x8000
    }
}

/// Which parts are configured, for a clean tear-down after a failure.
#[derive(Default)]
pub struct Done {
    rings: [bool; 4],
    tchan: bool,
    rchan: bool,
    flow: bool,
    pair_tx: bool,
    pair_rx: bool,
}

pub fn configure(p: &Plan, ring_phys: [u64; 4], ring_count: [u32; 4], done: &mut Done) -> Result<(), String> {
    for i in 0..4 {
        put(
            &format!("/scheme/tisci/ring/{}", p.rings[i]),
            &format!("cfg addr={:#x} count={} mode=0 size=1", ring_phys[i], ring_count[i]),
        )?;
        done.rings[i] = true;
    }
    put(&format!("/scheme/tisci/tchan/{}", p.tchan), &format!("cfg type=2 fetch={FETCH_WORDS} cq={}", p.rings[1]))?;
    done.tchan = true;
    put(
        &format!("/scheme/tisci/rchan/{}", p.rchan),
        &format!("cfg type=2 fetch={FETCH_WORDS} cq={} flow={}", p.rings[3], p.flow),
    )?;
    done.rchan = true;
    put(&format!("/scheme/tisci/flow/{}", p.flow), &format!("cfg dest={} fdq={} einfo=1 psinfo=1", p.rings[3], p.rings[2]))?;
    done.flow = true;
    put("/scheme/tisci/psil", &format!("pair src={:#x} dst={CPSW_DST:#x}", p.tx_src()))?;
    done.pair_tx = true;
    put("/scheme/tisci/psil", &format!("pair src={CPSW_SRC:#x} dst={:#x}", p.rx_dst()))?;
    done.pair_rx = true;
    Ok(())
}

pub fn release(p: &Plan, done: &Done) {
    if done.pair_tx {
        let _ = put("/scheme/tisci/psil", &format!("unpair src={:#x} dst={CPSW_DST:#x}", p.tx_src()));
    }
    if done.pair_rx {
        let _ = put("/scheme/tisci/psil", &format!("unpair src={CPSW_SRC:#x} dst={:#x}", p.rx_dst()));
    }
    for i in 0..4 {
        if done.rings[i] {
            let _ = put(&format!("/scheme/tisci/ring/{}", p.rings[i]), "free");
        }
    }
    let _ = (done.tchan, done.rchan, done.flow);
}
