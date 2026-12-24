// The register map and the init / FRO-shutdown sequence in this file follow
// core/arch/arm/plat-k3/drivers/eip76d_trng.c of OP-TEE (SPDX-License-Identifier: BSD-2-Clause):
//
// Texas Instruments K3 EIP76D TRNG Driver
//
// Copyright (C) 2022 Texas Instruments Incorporated - https://www.ti.com/
//	Andrew Davis <afd@ti.com>
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
// this list of conditions and the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above copyright notice,
// this list of conditions and the following disclaimer in the documentation
// and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

//! `ti-trngd`: the true random number generator in the TI K3 SA2UL crypto block
//! (`inside-secure,safexcel-eip76`, J721E: `rng@4e10000` inside `crypto@4e00000`).
//!
//! The parent node's TI-SCI power domain is switched on through `tiscid`, the TRNG is
//! configured (all free-running oscillators) and its
//! 128-bit blocks are written to `/scheme/rand`, which `randd` mixes into its CSPRNG
//! (a write reseeds it from the old state plus the new bytes). There is no other entropy
//! source on this platform; the log says how much was fed.
//!
//! Registers (32-bit) and init/alarm sequence: Texas Instruments K3 EIP76D TRNG driver in OP-TEE
//! (`core/arch/arm/plat-k3/drivers/eip76d_trng.c`, SPDX BSD-2-Clause, Copyright (C) 2022 Texas
//! Instruments Incorporated, Andrew Davis), checked against the file itself. Offsets: `0x00..0x0c`
//! OUTPUT 0-3, `0x10` STATUS (read) / INTACK (write), `0x14` CONTROL, `0x18` CONFIG, `0x1c`
//! ALARMCNT, `0x20` FROENABLE, `0x24` FRODETUNE, `0x28` ALARMMASK, `0x2c` ALARMSTOP, `0x78`
//! OPTIONS, `0x7c` EIP REV. The code below is our own implementation of that sequence.

use std::fs::OpenOptions;
use std::io::Write;
use std::path::Path;
use std::time::{Duration, Instant};
use std::{ptr, thread};

use dt_interface::{DtDevice, Tree};

const OUT0: usize = 0x00;
const STATUS: usize = 0x10;
const INTACK: usize = 0x10;
const CONTROL: usize = 0x14;
const CONFIG: usize = 0x18;
const ALARMCNT: usize = 0x1c;
const FROENABLE: usize = 0x20;
const FRODETUNE: usize = 0x24;
const ALARMMASK: usize = 0x28;
const ALARMSTOP: usize = 0x2c;
const OPTIONS: usize = 0x78;
const REV: usize = 0x7c;

const STATUS_READY: u32 = 1 << 0;
const STATUS_SHUTDOWN_OFLO: u32 = 1 << 1;
const CONTROL_ENABLE: u32 = 1 << 10;
/// MIN_REFIL_CYCLES (bits 7:0) = 0x5, MAX_REFIL_CYCLES (bits 31:16) = 0x22.
const CONFIG_REFILL: u32 = (0x22 << 16) | 0x5;
const FRO_ALL: u32 = 0x00ff_ffff;

/// Bytes fed to randd at start and then per round.
const FIRST_BYTES: usize = 256;
const ROUND_BYTES: usize = 64;
const ROUND_INTERVAL: Duration = Duration::from_secs(5);

struct Trng(*mut u8);

impl Trng {
    fn rd(&self, off: usize) -> u32 {
        unsafe { ptr::read_volatile(self.0.add(off) as *const u32) }
    }
    fn wr(&self, off: usize, v: u32) {
        unsafe { ptr::write_volatile(self.0.add(off) as *mut u32, v) }
    }

    /// The OP-TEE sequence: refill latency, FRO detune 0, all 24 FROs, enable.
    fn init(&self) {
        self.wr(CONFIG, CONFIG_REFILL);
        self.wr(FRODETUNE, 0);
        self.wr(FROENABLE, FRO_ALL);
        self.wr(CONTROL, CONTROL_ENABLE);
    }

    /// FRO shutdown alarm: clear the alarm, detune the offending FROs, re-enable all, ack.
    fn fix_shutdown(&self) {
        let alarm = self.rd(ALARMSTOP);
        let tune = self.rd(FRODETUNE);
        self.wr(ALARMMASK, 0);
        self.wr(ALARMSTOP, 0);
        self.wr(FRODETUNE, tune ^ alarm);
        self.wr(FROENABLE, FRO_ALL);
        self.wr(INTACK, STATUS_SHUTDOWN_OFLO);
        log::warn!("ti-trngd: fixed FRO shutdown (alarm {alarm:#x}, detune {tune:#x} -> {:#x})", tune ^ alarm);
    }

    fn dump(&self, what: &str) {
        log::info!(
            "ti-trngd: {what}: REV={:#x} OPTIONS={:#x} STATUS={:#x} CONTROL={:#x} CONFIG={:#x} ALARMCNT={:#x} FROENABLE={:#x} FRODETUNE={:#x} ALARMMASK={:#x} ALARMSTOP={:#x}",
            self.rd(REV),
            self.rd(OPTIONS),
            self.rd(STATUS),
            self.rd(CONTROL),
            self.rd(CONFIG),
            self.rd(ALARMCNT),
            self.rd(FROENABLE),
            self.rd(FRODETUNE),
            self.rd(ALARMMASK),
            self.rd(ALARMSTOP)
        );
    }

    /// One 128-bit block, or None on timeout. Repairs a FRO shutdown alarm on the way.
    fn block(&self, timeout: Duration) -> Option<[u8; 16]> {
        let start = Instant::now();
        loop {
            let st = self.rd(STATUS);
            if st & STATUS_READY != 0 {
                let mut out = [0u8; 16];
                for i in 0..4 {
                    out[i * 4..i * 4 + 4].copy_from_slice(&self.rd(OUT0 + i * 4).to_le_bytes());
                }
                self.wr(INTACK, STATUS_READY);
                return Some(out);
            } else if st & STATUS_SHUTDOWN_OFLO != 0 {
                self.dump("shutdown overflow");
                self.fix_shutdown();
            }
            if start.elapsed() > timeout {
                return None;
            }
            thread::sleep(Duration::from_millis(1));
        }
    }

    /// `n` bytes (rounded up to 16) or fewer on timeout. Blocks that are all one byte value are dropped.
    fn bytes(&self, n: usize) -> Vec<u8> {
        let mut v = Vec::with_capacity(n);
        while v.len() < n {
            match self.block(Duration::from_millis(500)) {
                Some(b) if b.iter().all(|&x| x == b[0]) => log::warn!("ti-trngd: dropped a constant block {b:02x?}"),
                Some(b) => v.extend_from_slice(&b),
                None => {
                    log::warn!("ti-trngd: no data (STATUS={:#x})", self.rd(STATUS));
                    break;
                }
            }
        }
        v
    }
}

fn cells(tree: &Tree, node: usize, prop: &str) -> Vec<u32> {
    tree.prop(node, prop)
        .map(|v| v.chunks_exact(4).map(|c| u32::from_be_bytes(c.try_into().unwrap())).collect())
        .unwrap_or_default()
}

fn put(path: &str, cmd: &str) -> Result<(), String> {
    let mut f = OpenOptions::new().write(true).open(path).map_err(|e| format!("{path}: {e}"))?;
    f.write_all(cmd.as_bytes()).map_err(|e| format!("{path} <- {cmd}: {e}"))
}

/// Power the SA2UL (the parent node's `power-domains = <&k3_pds ID flags>`) through tiscid.
fn power_on(device: &DtDevice) -> Result<(), String> {
    let dtb = dt_interface::read_dtb().map_err(|e| format!("devicetree: {e}"))?;
    let tree = Tree::parse(&dtb).map_err(|e| format!("devicetree: {e}"))?;
    let parent_path = device.path.rsplit_once('/').ok_or("no parent")?.0;
    let parent = tree.find_path(parent_path).ok_or("parent node not found")?;
    let pd = cells(&tree, parent, "power-domains");
    let Some(&id) = pd.get(1) else {
        log::info!("ti-trngd: {parent_path} has no power-domains; not touching TI-SCI");
        return Ok(());
    };
    let start = Instant::now();
    while !Path::new("/scheme/tisci/version").exists() {
        if start.elapsed() > Duration::from_secs(10) {
            return Err("no /scheme/tisci".into());
        }
        thread::sleep(Duration::from_millis(50));
    }
    put(&format!("/scheme/tisci/dev/{id}"), "on")?;
    let state = std::fs::read_to_string(format!("/scheme/tisci/dev/{id}")).unwrap_or_default();
    log::info!("ti-trngd: TI-SCI device {id}: {}", state.trim());
    Ok(())
}

fn feed(data: &[u8]) -> Result<(), String> {
    // randd registers its scheme early, but wait for it all the same.
    let start = Instant::now();
    loop {
        match OpenOptions::new().write(true).open("/scheme/rand") {
            Ok(mut f) => return f.write_all(data).map_err(|e| format!("write /scheme/rand: {e}")),
            Err(e) if start.elapsed() > Duration::from_secs(30) => return Err(format!("/scheme/rand: {e}")),
            Err(_) => thread::sleep(Duration::from_millis(100)),
        }
    }
}

fn daemon(daemon: daemon::Daemon) -> ! {
    common::setup_logging("misc", "ti", "ti-trngd", common::output_level(), common::file_level());
    let device = DtDevice::from_env().expect("ti-trngd: no HWD_DT_PATH");
    if let Err(e) = power_on(&device) {
        log::error!("ti-trngd: power on: {e}");
        daemon.ready();
        std::process::exit(1);
    }
    let base = match unsafe { device.map_reg(0) } {
        Ok(b) => b,
        Err(e) => {
            log::error!("ti-trngd: {e}");
            daemon.ready();
            std::process::exit(1);
        }
    };
    let trng = Trng(base);
    trng.dump("on entry");
    if trng.rd(CONTROL) & CONTROL_ENABLE == 0 {
        trng.init();
    }
    trng.dump("after init");
    daemon.ready();

    let mut total = 0usize;
    let mut first = true;
    loop {
        let data = trng.bytes(if first { FIRST_BYTES } else { ROUND_BYTES });
        if data.is_empty() {
            log::warn!("ti-trngd: no entropy this round; STATUS={:#x}", trng.rd(STATUS));
        } else {
            let ones: u32 = data.iter().map(|b| b.count_ones()).sum();
            match feed(&data) {
                Ok(()) => {
                    total += data.len();
                    if first {
                        log::info!(
                            "ti-trngd: first {} bytes fed to randd, {} ones of {} bits, head {:02x?}",
                            data.len(),
                            ones,
                            data.len() * 8,
                            &data[..4]
                        );
                    }
                }
                Err(e) => log::warn!("ti-trngd: {e}"),
            }
            first = false;
        }
        thread::sleep(ROUND_INTERVAL);
        if total > 0 && total % 4096 < ROUND_BYTES {
            log::info!("ti-trngd: {total} bytes fed so far");
        }
    }
}

fn main() {
    common::init();
    daemon::Daemon::new(daemon);
}
