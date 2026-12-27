// ---- Derived in part from FreeBSD sys/dev/eqos/if_eqos.c (https://github.com/freebsd/freebsd-src), BSD-2-Clause
//
// SPDX-License-Identifier: BSD-2-Clause
//
// Copyright (c) 2022 Soren Schmidt <sos@deepcore.dk>
// Copyright (c) 2022 Jared McNeill <jmcneill@invisible.ca>
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1. Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
// IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
// OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
// IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
// INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
// BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
// AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
// OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
// SUCH DAMAGE.
//
// $Id: eqos.c 1059 2022-12-08 19:32:32Z sos $
//
// ---- Derived in part from edk2-nvidia (Drivers/EqosDeviceDxe, Drivers/BpmpIpc*), BSD-2-Clause-Patent; licence text of the edk2-nvidia LICENSE file
//
// Copyright (c) 2018-2023 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
//
// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
//
// Subject to the terms and conditions of this license, each copyright holder
// and contributor hereby grants to those receiving rights under this license
// a perpetual, worldwide, non-exclusive, no-charge, royalty-free, irrevocable
// (except for failure to satisfy the conditions of this license) patent
// license to make, have made, use, offer to sell, sell, import, and otherwise
// transfer this software, where such license applies only to those patent
// claims, already acquired or hereafter acquired, licensable by such copyright
// holder or contributor that are necessarily infringed by:
//
// (a) their Contribution(s) (the licensed copyrights of copyright holders and
//     non-copyrightable additions of contributors, in source or binary form)
//     alone; or
//
// (b) combination of their Contribution(s) with the work of authorship to
//     which such Contribution(s) was added by such copyright holder or
//     contributor, if, at the time the Contribution is added, such addition
//     causes such combination to be necessarily infringed. The patent license
//     shall not apply to any other combinations which include the
//     Contribution.
//
// Except as expressly stated above, no rights or licenses from any copyright
// holder or contributor is granted under this license, whether expressly, by
// implication, estoppel or otherwise.
//
// DISCLAIMER
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
//

//! eqosd: NVIDIA Tegra194 DesignWare EQOS Ethernet (Jetson Xavier NX).
//! Started by hwd for the `nvidia,tegra194-eqos` node; serves
//! `network.eqos` for netstack. Clocks and the module reset come from the
//! BPMP through bpmpd (scheme `bpmp`). Structure follows genetd; hardware
//! programming follows FreeBSD's if_eqos.c (BSD-2-Clause) and edk2-nvidia's
//! EqosDeviceDxe; see device.rs.

use std::io::{Read, Write};
use std::os::fd::AsRawFd;
use std::time::{Duration, Instant};
use std::{process, thread};

use driver_network::NetworkScheme;
use dt_interface::{DtDevice, Tree};
use event::{user_data, EventQueue};

mod bpmp;
mod device;
mod regs;

use device::{Config, Eqos};

const LINK_POLL: Duration = Duration::from_secs(1);
const STATS_INTERVAL: Duration = Duration::from_secs(30);
/// Wait this long for autonegotiation before netstack sees the adapter.
const LINK_WAIT: Duration = Duration::from_secs(8);

struct DtInfo {
    phy_addr: u32,
    clocks: Vec<(String, u32)>,
    reset: Option<u32>,
    txpbl: u32,
    rxpbl: u32,
}

fn cells(tree: &Tree, node: usize, prop: &str) -> Vec<u32> {
    tree.prop(node, prop)
        .map(|v| v.chunks_exact(4).map(|c| u32::from_be_bytes(c.try_into().unwrap())).collect())
        .unwrap_or_default()
}

fn read_dt(path: &str) -> Result<DtInfo, String> {
    let dtb = dt_interface::read_dtb().map_err(|e| format!("cannot read the devicetree: {e}"))?;
    let tree = Tree::parse(&dtb).map_err(|e| format!("cannot parse the devicetree: {e}"))?;
    let node = tree.find_path(path).ok_or_else(|| format!("{path} not in the devicetree"))?;

    // clocks = <&bpmp id>... with clock-names.
    let names = tree.strings(node, "clock-names");
    let clk = cells(&tree, node, "clocks");
    let clocks: Vec<(String, u32)> =
        clk.chunks_exact(2).zip(names.iter()).map(|(c, n)| (n.to_string(), c[1])).collect();
    let rst = cells(&tree, node, "resets");

    let mut phy_addr = 0;
    if let Some(phy) = tree.prop_u32(node, "phy-handle").and_then(|h| tree.by_phandle(h)) {
        if let Some(reg) = tree.prop_u32(phy, "reg") {
            phy_addr = reg;
        }
    }
    if let Some(mode) = tree.strings(node, "phy-mode").first() {
        log::info!("eqosd: phy-mode {mode}");
    }
    Ok(DtInfo {
        phy_addr,
        clocks,
        reset: rst.get(1).copied(),
        txpbl: tree.prop_u32(node, "snps,txpbl").unwrap_or(0),
        rxpbl: tree.prop_u32(node, "snps,rxpbl").unwrap_or(0),
    })
}

/// Service and acknowledge every pending interrupt: read the 8-byte count (0 bytes means nothing
/// new), clear the device's status, write the same count back (which unmasks the line), and read
/// again until the count is stable. Returns true if at least one interrupt was handled.
fn drain_irq(irq: &mut std::fs::File, e: &mut device::Eqos) -> bool {
    let mut handled = false;
    loop {
        let mut count = [0u8; 8];
        if !matches!(irq.read(&mut count), Ok(8)) {
            return handled;
        }
        handled = true;
        e.stats.irqs += 1;
        let _ = e.irq_status();
        let _ = irq.write(&count);
    }
}

fn log_stats(e: &Eqos) {
    let s = &e.stats;
    log::info!(
        "stats: rx frames {} bytes {} errors {} queue-drops {}; tx frames {} errors {} no-link {} ring-full {} oversize {}; irqs {} (recovered {}, empty events {}) link {} [{}]",
        s.rx_frames,
        s.rx_bytes,
        s.rx_errors,
        s.rx_queue_drops,
        s.tx_frames,
        s.tx_errors,
        s.tx_nolink,
        s.tx_ring_full,
        s.tx_oversize,
        s.irqs,
        s.irq_recovered,
        s.irq_empty,
        match e.link() {
            Some(l) => format!("{} Mb/s {}", l.speed, if l.full { "full" } else { "half" }),
            None => "down".to_string(),
        },
        e.dump_state()
    );
}

fn service_and_tick(scheme: &mut NetworkScheme<Eqos>) {
    scheme.adapter_mut().service();
    scheme.tick().expect("eqosd: scheme tick failed");
}

/// Clocks on, module reset toggled (bpmpd does the BPMP requests).
fn power_up(dt: &DtInfo) -> Result<(), String> {
    bpmp::wait_for_bpmpd(Duration::from_secs(30))?;
    for (name, id) in &dt.clocks {
        bpmp::clk_enable(*id)?;
        log::info!("eqosd: clock {name} ({id:#x}): {}", bpmp::clk_status(*id));
    }
    if let Some((_, id)) = dt.clocks.iter().find(|(n, _)| n == "tx") {
        // The default for gigabit; retuned at link-up.
        if let Err(e) = bpmp::clk_set_rate(*id, 125_000_000) {
            log::warn!("eqosd: tx clock: {e}");
        }
    }
    if let Some(id) = dt.reset {
        bpmp::reset_assert(id)?;
        thread::sleep(Duration::from_millis(10));
        bpmp::reset_deassert(id)?;
        thread::sleep(Duration::from_millis(10));
        log::info!("eqosd: module reset {id:#x} toggled");
    }
    Ok(())
}

fn daemon(daemon: daemon::Daemon) -> ! {
    common::setup_logging("net", "eqos", "eqosd", common::output_level(), common::file_level());

    let device = DtDevice::from_env().expect("eqosd: not started by hwd (no HWD_DT_PATH)");
    let dt = match read_dt(&device.path) {
        Ok(dt) => dt,
        Err(e) => {
            log::error!("eqosd: {e}");
            daemon.ready();
            process::exit(1);
        }
    };
    let fail = |daemon: daemon::Daemon, msg: String| -> ! {
        log::error!("eqosd: {}: {msg}", device.path);
        daemon.ready();
        process::exit(1);
    };

    if let Err(e) = power_up(&dt) {
        fail(daemon, e);
    }

    let base = match unsafe { device.map_reg(0) } {
        Ok(p) => p as usize,
        Err(e) => fail(daemon, e),
    };

    let csr_clock = dt
        .clocks
        .iter()
        .find(|(n, _)| n == "slave_bus")
        .and_then(|(_, id)| bpmp::clk_rate(*id).ok())
        .filter(|&r| r > 0)
        .unwrap_or(204_000_000);
    log::info!("eqosd: CSR clock {csr_clock} Hz, phy address {}", dt.phy_addr);

    let mut irq = match device.open_irq(0) {
        Ok(f) => Some(f),
        Err(err) => {
            log::warn!("eqosd: {err}; polling");
            None
        }
    };
    log::info!("eqosd: {}", if irq.is_some() { "interrupt driven" } else { "polled" });

    let cfg = Config {
        phy_addr: dt.phy_addr,
        csr_clock,
        tx_clk: dt.clocks.iter().find(|(n, _)| n == "tx").map(|(_, id)| *id),
        txpbl: dt.txpbl,
        rxpbl: dt.rxpbl,
    };
    let mut eqos = match unsafe { Eqos::new(base, cfg) } {
        Ok(e) => e,
        Err(err) => fail(daemon, err),
    };

    let start = Instant::now();
    while start.elapsed() < LINK_WAIT {
        if eqos.update_link() && eqos.is_up() {
            break;
        }
        for _ in 0..1000 {
            thread::yield_now();
        }
    }
    if !eqos.is_up() {
        log::info!("eqosd: no link yet (cable unplugged?), continuing");
    }

    // Tick through a pipe so the single event loop owns the hardware.
    let (mut tick_rx, mut tick_tx) = std::io::pipe().expect("eqosd: failed to create pipe");
    // Even with an interrupt, a fast safety tick: costs little, covers a lost irq.
    let period = if irq.is_some() { Duration::from_millis(20) } else { Duration::from_millis(2) };
    thread::Builder::new()
        .name("eqosd-tick".into())
        .spawn(move || loop {
            thread::sleep(period);
            if tick_tx.write_all(&[0]).is_err() {
                return;
            }
        })
        .expect("eqosd: failed to spawn tick thread");

    let mut scheme = NetworkScheme::new(move || eqos, daemon, "network.eqos".to_string());

    user_data! {
        enum Source {
            Irq,
            Tick,
            Scheme,
        }
    }

    let event_queue = EventQueue::<Source>::new().expect("eqosd: failed to create event queue");
    if let Some(irq) = &irq {
        event_queue
            .subscribe(irq.as_raw_fd() as usize, Source::Irq, event::EventFlags::READ)
            .expect("eqosd: failed to watch the interrupt");
    }
    if let Some(irq) = irq.as_mut() {
        // Acknowledge the initial count (0): the kernel unmasks the line on a matching ack.
        let _ = irq.write(&[0u8; 8]);
    }
    event_queue
        .subscribe(tick_rx.as_raw_fd() as usize, Source::Tick, event::EventFlags::READ)
        .expect("eqosd: failed to watch the tick pipe");
    event_queue
        .subscribe(scheme.event_handle().raw(), Source::Scheme, event::EventFlags::READ)
        .expect("eqosd: failed to watch the scheme");

    libredox::call::setrens(0, 0).expect("eqosd: failed to enter null namespace");

    service_and_tick(&mut scheme);
    let mut last_link = Instant::now();
    let mut last_stats = Instant::now();
    let mut drain = [0u8; 64];
    // The tick pipe must be NON-blocking: tick events can be stale (their byte was already drained by an earlier
    // read, and one read takes up to 64 bytes), and a blocking read then parks the main thread until the next tick
    // byte (20 ms) while interrupt events wait behind it (OxAIde-OS/base#59, same fault as cpswd, base#24).
    let _ = syscall::fcntl(tick_rx.as_raw_fd() as usize, syscall::F_SETFL, syscall::O_NONBLOCK);

    let mut event_queue = event_queue;
    loop {
        let event = match event_queue.next() {
            Some(Ok(event)) => event,
            Some(Err(e)) if e.errno() == syscall::EINTR => continue,
            Some(Err(e)) => panic!("eqosd: failed to get next event: {e}"),
            None => break,
        };
        match event.user_data {
            Source::Irq => {
                let irq = irq.as_mut().expect("irq event without irq");
                let e = scheme.adapter_mut();
                if !drain_irq(irq, e) {
                    e.stats.irq_empty += 1;
                }
            }
            Source::Tick => {
                // drain until the pipe is empty (EAGAIN): a stale event finds nothing and does not block
                while matches!(tick_rx.read(&mut drain), Ok(n) if n > 0) {}
                // The irq scheme's read() never blocks: it returns 0 bytes while the count equals the
                // last acknowledged one. Catch an interrupt whose event was missed.
                if let Some(irq) = irq.as_mut() {
                    let e = scheme.adapter_mut();
                    if drain_irq(irq, e) {
                        e.stats.irq_recovered += 1;
                    }
                }
                let e = scheme.adapter_mut();
                if last_link.elapsed() >= LINK_POLL {
                    last_link = Instant::now();
                    e.update_link();
                }
                if last_stats.elapsed() >= STATS_INTERVAL {
                    last_stats = Instant::now();
                    log_stats(e);
                }
            }
            Source::Scheme => {}
        }
        service_and_tick(&mut scheme);
    }
    unreachable!()
}

fn main() {
    common::init();
    daemon::Daemon::new(daemon);
}
