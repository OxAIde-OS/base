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

//! BPMP request transport: an HSP doorbell rings the BPMP, and request and
//! reply travel in two IVC frames in shared SRAM.
//!
//! Protocol facts follow edk2-nvidia's BpmpIpc (BSD-2-Clause-Patent) and the
//! message layouts follow bpmp-abi.h (GPL-2.0 OR MIT, taken under the MIT
//! option). Everything is accessed with 32-bit volatile loads and stores: the
//! SRAM and HSP are mapped as Device memory, and a narrower or gathered
//! access to the HSP raises a fatal bus error on Tegra194.

use std::ptr;
use std::thread;
use std::time::{Duration, Instant};

// IVC frame layout (one 4 KiB-aligned frame per direction).
const WRITE_COUNT: usize = 0;
const STATE: usize = 4;
const READ_COUNT: usize = 64;
const MSG: usize = 128; // MRQ number in a request, error code in a reply
const FLAGS: usize = 132;
const DATA: usize = 136;
pub const MAX_DATA: usize = 120;

const FLAG_DO_ACK: u32 = 1;

// HSP doorbell block.
const DB_TRIGGER: usize = 0x0;
const DB_ENABLE: usize = 0x4;
/// Initiator bit of the CCPLEX (non-secure) in the doorbell ENABLE register.
const DB_CCPLEX_NS: u32 = 1 << 17;
/// The BPMP's doorbell, in units of 0x100 from the start of the doorbell block.
pub const DB_INDEX_BPMP: usize = 3;
const DB_STRIDE: usize = 0x100;

const HSP_DIMENSIONING: usize = 0x380;

const TIMEOUT: Duration = Duration::from_secs(2);

pub const MRQ_PING: u32 = 0;
pub const MRQ_I2C: u32 = 21;
pub const MRQ_RESET: u32 = 20;
pub const MRQ_CLK: u32 = 22;
pub const MRQ_THERMAL: u32 = 27;
/// Numbers from the mainline bpmp-abi.h (verified 2026-12-26): MRQ_QUERY_ABI 23, MRQ_CPU_NDIV_LIMITS 67.
pub const MRQ_QUERY_ABI: u32 = 23;
pub const MRQ_CPU_NDIV_LIMITS: u32 = 67;
pub const MRQ_PG: u32 = 66;
pub const MRQ_UPHY: u32 = 69;

pub struct ClkInfo {
    pub flags: u32,
    pub parent: u32,
    pub parents: Vec<u32>,
    pub name: String,
}

pub struct NdivLimits {
    pub ref_clk_hz: u32,
    pub pdiv: u16,
    pub mdiv: u16,
    pub ndiv_max: u16,
    pub ndiv_min: u16,
}

#[derive(Debug)]
pub enum Error {
    /// The doorbell is not enabled for the CCPLEX.
    NoDoorbell(u32),
    Timeout,
    /// The BPMP replied with a negative errno-style code.
    Bpmp(i32),
    TooBig,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::NoDoorbell(v) => write!(f, "doorbell not enabled for the CCPLEX (ENABLE={v:#x})"),
            Error::Timeout => write!(f, "timeout waiting for the BPMP"),
            Error::Bpmp(e) => write!(f, "BPMP error {e}"),
            Error::TooBig => write!(f, "message too large"),
        }
    }
}

pub struct Bpmp {
    doorbell: *mut u8,
    tx: *mut u8, // CPU to BPMP
    rx: *mut u8, // BPMP to CPU
}

// The pointers are MMIO owned by this process.
unsafe impl Send for Bpmp {}

fn rd(base: *mut u8, off: usize) -> u32 {
    unsafe { ptr::read_volatile(base.add(off) as *const u32) }
}
fn wr(base: *mut u8, off: usize, v: u32) {
    unsafe { ptr::write_volatile(base.add(off) as *mut u32, v) }
}

impl Bpmp {
    /// `hsp`: mapping of the HSP's first page; `doorbells`: mapping of the
    /// doorbell block is derived from `hsp_phys` by the caller (see
    /// [`doorbell_block_offset`]).
    ///
    /// # Safety
    /// The pointers must map the doorbell register block of the BPMP and the
    /// two IVC frames, as Device memory.
    pub unsafe fn new(doorbell: *mut u8, tx: *mut u8, rx: *mut u8) -> Self {
        Bpmp { doorbell, tx, rx }
    }

    pub fn tx_rx_state(&self) -> [u32; 6] {
        [
            rd(self.tx, WRITE_COUNT),
            rd(self.tx, READ_COUNT),
            rd(self.tx, STATE),
            rd(self.rx, WRITE_COUNT),
            rd(self.rx, READ_COUNT),
            rd(self.rx, STATE),
        ]
    }

    /// Send MRQ `mrq` with `req` as payload; return the reply payload.
    pub fn call(&mut self, mrq: u32, req: &[u8], reply_len: usize) -> Result<Vec<u8>, Error> {
        if req.len() > MAX_DATA || reply_len > MAX_DATA {
            return Err(Error::TooBig);
        }
        let enable = rd(self.doorbell, DB_ENABLE);
        if enable & DB_CCPLEX_NS == 0 {
            return Err(Error::NoDoorbell(enable));
        }

        wr(self.tx, MSG, mrq);
        wr(self.tx, FLAGS, FLAG_DO_ACK);
        for (i, chunk) in req.chunks(4).enumerate() {
            let mut w = [0u8; 4];
            w[..chunk.len()].copy_from_slice(chunk);
            wr(self.tx, DATA + i * 4, u32::from_le_bytes(w));
        }
        wr(self.tx, WRITE_COUNT, rd(self.tx, WRITE_COUNT).wrapping_add(1));
        std::sync::atomic::fence(std::sync::atomic::Ordering::SeqCst);
        wr(self.doorbell, DB_TRIGGER, 1);

        let start = Instant::now();
        loop {
            let w = rd(self.rx, WRITE_COUNT);
            let r = rd(self.rx, READ_COUNT);
            if w.wrapping_sub(r) == 1 {
                break;
            }
            if start.elapsed() > TIMEOUT {
                return Err(Error::Timeout);
            }
            thread::yield_now();
        }
        let err = rd(self.rx, MSG) as i32;
        let mut out = vec![0u8; reply_len.next_multiple_of(4)];
        for (i, chunk) in out.chunks_mut(4).enumerate() {
            chunk.copy_from_slice(&rd(self.rx, DATA + i * 4).to_le_bytes());
        }
        out.truncate(reply_len);
        wr(self.rx, READ_COUNT, rd(self.rx, READ_COUNT).wrapping_add(1));
        if err != 0 {
            return Err(Error::Bpmp(err));
        }
        Ok(out)
    }

    pub fn ping(&mut self, challenge: u32) -> Result<u32, Error> {
        let r = self.call(MRQ_PING, &challenge.to_le_bytes(), 4)?;
        Ok(u32::from_le_bytes(r[..4].try_into().unwrap()))
    }

    // ---- MRQ_CLK: request is {cmd << 24 | id, payload...}

    fn clk(&mut self, cmd: u32, id: u32, payload: &[u8], reply: usize) -> Result<Vec<u8>, Error> {
        let mut req = ((cmd << 24) | (id & 0x00ff_ffff)).to_le_bytes().to_vec();
        req.extend_from_slice(payload);
        self.call(MRQ_CLK, &req, reply)
    }
    pub fn clk_get_rate(&mut self, id: u32) -> Result<i64, Error> {
        let r = self.clk(1, id, &[], 8)?;
        Ok(i64::from_le_bytes(r[..8].try_into().unwrap()))
    }
    pub fn clk_set_rate(&mut self, id: u32, rate: i64) -> Result<i64, Error> {
        let mut p = vec![0u8; 4]; // unused
        p.extend_from_slice(&rate.to_le_bytes());
        let r = self.clk(2, id, &p, 8)?;
        Ok(i64::from_le_bytes(r[..8].try_into().unwrap()))
    }
    pub fn clk_round_rate(&mut self, id: u32, rate: i64) -> Result<i64, Error> {
        let mut p = vec![0u8; 4];
        p.extend_from_slice(&rate.to_le_bytes());
        let r = self.clk(3, id, &p, 8)?;
        Ok(i64::from_le_bytes(r[..8].try_into().unwrap()))
    }
    pub fn clk_get_parent(&mut self, id: u32) -> Result<u32, Error> {
        let r = self.clk(4, id, &[], 4)?;
        Ok(u32::from_le_bytes(r[..4].try_into().unwrap()))
    }
    pub fn clk_set_parent(&mut self, id: u32, parent: u32) -> Result<(), Error> {
        self.clk(5, id, &parent.to_le_bytes(), 0).map(|_| ())
    }
    pub fn clk_is_enabled(&mut self, id: u32) -> Result<bool, Error> {
        let r = self.clk(6, id, &[], 4)?;
        Ok(u32::from_le_bytes(r[..4].try_into().unwrap()) != 0)
    }
    pub fn clk_enable(&mut self, id: u32) -> Result<(), Error> {
        self.clk(7, id, &[], 0).map(|_| ())
    }
    pub fn clk_disable(&mut self, id: u32) -> Result<(), Error> {
        self.clk(8, id, &[], 0).map(|_| ())
    }

    // ---- read-only extras (mainline bpmp-abi.h: CMD_CLK_GET_ALL_INFO 14, GET_MAX_CLK_ID 15,
    // GET_FMAX_AT_VMIN 16). Getters only.

    pub fn clk_get_all_info(&mut self, id: u32) -> Result<ClkInfo, Error> {
        // flags u32, parent u32, parents[16] u32, num_parents u8, name[40]
        let r = self.clk(14, id, &[], 4 + 4 + 64 + 1 + 40)?;
        let flags = u32::from_le_bytes(r[0..4].try_into().unwrap());
        let parent = u32::from_le_bytes(r[4..8].try_into().unwrap());
        let num = r[72] as usize;
        let parents = (0..num.min(16))
            .map(|i| u32::from_le_bytes(r[8 + i * 4..12 + i * 4].try_into().unwrap()))
            .collect();
        let nm = &r[73..113];
        let end = nm.iter().position(|&b| b == 0).unwrap_or(nm.len());
        Ok(ClkInfo { flags, parent, parents, name: String::from_utf8_lossy(&nm[..end]).into_owned() })
    }
    pub fn clk_get_max_id(&mut self) -> Result<u32, Error> {
        let r = self.clk(15, 0, &[], 4)?;
        Ok(u32::from_le_bytes(r[..4].try_into().unwrap()))
    }
    pub fn clk_get_fmax_at_vmin(&mut self, id: u32) -> Result<i64, Error> {
        let r = self.clk(16, id, &[], 8)?;
        Ok(i64::from_le_bytes(r[..8].try_into().unwrap()))
    }

    /// MRQ_QUERY_ABI {mrq}: reply {status}; 0 = the firmware implements `mrq`.
    pub fn query_abi(&mut self, mrq: u32) -> Result<i32, Error> {
        let r = self.call(MRQ_QUERY_ABI, &mrq.to_le_bytes(), 4)?;
        Ok(i32::from_le_bytes(r[..4].try_into().unwrap()))
    }

    /// MRQ_CPU_NDIV_LIMITS {cluster_id}: reply {ref_clk_hz u32, pdiv u16, mdiv u16, ndiv_max u16, ndiv_min u16}.
    pub fn cpu_ndiv_limits(&mut self, cluster: u32) -> Result<NdivLimits, Error> {
        let r = self.call(MRQ_CPU_NDIV_LIMITS, &cluster.to_le_bytes(), 12)?;
        Ok(NdivLimits {
            ref_clk_hz: u32::from_le_bytes(r[0..4].try_into().unwrap()),
            pdiv: u16::from_le_bytes(r[4..6].try_into().unwrap()),
            mdiv: u16::from_le_bytes(r[6..8].try_into().unwrap()),
            ndiv_max: u16::from_le_bytes(r[8..10].try_into().unwrap()),
            ndiv_min: u16::from_le_bytes(r[10..12].try_into().unwrap()),
        })
    }

    // ---- MRQ_RESET: {cmd, reset_id}

    fn reset(&mut self, cmd: u32, id: u32) -> Result<(), Error> {
        let mut req = cmd.to_le_bytes().to_vec();
        req.extend_from_slice(&id.to_le_bytes());
        self.call(MRQ_RESET, &req, 0).map(|_| ())
    }
    pub fn reset_assert(&mut self, id: u32) -> Result<(), Error> {
        self.reset(1, id)
    }
    pub fn reset_deassert(&mut self, id: u32) -> Result<(), Error> {
        self.reset(2, id)
    }
    /// Assert, wait and deassert, done by the BPMP.
    pub fn reset_module(&mut self, id: u32) -> Result<(), Error> {
        self.reset(3, id)
    }

    // ---- MRQ_UPHY: {lane u16, cmd u16, payload}; cmd 4 = PCIe controller state {controller u8, enable u8}

    pub fn uphy_pcie_controller_state(&mut self, controller: u8, enable: bool) -> Result<(), Error> {
        let req = [0, 0, 4, 0, controller, enable as u8];
        self.call(MRQ_UPHY, &req, 0).map(|_| ())
    }

    // ---- MRQ_THERMAL: {cmd u32, payload...}. Layout from NVIDIA's bpmp-abi.h (GPL-2.0 OR MIT,
    // Copyright (c) 2014-2025 NVIDIA CORPORATION, used here under the MIT option): cmd 1 GET_TEMP
    // {zone} -> {temp i32, millicelsius}; cmd 3 GET_NUM_ZONES -> {num u32}; cmd 4 GET_THERMTRIP
    // {zone} -> {thermtrip i32, millicelsius}.
    fn thermal(&mut self, cmd: u32, zone: Option<u32>, reply: usize) -> Result<Vec<u8>, Error> {
        let mut req = cmd.to_le_bytes().to_vec();
        if let Some(z) = zone {
            req.extend_from_slice(&z.to_le_bytes());
        }
        self.call(MRQ_THERMAL, &req, reply)
    }
    pub fn thermal_num_zones(&mut self) -> Result<u32, Error> {
        let r = self.thermal(3, None, 4)?;
        Ok(u32::from_le_bytes(r[..4].try_into().unwrap()))
    }
    /// Temperature of `zone` in millicelsius.
    pub fn thermal_get_temp(&mut self, zone: u32) -> Result<i32, Error> {
        let r = self.thermal(1, Some(zone), 4)?;
        Ok(i32::from_le_bytes(r[..4].try_into().unwrap()))
    }
    /// The zone's hardware shutdown temperature in millicelsius.
    pub fn thermal_get_thermtrip(&mut self, zone: u32) -> Result<i32, Error> {
        let r = self.thermal(4, Some(zone), 4)?;
        Ok(i32::from_le_bytes(r[..4].try_into().unwrap()))
    }

    // ---- MRQ_PG: {cmd, id, payload...}

    fn pg(&mut self, cmd: u32, id: u32, payload: &[u8], reply: usize) -> Result<Vec<u8>, Error> {
        let mut req = cmd.to_le_bytes().to_vec();
        req.extend_from_slice(&id.to_le_bytes());
        req.extend_from_slice(payload);
        self.call(MRQ_PG, &req, reply)
    }
    pub fn pg_get_state(&mut self, id: u32) -> Result<u32, Error> {
        let r = self.pg(2, id, &[], 4)?;
        Ok(u32::from_le_bytes(r[..4].try_into().unwrap()))
    }
    pub fn pg_set_state(&mut self, id: u32, on: bool) -> Result<(), Error> {
        self.pg(1, id, &(on as u32).to_le_bytes(), 0).map(|_| ())
    }
    pub fn pg_get_name(&mut self, id: u32) -> Result<String, Error> {
        let r = self.pg(3, id, &[], 40)?;
        let end = r.iter().position(|&b| b == 0).unwrap_or(r.len());
        Ok(String::from_utf8_lossy(&r[..end]).into_owned())
    }
}

/// Offset of the doorbell block from the HSP base, from the value of
/// HSP_DIMENSIONING (offset [`HSP_DIMENSIONING_OFFSET`]): one 64 KiB common
/// block, then the shared mailboxes (two per 64 KiB), shared semaphores and
/// arbitrated semaphores.
pub fn doorbell_block_offset(dimensioning: u32) -> usize {
    let sm = (dimensioning & 0xf) as usize;
    let ss = ((dimensioning >> 4) & 0xf) as usize;
    let as_ = ((dimensioning >> 8) & 0xf) as usize;
    (1 + sm / 2 + ss + as_) * 0x10000
}
pub const HSP_DIMENSIONING_OFFSET: usize = HSP_DIMENSIONING;
pub const DOORBELL_STRIDE: usize = DB_STRIDE;

// ---- MRQ_I2C: READ-ONLY access to the PMIC's RTC block (nothing else, by construction).
//
// Layout from NVIDIA's bpmp-abi.h (GPL-2.0 OR MIT, used under MIT): request {cmd u32 = 1, bus_id u32, data_size u32,
// data_buf: packed messages {addr u16, flags u16, len u16, data[len] for writes only}}; the reply is {data_size u32,
// the bytes the read messages returned}. SERIALI2C_RD = 1. RTC block of the MAX77620 family: separate I2C slave 0x68
// (see FreeBSD sys/arm64/nvidia/tegra210/max77620_rtc.c, BSD-2-Clause, Copyright 2020 Michal Meloun).
//
// This is the only I2C code in the daemon. The only transaction it can build is "write one register index byte, then
// read N bytes" to ONE allow-listed address on the PMIC bus, with the index and the whole read inside the allow-listed
// register range. There is no data write path.
pub const PMIC_I2C_BUS: u32 = 5;
pub const PMIC_RTC_ADDR: u16 = 0x68;
/// RTC registers that may be read: CONTROLM .. DATE. Not 0x00/0x01 (interrupt status, may clear on read), not alarms.
pub const PMIC_RTC_REG_FIRST: u8 = 0x02;
pub const PMIC_RTC_REG_LAST: u8 = 0x0D;
const SERIALI2C_RD: u16 = 0x0001;

impl Bpmp {
    /// Read `len` bytes of the PMIC RTC block starting at register `reg` (register index write + read, one request).
    pub fn pmic_rtc_read(&mut self, reg: u8, len: usize) -> Result<Vec<u8>, Error> {
        if len == 0 || reg < PMIC_RTC_REG_FIRST || usize::from(reg) + len - 1 > usize::from(PMIC_RTC_REG_LAST) {
            return Err(Error::TooBig);
        }
        let mut msgs: Vec<u8> = Vec::new();
        // message 1: write the register index (1 byte)
        msgs.extend_from_slice(&PMIC_RTC_ADDR.to_le_bytes());
        msgs.extend_from_slice(&0u16.to_le_bytes());
        msgs.extend_from_slice(&1u16.to_le_bytes());
        msgs.push(reg);
        // message 2: read `len` bytes
        msgs.extend_from_slice(&PMIC_RTC_ADDR.to_le_bytes());
        msgs.extend_from_slice(&SERIALI2C_RD.to_le_bytes());
        msgs.extend_from_slice(&(len as u16).to_le_bytes());
        let mut req = 1u32.to_le_bytes().to_vec(); // CMD_I2C_XFER
        req.extend_from_slice(&PMIC_I2C_BUS.to_le_bytes());
        req.extend_from_slice(&(msgs.len() as u32).to_le_bytes());
        req.extend_from_slice(&msgs);
        let r = self.call(MRQ_I2C, &req, 4 + len)?;
        let n = u32::from_le_bytes(r[..4].try_into().unwrap()) as usize;
        if n != len {
            return Err(Error::Bpmp(-1000 - n as i32));
        }
        Ok(r[4..4 + len].to_vec())
    }
}

/// The one PMIC write that exists: the RTC read-buffer update strobe. MAX77620-family RTC UPDATE0 (register 0x04):
/// bit 4 = read buffer update (RBUDR), bit 0 = write buffer update (UDR). The value written is always
/// `(old & !UDR) | RBUDR`: the strobe that copies the running counter into the read registers, and never the strobe
/// that would copy the write registers (the time) into the counter. The RTC time itself is never written.
pub const PMIC_RTC_UPDATE0: u8 = 0x04;
const RTC_UPDATE0_UDR: u8 = 0x01;
const RTC_UPDATE0_RBUDR: u8 = 0x10;

impl Bpmp {
    /// Latch the running RTC counter into the read registers (UPDATE0 read, then write `(old & !0x01) | 0x10`),
    /// then wait 16 ms for the buffer to update.
    pub fn pmic_rtc_latch(&mut self) -> Result<(), Error> {
        let old = self.pmic_rtc_read(PMIC_RTC_UPDATE0, 1)?[0];
        let new = (old & !RTC_UPDATE0_UDR) | RTC_UPDATE0_RBUDR;
        let mut msgs: Vec<u8> = Vec::new();
        msgs.extend_from_slice(&PMIC_RTC_ADDR.to_le_bytes());
        msgs.extend_from_slice(&0u16.to_le_bytes()); // write
        msgs.extend_from_slice(&2u16.to_le_bytes());
        msgs.push(PMIC_RTC_UPDATE0);
        msgs.push(new);
        let mut req = 1u32.to_le_bytes().to_vec(); // CMD_I2C_XFER
        req.extend_from_slice(&PMIC_I2C_BUS.to_le_bytes());
        req.extend_from_slice(&(msgs.len() as u32).to_le_bytes());
        req.extend_from_slice(&msgs);
        let r = self.call(MRQ_I2C, &req, 4)?;
        let n = u32::from_le_bytes(r[..4].try_into().unwrap());
        if n != 0 {
            return Err(Error::Bpmp(-1000 - n as i32));
        }
        std::thread::sleep(std::time::Duration::from_millis(16));
        Ok(())
    }
}

/// Seconds since 1970 from the PMIC RTC registers 0x02..0x0D (as read after a latch), or None when the registers are
/// not a plausible time (12 hour mode, a field out of range, or a year before 2025: an RTC that was never set).
pub fn pmic_rtc_epoch(r: &[u8]) -> Option<u64> {
    if r.len() < 12 {
        return None;
    }
    let control = r[1];
    let (bcd, h24) = (control & 1 != 0, control & 2 != 0);
    if !h24 {
        return None;
    }
    let dec = |v: u8, mask: u8| -> u64 {
        let v = v & mask;
        if bcd { u64::from(v >> 4) * 10 + u64::from(v & 0xf) } else { u64::from(v) }
    };
    let (sec, min, hour) = (dec(r[5], 0x7f), dec(r[6], 0x7f), dec(r[7], 0x3f));
    let (month, year, day) = (dec(r[9], 0x1f), 2000 + dec(r[10], 0x7f), dec(r[11], 0x3f));
    if sec > 59 || min > 59 || hour > 23 || !(1..=12).contains(&month) || !(1..=31).contains(&day) || year < 2025 {
        return None;
    }
    // days from civil (Howard Hinnant)
    let y = if month <= 2 { year - 1 } else { year };
    let era = y / 400;
    let yoe = y - era * 400;
    let mp = (month + 9) % 12;
    let doy = (153 * mp + 2) / 5 + day - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    let days = era * 146_097 + doe - 719_468;
    Some(days * 86_400 + hour * 3600 + min * 60 + sec)
}

#[cfg(test)]
mod rtc_tests {
    #[test]
    fn epoch_known() {
        // 2026-12-26 12:54:56, BCD, 24 h, regs 0x02..0x0D
        let r = [0, 0x03, 0, 0, 0, 0x56, 0x54, 0x12, 0x06, 0x12, 0x26, 0x26];
        assert_eq!(super::pmic_rtc_epoch(&r), Some(1_798_289_696));
        assert_eq!(super::pmic_rtc_epoch(&[0; 12]), None);
    }
}
