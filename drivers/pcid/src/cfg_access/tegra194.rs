// ---- Derived in part from edk2-nvidia (Drivers/PcieDWControllerDxe, Drivers/TegraP2UDxe), BSD-2-Clause-Patent; licence text of the edk2-nvidia LICENSE file
//
// Copyright (c) 2019-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

//! Tegra194 (DesignWare) PCIe host controller: the config space is not an
//! ECAM. Bus 0 is the root port's DBI; buses below it are reached through one
//! outbound iATU region (CFG0 for the secondary bus) over a 256 KiB window.
//!
//! The controller is off after UEFI's ExitBootServices (no ACPI), so it is
//! brought up here through bpmpd (power gate, clock, resets), the P2U PHYs,
//! the APPL block and the root port, then the link is trained. Only the one
//! controller named by PCID_TEGRA194_APPL (default C5, the NVMe slot) is touched.
//! Nothing is written to a device other than the PCI configuration header of
//! the single endpoint behind the root port (BAR assignment, command register).

use std::cell::Cell;
use std::fs;
use std::io;
use std::thread::sleep;
use std::time::{Duration, Instant};

use common::{MemoryType, PhysBorrowed, Prot};
use fdt::properties::PHandle;
use pci_types::PciAddress;

use super::{parse_interrupt_map, Fdt, InterruptMap};

const DEFAULT_APPL: u64 = 0x141a_0000;
const BUS_ROOT: u8 = 0;
const BUS_SECONDARY: u8 = 1;

// APPL registers
const APPL_PINMUX: usize = 0x0;
const APPL_CTRL: usize = 0x4;
const APPL_INTR_EN_L0_0: usize = 0x8;
const APPL_INTR_EN_L1_8_0: usize = 0x44;
const APPL_LINK_STATUS: usize = 0xcc;
const APPL_DEBUG: usize = 0xd0;
const APPL_DM_TYPE: usize = 0x100;
const APPL_CFG_BASE_ADDR: usize = 0x104;
const APPL_CFG_IATU_DMA_BASE_ADDR: usize = 0x108;
const APPL_CFG_MISC: usize = 0x110;
const APPL_CFG_SLCG_OVERRIDE: usize = 0x114;

// DBI (root port) registers
const PCI_COMMAND: usize = 0x4;
const PCI_IO_BASE: usize = 0x1c;
const PCI_MEM_BASE: usize = 0x20;
const PCI_PREF_MEMORY_BASE: usize = 0x24;
const PCI_EXP_LNKCAP: usize = 0x7c;
const PCI_EXP_LNKCTL_STATUS: usize = 0x80;
const PCI_EXP_LNKCTL_STS_2: usize = 0xa0;
const PORT_LOGIC_ACK_F_ASPM_CTRL: usize = 0x70c;
const PCIE_PORT_LINK_CONTROL: usize = 0x710;
const PORT_LOGIC_GEN2_CTRL: usize = 0x80c;
const PORT_LOGIC_AMBA_ERROR_RESPONSE_DEFAULT: usize = 0x8d0;
const PCIE_MISC_CONTROL_1_OFF: usize = 0x8bc;
const GEN3_RELATED_OFF: usize = 0x890;
const GEN3_EQ_CONTROL_OFF: usize = 0x8a8;
const CAP_SPCIE_CAP_OFF: usize = 0x154;

struct Mapping {
    mem: PhysBorrowed,
}

impl Mapping {
    fn new(phys: u64, size: usize) -> io::Result<Self> {
        let mem = PhysBorrowed::map(
            phys.try_into().map_err(|_| io::Error::from(io::ErrorKind::InvalidInput))?,
            size,
            Prot::RW,
            MemoryType::DeviceMemory,
        )?;
        Ok(Self { mem })
    }
    fn p(&self, off: usize) -> *mut u8 {
        unsafe { self.mem.as_ptr().cast::<u8>().add(off) }
    }
    fn r32(&self, off: usize) -> u32 {
        unsafe { (self.p(off) as *const u32).read_volatile() }
    }
    fn w32(&self, off: usize, v: u32) {
        unsafe { (self.p(off) as *mut u32).write_volatile(v) }
    }
    fn r16(&self, off: usize) -> u16 {
        unsafe { (self.p(off) as *const u16).read_volatile() }
    }
    fn w16(&self, off: usize, v: u16) {
        unsafe { (self.p(off) as *mut u16).write_volatile(v) }
    }
    fn r8(&self, off: usize) -> u8 {
        unsafe { self.p(off).read_volatile() }
    }
    fn w8(&self, off: usize, v: u8) {
        unsafe { self.p(off).write_volatile(v) }
    }
    fn rmw(&self, off: usize, f: impl FnOnce(u32) -> u32) {
        self.w32(off, f(self.r32(off)))
    }
}

pub struct Tegra194 {
    dbi: Mapping,
    atu: Mapping,
    cfg: Mapping,
    cfg_cpu: u64,
    /// CPU address minus PCI bus address of the non-prefetchable memory window.
    mem_offset: u64,
    /// The ATU region 0 target currently programmed (bus/dev/func word).
    cur_target: Cell<Option<u32>>,
}

fn cells(dt_prop: &[u8]) -> Vec<u32> {
    dt_prop
        .chunks_exact(4)
        .map(|c| u32::from_be_bytes(c.try_into().unwrap()))
        .collect()
}

fn bpmp_write(path: &str, cmd: &str) -> io::Result<()> {
    let p = format!("/scheme/bpmp/{path}");
    let r = fs::OpenOptions::new().write(true).open(&p).and_then(|mut f| {
        use std::io::Write;
        f.write_all(cmd.as_bytes())
    });
    match &r {
        Ok(()) => log::debug!("pcid: bpmp {path} <- {cmd}: ok"),
        Err(e) => log::warn!("pcid: bpmp {path} <- {cmd}: {e}"),
    }
    r
}

fn bpmp_read(path: &str) -> io::Result<String> {
    fs::read_to_string(format!("/scheme/bpmp/{path}")).map(|s| s.trim().to_string())
}

/// `<&bpmp id>` entries of a clocks/resets/power-domains property: the ids.
fn bpmp_ids(prop: Option<&[u8]>) -> Vec<u32> {
    cells(prop.unwrap_or(&[])).chunks_exact(2).map(|c| c[1]).collect()
}

impl Tegra194 {
    /// Find the controller (APPL base PCID_TEGRA194_APPL, default C5), bring it
    /// up and train the link.
    pub fn probe(dt: &Fdt<'_>) -> io::Result<(Self, Vec<InterruptMap>, [u32; 4])> {
        let want = std::env::var("PCID_TEGRA194_APPL")
            .ok()
            .and_then(|s| u64::from_str_radix(s.trim_start_matches("0x"), 16).ok())
            .unwrap_or(DEFAULT_APPL);
        let node = dt
            .all_compatible(&["nvidia,tegra194-pcie"])
            .find(|n| {
                n.reg()
                    .and_then(|r| r.iter::<u64, u64>().next())
                    .and_then(|r| r.ok())
                    .map(|r| r.address == want)
                    .unwrap_or(false)
            })
            .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "no nvidia,tegra194-pcie node for the selected controller"))?;
        if node.raw_property("status").map(|p| !p.value.starts_with(b"okay")).unwrap_or(false) {
            return Err(io::Error::new(io::ErrorKind::NotFound, "controller is disabled in the devicetree"));
        }

        // reg-names = "appl", "config", "atu_dma", "dbi"
        let names = node.raw_property("reg-names").map(|p| p.value.to_vec()).unwrap_or_default();
        let names: Vec<&[u8]> = names.split(|b| *b == 0).filter(|s| !s.is_empty()).collect();
        let regs: Vec<(u64, u64)> = node
            .reg()
            .ok_or_else(|| io::Error::from(io::ErrorKind::InvalidData))?
            .iter::<u64, u64>()
            .filter_map(|r| r.ok())
            .map(|r| (r.address, r.len))
            .collect();
        let reg = |name: &str| -> io::Result<(u64, u64)> {
            names
                .iter()
                .position(|n| *n == name.as_bytes())
                .and_then(|i| regs.get(i).copied())
                .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, format!("no reg '{name}'")))
        };
        let (appl_pa, appl_sz) = reg("appl")?;
        let (cfg_pa, cfg_sz) = reg("config")?;
        let (atu_pa, atu_sz) = reg("atu_dma")?;
        let (dbi_pa, dbi_sz) = reg("dbi")?;

        let pg = *bpmp_ids(node.raw_property("power-domains").map(|p| p.value))
            .first()
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "no power-domains"))?;
        let clk = *bpmp_ids(node.raw_property("clocks").map(|p| p.value))
            .first()
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "no clocks"))?;
        // reset-names = "apb", "core"
        let rst = bpmp_ids(node.raw_property("resets").map(|p| p.value));
        let (rst_apb, rst_core) = match rst[..] {
            [a, c, ..] => (a, c),
            _ => return Err(io::Error::new(io::ErrorKind::InvalidData, "need two resets")),
        };
        let lanes = node
            .raw_property("num-lanes")
            .map(|p| cells(p.value).first().copied().unwrap_or(1))
            .unwrap_or(1);
        let ctrl_id = node
            .raw_property("nvidia,bpmp")
            .map(|p| cells(p.value).get(1).copied().unwrap_or(0))
            .unwrap_or(0);

        // P2U PHYs: phys = <&p2u ...>, each node's first reg.
        let mut p2u = Vec::new();
        for ph in cells(node.raw_property("phys").map(|p| p.value).unwrap_or(&[])) {
            let phy = dt
                .root()
                .resolve_phandle(PHandle::new(ph))
                .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "bad phys phandle"))?;
            let a = phy
                .reg()
                .and_then(|r| r.iter::<u64, u64>().next())
                .and_then(|r| r.ok())
                .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "phy without reg"))?;
            p2u.push(a.address);
        }

        // ranges: the non-prefetchable 32-bit memory window (space code 2, not prefetchable).
        let ranges = cells(node.raw_property("ranges").map(|p| p.value).unwrap_or(&[]));
        let (mem_pci, mem_cpu, mem_size) = ranges
            .chunks_exact(7)
            .find(|r| (r[0] >> 24) & 3 == 2 && r[0] & (1 << 30) == 0)
            .map(|r| (u64::from(r[2]) | u64::from(r[1]) << 32, u64::from(r[4]) | u64::from(r[3]) << 32, u64::from(r[6]) | u64::from(r[5]) << 32))
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "no non-prefetchable memory range"))?;

        let appl = Mapping::new(appl_pa, appl_sz as usize)?;
        let dbi = Mapping::new(dbi_pa, dbi_sz as usize)?;
        let atu = Mapping::new(atu_pa, atu_sz as usize)?;
        let cfg = Mapping::new(cfg_pa, cfg_sz as usize)?;
        let host = Self {
            dbi,
            atu,
            cfg,
            cfg_cpu: cfg_pa,
            mem_offset: mem_cpu - mem_pci,
            cur_target: Cell::new(None),
        };

        // Power on first (idempotent): the DBI must not be read while the controller is off, that hangs the SoC.
        host.power_on(&appl, ctrl_id, pg, clk, rst_apb, rst_core, &p2u, dbi_pa, atu_pa)?;
        if !host.link_up() {
            host.train(&appl, clk, lanes)?;
        } else {
            log::info!("pcid: Tegra194 PCIe C{ctrl_id}: link already up, not re-training");
        }
        if !host.link_up() {
            return Err(io::Error::new(io::ErrorKind::NotConnected, "PCIe link is down (no device or training failed)"));
        }
        let st = host.dbi.r32(PCI_EXP_LNKCTL_STATUS);
        log::info!(
            "pcid: Tegra194 PCIe C{ctrl_id}: link up, gen{} x{}",
            (st >> 16) & 0xf,
            (st >> 20) & 0x3f
        );
        host.assign_resources(&appl, mem_pci, mem_cpu, mem_size);

        let (imap, mask) = parse_interrupt_map(dt, &node);
        Ok((host, imap, mask))
    }

    fn link_up(&self) -> bool {
        (self.dbi.r32(PCI_EXP_LNKCTL_STATUS) >> 29) & 1 == 1
    }

    #[allow(clippy::too_many_arguments)]
    fn power_on(
        &self,
        appl: &Mapping,
        ctrl_id: u32,
        pg: u32,
        clk: u32,
        rst_apb: u32,
        rst_core: u32,
        p2u: &[u64],
        dbi_pa: u64,
        atu_pa: u64,
    ) -> io::Result<()> {
        // bpmpd comes up after pcid in the boot order: wait for it.
        let t0 = Instant::now();
        while bpmp_read("ping").is_err() {
            if t0.elapsed() > Duration::from_secs(60) {
                return Err(io::Error::new(io::ErrorKind::TimedOut, "bpmpd (scheme bpmp) did not appear"));
            }
            sleep(Duration::from_millis(200));
        }
        log::info!("pcid: Tegra194 PCIe C{ctrl_id}: powering up");
        // The controller-state call is rejected by the Xavier BPMP for C5 (T194 lists 0-4); optional.
        let _ = bpmp_write(&format!("uphy/{ctrl_id}"), "on");
        sleep(Duration::from_millis(100)); // T_PVPERL
        bpmp_write(&format!("pg/{pg}"), "on")?;
        bpmp_write(&format!("clk/{clk}"), "enable")?;
        bpmp_write(&format!("reset/{rst_apb}"), "deassert")?;
        sleep(Duration::from_millis(1));

        // P2U (Tegra194 path): GEN3/GEN4 init-preset EQ training, RX debounce.
        for &base in p2u {
            let p = Mapping::new(base, 0x1000)?;
            p.rmw(0xc0, |v| (v & !1) | 2);
            p.rmw(0xc4, |v| v | 2);
            p.rmw(0xa4, |v| (v & !0xffff) | 160);
        }

        // APPL: root-port mode, DBI/iATU bases, interrupts.
        appl.w32(APPL_CFG_BASE_ADDR, (dbi_pa & 0xffff_f000) as u32);
        appl.w32(APPL_DM_TYPE, 0x4);
        appl.w32(APPL_CFG_SLCG_OVERRIDE, 0);
        appl.rmw(APPL_CTRL, |v| v | 1 << 6);
        appl.rmw(APPL_CFG_MISC, |v| v | 3 << 10);
        appl.rmw(APPL_PINMUX, |v| (v | 1 << 2) & !(1 << 3));
        appl.w32(APPL_CFG_IATU_DMA_BASE_ADDR, (atu_pa & 0xfffc_0000) as u32);
        appl.rmw(APPL_INTR_EN_L0_0, |v| v | 1 << 8 | 1 << 30);
        appl.rmw(APPL_INTR_EN_L1_8_0, |v| v | 1 << 11);
        bpmp_write(&format!("reset/{rst_core}"), "deassert")?;
        sleep(Duration::from_millis(1));
        Ok(())
    }

    /// Root port (DBI) setup (edk2 PrepareHost), PERST# and LTSSM, then wait for the link.
    fn train(&self, appl: &Mapping, clk: u32, lanes: u32) -> io::Result<()> {
        let d = &self.dbi;
        d.rmw(PCIE_MISC_CONTROL_1_OFF, |v| v | 1); // DBI_RO_WR_EN while changing read-only fields
        d.rmw(PCI_IO_BASE, |v| v & !(1 | 1 << 8));
        d.rmw(PCI_PREF_MEMORY_BASE, |v| v | 1 | 1 << 16);
        d.rmw(PORT_LOGIC_AMBA_ERROR_RESPONSE_DEFAULT, |v| (v & !(3 << 3)) | 2 << 3); // CRS reads as 0xFFFF0001
        d.rmw(PCI_EXP_LNKCAP, |v| (v & !0x3f0) | (lanes << 4));
        // Gen3/Gen4 EQ presets
        let pl16 = Self::find_ext_cap(d, 0x26);
        for i in 0..lanes as usize {
            let h = d.r16(CAP_SPCIE_CAP_OFF + i * 2);
            d.w16(CAP_SPCIE_CAP_OFF + i * 2, (h & !0xf & !0xf00) | 5 | 5 << 8);
            if let Some(off) = pl16 {
                let c = d.r8(off + 0x20 + i);
                d.w8(off + 0x20 + i, (c & !0xf & !0xf0) | 5 | 5 << 4);
            }
        }
        d.rmw(GEN3_RELATED_OFF, |v| v & !(3 << 24));
        d.rmw(GEN3_EQ_CONTROL_OFF, |v| (v & !0x00ff_ff00 & !0xf) | 0x3ff << 8);
        d.rmw(GEN3_RELATED_OFF, |v| (v & !(3 << 24)) | 1 << 24);
        d.rmw(GEN3_EQ_CONTROL_OFF, |v| v & !0x00ff_ff00 & !0xf);
        d.rmw(GEN3_RELATED_OFF, |v| v & !(3 << 24));
        if let Some(off) = Self::find_ext_cap(d, 0x1e) {
            d.rmw(off + 4, |v| v & !(0x8 | 0x4)); // no ASPM L1.1/L1.2 (no CLKREQ dependency)
        }
        d.rmw(PCI_EXP_LNKCAP, |v| (v & !0xf) | 3); // max Gen3
        d.rmw(PCI_EXP_LNKCTL_STS_2, |v| (v & !0xf) | 3);
        d.rmw(PORT_LOGIC_ACK_F_ASPM_CTRL, |v| (v & !(0xff << 8 | 0xff << 16)) | 52 << 8 | 52 << 16);
        d.rmw(PORT_LOGIC_GEN2_CTRL, |v| v & !0xff);
        let cap = match lanes {
            1 => 0x1,
            2 => 0x3,
            4 => 0x7,
            _ => 0xf,
        };
        d.rmw(PCIE_PORT_LINK_CONTROL, |v| ((v & !(1 << 7) & !0x3f_0000) | 1 << 5) | cap << 16);
        d.rmw(PORT_LOGIC_GEN2_CTRL, |v| (v & !0x1f00) | lanes << 8);
        d.w32(0x10, 0);
        d.w32(0x14, 0);
        d.rmw(0x3c, |v| (v & 0xffff_00ff) | 0x100);
        d.rmw(0x18, |v| (v & 0xff00_0000) | 0x00ff_0100); // primary 0, secondary 1, subordinate 255
        d.rmw(PCI_COMMAND, |v| (v & 0xffff_0000) | 0x7 | 1 << 8);
        d.w32(0x8, 0x0604_00a1);
        d.rmw(PORT_LOGIC_GEN2_CTRL, |v| v | 1 << 17); // direct speed change
        d.rmw(PCIE_MISC_CONTROL_1_OFF, |v| v & !1);
        bpmp_write(&format!("clk/{clk}"), "rate 500000000")?;

        // PERST# / LTSSM
        appl.rmw(APPL_PINMUX, |v| v & !1);
        sleep(Duration::from_millis(1));
        appl.rmw(APPL_CTRL, |v| v | 1 << 7);
        appl.rmw(APPL_PINMUX, |v| v | 1);
        sleep(Duration::from_millis(200));
        let t0 = Instant::now();
        while !self.link_up() && t0.elapsed() < Duration::from_secs(2) {
            sleep(Duration::from_millis(50));
        }
        log::debug!(
            "pcid: Tegra194 PCIe: APPL link status {:#x}, debug {:#x}",
            appl.r32(APPL_LINK_STATUS),
            appl.r32(APPL_DEBUG)
        );
        Ok(())
    }

    fn find_ext_cap(d: &Mapping, id: u16) -> Option<usize> {
        let mut pos = 0x100usize;
        let mut ttl = 480;
        let mut h = d.r32(pos);
        if h == 0 {
            return None;
        }
        while ttl > 0 {
            if (h & 0xffff) as u16 == id {
                return Some(pos);
            }
            pos = ((h >> 20) & 0xffc) as usize;
            if pos < 0x100 {
                break;
            }
            h = d.r32(pos);
            ttl -= 1;
        }
        None
    }

    fn atu_region(&self, idx: usize, ty: u32, cpu: u64, pci: u64, size: u64) {
        let r = idx * 0x200;
        let max = cpu + size - 1;
        self.atu.w32(r + 0x8, cpu as u32);
        self.atu.w32(r + 0xc, (cpu >> 32) as u32);
        self.atu.w32(r + 0x10, max as u32);
        self.atu.w32(r + 0x20, (max >> 32) as u32);
        self.atu.w32(r + 0x14, pci as u32);
        self.atu.w32(r + 0x18, (pci >> 32) as u32);
        self.atu.w32(r, ty | 1 << 13);
        self.atu.w32(r + 0x4, 1 << 31);
    }

    /// Give the single endpoint behind the root port its BARs inside the
    /// non-prefetchable memory window and open the window on the root port and
    /// the outbound iATU. Reads or writes only configuration registers.
    fn assign_resources(&self, appl: &Mapping, mem_pci: u64, mem_cpu: u64, mem_size: u64) {
        let _ = appl;
        let id = unsafe { self.read(PciAddress::new(0, BUS_SECONDARY, 0, 0), 0) };
        if id == 0xffff_ffff || id == 0 {
            log::warn!("pcid: Tegra194 PCIe: nothing answers at bus 1 dev 0");
            return;
        }
        let ep = PciAddress::new(0, BUS_SECONDARY, 0, 0);
        let mut cursor = mem_pci;
        let end = mem_pci + mem_size;
        let mut i = 0u16;
        while i < 6 {
            let off = 0x10 + i * 4;
            let orig = unsafe { self.read(ep, off) };
            if orig & 1 == 1 {
                i += 1; // I/O BAR: not assigned here
                continue;
            }
            let is64 = (orig >> 1) & 3 == 2;
            unsafe { self.write(ep, off, 0xffff_ffff) };
            let lo = unsafe { self.read(ep, off) } & !0xf;
            let mut hi = 0xffff_ffffu32;
            if is64 {
                unsafe { self.write(ep, off + 4, 0xffff_ffff) };
                hi = unsafe { self.read(ep, off + 4) };
            }
            let mask = if is64 { u64::from(hi) << 32 | u64::from(lo) } else { u64::from(lo) | 0xffff_ffff_0000_0000 };
            if lo == 0 && (!is64 || hi == 0) {
                unsafe {
                    self.write(ep, off, orig);
                    if is64 {
                        self.write(ep, off + 4, 0);
                    }
                }
                i += if is64 { 2 } else { 1 };
                continue;
            }
            let size = (!mask).wrapping_add(1);
            let base = (cursor + size - 1) & !(size - 1);
            if base + size > end {
                log::warn!("pcid: Tegra194 PCIe: no room for BAR{i} ({size:#x})");
                unsafe { self.write(ep, off, orig) };
                i += if is64 { 2 } else { 1 };
                continue;
            }
            unsafe {
                self.write(ep, off, (base as u32 & !0xf) | (orig & 0xf));
                if is64 {
                    self.write(ep, off + 4, (base >> 32) as u32);
                }
            }
            log::info!("pcid: Tegra194 PCIe: bus 1 dev 0 BAR{i} at PCI {base:#x} (size {size:#x})");
            cursor = base + size;
            i += if is64 { 2 } else { 1 };
        }
        // Root port memory window [mem_pci, cursor rounded up to 1 MiB).
        let limit = ((cursor + 0xf_ffff) & !0xf_ffff) - 1;
        self.dbi.w32(PCI_MEM_BASE, ((limit >> 16) as u32 & 0xfff0) << 16 | ((mem_pci >> 16) as u32 & 0xfff0));
        self.atu_region(2, 0, mem_cpu, mem_pci, limit - mem_pci + 1);
        // Endpoint: memory decode and bus mastering.
        let cmd = unsafe { self.read(ep, 4) };
        unsafe { self.write(ep, 4, (cmd & 0xffff) | 0x6) };
    }

    /// PCI bus address of the memory window to CPU physical address.
    pub fn mem_to_cpu(&self, pci: u64) -> u64 {
        pci + self.mem_offset
    }

    fn cfg_access(&self, a: PciAddress, off: u16) -> Option<(&Mapping, usize)> {
        let off = usize::from(off);
        match a.bus() {
            BUS_ROOT if a.device() == 0 && a.function() == 0 => Some((&self.dbi, off)),
            BUS_SECONDARY if a.device() == 0 => {
                let target = u32::from(a.bus()) << 24 | u32::from(a.device()) << 19 | u32::from(a.function()) << 16;
                if self.cur_target.get() != Some(target) {
                    self.atu_region(0, 0x4, self.cfg_cpu, u64::from(target), 0x40000);
                    self.cur_target.set(Some(target));
                }
                Some((&self.cfg, off))
            }
            _ => None,
        }
    }

    pub unsafe fn read(&self, a: PciAddress, off: u16) -> u32 {
        match self.cfg_access(a, off) {
            Some((m, o)) => m.r32(o),
            None => 0xffff_ffff,
        }
    }

    pub unsafe fn write(&self, a: PciAddress, off: u16, v: u32) {
        if let Some((m, o)) = self.cfg_access(a, off) {
            m.w32(o, v)
        }
    }
}
