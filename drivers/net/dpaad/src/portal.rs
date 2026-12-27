//! BMan and QMan SW Portal 0 ring/command operations (CENA + CINH).

use std::ptr::{read_volatile, write_volatile};

use common::{MemoryType, Prot};

use crate::ccsr::{dsb_sy, rd_be32, wr_be32};
use crate::regs::*;

#[inline(always)]
unsafe fn dc_cvac(addr: usize) {
    #[cfg(target_arch = "aarch64")]
    core::arch::asm!("dc cvac, {0}", in(reg) addr, options(nostack, preserves_flags));
    #[cfg(not(target_arch = "aarch64"))]
    let _ = addr;
}

#[inline(always)]
unsafe fn dc_civac(addr: usize) {
    #[cfg(target_arch = "aarch64")]
    core::arch::asm!("dc civac, {0}", in(reg) addr, options(nostack, preserves_flags));
    #[cfg(not(target_arch = "aarch64"))]
    let _ = addr;
}

#[inline(always)]
unsafe fn zero_cl(addr: usize) {
    let p = addr as *mut u64;
    for i in 0..8 {
        write_volatile(p.add(i), 0);
    }
}

#[inline(always)]
fn cyc_diff(ring_size: usize, first: usize, last: usize) -> usize {
    if first <= last {
        last - first
    } else {
        ring_size + last - first
    }
}

pub struct BmanPortal {
    ce: usize,
    ci: usize,
    rcr_idx: usize,
    rcr_ci: usize,
    rcr_avail: usize,
    rcr_vbit: u8,
    mc_rridx: usize,
    mc_vbit: u8,
}

impl BmanPortal {
    pub unsafe fn new(ce_phys: usize, ci_phys: usize) -> Result<Self, String> {
        let ce = common::physmap(ce_phys, 0x4000, Prot::RW, MemoryType::Writeback)
            .map_err(|e| format!("physmap BMan CENA {ce_phys:#x}: {e}"))? as usize;
        let ci = common::physmap(ci_phys, 0x4000, Prot::RW, MemoryType::DeviceMemory)
            .map_err(|e| format!("physmap BMan CINH {ci_phys:#x}: {e}"))? as usize;

        let rcr_ci = (rd_be32(ci, BM_REG_RCR_CI_CINH) as usize) & (BM_RCR_SIZE - 1);
        let rcr_pi_raw = rd_be32(ci, BM_REG_RCR_PI_CINH) as usize;
        let rcr_idx = rcr_pi_raw & (BM_RCR_SIZE - 1);
        let rcr_vbit = if (rcr_pi_raw & BM_RCR_SIZE) != 0 {
            BM_RCR_VERB_VBIT
        } else {
            0
        };
        let rcr_avail = BM_RCR_SIZE - 1 - cyc_diff(BM_RCR_SIZE, rcr_ci, rcr_idx);

        // RPM = 2 (valid-bit production)
        let cfg = (rd_be32(ci, BM_REG_CFG) & 0xffff_ffe0) | 2;
        wr_be32(ci, BM_REG_CFG, cfg);

        // Determine starting MC RR index & vbit from CR verb valid-bit (per bman.h bm_mc_init)
        dc_civac(ce + BM_CL_CR);
        dsb_sy();
        let cr_verb = read_volatile((ce + BM_CL_CR) as *const u8);
        let mc_rridx = if (cr_verb & BM_MCC_VERB_VBIT) != 0 {
            0
        } else {
            1
        };
        let mc_vbit = if mc_rridx != 0 { BM_MCC_VERB_VBIT } else { 0 };

        // Disable & mask portal IRQs
        wr_be32(ci, BM_REG_ISDR, 0xffff_ffff);
        wr_be32(ci, BM_REG_IER, 0);
        wr_be32(ci, BM_REG_ISR, 0xffff_ffff);
        wr_be32(ci, BM_REG_IIR, 1);

        Ok(Self {
            ce,
            ci,
            rcr_idx,
            rcr_ci,
            rcr_avail,
            rcr_vbit,
            mc_rridx,
            mc_vbit,
        })
    }

    pub unsafe fn release(&mut self, bpid: u8, addrs: &[u64]) -> Result<(), &'static str> {
        if addrs.is_empty() || addrs.len() > 8 {
            return Err("invalid BMan release count");
        }
        if self.rcr_avail < 2 {
            dc_civac(self.ce + BM_CL_RCR_CI_CENA);
            dsb_sy();
            let new_ci = (rd_be32(self.ci, BM_REG_RCR_CI_CINH) as usize) & (BM_RCR_SIZE - 1);
            self.rcr_avail += cyc_diff(BM_RCR_SIZE, self.rcr_ci, new_ci);
            self.rcr_ci = new_ci;
        }
        if self.rcr_avail == 0 {
            return Err("BMan RCR full");
        }

        let entry = self.ce + BM_CL_RCR + (self.rcr_idx << 6);
        zero_cl(entry);

        // First buffer slot occupies bytes 0..8, overlapping byte 0 (verb) which is written last.
        let b0 = BmBufHw::with_bpid(bpid, addrs[0]).opaque_be.to_ne_bytes();
        for i in 1..8 {
            write_volatile((entry + i) as *mut u8, b0[i]);
        }
        for (idx, &addr) in addrs.iter().enumerate().skip(1) {
            let hw = BmBufHw::with_bpid(0, addr);
            write_volatile((entry + idx * 8) as *mut u64, hw.opaque_be);
        }

        dsb_sy();
        let verb = BM_RCR_VERB_CMD_BPID_SINGLE | (addrs.len() as u8 & 0x0f) | self.rcr_vbit;
        write_volatile(entry as *mut u8, verb);
        dsb_sy();
        dc_cvac(entry);
        dsb_sy();

        self.rcr_idx = (self.rcr_idx + 1) & (BM_RCR_SIZE - 1);
        if self.rcr_idx == 0 {
            self.rcr_vbit ^= BM_RCR_VERB_VBIT;
        }
        self.rcr_avail -= 1;
        Ok(())
    }

    pub unsafe fn acquire_into(&mut self, bpid: u8, count: u8, dst: &mut [u64]) -> usize {
        let max = (count as usize).min(dst.len()).min(8);
        if max == 0 {
            return 0;
        }
        let cr = self.ce + BM_CL_CR;
        let rr = self.ce + BM_CL_RR0 + self.mc_rridx * 64;

        zero_cl(cr);
        write_volatile((cr + 1) as *mut u8, bpid);
        dsb_sy();
        write_volatile(
            cr as *mut u8,
            BM_MCC_VERB_CMD_ACQUIRE | (max as u8 & 0x0f) | self.mc_vbit,
        );
        dsb_sy();
        dc_cvac(cr);
        dc_civac(rr);
        dsb_sy();

        for _ in 0..100_000 {
            dc_civac(rr);
            dsb_sy();
            let verb = read_volatile(rr as *const u8);
            if verb != 0 {
                let got = ((verb & 0x0f) as usize).min(max);
                for (i, slot) in dst[..got].iter_mut().enumerate() {
                    let raw = read_volatile((rr + i * 8) as *const u64);
                    // Clear byte 0 (verb) / byte 1 (bpid) -> lower 48 bits are address
                    *slot = BmBufHw { opaque_be: raw }.addr();
                }
                self.mc_rridx ^= 1;
                self.mc_vbit ^= BM_MCC_VERB_VBIT;
                return got;
            }
        }
        log::warn!("dpaad: BMan acquire timeout (bpid={bpid})");
        self.mc_rridx ^= 1;
        self.mc_vbit ^= BM_MCC_VERB_VBIT;
        0
    }

    /// Diagnostic only (stall dump): issues the BMan QUERY management command and returns the raw
    /// result bytes 32..64 (pool availability state followed by depletion state).
    pub unsafe fn query_pools_raw(&mut self) -> Option<[u8; 32]> {
        let cr = self.ce + BM_CL_CR;
        let rr = self.ce + BM_CL_RR0 + self.mc_rridx * 64;
        zero_cl(cr);
        dsb_sy();
        write_volatile(cr as *mut u8, BM_MCC_VERB_CMD_QUERY | self.mc_vbit);
        dsb_sy();
        dc_cvac(cr);
        dc_civac(rr);
        dsb_sy();
        let mut out = None;
        for _ in 0..100_000 {
            dc_civac(rr);
            dsb_sy();
            if read_volatile(rr as *const u8) != 0 {
                let mut b = [0u8; 32];
                for (i, v) in b.iter_mut().enumerate() {
                    *v = read_volatile((rr + 32 + i) as *const u8);
                }
                out = Some(b);
                break;
            }
        }
        self.mc_rridx ^= 1;
        self.mc_vbit ^= BM_MCC_VERB_VBIT;
        out
    }

    /// Diagnostic only: BMan portal ring state.
    pub unsafe fn dump(&self) -> String {
        format!(
            "bman portal: rcr_pi={:#x} rcr_ci={:#x} sw_idx={} sw_ci={} avail={} isr={:#x} ier={:#x}",
            rd_be32(self.ci, BM_REG_RCR_PI_CINH),
            rd_be32(self.ci, BM_REG_RCR_CI_CINH),
            self.rcr_idx,
            self.rcr_ci,
            self.rcr_avail,
            rd_be32(self.ci, BM_REG_ISR),
            rd_be32(self.ci, BM_REG_IER),
        )
    }

    pub unsafe fn acquire(&mut self, bpid: u8, count: u8) -> Vec<u64> {
        let mut buf = [0u64; 8];
        let got = self.acquire_into(bpid, count, &mut buf);
        buf[..got].to_vec()
    }
}

pub struct QmanPortal {
    ce: usize,
    ci: usize,
    eqcr_idx: usize,
    eqcr_ci: usize,
    eqcr_avail: usize,
    eqcr_vbit: u8,
    dqrr_pi: usize,
    dqrr_vbit: u8,
    mc_rridx: usize,
    mc_vbit: u8,
    pub channel: u16,
}

impl QmanPortal {
    pub unsafe fn new(ce_phys: usize, ci_phys: usize, channel: u16) -> Result<Self, String> {
        let ce = common::physmap(ce_phys, 0x4000, Prot::RW, MemoryType::Writeback)
            .map_err(|e| format!("physmap QMan CENA {ce_phys:#x}: {e}"))? as usize;
        let ci = common::physmap(ci_phys, 0x4000, Prot::RW, MemoryType::DeviceMemory)
            .map_err(|e| format!("physmap QMan CINH {ci_phys:#x}: {e}"))? as usize;

        // Silence static dequeue & IRQs first
        wr_be32(ci, QM_REG_DQRR_SDQCR, 0);
        wr_be32(ci, QM_REG_DQRR_VDQCR, 0);
        wr_be32(ci, QM_REG_DQRR_PDQCR, 0);
        wr_be32(ci, QM_REG_ISDR, 0xffff_ffff);
        wr_be32(ci, QM_REG_IER, 0);
        wr_be32(ci, QM_REG_ISR, 0xffff_ffff);
        wr_be32(ci, QM_REG_IIR, 1);

        // EQCR: EPM = 2 (valid-bit), EST = 1 (stash threshold), EP = 1
        let eqcr_ci = (rd_be32(ci, QM_REG_EQCR_CI_CINH) as usize) & (QM_EQCR_SIZE - 1);
        let eqcr_pi_raw = rd_be32(ci, QM_REG_EQCR_PI_CINH) as usize;
        let eqcr_idx = eqcr_pi_raw & (QM_EQCR_SIZE - 1);
        let eqcr_vbit = if (eqcr_pi_raw & QM_EQCR_SIZE) != 0 {
            QM_EQCR_VERB_VBIT
        } else {
            0
        };
        let eqcr_avail = QM_EQCR_SIZE - 1 - cyc_diff(QM_EQCR_SIZE, eqcr_ci, eqcr_idx);
        dc_civac(ce + QM_CL_EQCR_CI_CENA);

        let mut cfg = rd_be32(ci, QM_REG_CFG);
        cfg = (cfg & 0x00ff_ffff) | (1 << 28) | (1 << 26) | (2 << 24);
        wr_be32(ci, QM_REG_CFG, cfg);

        // DQRR: dpush (DP=0), pvb, Discrete Consumption Ack (DCM=2), max_fill=15
        let dqrr_pi_raw = rd_be32(ci, QM_REG_DQRR_PI_CINH) as usize;
        let dqrr_pi = dqrr_pi_raw & (QM_DQRR_SIZE - 1);
        let dqrr_ci = (rd_be32(ci, QM_REG_DQRR_CI_CINH) as usize) & (QM_DQRR_SIZE - 1);
        let dqrr_fill = cyc_diff(QM_DQRR_SIZE, dqrr_ci, dqrr_pi);
        let dqrr_vbit = if (dqrr_pi_raw & QM_DQRR_SIZE) != 0 {
            QM_DQRR_VERB_VBIT
        } else {
            0
        };
        for idx in 0..QM_DQRR_SIZE {
            dc_civac(ce + QM_CL_DQRR + (idx << 6));
        }
        cfg = (rd_be32(ci, QM_REG_CFG) & 0xff00_0f00)
            | (15 << 20) // DQRR_MF = 15
            | (0 << 18)  // DP = 0 (push)
            | (2 << 16)  // DCM = 2 (DCA)
            | 0xa0;      // RE + SE
        wr_be32(ci, QM_REG_CFG, cfg);

        // Clear any stale DQRR entries using S=1 bitmask mode
        if dqrr_fill > 0 {
            wr_be32(ci, QM_REG_DQRR_DCAP, (1 << 8) | (0xffff << 16));
        }

        // MR: MM = 0 (cci)
        cfg = rd_be32(ci, QM_REG_CFG) & 0xffff_f0ff;
        wr_be32(ci, QM_REG_CFG, cfg);

        // Determine starting MC RR index & vbit from CR verb valid-bit (per qman.h qm_mc_init)
        dc_civac(ce + QM_CL_CR);
        dsb_sy();
        let cr_verb = read_volatile((ce + QM_CL_CR) as *const u8);
        let mc_rridx = if (cr_verb & QM_MCC_VERB_VBIT) != 0 {
            0
        } else {
            1
        };
        let mc_vbit = if mc_rridx != 0 { QM_MCC_VERB_VBIT } else { 0 };

        wr_be32(ci, QM_REG_DQRR_ITR, 0);
        wr_be32(ci, QM_REG_MR_ITR, 0);
        wr_be32(ci, QM_REG_ITPR, 0);
        dsb_sy();

        // Enable static dequeue on portal dedicated channel
        let sdqcr = QM_SDQCR_COUNT_UPTO3
            | QM_SDQCR_DEDICATED_PRECEDENCE
            | QM_SDQCR_TYPE_PRIO_QOS
            | qm_sdqcr_token(0xab)
            | QM_SDQCR_CHANNELS_DEDICATED;
        wr_be32(ci, QM_REG_DQRR_SDQCR, sdqcr);
        dsb_sy();

        Ok(Self {
            ce,
            ci,
            eqcr_idx,
            eqcr_ci,
            eqcr_avail,
            eqcr_vbit,
            dqrr_pi,
            dqrr_vbit,
            mc_rridx,
            mc_vbit,
            channel,
        })
    }

    pub unsafe fn init_fq(
        &mut self,
        fqid: u32,
        dest_channel: u16,
        wq: u8,
        fq_ctrl: u16,
        context_b: u32,
        context_a: Option<u64>,
    ) -> Result<(), String> {
        let cr = self.ce + QM_CL_CR;
        let rr = self.ce + QM_CL_RR0 + self.mc_rridx * 64;
        zero_cl(cr);

        let mut we_mask = QM_INITFQ_WE_FQCTRL | QM_INITFQ_WE_DESTWQ | QM_INITFQ_WE_CONTEXTB;
        if context_a.is_some() {
            we_mask |= QM_INITFQ_WE_CONTEXTA;
        }
        let dest_wq = ((dest_channel & 0x1fff) << 3) | ((wq as u16) & 0x7);

        let cmd = cr as *mut QmMcInitFqHw;
        write_volatile(
            cmd,
            QmMcInitFqHw {
                verb: 0,
                reserved0: 0,
                we_mask_be: we_mask.to_be(),
                fqid_be: (fqid & 0x00ff_ffff).to_be(),
                count_be: 0,
                fqd: QmFqdHw {
                    orpc: 0,
                    cgid: 0,
                    fq_ctrl_be: fq_ctrl.to_be(),
                    dest_wq_be: dest_wq.to_be(),
                    ics_cred_be: 0,
                    td_oac_be: 0,
                    context_b_be: context_b.to_be(),
                    context_a_be: context_a.unwrap_or(0).to_be(),
                    oac_query: [0; 2],
                },
                reserved1: [0; 30],
            },
        );
        dsb_sy();
        write_volatile(cr as *mut u8, QM_MCC_VERB_INITFQ_SCHED | self.mc_vbit);
        dsb_sy();
        dc_cvac(cr);
        dc_civac(rr);
        dsb_sy();

        for _ in 0..100_000 {
            dc_civac(rr);
            dsb_sy();
            let verb = read_volatile(rr as *const u8);
            if verb != 0 {
                let res = read_volatile((rr + 1) as *const u8);
                self.mc_rridx ^= 1;
                self.mc_vbit ^= QM_MCC_VERB_VBIT;
                if res != QM_MCR_RESULT_OK {
                    return Err(format!("INITFQ fqid={fqid} failed: result={res:#x}"));
                }
                return Ok(());
            }
        }
        self.mc_rridx ^= 1;
        self.mc_vbit ^= QM_MCC_VERB_VBIT;
        Err(format!("INITFQ fqid={fqid} timed out"))
    }

    pub unsafe fn enqueue(&mut self, fqid: u32, fd: &QmFdHw) -> Result<(), &'static str> {
        if self.eqcr_avail == 0 {
            let old_ci = self.eqcr_ci;
            dc_civac(self.ce + QM_CL_EQCR_CI_CENA);
            dsb_sy();
            let new_ci = (rd_be32(self.ci, QM_REG_EQCR_CI_CINH) as usize) & (QM_EQCR_SIZE - 1);
            let diff = cyc_diff(QM_EQCR_SIZE, old_ci, new_ci);
            self.eqcr_avail += diff;
            self.eqcr_ci = new_ci;
            if diff == 0 {
                return Err("EQCR full");
            }
        }

        let entry = self.ce + QM_CL_EQCR + (self.eqcr_idx << 6);
        zero_cl(entry);
        write_volatile((entry + 8) as *mut u32, (fqid & 0x00ff_ffff).to_be());
        write_volatile((entry + 16) as *mut QmFdHw, *fd);
        dsb_sy();
        write_volatile(entry as *mut u8, QM_EQCR_VERB_CMD_ENQUEUE | self.eqcr_vbit);
        dsb_sy();
        dc_cvac(entry);
        dsb_sy();

        self.eqcr_idx = (self.eqcr_idx + 1) & (QM_EQCR_SIZE - 1);
        if self.eqcr_idx == 0 {
            self.eqcr_vbit ^= QM_EQCR_VERB_VBIT;
        }
        self.eqcr_avail -= 1;
        Ok(())
    }

    /// Pops up to one DQRR entry, returns `(fqid, stat, fd)`, and immediately consumes
    /// it via DCA CINH. Returns `None` if no valid entry is present.
    pub unsafe fn poll_dqrr(&mut self) -> Option<(u32, u8, QmFdHw)> {
        let idx = self.dqrr_pi;
        let entry = self.ce + QM_CL_DQRR + (idx << 6);
        dc_civac(entry);
        dsb_sy();
        let verb = read_volatile(entry as *const u8);
        if (verb & QM_DQRR_VERB_VBIT) != self.dqrr_vbit {
            return None;
        }
        let dq = read_volatile(entry as *const QmDqrrEntryHw);
        let fqid = u32::from_be(dq.fqid_be) & 0x00ff_ffff;
        let stat = dq.stat;
        let fd = dq.fd;

        // Advance cursor
        self.dqrr_pi = (idx + 1) & (QM_DQRR_SIZE - 1);
        if self.dqrr_pi == 0 {
            self.dqrr_vbit ^= QM_DQRR_VERB_VBIT;
        }

        // Consume via DCA (DCAP)
        wr_be32(self.ci, QM_REG_DQRR_DCAP, idx as u32);
        dsb_sy();
        Some((fqid, stat, fd))
    }

    /// Diagnostic only (stall dump): QMan QUERYFQ_NP for `fqid`. Returns
    /// `(state, fqd_link, byte_cnt, frm_cnt)`.
    pub unsafe fn query_fq_np(&mut self, fqid: u32) -> Result<(u8, u32, u32, u32), String> {
        let cr = self.ce + QM_CL_CR;
        let rr = self.ce + QM_CL_RR0 + self.mc_rridx * 64;
        zero_cl(cr);
        write_volatile((cr + 4) as *mut u32, (fqid & 0x00ff_ffff).to_be());
        dsb_sy();
        write_volatile(cr as *mut u8, QM_MCC_VERB_QUERYFQ_NP | self.mc_vbit);
        dsb_sy();
        dc_cvac(cr);
        dc_civac(rr);
        dsb_sy();
        let mut res = Err(format!("QUERYFQ_NP fqid={fqid} timed out"));
        for _ in 0..100_000 {
            dc_civac(rr);
            dsb_sy();
            if read_volatile(rr as *const u8) != 0 {
                let rd32 = |o: usize| u32::from_be(read_volatile((rr + o) as *const u32));
                let result = read_volatile((rr + 1) as *const u8);
                res = if result == QM_MCR_RESULT_OK {
                    Ok((read_volatile((rr + 3) as *const u8), rd32(4), rd32(40), rd32(44)))
                } else {
                    Err(format!("QUERYFQ_NP fqid={fqid} result={result:#x}"))
                };
                break;
            }
        }
        self.mc_rridx ^= 1;
        self.mc_vbit ^= QM_MCC_VERB_VBIT;
        res
    }

    /// Diagnostic only: QMan portal ring state (hardware indices vs the driver's cursor).
    pub unsafe fn dump(&self) -> String {
        let entry = self.ce + QM_CL_DQRR + (self.dqrr_pi << 6);
        dc_civac(entry);
        dsb_sy();
        let verb = read_volatile(entry as *const u8);
        format!(
            "qman portal: eqcr_pi={:#x} eqcr_ci={:#x} sw_eq_idx={} avail={} dqrr_pi={:#x} dqrr_ci={:#x} sw_dq_pi={} sw_vbit={:#x} entry_verb={verb:#x} mr_pi={:#x} mr_ci={:#x} isr={:#x} ier={:#x} isdr={:#x}",
            rd_be32(self.ci, QM_REG_EQCR_PI_CINH),
            rd_be32(self.ci, QM_REG_EQCR_CI_CINH),
            self.eqcr_idx,
            self.eqcr_avail,
            rd_be32(self.ci, QM_REG_DQRR_PI_CINH),
            rd_be32(self.ci, QM_REG_DQRR_CI_CINH),
            self.dqrr_pi,
            self.dqrr_vbit,
            rd_be32(self.ci, QM_REG_MR_PI_CINH),
            rd_be32(self.ci, QM_REG_MR_CI_CINH),
            rd_be32(self.ci, QM_REG_ISR),
            rd_be32(self.ci, QM_REG_IER),
            rd_be32(self.ci, QM_REG_ISDR),
        )
    }

    /// Enable the portal's DQRR non-empty interrupt (`QM_PIRQ_DQRI`) and uninhibit delivery.
    pub unsafe fn enable_dqri_irq(&mut self) {
        wr_be32(self.ci, QM_REG_DQRR_ITR, 0);
        wr_be32(self.ci, QM_REG_ITPR, 0);
        wr_be32(self.ci, QM_REG_ISR, QM_PIRQ_DQRI | QM_PIRQ_DQAVAIL);
        wr_be32(self.ci, QM_REG_ISDR, !QM_PIRQ_DQRI);
        wr_be32(self.ci, QM_REG_IER, QM_PIRQ_DQRI);
        wr_be32(self.ci, QM_REG_IIR, 0);
        dsb_sy();
    }

    /// Clear W1C DQRR/DQAVAIL portal interrupt status bits after draining DQRR.
    pub unsafe fn clear_dqri_irq(&mut self) {
        wr_be32(self.ci, QM_REG_ISR, QM_PIRQ_DQRI | QM_PIRQ_DQAVAIL);
        dsb_sy();
    }
}
