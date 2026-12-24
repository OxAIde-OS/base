#![allow(dead_code)]
//! Global CCSR initialization for BMan, QMan, and DMA memory pools.

use std::ptr::{read_volatile, write_volatile};

use common::dma::Dma;
use common::{MemoryType, Prot};

use crate::regs::*;

pub const RX_BPID: u8 = 1;
pub const TX_BPID: u8 = 2;
pub const BUF_SIZE: usize = 2048;
pub const RX_POOL_COUNT: usize = 256;
pub const TX_POOL_COUNT: usize = 128;

/// 512 KiB tables (order-7 buddy allocations -> 512 KiB aligned).
const TABLE_SIZE: usize = 512 * 1024;

#[inline(always)]
pub unsafe fn rd_be32(base: usize, off: usize) -> u32 {
    u32::from_be(read_volatile((base + off) as *const u32))
}

#[inline(always)]
pub unsafe fn wr_be32(base: usize, off: usize, val: u32) {
    write_volatile((base + off) as *mut u32, val.to_be());
}

#[inline(always)]
pub fn dsb_sy() {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        core::arch::asm!("dsb sy", options(nostack, preserves_flags));
    }
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
}

fn alloc_aligned_table(name: &str, size: usize) -> Result<Dma<[u8]>, String> {
    assert!(size.is_power_of_two() && size >= 4096);
    let dma = Dma::<[u8]>::zeroed_slice(size)
        .map_err(|e| format!("failed to allocate {name} ({size} B): {e}"))?;
    let dma = unsafe { dma.assume_init() };
    let phys = dma.physical() as u64;
    if (phys & (size as u64 - 1)) != 0 {
        return Err(format!(
            "{name} phys {phys:#x} is not aligned to {size:#x}"
        ));
    }
    Ok(dma)
}

pub struct CcsrResources {
    pub bman_ccsr: usize,
    pub qman_ccsr: usize,
    pub fman_ccsr: usize,
    _fbpr: Dma<[u8]>,
    _fqd: Dma<[u8]>,
    _pfdr: Dma<[u8]>,
    pub rx_slab: Dma<[u8]>,
    pub tx_slab: Dma<[u8]>,
}

impl CcsrResources {
    pub unsafe fn init(
        bman_phys: usize,
        qman_phys: usize,
        fman_phys: usize,
    ) -> Result<Self, String> {
        let bman_ccsr = common::physmap(bman_phys, 0x10000, Prot::RW, MemoryType::DeviceMemory)
            .map_err(|e| format!("physmap BMan CCSR {bman_phys:#x}: {e}"))?
            as usize;
        let qman_ccsr = common::physmap(qman_phys, 0x10000, Prot::RW, MemoryType::DeviceMemory)
            .map_err(|e| format!("physmap QMan CCSR {qman_phys:#x}: {e}"))?
            as usize;
        let fman_ccsr = common::physmap(fman_phys, 0x100_000, Prot::RW, MemoryType::DeviceMemory)
            .map_err(|e| format!("physmap FMan CCSR {fman_phys:#x}: {e}"))?
            as usize;

        let bm_rev = rd_be32(bman_ccsr, BM_CCSR_IP_REV_1);
        let qm_rev = rd_be32(qman_ccsr, QM_CCSR_IP_REV_1);
        log::info!(
            "dpaad: BMan IP_REV_1={bm_rev:#010x} QMan IP_REV_1={qm_rev:#010x}"
        );

        let fbpr = alloc_aligned_table("BMan FBPR", TABLE_SIZE)?;
        let fqd = alloc_aligned_table("QMan FQD", TABLE_SIZE)?;
        let pfdr = alloc_aligned_table("QMan PFDR", TABLE_SIZE)?;

        let rx_slab = unsafe {
            Dma::<[u8]>::zeroed_slice(RX_POOL_COUNT * BUF_SIZE)
                .map_err(|e| format!("alloc RX slab: {e}"))?
                .assume_init()
        };
        let tx_slab = unsafe {
            Dma::<[u8]>::zeroed_slice(TX_POOL_COUNT * BUF_SIZE)
                .map_err(|e| format!("alloc TX slab: {e}"))?
                .assume_init()
        };

        Self::init_bman_ccsr(bman_ccsr, fbpr.physical() as u64, TABLE_SIZE)?;
        Self::init_qman_ccsr(
            qman_ccsr,
            fqd.physical() as u64,
            TABLE_SIZE,
            pfdr.physical() as u64,
            TABLE_SIZE,
        )?;

        Ok(Self {
            bman_ccsr,
            qman_ccsr,
            fman_ccsr,
            _fbpr: fbpr,
            _fqd: fqd,
            _pfdr: pfdr,
            rx_slab,
            tx_slab,
        })
    }

    unsafe fn init_bman_ccsr(bman_ccsr: usize, ba: u64, size: usize) -> Result<(), String> {
        let exp = size.trailing_zeros();
        let bar = rd_be32(bman_ccsr, BM_CCSR_FBPR_BAR);
        if bar == 0 {
            wr_be32(bman_ccsr, BM_CCSR_FBPR_BARE, (ba >> 32) as u32);
            wr_be32(bman_ccsr, BM_CCSR_FBPR_BAR, ba as u32);
            wr_be32(bman_ccsr, BM_CCSR_FBPR_AR, exp - 1);
            dsb_sy();
            log::info!("dpaad: BMan FBPR configured at phys {ba:#x} ({size:#x})");
        } else {
            let bare = rd_be32(bman_ccsr, BM_CCSR_FBPR_BARE);
            log::warn!("dpaad: BMan FBPR BAR already set: {bare:#x}:{bar:#x}");
        }
        wr_be32(bman_ccsr, BM_CCSR_ERR_ISR, 0xffff_ffff);
        wr_be32(bman_ccsr, BM_CCSR_ERR_IER, 0);
        Ok(())
    }

    unsafe fn init_qman_ccsr(
        qman_ccsr: usize,
        fqd_ba: u64,
        fqd_sz: usize,
        pfdr_ba: u64,
        pfdr_sz: usize,
    ) -> Result<(), String> {
        let fqd_exp = fqd_sz.trailing_zeros();
        let pfdr_exp = pfdr_sz.trailing_zeros();

        let bar = rd_be32(qman_ccsr, QM_CCSR_FQD_BAR);
        if bar == 0 {
            wr_be32(qman_ccsr, QM_CCSR_FQD_BARE, (fqd_ba >> 32) as u32);
            wr_be32(qman_ccsr, QM_CCSR_FQD_BAR, fqd_ba as u32);
            wr_be32(qman_ccsr, QM_CCSR_FQD_AR, QM_MEM_AR_EN | (fqd_exp - 1));
            dsb_sy();
            log::info!("dpaad: QMan FQD configured at phys {fqd_ba:#x} ({fqd_sz:#x})");
        } else {
            let bare = rd_be32(qman_ccsr, QM_CCSR_FQD_BARE);
            log::warn!("dpaad: QMan FQD BAR already set: {bare:#x}:{bar:#x}");
        }

        let p_bar = rd_be32(qman_ccsr, QM_CCSR_PFDR_BAR);
        if p_bar == 0 {
            wr_be32(qman_ccsr, QM_CCSR_PFDR_BARE, (pfdr_ba >> 32) as u32);
            wr_be32(qman_ccsr, QM_CCSR_PFDR_BAR, pfdr_ba as u32);
            wr_be32(qman_ccsr, QM_CCSR_PFDR_AR, QM_MEM_AR_EN | (pfdr_exp - 1));
            dsb_sy();

            // Initialize PFDR free pool via MCR (skipping first 8 and leaving 8/16 workaround margin).
            let pfdr_start = 8u32;
            let num = (pfdr_sz as u32 / 64) - 8;
            let mut rslt = (rd_be32(qman_ccsr, QM_CCSR_MCR) >> 24) as u8;
            if rslt != 0 && rslt < 0xf0 {
                return Err(format!("QMan MCR not idle before INIT_PFDR: {rslt:#x}"));
            }
            wr_be32(qman_ccsr, QM_CCSR_MCP_0, pfdr_start);
            wr_be32(qman_ccsr, QM_CCSR_MCP_1, pfdr_start + num - 16);
            dsb_sy();
            wr_be32(qman_ccsr, QM_CCSR_MCR, QM_MCR_INIT_PFDR);
            for _ in 0..100_000 {
                rslt = (rd_be32(qman_ccsr, QM_CCSR_MCR) >> 24) as u8;
                if rslt == 0 || rslt >= 0xf0 {
                    break;
                }
            }
            if rslt != 0xf0 {
                return Err(format!("QMan MCR INIT_PFDR failed: {rslt:#x}"));
            }
            log::info!(
                "dpaad: QMan PFDR configured at phys {pfdr_ba:#x} ({num} records)"
            );
        } else {
            let p_bare = rd_be32(qman_ccsr, QM_CCSR_PFDR_BARE);
            log::warn!("dpaad: QMan PFDR BAR already set: {p_bare:#x}:{p_bar:#x}");
        }

        // PFDR / SFDR thresholds and corenet initiator settings
        wr_be32(qman_ccsr, QM_CCSR_PFDR_FP_LWIT, 512);
        wr_be32(qman_ccsr, QM_CCSR_PFDR_CFG, 64);
        wr_be32(qman_ccsr, QM_CCSR_SFDR_CFG, 128);
        wr_be32(qman_ccsr, QM_CCSR_ERR_ISR, QM_EIRQ_PEBI);
        wr_be32(qman_ccsr, QM_CCSR_CI_SCHED_CFG, QM_CI_SCHED_CFG_VAL);
        wr_be32(qman_ccsr, QM_CCSR_HID_CFG, 0);

        for i in 0..=5 {
            wr_be32(qman_ccsr, QM_CCSR_WQ_CS_CFG_BASE + i * 4, 0);
        }
        // Disable ERNs on FMan DCPs (fman0 & fman1)
        wr_be32(qman_ccsr, QM_CCSR_DCP_CFG_0, QM_DCP_CFG_ED_REV3);
        wr_be32(qman_ccsr, QM_CCSR_DCP_CFG_1, QM_DCP_CFG_ED_REV3);

        // Ensure swportal0 SDEST points to CPU0 (no stash destination override needed)
        let io_cfg = rd_be32(qman_ccsr, QM_CCSR_REV3_QCSP_IO_CFG_0) & !0x00ff_0000;
        wr_be32(qman_ccsr, QM_CCSR_REV3_QCSP_IO_CFG_0, io_cfg);
        let lio_cfg = rd_be32(qman_ccsr, QM_CCSR_REV3_QCSP_LIO_CFG_0) & !0x0fff_0000;
        wr_be32(qman_ccsr, QM_CCSR_REV3_QCSP_LIO_CFG_0, lio_cfg);

        wr_be32(qman_ccsr, QM_CCSR_ERR_ISR, 0xffff_ffff);
        wr_be32(qman_ccsr, QM_CCSR_ERR_IER, 0);
        Ok(())
    }

    /// Diagnostic only: latched BMan/QMan CCSR error status (write-1-to-clear registers, read here only).
    pub unsafe fn err_status(&self) -> (u32, u32) {
        (
            rd_be32(self.bman_ccsr, BM_CCSR_ERR_ISR),
            rd_be32(self.qman_ccsr, QM_CCSR_ERR_ISR),
        )
    }

    pub fn rx_buf_vaddr(&self, phys: u64) -> Option<*mut u8> {
        let base = self.rx_slab.physical() as u64;
        let end = base + self.rx_slab.len() as u64;
        if phys >= base && phys + BUF_SIZE as u64 <= end {
            let off = (phys - base) as usize;
            Some(unsafe { self.rx_slab.as_ptr().add(off) as *mut u8 })
        } else {
            None
        }
    }

    pub fn tx_buf_vaddr(&self, phys: u64) -> Option<*mut u8> {
        let base = self.tx_slab.physical() as u64;
        let end = base + self.tx_slab.len() as u64;
        if phys >= base && phys + BUF_SIZE as u64 <= end {
            let off = (phys - base) as usize;
            Some(unsafe { self.tx_slab.as_ptr().add(off) as *mut u8 })
        } else {
            None
        }
    }
}
