//! Memory barriers between the CPU and the xHC's DMA.
//!
//! On x86 stores are seen in order and these are only compiler fences. On
//! AArch64 the DMA rings live in Normal non-cacheable memory and the
//! doorbells in Device memory, and the architecture orders neither against
//! the other: without barriers the controller can see a doorbell before the
//! TRB it announces, or a TRB's cycle bit before its other fields (seen on
//! the Ultra96-V2's DWC3: commands never completed). QEMU does not model
//! this. Barrier choice as in the usual xHCI producer/consumer rules.

use core::sync::atomic::{compiler_fence, Ordering};

/// Before writing the TRB word that holds the cycle bit: its other fields
/// must be visible to the device first.
#[inline(always)]
pub fn dma_wmb() {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        core::arch::asm!("dmb oshst", options(nostack, preserves_flags));
    }
    compiler_fence(Ordering::SeqCst);
}

/// Before a doorbell (MMIO) write: every earlier store to DMA memory
/// (TRBs, contexts) must have completed.
#[inline(always)]
pub fn wmb() {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        core::arch::asm!("dsb st", options(nostack, preserves_flags));
    }
    compiler_fence(Ordering::SeqCst);
}

/// After seeing that an event TRB is valid, before reading its other fields.
#[inline(always)]
pub fn dma_rmb() {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        core::arch::asm!("dmb oshld", options(nostack, preserves_flags));
    }
    compiler_fence(Ordering::SeqCst);
}
