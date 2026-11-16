//! Memory barriers between the CPU and the SDHC's DMA engine.
//!
//! On AArch64 the DMA buffers live in Normal non-cacheable memory and the
//! controller registers in Device memory. Without barriers, writes to DMA
//! memory may not be completed before the controller starts reading them,
//! or DMA writes by the controller may not be visible before CPU reads.

use core::sync::atomic::{compiler_fence, Ordering};

/// Before writing the descriptor/TRB word that makes it valid: its other fields
/// must be visible to the device first.
#[inline(always)]
pub fn dma_wmb() {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        core::arch::asm!("dmb oshst", options(nostack, preserves_flags));
    }
    compiler_fence(Ordering::SeqCst);
}

/// Before an MMIO write that triggers DMA: every earlier store to DMA memory
/// (descriptors, data buffers) must have completed.
#[inline(always)]
pub fn wmb() {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        core::arch::asm!("dsb st", options(nostack, preserves_flags));
    }
    compiler_fence(Ordering::SeqCst);
}

/// After seeing that a transfer is complete, before reading data from DMA memory.
#[inline(always)]
pub fn dma_rmb() {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        core::arch::asm!("dmb oshld", options(nostack, preserves_flags));
    }
    compiler_fence(Ordering::SeqCst);
}
