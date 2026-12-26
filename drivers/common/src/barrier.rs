//! Memory barriers for descriptor rings that a device writes into DMA memory.
//!
//! A driver that polls a ring must read the ownership/phase/done word first, test it, issue
//! [`dma_rmb`], and only then read the other fields of the same entry. Without the barrier a
//! weakly ordered CPU (aarch64, riscv64) may satisfy the later loads before the flag load and
//! see the previous lap's data. x86 is strongly ordered for loads, so the bug never shows there.

/// Orders earlier loads from DMA memory before later loads from DMA memory (Linux `dma_rmb()`).
#[inline(always)]
pub fn dma_rmb() {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        core::arch::asm!("dmb oshld", options(nostack, preserves_flags));
    }
    #[cfg(target_arch = "riscv64")]
    unsafe {
        core::arch::asm!("fence ir, ir", options(nostack, preserves_flags));
    }
    #[cfg(not(any(target_arch = "aarch64", target_arch = "riscv64")))]
    core::sync::atomic::fence(core::sync::atomic::Ordering::Acquire);
}
