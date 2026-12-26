use std::cell::UnsafeCell;
use std::ptr;

use common::dma::Dma;
use common::io::{Io, Mmio};
use syscall::Result;

/// A submission queue entry.
#[derive(Clone, Copy, Debug, Default)]
#[repr(C, packed)]
pub struct NvmeCmd {
    /// Opcode
    pub opcode: u8,
    /// Flags
    pub flags: u8,
    /// Command ID
    pub cid: u16,
    /// Namespace identifier
    pub nsid: u32,
    /// Reserved
    pub _rsvd: u64,
    /// Metadata pointer
    pub mptr: u64,
    /// Data pointer
    pub dptr: [u64; 2],
    /// Command dword 10
    pub cdw10: u32,
    /// Command dword 11
    pub cdw11: u32,
    /// Command dword 12
    pub cdw12: u32,
    /// Command dword 13
    pub cdw13: u32,
    /// Command dword 14
    pub cdw14: u32,
    /// Command dword 15
    pub cdw15: u32,
}

/// Orders the loads that follow a read of a DMA flag (the CQE phase bit) after that read.
#[inline(always)]
fn dma_read_barrier() {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        core::arch::asm!("dmb oshld", options(nostack, preserves_flags));
    }
    #[cfg(not(target_arch = "aarch64"))]
    core::sync::atomic::fence(core::sync::atomic::Ordering::Acquire);
}

/// A completion queue entry.
#[derive(Clone, Copy, Debug)]
#[repr(C, packed)]
pub struct NvmeComp {
    pub command_specific: u32,
    pub _rsvd: u32,
    pub sq_head: u16,
    pub sq_id: u16,
    pub cid: u16,
    pub status: u16,
}

/// Completion queue
pub struct NvmeCompQueue {
    // Size must be a power of two.
    pub data: Dma<[UnsafeCell<NvmeComp>]>,
    pub head: u16,
    pub phase: bool,
    pub doorbell: &'static mut Mmio<u32>,
    last_doorbell: u16,
}

impl NvmeCompQueue {
    pub fn new(doorbell: &'static mut Mmio<u32>) -> Result<Self> {
        Ok(Self {
            data: unsafe { Dma::zeroed_slice(256)?.assume_init() },
            head: 0,
            phase: true,
            doorbell,
            last_doorbell: 0,
        })
    }

    /// Get a new completion queue entry, or return None if no entry is available yet.
    pub(crate) fn complete(&mut self) -> Option<NvmeComp> {
        let slot = self.data[usize::from(self.head)].get() as *const u8;

        // CQE dword 3 holds the command id (bits 15:0) and the status with the phase bit (31:16).
        // Load it ONCE, check the phase bit in that same value, then order the loads of the other
        // dwords after it. The old code loaded sq_head and cid (separate halfword loads, in
        // program order BEFORE the status halfword) and only then tested the phase: an entry the
        // device completed between those loads gave the new phase bit with the previous lap's
        // cid and sq_head, so the completion matched no waiter and the command never finished.
        let dw3 = unsafe { ptr::read_volatile(slot.add(12) as *const u32) };
        let status = (dw3 >> 16) as u16;

        if ((status & 1) == 1) == self.phase {
            dma_read_barrier();
            let (dw0, dw2) = unsafe {
                (
                    ptr::read_volatile(slot as *const u32),
                    ptr::read_volatile(slot.add(8) as *const u32),
                )
            };
            let entry = NvmeComp {
                command_specific: dw0,
                _rsvd: 0,
                sq_head: dw2 as u16,
                sq_id: (dw2 >> 16) as u16,
                cid: dw3 as u16,
                status,
            };
            self.head = (self.head + 1) % (self.data.len() as u16);
            if self.head == 0 {
                self.phase = !self.phase;
            }
            Some(entry)
        } else {
            None
        }
    }

    /// Get a new CQ entry, busy waiting until an entry appears.
    pub fn complete_spin(&mut self) -> NvmeComp {
        log::debug!("Waiting for new CQ entry");
        loop {
            if let Some(some) = self.complete() {
                return some;
            } else {
                core::hint::spin_loop();
            }
        }
    }

    pub fn kick(&mut self) {
        if self.last_doorbell != self.head {
            self.doorbell.write(u32::from(self.head));
            self.last_doorbell = self.head;
        }
    }
}

/// Submission queue
pub struct NvmeCmdQueue {
    // Size must be a power of 2.
    pub data: Dma<[UnsafeCell<NvmeCmd>]>,
    pub tail: u16,
    pub head: u16,
    pub next_cid: u16,

    doorbell: &'static mut Mmio<u32>,
}

impl NvmeCmdQueue {
    pub fn new(doorbell: &'static mut Mmio<u32>) -> Result<Self> {
        Ok(Self {
            data: unsafe { Dma::zeroed_slice(64)?.assume_init() },
            tail: 0,
            head: 0,
            next_cid: 0,
            doorbell,
        })
    }

    pub fn is_empty(&self) -> bool {
        self.head == self.tail
    }
    pub fn is_full(&self) -> bool {
        self.head == ((self.tail + 1) & (self.data.len() as u16 - 1))
    }

    /// Add a new submission command entry to the queue. The caller must ensure that the queue have free
    /// entries; this can be checked using `is_full`.
    pub fn submit_unchecked(&mut self, entry: NvmeCmd) -> u16 {
        unsafe { ptr::write_volatile(self.data[usize::from(self.tail)].get(), entry) }
        self.tail = (self.tail + 1) & (self.data.len() as u16 - 1);
        self.tail
    }

    pub fn kick(&mut self) {
        self.doorbell.write(u32::from(self.tail));
    }
}

#[derive(Debug)]
pub enum Status {
    GenericCmdStatus(u8),
    CommandSpecificStatus(u8),
    IntegrityError(u8),
    PathRelatedStatus(u8),
    Rsvd(u8),
    Vendor(u8),
}
impl Status {
    pub fn parse(raw: u16) -> Self {
        let code = (raw >> 1) as u8;
        match (raw >> 9) & 0b111 {
            0 => Self::GenericCmdStatus(code),
            1 => Self::CommandSpecificStatus(code),
            2 => Self::IntegrityError(code),
            3 => Self::PathRelatedStatus(code),
            4..=6 => Self::Rsvd(code),
            7 => Self::Vendor(code),
            _ => unreachable!(),
        }
    }
}
