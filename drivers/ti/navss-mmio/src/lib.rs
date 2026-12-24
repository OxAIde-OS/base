//! Batched 32-bit register access to the J721E MCU NAVSS data-path windows (ring accelerator run-time pages,
//! ring FIFO and proxy windows, UDMAP channel run-time pages) through the kernel's `sys:navss_mmio` call.
//!
//! Why: accesses to those windows from EL0 are rejected by the interconnect (the A72 sends them as
//! unprivileged transactions; an asynchronous SError follows). The kernel does the accesses at EL1; the
//! caller must be root. One call carries a whole batch, so a doorbell write plus an occupancy read cost
//! one syscall.

use std::{fs::File, io, os::fd::AsRawFd};

/// Largest batch the kernel accepts.
pub const MAX_BATCH: usize = 256;

/// One register access: `Op::read(addr)` (the value is filled in by the call) or `Op::write(addr, value)`.
#[derive(Clone, Copy, Debug)]
#[repr(C)]
pub struct Op {
    op: u32,
    pub value: u32,
    pub addr: u64,
}

impl Op {
    pub fn read(addr: u64) -> Self {
        Op { op: 0, value: 0, addr }
    }
    pub fn write(addr: u64, value: u32) -> Self {
        Op { op: 1, value, addr }
    }
}

pub struct Navss {
    file: File,
}

impl Navss {
    pub fn open() -> io::Result<Self> {
        Ok(Navss { file: File::options().write(true).open("/scheme/sys/navss_mmio")? })
    }

    /// Runs the batch in order; read values are stored in the entries. All-or-nothing validation in the
    /// kernel (EINVAL if any address is outside the whitelisted windows or not 4-byte aligned).
    pub fn batch(&self, ops: &mut [Op]) -> io::Result<()> {
        assert!(ops.len() <= MAX_BATCH);
        if ops.is_empty() {
            return Ok(());
        }
        let bytes = unsafe { std::slice::from_raw_parts_mut(ops.as_mut_ptr() as *mut u8, std::mem::size_of_val(ops)) };
        let n = syscall::call::call_rw(self.file.as_raw_fd() as usize, bytes, syscall::CallFlags::empty(), &[])
            .map_err(|e| io::Error::from_raw_os_error(e.errno))?;
        if n != ops.len() {
            return Err(io::Error::new(io::ErrorKind::Other, "short batch"));
        }
        Ok(())
    }

    pub fn read(&self, addr: u64) -> io::Result<u32> {
        let mut op = [Op::read(addr)];
        self.batch(&mut op)?;
        Ok(op[0].value)
    }

    pub fn write(&self, addr: u64, value: u32) -> io::Result<()> {
        self.batch(&mut [Op::write(addr, value)])
    }
}
