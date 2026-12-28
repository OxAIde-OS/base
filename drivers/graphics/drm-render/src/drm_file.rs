//! A DRM client inside the daemon: one open file on the driver's device
//! node (`lkpi_dev_*`, LinuxKPI's char-device layer), with raw Linux-encoded
//! ioctls. Every LinuxKPI-based driver links the same `lkpi_*` symbols.

use std::ffi::{c_char, c_int, c_long, c_uint, c_ulong, c_ulonglong, c_void, CString};
use std::mem::size_of;

#[repr(C)]
pub struct LkpiDevFile {
    _opaque: [u8; 0],
}

extern "C" {
    fn lkpi_dev_open(name: *const c_char, flags: c_int, out: *mut *mut LkpiDevFile) -> c_int;
    fn lkpi_dev_close(f: *mut LkpiDevFile);
    fn lkpi_dev_ioctl(f: *mut LkpiDevFile, cmd: c_uint, arg: *mut c_void) -> c_long;
    fn lkpi_dev_read(f: *mut LkpiDevFile, buf: *mut c_void, len: c_ulong) -> c_long;
    fn lkpi_dev_mmap(
        f: *mut LkpiDevFile,
        offset: c_ulonglong,
        size: c_ulong,
        prot: c_int,
        va: *mut *mut c_void,
    ) -> c_int;
    fn lkpi_dev_munmap(f: *mut LkpiDevFile, va: *mut c_void) -> c_int;
    fn lkpi_fd_close(fd: c_int) -> c_int;
    fn lkpi_dmabuf_size(fd: c_int) -> c_long;
}

/// The size of the dma-buf behind a driver fd.
pub fn dmabuf_size(fd: i32) -> Result<usize, Errno> {
    let r = unsafe { lkpi_dmabuf_size(fd) };
    if r < 0 { Err(r as Errno) } else { Ok(r as usize) }
}

/// Close a driver-created fd (dma-buf, sync_file, syncobj).
pub fn close_driver_fd(fd: i32) {
    unsafe { lkpi_fd_close(fd) };
}

pub const LKPI_O_RDWR: c_int = 0x0002;
pub const LKPI_O_NONBLOCK: c_int = 0x0004;

#[derive(Debug)]
pub struct DrmFile(*mut LkpiDevFile);

// The driver serializes access to a file itself.
unsafe impl Send for DrmFile {}
unsafe impl Sync for DrmFile {}

/// A negative errno from the driver.
pub type Errno = i32;

impl DrmFile {
    pub fn open(node: &str) -> Result<DrmFile, Errno> {
        let name = CString::new(node).unwrap();
        let mut f = std::ptr::null_mut();
        let r = unsafe { lkpi_dev_open(name.as_ptr(), LKPI_O_RDWR | LKPI_O_NONBLOCK, &mut f) };
        if r < 0 {
            Err(r)
        } else {
            Ok(DrmFile(f))
        }
    }

    /// `_IOWR('d', nr, T)` on `arg`.
    pub fn ioctl<T>(&self, nr: u32, arg: &mut T) -> Result<(), Errno> {
        let cmd = (3u32 << 30) | ((size_of::<T>() as u32) << 16) | (u32::from(b'd') << 8) | nr;
        let r = unsafe { lkpi_dev_ioctl(self.0, cmd, (arg as *mut T).cast()) };
        if r < 0 {
            Err(r as Errno)
        } else {
            Ok(())
        }
    }

    /// An already-encoded ioctl command on a raw argument (render-node IPC).
    pub fn ioctl_raw(&self, cmd: u32, arg: *mut c_void) -> Result<(), Errno> {
        let r = unsafe { lkpi_dev_ioctl(self.0, cmd, arg) };
        if r < 0 {
            Err(r as Errno)
        } else {
            Ok(())
        }
    }

    /// `_IO('d', nr)`.
    pub fn ioctl_none(&self, nr: u32) -> Result<(), Errno> {
        let cmd = (u32::from(b'd') << 8) | nr;
        let r = unsafe { lkpi_dev_ioctl(self.0, cmd, std::ptr::null_mut()) };
        if r < 0 {
            Err(r as Errno)
        } else {
            Ok(())
        }
    }

    /// `read(2)` on the DRM file: pending events (page flip, vblank). The
    /// file is non-blocking, so no event reads as `Err(-EAGAIN)` (-35 here:
    /// the driver's errno, see `EAGAIN`).
    pub fn read(&self, buf: &mut [u8]) -> Result<usize, Errno> {
        let r = unsafe { lkpi_dev_read(self.0, buf.as_mut_ptr().cast(), buf.len() as c_ulong) };
        if r < 0 { Err(r as Errno) } else { Ok(r as usize) }
    }

    /// Map a DRM mmap offset (MAP_DUMB etc.) into this process.
    pub fn mmap(&self, offset: u64, size: usize) -> Result<*mut u8, Errno> {
        let mut va = std::ptr::null_mut();
        let r = unsafe { lkpi_dev_mmap(self.0, offset, size as c_ulong, 3, &mut va) };
        if r < 0 {
            Err(r)
        } else {
            Ok(va.cast())
        }
    }

    pub fn munmap(&self, va: *mut u8) {
        unsafe { lkpi_dev_munmap(self.0, va.cast()) };
    }
}

impl Drop for DrmFile {
    fn drop(&mut self) {
        unsafe { lkpi_dev_close(self.0) };
    }
}
