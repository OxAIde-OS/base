//! The render node for other processes: scheme `gpu.i915`, path `renderD128`.
//!
//! Wire format (v1): an ioctl is a scheme `call` with `metadata[0]` = the
//! Linux-encoded ioctl command. The payload is the ioctl struct followed by
//! whatever arrays it points to; pointer fields hold *offsets into the
//! payload* (0 = NULL). i915d turns them into addresses in its own copy of
//! the payload, runs the ioctl on the client's i915 file, and turns them back
//! into offsets, so the client gets the updated struct and arrays back.
//! Only whitelisted ioctls with known layouts are accepted.
//!
//! mmap: `mmap(fd, size, offset)` with an offset from GEM_MMAP_OFFSET maps
//! the object in i915d (`lkpi_dev_mmap`); `mmap_prep` returns that address
//! and the kernel lends the pages to the client.

use std::collections::HashMap;

use redox_scheme::scheme::SchemeSync;
use redox_scheme::{CallerCtx, OpenResult, Socket};
use syscall::error::{Error, Result, EBADF, EINVAL, ENODEV, ENOENT, ENOTTY};
use syscall::flag::{MapFlags, MunmapFlags};
use syscall::schemev2::NewFdFlags;

use crate::drm::DrmFile;
use scheme_utils::FpathWriter;

pub const SCHEME: &str = "gpu.i915";

const NR_GEM_CREATE: u32 = 0x5b;
const NR_GEM_MMAP_OFFSET: u32 = 0x64;
const NR_GEM_EXECBUFFER2: u32 = 0x69;
const NR_GEM_WAIT: u32 = 0x6c;

use crate::gpu_layouts::{self, Count, Ptr, MAX_ARRAY, MAX_CHAIN};

fn rd_u32(p: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(p[at..at + 4].try_into().unwrap())
}
fn rd_u64(p: &[u8], at: usize) -> u64 {
    u64::from_le_bytes(p[at..at + 8].try_into().unwrap())
}
fn wr_u64(p: &mut [u8], at: usize, v: u64) {
    p[at..at + 8].copy_from_slice(&v.to_le_bytes());
}

/// A driver errno (FreeBSD numbering, through LinuxKPI) as the Linux/Redox
/// number userspace checks: drmIoctl retries on EINTR/EAGAIN, Mesa waits
/// look for ETIME.
fn errno(bsd: i32) -> Error {
    let linux = match bsd {
        11 => 35,                    // EDEADLK
        35 => 11,                    // EAGAIN
        36 => 115,                   // EINPROGRESS
        37 => 114,                   // EALREADY
        45 => 95,                    // EOPNOTSUPP (and Linux ENOTSUPP)
        55 => 105,                   // ENOBUFS
        60 => 62,                    // ETIMEDOUT: LinuxKPI's ETIME, what i915 waits return
        62 => 40,                    // ELOOP
        63 => 36,                    // ENAMETOOLONG
        64 => 112,                   // EHOSTDOWN
        66 => 39,                    // ENOTEMPTY
        70 => 116,                   // ESTALE
        78 => 38,                    // ENOSYS
        85 => 125,                   // ECANCELED
        86 => 84,                    // EILSEQ
        512..=516 => 4,              // ERESTART*: EINTR
        e if e > 0 => e,
        _ => 5,                      // EIO
    };
    Error::new(linux)
}

/// Pointer fields rewritten for one call: (field position, original offset).
struct Fixups(Vec<(usize, u64)>);

impl Fixups {
    fn restore(self, p: &mut [u8]) {
        for (field, off) in self.0.into_iter().rev() {
            wr_u64(p, field, off);
        }
    }
}

/// Point the field at `field` (a payload offset) at `off..off + len` of the
/// payload, after checking it fits.
fn fix(p: &mut [u8], field: usize, off: u64, len: usize, fx: &mut Fixups) -> Result<usize> {
    let off_us = usize::try_from(off).map_err(|_| Error::new(EINVAL))?;
    if len > MAX_ARRAY {
        return Err(Error::new(EINVAL));
    }
    let end = off_us.checked_add(len).ok_or(Error::new(EINVAL))?;
    if off_us < 8 || end > p.len() {
        return Err(Error::new(EINVAL));
    }
    let addr = p.as_ptr() as u64 + off;
    wr_u64(p, field, addr);
    fx.0.push((field, off));
    Ok(off_us)
}

/// Turn the payload offsets in the pointer fields of the struct (or element)
/// at `base` into addresses, recursively, checking every array fits.
fn marshal(p: &mut [u8], base: usize, ptrs: &[Ptr], fx: &mut Fixups) -> Result<()> {
    for ptr in ptrs {
        let field = base + ptr.at;
        let off = rd_u64(p, field);
        if off == 0 {
            continue;
        }
        let count = match ptr.count {
            Count::Fixed(n) => n,
            Count::U32At(at) => rd_u32(p, base + at) as usize,
            Count::U64At(at) => usize::try_from(rd_u64(p, base + at)).map_err(|_| Error::new(EINVAL))?,
            Count::Chain(exts) => {
                // next_extension at 0, name at 8 of each node.
                let (mut field, mut off) = (field, off);
                for n in 0.. {
                    if n == MAX_CHAIN {
                        return Err(Error::new(EINVAL));
                    }
                    let hdr = fix(p, field, off, 16, fx)?;
                    let name = rd_u32(p, hdr + 8);
                    let ext = exts.iter().find(|e| e.name == name).ok_or(Error::new(EINVAL))?;
                    if hdr + ext.size > p.len() {
                        return Err(Error::new(EINVAL));
                    }
                    marshal(p, hdr, ext.nested, fx)?;
                    let next = rd_u64(p, hdr);
                    if next == 0 {
                        break;
                    }
                    (field, off) = (hdr, next);
                }
                continue;
            }
        };
        // A zero count leaves the field alone: it may be an immediate.
        if count == 0 {
            continue;
        }
        let len = ptr.elem.checked_mul(count).ok_or(Error::new(EINVAL))?;
        let off_us = fix(p, field, off, len, fx)?;
        for i in 0..count {
            marshal(p, off_us + i * ptr.elem, ptr.nested, fx)?;
        }
    }
    Ok(())
}

/// Live resource accounting, logged about once a second while clients are
/// active (the SP3 freezes ~60 s into GPU sessions; this shows what grows).
mod acct {
    use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
    pub static IOCTLS: AtomicU64 = AtomicU64::new(0);
    pub static CREATES: AtomicU64 = AtomicU64::new(0);
    pub static CREATE_BYTES: AtomicU64 = AtomicU64::new(0);
    pub static CLOSES: AtomicU64 = AtomicU64::new(0);
    pub static MAPS: AtomicU64 = AtomicU64::new(0);
    pub static UNMAPS: AtomicU64 = AtomicU64::new(0);
    pub static MAP_BYTES: AtomicU64 = AtomicU64::new(0);
    pub static UNMAP_BYTES: AtomicU64 = AtomicU64::new(0);
    pub static MAX_IOCTL_US: AtomicU64 = AtomicU64::new(0);
    pub static LAST_NR: AtomicU64 = AtomicU64::new(0);
    static LAST_LOG: AtomicU64 = AtomicU64::new(0);

    pub fn tick(clients: usize, exports: usize) {
        let now = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_millis() as u64)
            .unwrap_or(0);
        if now.saturating_sub(LAST_LOG.load(Relaxed)) < 1000 {
            return;
        }
        LAST_LOG.store(now, Relaxed);
        log::info!(
            "i915d: gem stats: {} clients {} exports; {} ioctls (last nr {:#x}, max {} us); gem create {} ({} KiB) close {}; mmap {} ({} KiB) munmap {} ({} KiB); live map {} KiB",
            clients,
            exports,
            IOCTLS.load(Relaxed),
            LAST_NR.load(Relaxed),
            MAX_IOCTL_US.swap(0, Relaxed),
            CREATES.load(Relaxed),
            CREATE_BYTES.load(Relaxed) / 1024,
            CLOSES.load(Relaxed),
            MAPS.load(Relaxed),
            MAP_BYTES.load(Relaxed) / 1024,
            UNMAPS.load(Relaxed),
            UNMAP_BYTES.load(Relaxed) / 1024,
            MAP_BYTES.load(Relaxed).saturating_sub(UNMAP_BYTES.load(Relaxed)) / 1024
        );
    }
}

struct Client {
    /// The client's i915 file, opened on its first ioctl that needs one:
    /// device probing (libdrm, Mesa's loader) opens the node many times
    /// just to ask VERSION/GETPARAM, and an i915 file costs ~40 ms.
    file: Option<DrmFile>,
    maps: HashMap<u64, *mut u8>,
    /// Per ioctl nr: (calls, errors, time in the driver); logged on close.
    stats: HashMap<u32, (u32, u32, std::time::Duration)>,
    opened: std::time::Instant,
}

impl Client {
    fn file(&mut self) -> Result<&DrmFile> {
        if self.file.is_none() {
            self.file = Some(DrmFile::open("dri/renderD128").map_err(|e| errno(-e))?);
        }
        Ok(self.file.as_ref().unwrap())
    }

    fn log_stats(&self, id: usize) {
        let mut v: Vec<_> = self.stats.iter().collect();
        v.sort_by(|a, b| b.1 .2.cmp(&a.1 .2));
        let calls: u32 = v.iter().map(|(_, s)| s.0).sum();
        let busy: std::time::Duration = v.iter().map(|(_, s)| s.2).sum();
        let top: Vec<String> = v
            .iter()
            .take(8)
            .map(|(nr, (n, e, t))| format!("{nr:#04x}x{n}{} {:.1}ms", if *e > 0 { format!("({e}err)") } else { String::new() }, t.as_secs_f64() * 1e3))
            .collect();
        log::info!(
            "i915d: render client {id} closed after {:.2}s: {calls} ioctls, {:.1}ms in the driver; {}",
            self.opened.elapsed().as_secs_f64(),
            busy.as_secs_f64() * 1e3,
            top.join(", ")
        );
    }
}

pub struct RenderScheme {
    clients: HashMap<usize, Client>,
    next: usize,
    /// O_PATH handles (stat, fpath): no i915 file behind them.
    paths: std::collections::HashSet<usize>,
    /// Exported buffers and fences: handle -> the driver-created fd (a
    /// dma-buf, sync_file or syncobj fd in the LinuxKPI fd table).
    exports: HashMap<usize, Export>,
    /// The scheme's own i915 file for mapping exported dma-bufs: each is
    /// imported there once (PRIME_FD_TO_HANDLE) and mapped like any object.
    mapper: Option<DrmFile>,
    /// Shared i915 file for read-only device queries (VERSION, GET_CAP,
    /// GETPARAM) from clients that have not opened their own yet.
    probe: Option<DrmFile>,
}

struct Export {
    driver_fd: i32,
    what: &'static str,
    /// For CPU mappings of a dma-buf: its GEM handle in the scheme's own
    /// i915 file (`mapper`), and the mappings handed out, by offset.
    gem: Option<u32>,
    maps: HashMap<u64, *mut u8>,
}

/// Scheme call on an exported dma-buf: its driver fd (i915d-internal).
pub const DMABUF_DRIVER_FD: u64 = u64::from_be_bytes(*b"RXDMABUF");

const NR_PRIME_HANDLE_TO_FD: u32 = 0x2d;
const NR_PRIME_FD_TO_HANDLE: u32 = 0x2e;
const NR_SYNCOBJ_HANDLE_TO_FD: u32 = 0xc1;
const NR_SYNCOBJ_FD_TO_HANDLE: u32 = 0xc2;

/// The handle <-> fd ioctls: (nr, struct size, what the fd is). The fd is
/// the s32 at offset 8 in both drm_prime_handle and drm_syncobj_handle.
fn fd_ioctl(cmd: u64) -> Option<(u32, usize, &'static str)> {
    let nr = (cmd & 0xff) as u32;
    let size = ((cmd >> 16) & 0x3fff) as usize;
    if (cmd >> 8) & 0xff != u64::from(b'd') {
        return None;
    }
    match (nr, size) {
        (NR_PRIME_HANDLE_TO_FD | NR_PRIME_FD_TO_HANDLE, 12) => Some((nr, size, "dmabuf")),
        (NR_SYNCOBJ_HANDLE_TO_FD | NR_SYNCOBJ_FD_TO_HANDLE, 16) => Some((nr, size, "syncobj")),
        _ => None,
    }
}

/// Device queries that need no per-client state.
fn is_device_query(nr: u32) -> bool {
    matches!(nr, 0x00 | 0x0c | 0x46)
}

const ROOT: usize = 0;

impl RenderScheme {
    pub fn new() -> Self {
        RenderScheme { clients: HashMap::new(), paths: std::collections::HashSet::new(), probe: None, mapper: None, exports: HashMap::new(), next: 1 }
    }
}

const GEM_CLOSE: u32 = 0x4008_6409;
const PRIME_FD_TO_HANDLE: u32 = 0xc00c_642e;
const I915_GEM_MMAP_OFFSET: u32 = 0xc020_6464;
const I915_MMAP_OFFSET_WB: u64 = 2;

impl RenderScheme {
    /// mmap of an exported dma-buf fd: the same pages as the object's own
    /// mappings (write-back), so a CPU writer and the GPU share memory.
    fn map_export(&mut self, id: usize, offset: u64, size: usize) -> Result<usize> {
        if self.mapper.is_none() {
            self.mapper = Some(DrmFile::open("dri/renderD128").map_err(|e| errno(-e))?);
        }
        let file = self.mapper.as_ref().unwrap();
        let e = self.exports.get_mut(&id).ok_or(Error::new(EBADF))?;
        if e.what != "dmabuf" {
            return Err(Error::new(ENODEV));
        }
        if let Some(va) = e.maps.get(&offset) {
            return Ok(*va as usize);
        }
        let handle = match e.gem {
            Some(h) => h,
            None => {
                let mut prime = [0u8; 12];
                prime[8..12].copy_from_slice(&e.driver_fd.to_ne_bytes());
                file.ioctl_raw(PRIME_FD_TO_HANDLE, prime.as_mut_ptr().cast()).map_err(|e| errno(-e))?;
                let h = u32::from_ne_bytes(prime[..4].try_into().unwrap());
                e.gem = Some(h);
                h
            }
        };
        let mut mo = [0u8; 32];
        mo[..4].copy_from_slice(&handle.to_ne_bytes());
        mo[16..24].copy_from_slice(&I915_MMAP_OFFSET_WB.to_ne_bytes());
        file.ioctl_raw(I915_GEM_MMAP_OFFSET, mo.as_mut_ptr().cast()).map_err(|e| errno(-e))?;
        let fake = u64::from_ne_bytes(mo[8..16].try_into().unwrap());
        let va = file.mmap(fake + offset, size).map_err(|e| errno(-e))?;
        e.maps.insert(offset, va);
        Ok(va as usize)
    }
}

impl SchemeSync for RenderScheme {
    fn scheme_root(&mut self) -> Result<usize> {
        Ok(ROOT)
    }

    fn openat(&mut self, dirfd: usize, path: &str, flags: usize, _fcntl: u32, _ctx: &CallerCtx) -> Result<OpenResult> {
        if dirfd != ROOT {
            return Err(Error::new(EBADF));
        }
        if path.trim_matches('/') != "renderD128" {
            return Err(Error::new(ENOENT));
        }
        if flags & libc::O_PATH as usize != 0 {
            let id = self.next;
            self.next += 1;
            self.paths.insert(id);
            return Ok(OpenResult::ThisScheme { number: id, flags: NewFdFlags::empty() });
        }
        let id = self.next;
        self.next += 1;
        self.clients.insert(id, Client { file: None, maps: HashMap::new(), stats: HashMap::new(), opened: std::time::Instant::now() });
        Ok(OpenResult::ThisScheme { number: id, flags: NewFdFlags::empty() })
    }

    fn call(&mut self, id: usize, payload: &mut [u8], metadata: &[u64], ctx: &CallerCtx) -> Result<usize> {
        if let Some(e) = self.exports.get(&id) {
            // i915d's display side, handed a dma-buf fd by a client, asks
            // which driver fd it stands for. Only meaningful in-process.
            if metadata.first() == Some(&DMABUF_DRIVER_FD) && ctx.pid == std::process::id() as usize && e.what == "dmabuf" {
                return Ok(e.driver_fd as usize);
            }
            return Err(Error::new(EINVAL));
        }
        acct::tick(self.clients.len(), self.exports.len());
        let client = self.clients.get_mut(&id).ok_or(Error::new(EBADF))?;
        let cmd = *metadata.first().ok_or(Error::new(EINVAL))? as u32;
        let nr = cmd & 0xff;
        if (cmd >> 8) & 0xff != u32::from(b'd') {
            return Err(Error::new(ENOTTY));
        }
        let size = ((cmd >> 16) & 0x3fff) as usize;
        let layout = gpu_layouts::layout(nr as u8, size).ok_or(Error::new(ENOTTY))?;
        if payload.len() < size {
            return Err(Error::new(EINVAL));
        }
        if gpu_layouts::MUST_BE_ZERO.iter().any(|&(n, sz, at)| n as u32 == nr && sz == size && rd_u64(payload, at) != 0) {
            return Err(Error::new(EINVAL));
        }
        if nr == NR_GEM_EXECBUFFER2 && rd_u64(payload, 40) & gpu_layouts::EXECBUF_UNSUPPORTED_FLAGS != 0 {
            return Err(Error::new(EINVAL));
        }
        let mut fx = Fixups(Vec::new());
        let t0 = std::time::Instant::now();
        let r = marshal(payload, 0, layout.ptrs, &mut fx).and_then(|()| {
            let file = if client.file.is_none() && is_device_query(nr) {
                if self.probe.is_none() {
                    self.probe = Some(DrmFile::open("dri/renderD128").map_err(|e| errno(-e))?);
                }
                self.probe.as_ref().unwrap()
            } else {
                client.file()?
            };
            file.ioctl_raw(cmd, payload.as_mut_ptr().cast()).map_err(|e| errno(-e))
        });
        {
            use std::sync::atomic::Ordering::Relaxed;
            let us = t0.elapsed().as_micros() as u64;
            acct::IOCTLS.fetch_add(1, Relaxed);
            acct::LAST_NR.store(nr as u64, Relaxed);
            acct::MAX_IOCTL_US.fetch_max(us, Relaxed);
            if r.is_ok() {
                if nr == NR_GEM_CREATE {
                    acct::CREATES.fetch_add(1, Relaxed);
                    acct::CREATE_BYTES.fetch_add(rd_u64(payload, 0), Relaxed);
                } else if nr == 0x09 {
                    acct::CLOSES.fetch_add(1, Relaxed);
                }
            }
            if us > 200_000 {
                log::warn!("i915d: slow ioctl nr {nr:#x}: {us} us");
            }
        }
        let st = client.stats.entry(nr).or_default();
        st.0 += 1;
        st.1 += u32::from(r.is_err());
        st.2 += t0.elapsed();
        fx.restore(payload);
        r.map(|()| payload.len())
    }

    /// Export (PRIME_HANDLE_TO_FD, SYNCOBJ_HANDLE_TO_FD): relibc dups the
    /// render fd with buf = cmd (u64) + the ioctl struct. The driver's fd
    /// becomes a new handle of this scheme, i.e. an ordinary Redox fd the
    /// client can pass to other processes.
    fn dup(&mut self, old_id: usize, buf: &[u8], _ctx: &CallerCtx) -> Result<OpenResult> {
        if buf.len() < 8 {
            return Err(Error::new(EINVAL));
        }
        let cmd = u64::from_ne_bytes(buf[..8].try_into().unwrap());
        let (nr, size, what) = fd_ioctl(cmd).ok_or(Error::new(EINVAL))?;
        if !matches!(nr, NR_PRIME_HANDLE_TO_FD | NR_SYNCOBJ_HANDLE_TO_FD) || buf.len() != 8 + size {
            return Err(Error::new(EINVAL));
        }
        let client = self.clients.get_mut(&old_id).ok_or(Error::new(EBADF))?;
        let mut arg = buf[8..].to_vec();
        if nr == NR_PRIME_HANDLE_TO_FD {
            // DRM_CLOEXEC/DRM_RDWR come as Redox O_CLOEXEC (0x0100_0000) and
            // O_RDWR (0x3_0000); i915 is built with FreeBSD's (0x0010_0000, 2).
            let f = u32::from_ne_bytes(arg[4..8].try_into().unwrap());
            let mut lk = 0u32;
            if f & 0x0100_0000 != 0 {
                lk |= 0x0010_0000;
            }
            if f & 0x0002_0000 != 0 {
                lk |= 2;
            }
            if f & !(0x0100_0000 | 0x0003_0000) != 0 {
                return Err(Error::new(EINVAL));
            }
            arg[4..8].copy_from_slice(&lk.to_ne_bytes());
        }
        client.file()?.ioctl_raw(cmd as u32, arg.as_mut_ptr().cast()).map_err(|e| errno(-e))?;
        let driver_fd = i32::from_ne_bytes(arg[8..12].try_into().unwrap());
        let id = self.next;
        self.next += 1;
        self.exports.insert(id, Export { driver_fd, what, gem: None, maps: HashMap::new() });
        Ok(OpenResult::ThisScheme { number: id, flags: NewFdFlags::empty() })
    }

    /// Import (PRIME_FD_TO_HANDLE, SYNCOBJ_FD_TO_HANDLE): relibc calls with
    /// [render fd, exported fd]; the exported fd stands in for its driver fd.
    fn call_multiple_ids(&mut self, ids: &[usize], payload: &mut [u8], metadata: &[u64], _ctx: &CallerCtx) -> Result<usize> {
        let [client_id, export_id] = ids else {
            return Err(Error::new(EINVAL));
        };
        let cmd = *metadata.first().ok_or(Error::new(EINVAL))?;
        let (nr, size, what) = fd_ioctl(cmd).ok_or(Error::new(EINVAL))?;
        if !matches!(nr, NR_PRIME_FD_TO_HANDLE | NR_SYNCOBJ_FD_TO_HANDLE) || payload.len() != size {
            return Err(Error::new(EINVAL));
        }
        let export = self.exports.get(export_id).ok_or(Error::new(EBADF))?;
        if export.what != what {
            return Err(Error::new(EINVAL));
        }
        let driver_fd = export.driver_fd;
        let client = self.clients.get_mut(client_id).ok_or(Error::new(EBADF))?;
        let user_fd: [u8; 4] = payload[8..12].try_into().unwrap();
        payload[8..12].copy_from_slice(&driver_fd.to_ne_bytes());
        let r = client.file()?.ioctl_raw(cmd as u32, payload.as_mut_ptr().cast()).map_err(|e| errno(-e));
        payload[8..12].copy_from_slice(&user_fd);
        r.map(|()| 0)
    }

    fn mmap_prep(&mut self, id: usize, offset: u64, size: usize, _flags: MapFlags, _ctx: &CallerCtx) -> Result<usize> {
        if self.exports.contains_key(&id) {
            return self.map_export(id, offset, size);
        }
        let client = self.clients.get_mut(&id).ok_or(Error::new(EBADF))?;
        if let Some(va) = client.maps.get(&offset) {
            return Ok(*va as usize);
        }
        let va = client.file()?.mmap(offset, size).map_err(|e| errno(-e))?;
        client.maps.insert(offset, va);
        acct::MAPS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        acct::MAP_BYTES.fetch_add(size as u64, std::sync::atomic::Ordering::Relaxed);
        Ok(va as usize)
    }

    fn munmap(&mut self, id: usize, offset: u64, _size: usize, _flags: MunmapFlags, _ctx: &CallerCtx) -> Result<()> {
        if let Some(e) = self.exports.get_mut(&id) {
            if let (Some(va), Some(file)) = (e.maps.remove(&offset), self.mapper.as_ref()) {
                file.munmap(va);
            }
            return Ok(());
        }
        let client = self.clients.get_mut(&id).ok_or(Error::new(EBADF))?;
        if let (Some(va), Some(file)) = (client.maps.remove(&offset), client.file.as_ref()) {
            acct::UNMAPS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            acct::UNMAP_BYTES.fetch_add(_size as u64, std::sync::atomic::Ordering::Relaxed);
            file.munmap(va);
        }
        Ok(())
    }

    // A character device (relibc adds st_rdev = makedev(226, 128) for
    // gpu.*/renderD<N>); the root is a directory.
    fn fstat(&mut self, id: usize, stat: &mut syscall::Stat, _ctx: &CallerCtx) -> Result<()> {
        if id == ROOT {
            stat.st_mode = syscall::flag::MODE_DIR | 0o755;
        } else if self.clients.contains_key(&id) || self.paths.contains(&id) {
            stat.st_mode = syscall::flag::MODE_CHR | 0o666;
        } else if let Some(e) = self.exports.get(&id) {
            stat.st_mode = syscall::flag::MODE_FILE | 0o600;
            if e.what == "dmabuf" {
                stat.st_size = crate::drm::dmabuf_size(e.driver_fd).unwrap_or(0) as u64;
            }
        } else {
            return Err(Error::new(EBADF));
        }
        Ok(())
    }

    /// lseek(SEEK_END) on a dma-buf fd gives its size, as on Linux; Mesa
    /// sizes imported buffers this way (iris left them at 0 bytes of GPU
    /// address space, and rendering into one overwrote its neighbours).
    fn fsize(&mut self, id: usize, _ctx: &CallerCtx) -> Result<u64> {
        match self.exports.get(&id) {
            Some(e) if e.what == "dmabuf" => crate::drm::dmabuf_size(e.driver_fd).map(|s| s as u64).map_err(|e| errno(-e)),
            _ => Err(Error::new(syscall::error::ESPIPE)),
        }
    }

    // relibc routes an fd's DRM ioctls here when its path is /scheme/gpu.*.
    fn fpath(&mut self, id: usize, buf: &mut [u8], _ctx: &CallerCtx) -> Result<usize> {
        let export = self.exports.get(&id).map(|e| e.what);
        FpathWriter::with(buf, SCHEME, |w| {
            if let Some(what) = export {
                w.push_str(what);
            } else if id != 0 {
                w.push_str("renderD128");
            }
            Ok(())
        })
    }

    fn on_close(&mut self, id: usize) {
        // Dropping the DrmFile closes the i915 file (and its mappings).
        if let Some(c) = self.clients.remove(&id) {
            c.log_stats(id);
        }
        if let Some(e) = self.exports.remove(&id) {
            if let Some(file) = self.mapper.as_ref() {
                for (_, va) in e.maps {
                    file.munmap(va);
                }
                if let Some(h) = e.gem {
                    let mut close = [0u8; 8];
                    close[..4].copy_from_slice(&h.to_ne_bytes());
                    let _ = file.ioctl_raw(GEM_CLOSE, close.as_mut_ptr().cast());
                }
            }
            crate::drm::close_driver_fd(e.driver_fd);
        }
        self.paths.remove(&id);
    }
}

/// Serve the render node on its own thread.
pub fn spawn() {
    let _ = std::thread::Builder::new().name("i915d-render".into()).spawn(|| {
        let socket = match Socket::create() {
            Ok(s) => s,
            Err(e) => {
                log::error!("i915d: render scheme socket: {e}");
                return;
            }
        };
        let mut scheme = RenderScheme::new();
        if let Err(e) = redox_scheme::scheme::register_sync_scheme(&socket, SCHEME, &mut scheme) {
            log::error!("i915d: registering {SCHEME}: {e}");
            return;
        }
        log::info!("i915d: render node at /scheme/{SCHEME}/renderD128");
        // Where libdrm and Mesa look for render nodes.
        let link = std::path::Path::new("/dev/dri/renderD128");
        let _ = std::fs::create_dir_all("/dev/dri");
        let _ = std::fs::remove_file(link);
        if let Err(e) = std::os::unix::fs::symlink(format!("/scheme/{SCHEME}/renderD128"), link) {
            log::warn!("i915d: {}: {e}", link.display());
        }
        // Not process_requests_blocking: a signal (LinuxKPI wakes threads
        // with them) interrupts the read and that helper panics on EINTR.
        let mut blocking = scheme_utils::Blocking::new(&socket, 16);
        // A read that returns EINTR/EAGAIN at once, over and over (a signal left pending on this
        // thread), made this loop spin at 100% CPU with no client (slettela/redox#5). Count
        // consecutive non-requests, log it, and back off.
        let mut idle_streak: u64 = 0;
        loop {
            match blocking.process_requests_nonblocking(&mut scheme) {
                Err(e) => {
                    log::error!("i915d: render scheme: {e}");
                    return;
                }
                Ok(std::ops::ControlFlow::Continue(())) => idle_streak = 0,
                Ok(std::ops::ControlFlow::Break(())) => {
                    idle_streak += 1;
                    if idle_streak == 1000 || idle_streak % 100_000 == 0 {
                        log::warn!("i915d: render scheme read returned EINTR/EAGAIN {idle_streak} times in a row (tight loop); backing off");
                    }
                    if idle_streak > 100 {
                        std::thread::sleep(std::time::Duration::from_millis(2));
                    }
                }
            }
        }
    });
}

// ---- the test client (`i915d --render-test`), a separate process ----

mod client {
    use super::*;


    fn ioctl(fd: &libredox::Fd, nr: u32, size: usize, write: bool, payload: &mut [u8]) -> std::result::Result<(), String> {
        let dir = if write { 1u32 << 30 } else { 3u32 << 30 };
        let cmd = dir | ((size as u32) << 16) | (u32::from(b'd') << 8) | nr;
        fd.call_rw(payload, syscall::CallFlags::empty(), &[u64::from(cmd)])
            .map(|_| ())
            .map_err(|e| format!("ioctl {nr:#x}: {e}"))
    }

    fn put(p: &mut [u8], at: usize, v: u64, n: usize) {
        p[at..at + n].copy_from_slice(&v.to_le_bytes()[..n]);
    }

    pub fn create_pub(fd: &libredox::Fd, size: u64) -> std::result::Result<u32, String> {
        create(fd, size)
    }
    pub fn map_pub(fd: &libredox::Fd, raw: i32, handle: u32) -> std::result::Result<*mut u32, String> {
        map(fd, raw, handle)
    }

    fn create(fd: &libredox::Fd, size: u64) -> std::result::Result<u32, String> {
        let mut p = [0u8; 16];
        put(&mut p, 0, size, 8);
        ioctl(fd, NR_GEM_CREATE, 16, false, &mut p)?;
        Ok(rd_u32(&p, 8))
    }

    fn map(fd: &libredox::Fd, raw: i32, handle: u32) -> std::result::Result<*mut u32, String> {
        let mut p = [0u8; 32];
        put(&mut p, 0, u64::from(handle), 4);
        put(&mut p, 16, 2, 8); // I915_MMAP_OFFSET_WB
        ioctl(fd, NR_GEM_MMAP_OFFSET, 32, false, &mut p)?;
        let off = rd_u64(&p, 8);
        let va = unsafe {
            libc::mmap(core::ptr::null_mut(), 4096, libc::PROT_READ | libc::PROT_WRITE, libc::MAP_SHARED, raw, off as libc::off_t)
        };
        if va == libc::MAP_FAILED {
            return Err(format!("mmap of handle {handle}: {}", std::io::Error::last_os_error()));
        }
        Ok(va.cast())
    }

    pub fn hang(gen8_plus: bool) -> std::result::Result<String, String> {
        let path = format!("/scheme/{SCHEME}/renderD128");
        let fd = libredox::Fd::open(&path, libredox::flag::O_RDWR, 0).map_err(|e| format!("{path}: {e}"))?;
        let raw = fd.raw() as i32;
        let batch = create(&fd, 4096)?;
        let bmap = map(&fd, raw, batch)?;
        const VA_B: u64 = 0x20_0000;
        // MI_BATCH_BUFFER_START (PPGTT) back to the start of this batch.
        let cmds: [u32; 4] = if gen8_plus {
            [(0x31 << 23) | (1 << 8) | 1, VA_B as u32, (VA_B >> 32) as u32, 0]
        } else {
            [(0x31 << 23) | (1 << 8), 0, 0, 0]
        };
        for (i, c) in cmds.iter().enumerate() {
            unsafe { bmap.add(i).write_volatile(*c) };
        }
        // execbuffer2 [0..64), one exec_object2 [64..120), reloc [120..152)
        let mut p = vec![0u8; 152];
        put(&mut p, 0, 64, 8);
        put(&mut p, 8, 1, 4);
        put(&mut p, 16, 16, 4);
        put(&mut p, 40, 1, 8);
        put(&mut p, 64, u64::from(batch), 4);
        if gen8_plus {
            put(&mut p, 64 + 24, VA_B, 8);
            put(&mut p, 64 + 32, (1 << 4) | (1 << 3), 8);
        } else {
            put(&mut p, 64 + 4, 1, 4);
            put(&mut p, 64 + 8, 120, 8);
            put(&mut p, 120, u64::from(batch), 4);
            put(&mut p, 120 + 8, 4, 8);
            put(&mut p, 120 + 16, u64::MAX, 8);
            put(&mut p, 120 + 24, 0x10, 4);
        }
        ioctl(&fd, NR_GEM_EXECBUFFER2, 64, true, &mut p)?;
        let t0 = std::time::Instant::now();
        let mut w = [0u8; 16];
        put(&mut w, 0, u64::from(batch), 4);
        put(&mut w, 8, 60_000_000_000, 8);
        let waited = ioctl(&fd, 0x6c, 16, false, &mut w);
        let took = t0.elapsed();
        // GET_RESET_STATS for the default context: { ctx_id, flags,
        // reset_count, batch_active, batch_pending, pad }
        let mut rs = [0u8; 24];
        let stats = ioctl(&fd, 0x72, 24, false, &mut rs);
        let active = u32::from_le_bytes(rs[12..16].try_into().unwrap());
        Ok(format!(
            "the hung batch ended after {:.1}s (wait: {}), reset stats: {} (guilty batches {active}); i915d still answering",
            took.as_secs_f64(),
            match waited { Ok(()) => "ok".into(), Err(e) => e },
            match stats { Ok(()) => "ok".into(), Err(e) => e },
        ))
    }

    pub fn run(gen8_plus: bool) -> std::result::Result<u32, String> {
        let path = format!("/scheme/{SCHEME}/renderD128");
        let fd = libredox::Fd::open(&path, libredox::flag::O_RDWR, 0).map_err(|e| format!("{path}: {e}"))?;
        let raw = fd.raw() as i32;
        let target = create(&fd, 4096)?;
        let batch = create(&fd, 4096)?;
        let tmap = map(&fd, raw, target)?;
        let bmap = map(&fd, raw, batch)?;
        const VA_T: u64 = 0x10_0000;
        const VA_B: u64 = 0x20_0000;
        let cmds: [u32; 6] = if gen8_plus {
            [(0x20 << 23) | 2, VA_T as u32, (VA_T >> 32) as u32, 0x00c0_ffee, 0x0a << 23, 0]
        } else {
            [(0x20 << 23) | 2, 0, 0, 0x00c0_ffee, 0x0a << 23, 0]
        };
        unsafe {
            for i in 0..4 {
                tmap.add(i).write_volatile(0xdead_beef);
            }
            for (i, c) in cmds.iter().enumerate() {
                bmap.add(i).write_volatile(*c);
            }
        }
        // payload: execbuffer2 [0..64), 2 x exec_object2 [64..176), reloc [176..208)
        let mut p = vec![0u8; 208];
        put(&mut p, 0, 64, 8); // buffers_ptr -> offset 64
        put(&mut p, 8, 2, 4); // buffer_count
        put(&mut p, 16, (cmds.len() * 4) as u64, 4); // batch_len
        put(&mut p, 40, 1, 8); // flags: I915_EXEC_RENDER
        let (o0, o1) = (64, 120);
        put(&mut p, o0, u64::from(target), 4);
        put(&mut p, o1, u64::from(batch), 4);
        if gen8_plus {
            put(&mut p, o0 + 24, VA_T, 8);
            put(&mut p, o0 + 32, (1 << 4) | (1 << 3) | (1 << 2), 8); // PINNED | 48B | WRITE
            put(&mut p, o1 + 24, VA_B, 8);
            put(&mut p, o1 + 32, (1 << 4) | (1 << 3), 8);
        } else {
            put(&mut p, o1 + 4, 1, 4); // relocation_count
            put(&mut p, o1 + 8, 176, 8); // relocs_ptr -> offset 176
            put(&mut p, 176, u64::from(target), 4); // target_handle
            put(&mut p, 176 + 8, 8, 8); // offset in batch
            put(&mut p, 176 + 16, u64::MAX, 8); // presumed_offset
            put(&mut p, 176 + 24, 0x10, 4); // read domains
            put(&mut p, 176 + 28, 0x10, 4); // write domain
        }
        ioctl(&fd, NR_GEM_EXECBUFFER2, 64, true, &mut p)?;
        let mut w = [0u8; 16];
        put(&mut w, 0, u64::from(target), 4);
        put(&mut w, 8, 2_000_000_000, 8);
        ioctl(&fd, NR_GEM_WAIT, 16, false, &mut w)?;
        let got = unsafe { tmap.read_volatile() };
        unsafe {
            libc::munmap(tmap.cast(), 4096);
            libc::munmap(bmap.cast(), 4096);
        }
        Ok(got)
    }
}

/// `i915d --hang-test [--gen7]`: a batch that jumps to itself forever.
/// i915 must detect the hang and reset the engine; i915d must survive it
/// and keep serving (run --render-test afterwards).
pub fn hang_test(gen8_plus: bool) -> ! {
    match client::hang(gen8_plus) {
        Ok(msg) => {
            println!("hang-test: {msg}");
            std::process::exit(0)
        }
        Err(e) => {
            println!("hang-test: FAIL, {e}");
            std::process::exit(1)
        }
    }
}

/// `i915d --render-test [--gen7]`: the store-dword test from another process.
pub fn client_test(gen8_plus: bool) -> ! {
    let t0 = std::time::Instant::now();
    match client::run(gen8_plus) {
        Ok(0x00c0_ffee) => {
            println!("render-test: PASS, the GPU wrote 0xc0ffee for another process ({:?})", t0.elapsed());
            std::process::exit(0)
        }
        Ok(v) => {
            println!("render-test: FAIL, read {v:#x}");
            std::process::exit(1)
        }
        Err(e) => {
            println!("render-test: FAIL, {e}");
            std::process::exit(1)
        }
    }
}

// ---- `i915d --relay-test`: can a scheme hand out pages it mapped from
// the render node? (A compositor serving window buffers that live in GPU
// memory to unmodified apps.) ----

struct Relay(usize);

impl SchemeSync for Relay {
    fn scheme_root(&mut self) -> Result<usize> {
        Ok(0)
    }
    fn openat(&mut self, _dirfd: usize, _path: &str, _flags: usize, _fcntl: u32, _ctx: &CallerCtx) -> Result<OpenResult> {
        Ok(OpenResult::ThisScheme { number: 1, flags: NewFdFlags::empty() })
    }
    fn mmap_prep(&mut self, _id: usize, offset: u64, size: usize, _flags: MapFlags, _ctx: &CallerCtx) -> Result<usize> {
        if offset + size as u64 > 4096 {
            return Err(Error::new(EINVAL));
        }
        Ok(self.0 + offset as usize)
    }
}

pub fn relay_test() -> ! {
    let fail = |m: String| -> ! {
        println!("relay-test: FAIL, {m}");
        std::process::exit(1)
    };
    let path = format!("/scheme/{SCHEME}/renderD128");
    let fd = libredox::Fd::open(&path, libredox::flag::O_RDWR, 0).unwrap_or_else(|e| fail(format!("{path}: {e}")));
    let raw = fd.raw() as i32;
    let bo = client::create_pub(&fd, 4096).unwrap_or_else(|e| fail(e));
    let p = client::map_pub(&fd, raw, bo).unwrap_or_else(|e| fail(e));
    unsafe {
        p.write_volatile(0x1111_2222);
        p.add(1).write_volatile(0);
    }
    let socket = Socket::create().unwrap_or_else(|e| fail(format!("socket: {e}")));
    let mut relay = Relay(p as usize);
    redox_scheme::scheme::register_sync_scheme(&socket, "relaytest", &mut relay).unwrap_or_else(|e| fail(format!("register: {e}")));
    std::thread::spawn(move || {
        let mut b = scheme_utils::Blocking::new(&socket, 4);
        loop {
            if b.process_requests_nonblocking(&mut relay).is_err() {
                return;
            }
        }
    });
    let exe = std::env::current_exe().unwrap_or_else(|e| fail(format!("current_exe: {e}")));
    let status = std::process::Command::new(exe).arg("--relay-child").status().unwrap_or_else(|e| fail(format!("child: {e}")));
    let got = unsafe { p.add(1).read_volatile() };
    if status.success() && got == 0x3333_4444 {
        println!("relay-test: PASS, a child mapped render-node pages through another scheme and wrote {got:#x} into the GPU buffer");
        std::process::exit(0)
    }
    fail(format!("child {status}, GPU buffer word 1 = {got:#x}"))
}

pub fn relay_child() -> ! {
    let fd = match libredox::Fd::open("/scheme/relaytest/w", libredox::flag::O_RDWR, 0) {
        Ok(f) => f,
        Err(e) => {
            println!("relay-test child: open: {e}");
            std::process::exit(1)
        }
    };
    let p = unsafe { libc::mmap(std::ptr::null_mut(), 4096, libc::PROT_READ | libc::PROT_WRITE, libc::MAP_SHARED, fd.raw() as i32, 0) };
    if p == libc::MAP_FAILED {
        println!("relay-test child: mmap: {}", std::io::Error::last_os_error());
        std::process::exit(1)
    }
    let p = p as *mut u32;
    let first = unsafe { p.read_volatile() };
    println!("relay-test child: mapped through the relay, word 0 = {first:#x} (expect 0x11112222)");
    unsafe { p.add(1).write_volatile(0x3333_4444) };
    std::process::exit(if first == 0x1111_2222 { 0 } else { 1 })
}
