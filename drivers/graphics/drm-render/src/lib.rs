//! Generic render-node relay for LinuxKPI-based DRM drivers (extracted from
//! i915d, OxAIde-OS/base#26).
//!
//! A driver daemon serves a scheme (`gpu.<name>`) with a `renderD128` node.
//! Wire format (v1): an ioctl is a scheme `call` with `metadata[0]` = the
//! Linux-encoded ioctl command. The payload is the ioctl struct followed by
//! whatever arrays it points to; pointer fields hold *offsets into the
//! payload* (0 = NULL). The daemon turns them into addresses in its own copy
//! of the payload, runs the ioctl on the client's DRM file, and turns them
//! back into offsets. Only ioctls with a layout the driver knows are accepted.
//!
//! mmap: `mmap(fd, size, offset)` with an offset the driver handed out maps
//! the object in the daemon (`lkpi_dev_mmap`); `mmap_prep` returns that
//! address and the kernel lends the pages to the client.
//!
//! Per-driver behavior comes from the [`RenderDriver`] trait.

pub mod drm_file;
pub mod generic;
pub mod layout;

use std::collections::HashMap;
use std::sync::Arc;

use redox_scheme::scheme::SchemeSync;
use redox_scheme::{CallerCtx, OpenResult, Socket};
use syscall::error::{Error, Result, EBADF, EINVAL, ENODEV, ENOENT, ENOTTY};
use syscall::flag::{MapFlags, MunmapFlags};
use syscall::schemev2::NewFdFlags;

pub use drm_file::DrmFile;
use layout::{Count, Layout, Ptr, MAX_ARRAY, MAX_CHAIN};
use scheme_utils::FpathWriter;

/// What a driver provides to the relay.
pub trait RenderDriver: 'static {
    /// Scheme name, e.g. `gpu.i915`.
    const SCHEME: &'static str;
    /// The driver's DRM node name inside LinuxKPI, e.g. `dri/renderD128`.
    const DEV_NODE: &'static str;
    /// Log prefix, e.g. `i915d`.
    const LOG: &'static str;
    /// Warn about an ioctl slower than this.
    const SLOW_IOCTL_US: u64 = 200_000;

    /// The layout of the whitelisted ioctl `nr` with struct size `size`.
    fn layout(nr: u8, size: usize) -> Option<&'static Layout>;
    /// Extra per-ioctl checks on the (not yet marshalled) payload.
    fn validate(_nr: u32, _size: usize, _payload: &[u8]) -> Result<()> {
        Ok(())
    }
    /// Cap on one array (and the payload) of this ioctl.
    fn max_bytes(_nr: u32, _size: usize) -> usize {
        MAX_ARRAY
    }
    /// Ioctls that need no per-client file (VERSION, GET_CAP, GETPARAM ...).
    fn is_device_query(nr: u32) -> bool;
    /// The fake mmap offset of the GEM object `handle` (in `file`) for a CPU
    /// mapping of an imported dma-buf (i915: GEM_MMAP_OFFSET, write-back;
    /// nouveau: the object's map_handle). A negative errno on failure.
    fn dmabuf_mmap_offset(file: &DrmFile, handle: u32) -> std::result::Result<u64, i32>;
    /// If ioctl `nr` created a GEM object, its size (for the accounting).
    fn gem_create_size(_nr: u32, _payload: &[u8]) -> Option<u64> {
        None
    }
    /// Serve with worker threads for blocking ioctls (see `blocking`). Off by
    /// default: the loop is then the plain single-threaded one.
    const BLOCKING_WORKERS: bool = false;
    /// Only with `BLOCKING_WORKERS`: ioctls that may block for long (GEM_WAIT,
    /// GEM_CPU_PREP, an EXEC that waits on fences) run on their own thread, so
    /// one client cannot stall the others; the reply is written when the
    /// ioctl returns.
    fn blocking(_nr: u32, _payload: &[u8]) -> bool {
        false
    }
    /// Runs after a client's handle is closed and its DRM file has been
    /// closed (the driver's postclose has run: channels, VMs, GEM handles of
    /// that client are gone; with a blocking ioctl still in flight the file
    /// closes when that ioctl returns). Called whether the client closed the
    /// fd or died: the kernel closes a dead process's scheme handles.
    fn after_close(_client: usize) {}
}

pub fn rd_u32(p: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(p[at..at + 4].try_into().unwrap())
}
pub fn rd_u64(p: &[u8], at: usize) -> u64 {
    u64::from_le_bytes(p[at..at + 8].try_into().unwrap())
}
pub fn wr_u64(p: &mut [u8], at: usize, v: u64) {
    p[at..at + 8].copy_from_slice(&v.to_le_bytes());
}

/// A driver errno (FreeBSD numbering, through LinuxKPI) as the Linux/Redox
/// number userspace checks: drmIoctl retries on EINTR/EAGAIN, Mesa waits
/// look for ETIME.
pub fn errno(bsd: i32) -> Error {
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
#[derive(Default)]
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
fn fix(p: &mut [u8], field: usize, off: u64, len: usize, cap: usize, fx: &mut Fixups) -> Result<usize> {
    let off_us = usize::try_from(off).map_err(|_| Error::new(EINVAL))?;
    if len > cap {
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
fn marshal(p: &mut [u8], base: usize, ptrs: &[Ptr], cap: usize, fx: &mut Fixups) -> Result<()> {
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
                    let hdr = fix(p, field, off, 16, cap, fx)?;
                    let name = rd_u32(p, hdr + 8);
                    let ext = exts.iter().find(|e| e.name == name).ok_or(Error::new(EINVAL))?;
                    if hdr + ext.size > p.len() {
                        return Err(Error::new(EINVAL));
                    }
                    marshal(p, hdr, ext.nested, cap, fx)?;
                    let next = rd_u64(p, hdr);
                    if next == 0 {
                        break;
                    }
                    (field, off) = (hdr, next);
                }
                continue;
            }
            Count::Tagged { len_at, tag_at, kinds } => {
                let tag = rd_u32(p, base + tag_at);
                let kind = kinds.iter().find(|k| k.tag == tag).ok_or(Error::new(EINVAL))?;
                let len = ptr.elem.checked_mul(rd_u32(p, base + len_at) as usize).ok_or(Error::new(EINVAL))?;
                if len < kind.min {
                    return Err(Error::new(EINVAL));
                }
                let off_us = fix(p, field, off, len, cap, fx)?;
                marshal(p, off_us, kind.nested, cap, fx)?;
                continue;
            }
        };
        // A zero count leaves the field alone: it may be an immediate.
        if count == 0 {
            continue;
        }
        let len = ptr.elem.checked_mul(count).ok_or(Error::new(EINVAL))?;
        let off_us = fix(p, field, off, len, cap, fx)?;
        for i in 0..count {
            marshal(p, off_us + i * ptr.elem, ptr.nested, cap, fx)?;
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

    pub fn tick(log: &str, clients: usize, exports: usize) {
        let now = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_millis() as u64)
            .unwrap_or(0);
        if now.saturating_sub(LAST_LOG.load(Relaxed)) < 1000 {
            return;
        }
        LAST_LOG.store(now, Relaxed);
        log::info!(
            "{log}: gem stats: {} clients {} exports; {} ioctls (last nr {:#x}, max {} us); gem create {} ({} KiB) close {}; mmap {} ({} KiB) munmap {} ({} KiB); live map {} KiB",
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
    /// The client's DRM file, opened on its first ioctl that needs one:
    /// device probing (libdrm, Mesa's loader) opens the node many times
    /// just to ask VERSION/GETPARAM, and opening a file can be slow (i915:
    /// ~40 ms).
    file: Option<Arc<DrmFile>>,
    maps: HashMap<u64, *mut u8>,
    /// Per ioctl nr: (calls, errors, time in the driver); logged on close.
    stats: HashMap<u32, (u32, u32, std::time::Duration)>,
    opened: std::time::Instant,
}

impl Client {
    fn file(&mut self, node: &str) -> Result<&Arc<DrmFile>> {
        if self.file.is_none() {
            self.file = Some(Arc::new(DrmFile::open(node).map_err(|e| errno(-e))?));
        }
        Ok(self.file.as_ref().unwrap())
    }

    fn log_stats(&self, log: &str, id: usize) {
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
            "{log}: render client {id} closed after {:.2}s: {calls} ioctls, {:.1}ms in the driver; {}",
            self.opened.elapsed().as_secs_f64(),
            busy.as_secs_f64() * 1e3,
            top.join(", ")
        );
    }
}

pub struct RenderScheme<D: RenderDriver> {
    clients: HashMap<usize, Client>,
    next: usize,
    /// O_PATH handles (stat, fpath): no DRM file behind them.
    paths: std::collections::HashSet<usize>,
    /// Exported buffers and fences: handle -> the driver-created fd (a
    /// dma-buf, sync_file or syncobj fd in the LinuxKPI fd table).
    exports: HashMap<usize, Export>,
    /// The scheme's own DRM file for mapping exported dma-bufs: each is
    /// imported there once (PRIME_FD_TO_HANDLE) and mapped like any object.
    mapper: Option<DrmFile>,
    /// Shared DRM file for read-only device queries from clients that have
    /// not opened their own yet.
    probe: Option<Arc<DrmFile>>,
    _driver: std::marker::PhantomData<D>,
}

struct Export {
    driver_fd: i32,
    what: &'static str,
    /// For CPU mappings of a dma-buf: its GEM handle in the scheme's own
    /// DRM file (`mapper`), and the mappings handed out, by offset.
    gem: Option<u32>,
    /// The object's fake mmap offset, asked of the driver once per export.
    fake: Option<u64>,
    maps: HashMap<u64, *mut u8>,
}

/// Scheme call on an exported dma-buf: its driver fd (daemon-internal).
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

const ROOT: usize = 0;

impl<D: RenderDriver> RenderScheme<D> {
    pub fn new() -> Self {
        RenderScheme { clients: HashMap::new(), paths: std::collections::HashSet::new(), probe: None, mapper: None, exports: HashMap::new(), next: 1, _driver: std::marker::PhantomData }
    }
}

impl<D: RenderDriver> Default for RenderScheme<D> {
    fn default() -> Self {
        Self::new()
    }
}

const GEM_CLOSE: u32 = 0x4008_6409;
const PRIME_FD_TO_HANDLE: u32 = 0xc00c_642e;

impl<D: RenderDriver> RenderScheme<D> {
    /// mmap of an exported dma-buf fd: the same pages as the object's own
    /// mappings (write-back), so a CPU writer and the GPU share memory.
    fn map_export(&mut self, id: usize, offset: u64, size: usize) -> Result<usize> {
        if self.mapper.is_none() {
            self.mapper = Some(DrmFile::open(D::DEV_NODE).map_err(|e| errno(-e))?);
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
        let fake = match e.fake {
            Some(f) => f,
            None => {
                let f = D::dmabuf_mmap_offset(file, handle).map_err(|e| errno(-e))?;
                e.fake = Some(f);
                f
            }
        };
        let va = file.mmap(fake + offset, size).map_err(|e| errno(-e))?;
        e.maps.insert(offset, va);
        Ok(va as usize)
    }
}

/// An ioctl checked, marshalled and bound to its DRM file, ready to run.
struct Prepared {
    cmd: u32,
    nr: u32,
    t0: std::time::Instant,
    fx: Fixups,
    file: Option<Arc<DrmFile>>,
    /// A marshalling or file-open error, reported as the ioctl's result.
    err: Option<Error>,
}

/// Account one finished ioctl and warn when it was slow.
fn finish<D: RenderDriver>(nr: u32, t0: std::time::Instant, ok: bool, payload: &[u8]) {
    use std::sync::atomic::Ordering::Relaxed;
    let us = t0.elapsed().as_micros() as u64;
    acct::IOCTLS.fetch_add(1, Relaxed);
    acct::LAST_NR.store(nr as u64, Relaxed);
    acct::MAX_IOCTL_US.fetch_max(us, Relaxed);
    if ok {
        if let Some(bytes) = D::gem_create_size(nr, payload) {
            acct::CREATES.fetch_add(1, Relaxed);
            acct::CREATE_BYTES.fetch_add(bytes, Relaxed);
        } else if nr == 0x09 {
            acct::CLOSES.fetch_add(1, Relaxed);
        }
    }
    if us > D::SLOW_IOCTL_US {
        log::warn!("{}: slow ioctl nr {nr:#x}: {us} us", D::LOG);
    }
}

impl<D: RenderDriver> RenderScheme<D> {
    /// Check ioctl `metadata[0]` for client `id`, turn its payload offsets
    /// into addresses and pick the DRM file to run it on.
    fn prepare(&mut self, id: usize, payload: &mut [u8], metadata: &[u64]) -> Result<Prepared> {
        let client = self.clients.get_mut(&id).ok_or(Error::new(EBADF))?;
        let cmd = *metadata.first().ok_or(Error::new(EINVAL))? as u32;
        let nr = cmd & 0xff;
        if (cmd >> 8) & 0xff != u32::from(b'd') {
            return Err(Error::new(ENOTTY));
        }
        let size = ((cmd >> 16) & 0x3fff) as usize;
        let layout = D::layout(nr as u8, size).ok_or(Error::new(ENOTTY))?;
        if payload.len() < size {
            return Err(Error::new(EINVAL));
        }
        D::validate(nr, size, payload)?;
        let cap = D::max_bytes(nr, size);
        if payload.len() > cap {
            return Err(Error::new(EINVAL));
        }
        let mut fx = Fixups(Vec::new());
        let t0 = std::time::Instant::now();
        let mut err = None;
        let mut file = None;
        match marshal(payload, 0, layout.ptrs, cap, &mut fx) {
            Err(e) => err = Some(e),
            Ok(()) => {
                let f = if client.file.is_none() && D::is_device_query(nr) {
                    if self.probe.is_none() {
                        match DrmFile::open(D::DEV_NODE) {
                            Ok(f) => self.probe = Some(Arc::new(f)),
                            Err(e) => err = Some(errno(-e)),
                        }
                    }
                    self.probe.clone()
                } else {
                    match client.file(D::DEV_NODE) {
                        Ok(f) => Some(f.clone()),
                        Err(e) => {
                            err = Some(e);
                            None
                        }
                    }
                };
                file = f;
            }
        }
        Ok(Prepared { cmd, nr, t0, fx, file, err })
    }
}

impl<D: RenderDriver> SchemeSync for RenderScheme<D> {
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
            // the display side, handed a dma-buf fd by a client, asks
            // which driver fd it stands for. Only meaningful in-process.
            if metadata.first() == Some(&DMABUF_DRIVER_FD) && ctx.pid == std::process::id() as usize && e.what == "dmabuf" {
                return Ok(e.driver_fd as usize);
            }
            return Err(Error::new(EINVAL));
        }
        acct::tick(D::LOG, self.clients.len(), self.exports.len());
        let mut pre = self.prepare(id, payload, metadata)?;
        let r = match pre.err.take() {
            Some(e) => Err(e),
            None => pre.file.as_ref().unwrap().ioctl_raw(pre.cmd, payload.as_mut_ptr().cast()).map_err(|e| errno(-e)),
        };
        finish::<D>(pre.nr, pre.t0, r.is_ok(), payload);
        let client = self.clients.get_mut(&id).ok_or(Error::new(EBADF))?;
        let st = client.stats.entry(pre.nr).or_default();
        st.0 += 1;
        st.1 += u32::from(r.is_err());
        st.2 += pre.t0.elapsed();
        pre.fx.restore(payload);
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
        client.file(D::DEV_NODE)?.ioctl_raw(cmd as u32, arg.as_mut_ptr().cast()).map_err(|e| errno(-e))?;
        let driver_fd = i32::from_ne_bytes(arg[8..12].try_into().unwrap());
        let id = self.next;
        self.next += 1;
        self.exports.insert(id, Export { driver_fd, what, gem: None, fake: None, maps: HashMap::new() });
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
        let r = client.file(D::DEV_NODE)?.ioctl_raw(cmd as u32, payload.as_mut_ptr().cast()).map_err(|e| errno(-e));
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
        let va = client.file(D::DEV_NODE)?.mmap(offset, size).map_err(|e| errno(-e))?;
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
                stat.st_size = drm_file::dmabuf_size(e.driver_fd).unwrap_or(0) as u64;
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
            Some(e) if e.what == "dmabuf" => drm_file::dmabuf_size(e.driver_fd).map(|s| s as u64).map_err(|e| errno(-e)),
            _ => Err(Error::new(syscall::error::ESPIPE)),
        }
    }

    // relibc routes an fd's DRM ioctls here when its path is /scheme/gpu.*.
    fn fpath(&mut self, id: usize, buf: &mut [u8], _ctx: &CallerCtx) -> Result<usize> {
        let export = self.exports.get(&id).map(|e| e.what);
        FpathWriter::with(buf, D::SCHEME, |w| {
            if let Some(what) = export {
                w.push_str(what);
            } else if id != 0 {
                w.push_str("renderD128");
            }
            Ok(())
        })
    }

    fn on_close(&mut self, id: usize) {
        // Dropping the DrmFile closes the DRM file (and its mappings).
        if let Some(c) = self.clients.remove(&id) {
            c.log_stats(D::LOG, id);
            // Close the DRM file now (not at some later drop): its postclose
            // is what releases the client's GPU state.
            let Client { file, maps, .. } = c;
            if let Some(file) = file.as_ref() {
                for (_, va) in maps {
                    file.munmap(va);
                }
            }
            drop(file);
            D::after_close(id);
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
            drm_file::close_driver_fd(e.driver_fd);
        }
        self.paths.remove(&id);
    }
}


/// The scheme loop that answers blocking ioctls from worker threads
/// (`RenderDriver::BLOCKING_WORKERS`). Mirrors scheme_utils::Blocking, except
/// that a `call` selected by `D::blocking` is prepared here and finished on its
/// own thread, which writes the response itself.
struct WorkerLoop {
    socket: Arc<Socket>,
    state: redox_scheme::scheme::SchemeState,
    requests: Vec<redox_scheme::Request>,
}

impl WorkerLoop {
    fn new(socket: Arc<Socket>) -> Self {
        WorkerLoop { socket, state: redox_scheme::scheme::SchemeState::new(), requests: Vec::with_capacity(16) }
    }

    fn step<D: RenderDriver>(&mut self, scheme: &mut RenderScheme<D>) -> Result<std::ops::ControlFlow<()>> {
        use redox_scheme::{RequestKind, Response, SignalBehavior};
        use syscall::error::{EAGAIN, EINTR, ENOSYS, EWOULDBLOCK};
        match self.socket.read_requests(&mut self.requests, SignalBehavior::Interrupt) {
            Ok(()) if self.requests.is_empty() => return Ok(std::ops::ControlFlow::Break(())),
            Ok(()) => {}
            Err(Error { errno: EINTR | EWOULDBLOCK | EAGAIN }) => return Ok(std::ops::ControlFlow::Break(())),
            Err(e) => return Err(e),
        }
        let mut responses = std::collections::VecDeque::new();
        for request in self.requests.drain(..) {
            match request.kind() {
                RequestKind::Call(req) => {
                    let caller = req.caller();
                    match req.op() {
                        Ok(redox_scheme::scheme::Op::Call(mut oc)) => {
                            let deferred = {
                                let (fds, payload, metadata) = oc.fds_and_payload_and_metadata();
                                let cmd = metadata.first().copied().unwrap_or(0) as u32;
                                if fds.len() == 1 && (cmd >> 8) & 0xff == u32::from(b'd') && D::blocking(cmd & 0xff, payload) {
                                    Some(scheme.prepare(fds[0], payload, metadata))
                                } else {
                                    None
                                }
                            };
                            match deferred {
                                None => responses.push_back(redox_scheme::scheme::Op::Call(oc).handle_sync(caller, scheme, &mut self.state)),
                                Some(Err(e)) => responses.push_back(Response::new(Err(e), oc)),
                                Some(Ok(pre)) => run_on_worker::<D>(self.socket.clone(), oc, pre),
                            }
                        }
                        Ok(op) => responses.push_back(op.handle_sync(caller, scheme, &mut self.state)),
                        Err(req) => responses.push_back(Response::new(Err(Error::new(ENOSYS)), req)),
                    }
                }
                RequestKind::Cancellation(_) => {}
                RequestKind::OnClose { id } => scheme.on_close(id),
                RequestKind::SendFd(r) => {
                    let result = scheme.on_sendfd(&r);
                    responses.push_back(Response::new(result, r));
                }
                RequestKind::RecvFd(r) => {
                    let result = scheme.on_recvfd(&r);
                    responses.push_back(Response::open_dup_like(result, r));
                }
                RequestKind::OnDetach { .. } => {}
                RequestKind::MsyncMsg | RequestKind::MunmapMsg | RequestKind::MmapMsg => unreachable!(),
            }
        }
        self.socket.write_responses(&mut responses, SignalBehavior::Restart)?;
        Ok(std::ops::ControlFlow::Continue(()))
    }
}

/// Run a prepared ioctl on its own thread and write its response.
fn run_on_worker<D: RenderDriver>(socket: Arc<Socket>, oc: redox_scheme::scheme::OpCall, pre: Prepared) {
    std::thread::spawn(move || {
        use redox_scheme::{Response, SignalBehavior};
        let (mut oc, mut pre) = (oc, pre);
        let (r, len) = {
            let (payload, _) = oc.payload_and_metadata();
            let r = match pre.err.take() {
                Some(e) => Err(e),
                None => pre.file.as_ref().unwrap().ioctl_raw(pre.cmd, payload.as_mut_ptr().cast()).map_err(|e| errno(-e)),
            };
            finish::<D>(pre.nr, pre.t0, r.is_ok(), payload);
            std::mem::take(&mut pre.fx).restore(payload);
            (r, payload.len())
        };
        let _ = socket.write_response(Response::new(r.map(|()| len), oc), SignalBehavior::Restart);
    });
}

/// Serve the render node on its own thread.
pub fn spawn<D: RenderDriver>() {
    let _ = std::thread::Builder::new().name(format!("{}-render", D::LOG)).spawn(|| {
        let socket = match Socket::create() {
            Ok(s) => s,
            Err(e) => {
                log::error!("{}: render scheme socket: {e}", D::LOG);
                return;
            }
        };
        let socket = Arc::new(socket);
        let mut scheme = RenderScheme::<D>::new();
        if let Err(e) = redox_scheme::scheme::register_sync_scheme(&socket, D::SCHEME, &mut scheme) {
            log::error!("{}: registering {}: {e}", D::LOG, D::SCHEME);
            return;
        }
        log::info!("{}: render node at /scheme/{}/renderD128", D::LOG, D::SCHEME);
        // Where libdrm and Mesa look for render nodes.
        let link = std::path::Path::new("/dev/dri/renderD128");
        let _ = std::fs::create_dir_all("/dev/dri");
        let _ = std::fs::remove_file(link);
        if let Err(e) = std::os::unix::fs::symlink(format!("/scheme/{}/renderD128", D::SCHEME), link) {
            log::warn!("{}: {}: {e}", D::LOG, link.display());
        }
        // Not process_requests_blocking: a signal (LinuxKPI wakes threads
        // with them) interrupts the read and that helper panics on EINTR.
        let mut blocking = scheme_utils::Blocking::new(socket.clone(), 16);
        let mut workers = WorkerLoop::new(socket.clone());
        // A read that returns EINTR/EAGAIN at once, over and over (a signal left pending on this
        // thread), made this loop spin at 100% CPU with no client (old-tracker#5). Count
        // consecutive non-requests, log it, and back off.
        let mut idle_streak: u64 = 0;
        loop {
            let step = if D::BLOCKING_WORKERS { workers.step::<D>(&mut scheme) } else { blocking.process_requests_nonblocking(&mut scheme) };
            match step {
                Err(e) => {
                    log::error!("{}: render scheme: {e}", D::LOG);
                    return;
                }
                Ok(std::ops::ControlFlow::Continue(())) => idle_streak = 0,
                Ok(std::ops::ControlFlow::Break(())) => {
                    idle_streak += 1;
                    if idle_streak == 1000 || idle_streak % 100_000 == 0 {
                        log::warn!("{}: render scheme read returned EINTR/EAGAIN {idle_streak} times in a row (tight loop); backing off", D::LOG);
                    }
                    if idle_streak > 100 {
                        std::thread::sleep(std::time::Duration::from_millis(2));
                    }
                }
            }
        }
    });
}
