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
use syscall::error::{Error, Result, EBADF, EINVAL, ENOENT, ENOTTY};
use syscall::flag::{MapFlags, MunmapFlags};
use syscall::schemev2::NewFdFlags;

use crate::drm::DrmFile;
use scheme_utils::FpathWriter;

pub const SCHEME: &str = "gpu.i915";

const NR_VERSION: u32 = 0x00;
const NR_GEM_CLOSE: u32 = 0x09;
const NR_GET_CAP: u32 = 0x0c;
const NR_GETPARAM: u32 = 0x46;
const NR_GEM_BUSY: u32 = 0x57;
const NR_GEM_CREATE: u32 = 0x5b;
const NR_GEM_MMAP_OFFSET: u32 = 0x64;
const NR_GEM_EXECBUFFER2: u32 = 0x69;
const NR_GEM_WAIT: u32 = 0x6c;

#[derive(Clone, Copy)]
enum Count {
    Fixed(usize),
    U32At(usize),
    U64At(usize),
}

/// A pointer field: where it is, how many elements of what size it points
/// to, and the pointer fields inside each element. Must match relibc's
/// table (src/header/sys_ioctl/redox/gpu.rs, gpu-render-ioctl.patch).
struct Ptr {
    at: usize,
    count: Count,
    elem: usize,
    nested: &'static [Ptr],
}

const EXEC_OBJECT2: &[Ptr] = &[Ptr { at: 8, count: Count::U32At(4), elem: 32, nested: &[] }];

const LAYOUTS: &[(u32, usize, &[Ptr])] = &[
    (
        NR_VERSION,
        64,
        &[
            Ptr { at: 24, count: Count::U64At(16), elem: 1, nested: &[] },
            Ptr { at: 40, count: Count::U64At(32), elem: 1, nested: &[] },
            Ptr { at: 56, count: Count::U64At(48), elem: 1, nested: &[] },
        ],
    ),
    (NR_GEM_CLOSE, 8, &[]),
    (NR_GET_CAP, 16, &[]),
    (NR_GETPARAM, 16, &[Ptr { at: 8, count: Count::Fixed(1), elem: 4, nested: &[] }]),
    (NR_GEM_BUSY, 8, &[]),
    (NR_GEM_CREATE, 16, &[]),
    (NR_GEM_MMAP_OFFSET, 32, &[]),
    (NR_GEM_EXECBUFFER2, 64, &[Ptr { at: 0, count: Count::U32At(8), elem: 56, nested: EXEC_OBJECT2 }]),
    (NR_GEM_WAIT, 16, &[]),
];

fn rd_u32(p: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(p[at..at + 4].try_into().unwrap())
}
fn rd_u64(p: &[u8], at: usize) -> u64 {
    u64::from_le_bytes(p[at..at + 8].try_into().unwrap())
}
fn wr_u64(p: &mut [u8], at: usize, v: u64) {
    p[at..at + 8].copy_from_slice(&v.to_le_bytes());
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
        };
        let off_us = usize::try_from(off).map_err(|_| Error::new(EINVAL))?;
        let end = ptr.elem.checked_mul(count).and_then(|n| n.checked_add(off_us)).ok_or(Error::new(EINVAL))?;
        if off_us < 8 || end > p.len() {
            return Err(Error::new(EINVAL));
        }
        let addr = p.as_ptr() as u64 + off;
        wr_u64(p, field, addr);
        fx.0.push((field, off));
        for i in 0..count {
            marshal(p, off_us + i * ptr.elem, ptr.nested, fx)?;
        }
    }
    Ok(())
}

struct Client {
    file: DrmFile,
    maps: HashMap<u64, *mut u8>,
}

pub struct RenderScheme {
    clients: HashMap<usize, Client>,
    next: usize,
    /// O_PATH handles (stat, fpath): no i915 file behind them.
    paths: std::collections::HashSet<usize>,
}

const ROOT: usize = 0;

impl RenderScheme {
    pub fn new() -> Self {
        RenderScheme { clients: HashMap::new(), paths: std::collections::HashSet::new(), next: 1 }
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
        let file = DrmFile::open("dri/renderD128").map_err(|e| Error::new((-e).max(1)))?;
        let id = self.next;
        self.next += 1;
        self.clients.insert(id, Client { file, maps: HashMap::new() });
        Ok(OpenResult::ThisScheme { number: id, flags: NewFdFlags::empty() })
    }

    fn call(&mut self, id: usize, payload: &mut [u8], metadata: &[u64], _ctx: &CallerCtx) -> Result<usize> {
        let client = self.clients.get(&id).ok_or(Error::new(EBADF))?;
        let cmd = *metadata.first().ok_or(Error::new(EINVAL))? as u32;
        let nr = cmd & 0xff;
        if (cmd >> 8) & 0xff != u32::from(b'd') {
            return Err(Error::new(ENOTTY));
        }
        let &(_, size, ptrs) = LAYOUTS.iter().find(|l| l.0 == nr).ok_or(Error::new(ENOTTY))?;
        if ((cmd >> 16) & 0x3fff) as usize != size || payload.len() < size {
            return Err(Error::new(EINVAL));
        }
        // Extension chains are not marshalled yet.
        if (nr == NR_GEM_MMAP_OFFSET && rd_u64(payload, 24) != 0) || (nr == NR_GEM_EXECBUFFER2 && rd_u64(payload, 32) != 0) {
            return Err(Error::new(EINVAL));
        }
        let mut fx = Fixups(Vec::new());
        let r = marshal(payload, 0, ptrs, &mut fx).and_then(|()| {
            client
                .file
                .ioctl_raw(cmd, payload.as_mut_ptr().cast())
                .map_err(|e| Error::new((-e).max(1)))
        });
        fx.restore(payload);
        r.map(|()| payload.len())
    }

    fn mmap_prep(&mut self, id: usize, offset: u64, size: usize, _flags: MapFlags, _ctx: &CallerCtx) -> Result<usize> {
        let client = self.clients.get_mut(&id).ok_or(Error::new(EBADF))?;
        if let Some(va) = client.maps.get(&offset) {
            return Ok(*va as usize);
        }
        let va = client.file.mmap(offset, size).map_err(|e| Error::new((-e).max(1)))?;
        client.maps.insert(offset, va);
        Ok(va as usize)
    }

    fn munmap(&mut self, id: usize, offset: u64, _size: usize, _flags: MunmapFlags, _ctx: &CallerCtx) -> Result<()> {
        let client = self.clients.get_mut(&id).ok_or(Error::new(EBADF))?;
        if let Some(va) = client.maps.remove(&offset) {
            client.file.munmap(va);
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
        } else {
            return Err(Error::new(EBADF));
        }
        Ok(())
    }

    // relibc routes an fd's DRM ioctls here when its path is /scheme/gpu.*.
    fn fpath(&mut self, id: usize, buf: &mut [u8], _ctx: &CallerCtx) -> Result<usize> {
        FpathWriter::with(buf, SCHEME, |w| {
            if id != 0 {
                w.push_str("renderD128");
            }
            Ok(())
        })
    }

    fn on_close(&mut self, id: usize) {
        // Dropping the DrmFile closes the i915 file (and its mappings).
        self.clients.remove(&id);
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
        let _ = scheme_utils::Blocking::new(&socket, 16).process_requests_blocking(scheme);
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
