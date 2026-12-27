//! The i915 render node: scheme `gpu.i915`, path `renderD128`. The relay
//! itself is the shared `drm-render` crate (OxAIde-OS/base#26); this file is
//! i915's part (whitelist/layout table, validation, mmap offset) and the
//! `--render-test` / `--hang-test` / `--relay-test` clients.

use drm_render::{layout::Layout, DrmFile, RenderDriver};
use redox_scheme::scheme::SchemeSync;
use redox_scheme::{CallerCtx, OpenResult, Socket};
use syscall::error::{Error, Result, EINVAL};
use syscall::flag::MapFlags;
use syscall::schemev2::NewFdFlags;

pub use drm_render::DMABUF_DRIVER_FD;

pub const SCHEME: &str = "gpu.i915";

const NR_GEM_CREATE: u32 = 0x5b;
const NR_GEM_MMAP_OFFSET: u32 = 0x64;
const NR_GEM_EXECBUFFER2: u32 = 0x69;
const NR_GEM_WAIT: u32 = 0x6c;

const I915_GEM_MMAP_OFFSET: u32 = 0xc020_6464;
const I915_MMAP_OFFSET_WB: u64 = 2;

use crate::gpu_layouts;

fn rd_u32(p: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(p[at..at + 4].try_into().unwrap())
}
fn rd_u64(p: &[u8], at: usize) -> u64 {
    u64::from_le_bytes(p[at..at + 8].try_into().unwrap())
}

struct I915;

impl RenderDriver for I915 {
    const SCHEME: &'static str = SCHEME;
    const DEV_NODE: &'static str = "dri/renderD128";
    const LOG: &'static str = "i915d";

    fn layout(nr: u8, size: usize) -> Option<&'static Layout> {
        gpu_layouts::layout(nr, size)
    }

    fn validate(nr: u32, size: usize, payload: &[u8]) -> Result<()> {
        if gpu_layouts::MUST_BE_ZERO.iter().any(|&(n, sz, at)| n as u32 == nr && sz == size && rd_u64(payload, at) != 0) {
            return Err(Error::new(EINVAL));
        }
        if nr == NR_GEM_EXECBUFFER2 && rd_u64(payload, 40) & gpu_layouts::EXECBUF_UNSUPPORTED_FLAGS != 0 {
            return Err(Error::new(EINVAL));
        }
        Ok(())
    }

    fn is_device_query(nr: u32) -> bool {
        matches!(nr, 0x00 | 0x0c | 0x46)
    }

    fn dmabuf_mmap_offset(file: &DrmFile, handle: u32) -> std::result::Result<u64, i32> {
        let mut mo = [0u8; 32];
        mo[..4].copy_from_slice(&handle.to_ne_bytes());
        mo[16..24].copy_from_slice(&I915_MMAP_OFFSET_WB.to_ne_bytes());
        file.ioctl_raw(I915_GEM_MMAP_OFFSET, mo.as_mut_ptr().cast())?;
        Ok(u64::from_ne_bytes(mo[8..16].try_into().unwrap()))
    }

    fn gem_create_size(nr: u32, payload: &[u8]) -> Option<u64> {
        (nr == NR_GEM_CREATE).then(|| rd_u64(payload, 0))
    }
}

/// Serve the render node on its own thread.
pub fn spawn() {
    drm_render::spawn::<I915>();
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
