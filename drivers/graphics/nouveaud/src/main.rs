//! nouveaud: Linux's nouveau (nvkm + the DRM layer) on the LinuxKPI backend, for the Tegra194 GV11B GPU.
//!
//! The daemon powers the GPU up, brings the nouveau DRM device up with `drm_dev_register` on the platform
//! parent, and serves the render node `/scheme/gpu.nouveau/renderD128` (also linked as /dev/dri/renderD128)
//! through the shared drm-render relay. There is no display here (the Tegra display driver is a later stage).

use drm_render::layout::Layout;
use drm_render::{DrmFile, RenderDriver};
use syscall::error::{Error, Result, EINVAL};

#[path = "../../nouveau/render/nouveau_layouts.rs"]
mod nouveau_layouts;
// nouveau_layouts.rs says `crate::layout`.
use drm_render::layout;

extern "C" {
    fn nouveaud_init(power_cycle: libc::c_int) -> libc::c_int;
    fn lkpi_dev_list(buf: *mut libc::c_char, len: libc::c_ulong) -> libc::c_long;
}

fn device_nodes() -> Vec<String> {
    let mut buf = vec![0u8; 4096];
    let n = unsafe { lkpi_dev_list(buf.as_mut_ptr().cast(), buf.len() as _) } as usize;
    buf.truncate(n.min(buf.len()));
    buf.split(|&b| b == 0).filter(|s| !s.is_empty()).map(|s| String::from_utf8_lossy(s).into_owned()).collect()
}

/// DRM_NOUVEAU_GEM_INFO (0x84 with DRM_COMMAND_BASE): struct drm_nouveau_gem_info.
#[repr(C)]
#[derive(Default)]
struct GemInfo {
    handle: u32,
    domain: u32,
    size: u64,
    offset: u64,
    map_handle: u64,
    tile_mode: u32,
    tile_flags: u32,
}
const DRM_NOUVEAU_GEM_INFO_NR: u32 = 0x84;

struct Nouveau;

impl RenderDriver for Nouveau {
    const SCHEME: &'static str = "gpu.nouveau";
    const DEV_NODE: &'static str = "dri/renderD128";
    const LOG: &'static str = "nouveaud";
    // GEM_CPU_PREP waits for the GPU; EXEC and VM_BIND with wait syncs can too.
    const BLOCKING_WORKERS: bool = true;

    fn layout(nr: u8, size: usize) -> Option<&'static Layout> {
        nouveau_layouts::layout(nr, size).or_else(|| drm_render::generic::generic_layout(nr, size))
    }

    fn validate(nr: u32, _size: usize, payload: &[u8]) -> Result<()> {
        let u32_at = |at: usize| drm_render::rd_u32(payload, at);
        match nr {
            0x51 if u32_at(0) > nouveau_layouts::MAX_VM_BIND_OPS || u32_at(8) > nouveau_layouts::MAX_SYNCS || u32_at(12) > nouveau_layouts::MAX_SYNCS => {
                Err(Error::new(EINVAL))
            }
            0x52 if u32_at(4) > nouveau_layouts::MAX_EXEC_PUSHES || u32_at(8) > nouveau_layouts::MAX_SYNCS || u32_at(12) > nouveau_layouts::MAX_SYNCS => {
                Err(Error::new(EINVAL))
            }
            _ => Ok(()),
        }
    }

    fn is_device_query(nr: u32) -> bool {
        nouveau_layouts::is_device_query(nr as u8)
    }

    fn dmabuf_mmap_offset(file: &DrmFile, handle: u32) -> std::result::Result<u64, i32> {
        let mut info = GemInfo { handle, ..Default::default() };
        file.ioctl(DRM_NOUVEAU_GEM_INFO_NR, &mut info)?;
        Ok(info.map_handle)
    }

    fn gem_create_size(nr: u32, payload: &[u8]) -> Option<u64> {
        // GEM_NEW { info.handle, domain, size@8, ... }: the size field of the embedded info.
        (nr == 0x80 && payload.len() >= 16).then(|| drm_render::rd_u64(payload, 8))
    }

    fn after_close(client: usize) {
        log::info!("nouveaud: client {client} closed (postclose done)");
    }

    fn blocking(nr: u32, payload: &[u8]) -> bool {
        match nr {
            0x82 => true,                                                // GEM_CPU_PREP
            0x51 | 0x52 => payload.len() >= 12 && drm_render::rd_u32(payload, 8) != 0, // waits on syncs
            _ => false,
        }
    }
}

// ---- the test client (`nouveaud --render-test`), a separate process: the same calls libdrm would make ----
mod client {
    const NODE: &str = "/scheme/gpu.nouveau/renderD128";

    fn ioctl(fd: &libredox::Fd, nr: u32, p: &mut [u8]) -> Result<(), String> {
        let cmd = (3u32 << 30) | ((p.len() as u32) << 16) | (u32::from(b'd') << 8) | nr;
        fd.call_rw(p, syscall::CallFlags::empty(), &[u64::from(cmd)]).map(|_| ()).map_err(|e| format!("ioctl {nr:#x}: {e}"))
    }
    fn put(p: &mut [u8], at: usize, v: u64, n: usize) {
        p[at..at + n].copy_from_slice(&v.to_le_bytes()[..n]);
    }
    fn get(p: &[u8], at: usize, n: usize) -> u64 {
        let mut b = [0u8; 8];
        b[..n].copy_from_slice(&p[at..at + n]);
        u64::from_le_bytes(b)
    }

    fn run() -> Result<(), String> {
        let fd = libredox::Fd::open(NODE, libredox::flag::O_RDWR, 0).map_err(|e| format!("{NODE}: {e}"))?;
        let mut gp = [0u8; 16];
        put(&mut gp, 0, 11, 8); // NOUVEAU_GETPARAM_CHIPSET_ID
        ioctl(&fd, 0x40, &mut gp)?;
        println!("render-test: GETPARAM chipset = {:#x}", get(&gp, 8, 8));
        let mut vi = [0u8; 16];
        put(&mut vi, 0, 0xff_0000_0000, 8);
        put(&mut vi, 8, 0x1000_0000, 8);
        ioctl(&fd, 0x50, &mut vi)?;
        println!("render-test: VM_INIT ok");
        let mut ca = [0u8; 88];
        put(&mut ca, 12, 4, 4); // pushbuf_domains = GART
        ioctl(&fd, 0x42, &mut ca)?;
        let chan = get(&ca, 8, 4) as u32;
        println!("render-test: CHANNEL_ALLOC channel {chan} nr_subchan {}", get(&ca, 84, 4));
        let mut gn = [0u8; 48];
        put(&mut gn, 4, 4 | 8 | 16, 4); // GART | MAPPABLE | COHERENT
        put(&mut gn, 8, 4096, 8);
        put(&mut gn, 44, 4096, 4);
        ioctl(&fd, 0x80, &mut gn)?;
        let (handle, map) = (get(&gn, 0, 4) as u32, get(&gn, 24, 8));
        println!("render-test: GEM_NEW handle {handle} map_handle {map:#x}");
        let mut gi = [0u8; 40];
        put(&mut gi, 0, u64::from(handle), 4);
        ioctl(&fd, 0x84, &mut gi)?;
        println!("render-test: GEM_INFO map_handle {:#x} size {}", get(&gi, 24, 8), get(&gi, 8, 8));
        let va = unsafe { libc::mmap(std::ptr::null_mut(), 4096, libc::PROT_READ | libc::PROT_WRITE, libc::MAP_SHARED, fd.raw() as i32, map as libc::off_t) };
        if va == libc::MAP_FAILED {
            return Err(format!("mmap: {}", std::io::Error::last_os_error()));
        }
        let w = va.cast::<u32>();
        unsafe {
            for i in 0..1024 {
                w.add(i).write_volatile(0xc0de_0000 + i as u32);
            }
        }
        let bad = (0..1024).filter(|&i| unsafe { w.add(i).read_volatile() } != 0xc0de_0000 + i as u32).count();
        println!("render-test: mmap write/read: {bad} of 1024 words wrong");
        let mut cp = [0u8; 8];
        put(&mut cp, 0, u64::from(handle), 4);
        put(&mut cp, 4, 4, 4); // CPU_PREP_WRITE (blocking worker path)
        ioctl(&fd, 0x82, &mut cp)?;
        let mut cf = [0u8; 4];
        put(&mut cf, 0, u64::from(handle), 4);
        ioctl(&fd, 0x83, &mut cf)?;
        println!("render-test: GEM_CPU_PREP / CPU_FINI ok");
        unsafe { libc::munmap(va, 4096) };
        let mut gc = [0u8; 8];
        put(&mut gc, 0, u64::from(handle), 4);
        ioctl(&fd, 0x09, &mut gc)?;
        let mut cfr = [0u8; 4];
        put(&mut cfr, 0, u64::from(chan), 4);
        ioctl(&fd, 0x43, &mut cfr)?;
        println!("render-test: GEM_CLOSE / CHANNEL_FREE ok");
        if args_has("--leave-open") {
            println!("render-test: leaving the file open with live state; killing myself");
            let mut gn2 = gn;
            put(&mut gn2, 0, 0, 4);
            ioctl(&fd, 0x80, &mut gn2)?; // one more live BO and the channel is gone: close() must clean the rest
            unsafe { libc::raise(libc::SIGKILL) };
        }
        println!("render-test: PASS");
        Ok(())
    }

    fn args_has(a: &str) -> bool {
        std::env::args().any(|x| x == a)
    }

    pub fn main() -> ! {
        match run() {
            Ok(()) => std::process::exit(0),
            Err(e) => {
                println!("render-test: FAIL: {e}");
                std::process::exit(1)
            }
        }
    }
}

fn sock_test() -> ! {
    let cap = libredox::Fd::open("/scheme/namespace/scheme-creation-cap", libredox::flag::O_CLOEXEC, 0);
    println!("sock-test: open cap = {:?}", cap.as_ref().map(|c| c.raw()));
    let cap = cap.unwrap();
    let fd = libredox::call::dup(cap.raw(), b"create-scheme");
    println!("sock-test: dup = {fd:?}");
    let fd = fd.unwrap();
    println!("sock-test: F_SETFD = {:?}", libredox::call::fcntl(fd, libredox::flag::F_SETFD as usize, libredox::flag::O_CLOEXEC as usize));
    let flags = libredox::flag::O_FSYNC | 0x0020_0000;
    println!("sock-test: F_SETFL({flags:#x}) = {:?}", libredox::call::fcntl(fd, syscall::F_SETFL, flags as usize));
    std::process::exit(0)
}

fn main() {
    if std::env::args().any(|a| a == "--sock-test") {
        sock_test();
    }
    if std::env::args().any(|a| a == "--render-test") {
        client::main();
    }
    common::setup_logging("graphics", "gpu", "nouveaud", common::output_level(), common::file_level());
    let power_cycle = !std::env::args().any(|a| a == "--nopg");
    let r = unsafe { nouveaud_init(power_cycle as libc::c_int) };
    if r != 0 {
        log::error!("nouveaud: GPU bring-up failed ({r}); nothing to serve");
        std::process::exit(1);
    }
    log::info!("nouveaud: device nodes: {:?}", device_nodes());
    drm_render::spawn::<Nouveau>();
    loop {
        std::thread::sleep(std::time::Duration::from_secs(3600));
    }
}
