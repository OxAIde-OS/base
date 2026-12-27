//! i915d: Linux's i915 and DRM, as ported to FreeBSD by drm-kmod, running
//! on the LinuxKPI backend in drivers/graphics/lkpi.
//!
//!   i915d                 spawned by pcid-spawner for an Intel GPU
//!   i915d --pci <path>    take the function at <path> (e.g.
//!                         /scheme/pci/0000--00--02.0) by hand
//!   i915d --fake          no hardware: the backend's fake KMS GPU
//!
//! Once the driver has a DRM device, the daemon serves it as a Redox
//! display scheme (display.i915.*) through driver-graphics (adapter.rs).

mod adapter;
mod drm;
mod ffi;
mod gpu_layouts;
mod gputest;
mod lid;
mod pci;
mod render;

use std::ffi::c_char;
use std::path::Path;
use std::time::{Duration, Instant};

use driver_graphics::GraphicsScheme;
use event::{user_data, EventQueue};
use pcid_interface::PciFunctionHandle;

const DISABLE_FILE: &str = "/etc/i915d.disable";

fn device_nodes() -> Vec<String> {
    let mut buf = vec![0u8; 16384];
    let n = unsafe { ffi::lkpi_dev_list(buf.as_mut_ptr().cast::<c_char>(), buf.len() as _) } as usize;
    buf.truncate(n.min(buf.len()));
    buf.split(|&b| b == 0)
        .filter(|s| !s.is_empty())
        .map(|s| String::from_utf8_lossy(s).into_owned())
        .filter(|s| !s.starts_with("drm/"))
        .collect()
}

fn init() {
    // i915 touches legacy VGA ports (0x3c2/0x3c4/0x3cc: VGA disable, I/O
    // and memory decode reset). Before the backend starts its threads.
    if let Err(err) = common::acquire_port_io_rights() {
        log::error!("i915d: no I/O port rights ({err}); VGA register access will fault");
    }
    let t0 = Instant::now();
    unsafe { ffi::lkpi_init() };
    log::info!("i915d: LinuxKPI up in {:?}", t0.elapsed());
}

/// Give the backend a function i915 looks at but doesn't drive: the host
/// bridge (00.0: MCHBAR, GMCH) and the PCH's LPC bridge (1f.0: PCH type).
/// Config space only; nothing attaches to them.
fn add_peer(segment: u16, bus: u8, device: u8, function: u8) {
    let path = format!("/scheme/pci/{segment:04x}--{bus:02x}--{device:02x}.{function}");
    let handle = match PciFunctionHandle::connect_by_path(Path::new(&path)) {
        Ok(h) => h,
        Err(err) => {
            log::warn!("i915d: {path}: {err}; i915 will run without it");
            return;
        }
    };
    let host = pci::PciHost::new(handle);
    let cfg = host.config_header();
    log::info!(
        "i915d: peer {path}: {:04x}:{:04x} class {:02x}{:02x}",
        u16::from_le_bytes([cfg[0], cfg[1]]),
        u16::from_le_bytes([cfg[2], cfg[3]]),
        cfg[11],
        cfg[10]
    );
    unsafe {
        ffi::lkpi_pci_add_function(cfg.as_ptr(), u32::from(segment), bus, device, function, host.as_host())
    };
}

fn run_pci(handle: PciFunctionHandle) -> ! {
    let func = handle.config().func;
    log::info!("i915d: {}", func.display());
    let host = pci::PciHost::new(handle);
    // The host lives for the whole process (leaked), as the guard requires.
    pci::install_crash_guard(unsafe { &*(host as *const pci::PciHost) });
    let cfg = host.config_header();
    init();
    let addr = func.addr;
    if addr.bus() == 0 {
        add_peer(addr.segment(), 0, 0x00, 0);
        add_peer(addr.segment(), 0, 0x1f, 0);
    }
    let t0 = Instant::now();
    unsafe {
        ffi::lkpi_pci_add_function(
            cfg.as_ptr(),
            u32::from(addr.segment()),
            addr.bus(),
            addr.device(),
            addr.function(),
            host.as_host(),
        )
    };
    log::info!("i915d: attach took {:?}; device nodes: {:?}", t0.elapsed(), device_nodes());
    if std::env::args().any(|a| a == "--gpu-test") || std::env::var_os("I915D_GPU_TEST").is_some() {
        // Gen4-7 (Sandy Bridge, Ivy Bridge, Haswell: 0x01xx, 0x04xx, 0x0Axx,
        // 0x0Cxx, 0x0Dxx, Valleyview 0x0Fxx) use the older MI_STORE_DWORD layout.
        let dev = u16::from_le_bytes([cfg[2], cfg[3]]);
        let gen8_plus = !matches!(dev >> 8, 0x01 | 0x04 | 0x0A | 0x0C | 0x0D | 0x0F);
        gputest::run(gen8_plus);
    }
    render::spawn();
    // The PID keeps the name unique: a scheme stays registered after its
    // daemon dies while clients still hold handles to it, and a restarted
    // i915d could not register the same name ("File exists").
    serve(&format!("display.i915.{}.{}", func.name(), std::process::id()), func.name())
}

fn run_fake() -> ! {
    init();
    let r = unsafe { ffi::lkpi_fake_gpu_attach() };
    log::info!("i915d: fake GPU attach: {r}; device nodes: {:?}", device_nodes());
    serve("display.i915.fake", "fake".to_string())
}

/// The display scheme over dri/card0, until the process ends.
fn serve(scheme_name: &str, unique: String) -> ! {
    if !device_nodes().iter().any(|n| n == "dri/card0") {
        log::error!("i915d: no DRM device (dri/card0); nothing to serve");
        loop {
            std::thread::sleep(Duration::from_secs(3600));
        }
    }
    let adapter = match adapter::DrmAdapter::new("dri/card0", b"i915", b"Intel Graphics (i915 via LinuxKPI)", unique) {
        Ok(a) => a,
        Err(e) => {
            // A node can outlive a failed attach; the driver is gone.
            log::error!("i915d: opening dri/card0: {e}; nothing to serve");
            loop {
                std::thread::sleep(Duration::from_secs(3600));
            }
        }
    };

    user_data! {
        enum Source {
            Scheme,
        }
    }
    // Before GraphicsScheme::new (see ihdgd: initnsmgr blocks on the new scheme).
    let event_queue: EventQueue<Source> = EventQueue::new().expect("i915d: event queue");
    let mut scheme = GraphicsScheme::new(adapter, scheme_name.to_string(), false);
    event_queue
        .subscribe(scheme.event_handle().raw(), Source::Scheme, event::EventFlags::READ)
        .expect("i915d: subscribing to the scheme");
    log::info!("i915d: serving {scheme_name}");
    lid::spawn_watcher();
    scheme.tick().expect("i915d: scheme");
    let mut eintr_streak: u64 = 0;
    loop {
        let event = match event_queue.next_event() {
            Ok(e) => {
                eintr_streak = 0;
                e
            }
            // A signal (e.g. a child or timer) interrupted the wait.
            Err(e) if e.errno() == syscall::EINTR => {
                eintr_streak += 1;
                if eintr_streak == 1000 || eintr_streak % 100_000 == 0 {
                    log::warn!("i915d: display event queue returned EINTR {eintr_streak} times in a row (tight loop); backing off");
                }
                if eintr_streak > 100 {
                    std::thread::sleep(Duration::from_millis(2));
                }
                continue;
            }
            Err(e) => panic!("i915d: event queue: {e}"),
        };
        match event.user_data {
            Source::Scheme => scheme.tick().expect("i915d: scheme"),
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.iter().any(|a| a == "--hang-test") {
        render::hang_test(!args.iter().any(|a| a == "--gen7"));
    }
    if args.iter().any(|a| a == "--relay-test") {
        render::relay_test();
    }
    if args.iter().any(|a| a == "--relay-child") {
        render::relay_child();
    }
    if args.iter().any(|a| a == "--render-test") {
        render::client_test(!args.iter().any(|a| a == "--gen7"));
    }
    if args.iter().any(|a| a == "--fake" || a == "--pci") {
        common::setup_logging("graphics", "pci", "i915d", common::output_level(), common::file_level());
    }
    if args.iter().any(|a| a == "--fake") {
        run_fake();
    }
    if let Some(i) = args.iter().position(|a| a == "--pci") {
        let path = args.get(i + 1).expect("i915d: --pci needs a /scheme/pci/<function> path");
        let mut handle = PciFunctionHandle::connect_by_path(Path::new(path))
            .unwrap_or_else(|err| panic!("i915d: opening {path}: {err}"));
        handle.enable_device();
        run_pci(handle);
    }
    pcid_interface::pci_daemon(|daemon, handle| {
        let name = format!("{}_i915", handle.config().func.name());
        common::setup_logging("graphics", "pci", &name, common::output_level(), common::file_level());
        daemon.ready();
        // Off switch: leave the GPU alone (vesad keeps the display).
        if Path::new(DISABLE_FILE).exists() {
            log::info!("i915d: {DISABLE_FILE} exists; not starting");
            std::process::exit(0);
        }
        run_pci(handle)
    });
}
