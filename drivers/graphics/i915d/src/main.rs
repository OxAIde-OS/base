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
mod pci;

use std::ffi::c_char;
use std::path::Path;
use std::time::{Duration, Instant};

use driver_graphics::GraphicsScheme;
use event::{user_data, EventQueue};
use pcid_interface::PciFunctionHandle;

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
    let t0 = Instant::now();
    unsafe { ffi::lkpi_init() };
    log::info!("i915d: LinuxKPI up in {:?}", t0.elapsed());
}

fn run_pci(handle: PciFunctionHandle) -> ! {
    let func = handle.config().func;
    log::info!("i915d: {}", func.display());
    let host = pci::PciHost::new(handle);
    let cfg = host.config_header();
    init();
    let addr = func.addr;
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
    serve(&format!("display.i915.{}", func.name()), func.name())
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
    let adapter = adapter::DrmAdapter::new("dri/card0", b"i915", b"Intel Graphics (i915 via LinuxKPI)", unique)
        .unwrap_or_else(|e| panic!("i915d: opening dri/card0: {e}"));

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
    scheme.tick().expect("i915d: scheme");
    for event in event_queue {
        match event.expect("i915d: event queue").user_data {
            Source::Scheme => scheme.tick().expect("i915d: scheme"),
        }
    }
    std::process::exit(0);
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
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
        run_pci(handle)
    });
}
