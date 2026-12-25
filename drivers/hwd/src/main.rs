use std::process;

mod backend;
use self::backend::{AcpiBackend, Backend, DeviceTreeBackend, LegacyBackend};

fn daemon(daemon: daemon::Daemon) -> ! {
    common::setup_logging(
        "misc",
        "hwd",
        "hwd",
        common::output_level(),
        common::file_level(),
    );

    // Prefer DTB if available (matches kernel preference)
    let mut backend: Box<dyn Backend> = match DeviceTreeBackend::new() {
        Ok(ok) => {
            log::info!("using devicetree backend");
            Box::new(ok)
        }
        Err(err) => {
            log::debug!("cannot use devicetree backend: {}", err);
            match AcpiBackend::new() {
                Ok(ok) => {
                    log::info!("using ACPI backend");
                    Box::new(ok)
                }
                Err(err) => {
                    log::debug!("cannot use ACPI backend: {}", err);

                    log::info!("using legacy backend");
                    Box::new(LegacyBackend)
                }
            }
        }
    };

    if let Err(err) = backend.early() {
        log::error!("early drivers failed: {}", err);
    }

    //TODO: launch pcid based on backend information?
    // Must launch after acpid but before probe calls /scheme/acpi/symbols
    #[allow(deprecated, reason = "we can't yet move this to init")]
    daemon::Daemon::spawn(process::Command::new("pcid"));

    daemon.ready();

    //TODO: HWD is meant to locate PCI/XHCI/etc devices in ACPI and DeviceTree definitions and start their drivers
    match backend.probe() {
        Ok(()) => {
            process::exit(0);
        }
        Err(err) => {
            log::error!("failed to probe with error {}", err);
            process::exit(1);
        }
    }
}

fn main() {
    // `hwd --spawn` (init.d, once the root filesystem is mounted): start the
    // drivers of the root filesystem's hwd.d files for devicetree nodes.
    if std::env::args().nth(1).as_deref() == Some("--spawn") {
        common::setup_logging(
            "misc",
            "hwd",
            "hwd-spawn",
            common::output_level(),
            common::file_level(),
        );
        let Ok(dtb) = dt_interface::read_dtb() else {
            // No devicetree (ACPI/BIOS machine): nothing to do.
            process::exit(0);
        };
        if let Err(err) = DeviceTreeBackend::spawn_drivers(&dtb, false) {
            log::error!("hwd --spawn: {}", err);
            process::exit(1);
        }
        process::exit(0);
    }
    daemon::Daemon::new(daemon);
}
