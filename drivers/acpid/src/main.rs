#![feature(once_cell_try)]

use std::convert::TryFrom;
use std::ops::ControlFlow;
use std::sync::Arc;

use ::acpi::aml::op_region::{RegionHandler, RegionSpace};
use event::{EventFlags, RawEventQueue};
use redox_scheme::Socket;
use redox_scheme::scheme::register_sync_scheme;
use scheme_utils::Blocking;

mod acpi;
mod aml_physmem;
#[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
mod ec;

mod scheme;
#[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
mod sci;

use libredox::Fd;
use syscall::flag::{AcpiVerb, CallFlags};

fn daemon(daemon: daemon::Daemon) -> ! {
    common::setup_logging(
        "misc",
        "acpi",
        "acpid",
        common::output_level(),
        common::file_level(),
    );

    log::info!("acpid start");

    let kernel_acpi_handle = Fd::open("/scheme/kernel.acpi", libredox::flag::O_CLOEXEC, 0)
        .expect("acpid: failed to open kernel ACPI handle");

    let rxsdt_raw_data: Arc<[u8]> = {
        let len = kernel_acpi_handle
            .call_ro(&mut [], CallFlags::READ, &[AcpiVerb::ReadRxsdt as u64])
            .expect("acpid: failed to get rxsdt length");
        let mut buf = vec![0_u8; len];
        kernel_acpi_handle
            .call_ro(&mut buf, CallFlags::READ, &[AcpiVerb::ReadRxsdt as u64])
            .expect("acpid: failed to read rxsdt");
        buf.into()
    };

    if rxsdt_raw_data.is_empty() {
        log::info!("System doesn't use ACPI");
        daemon.ready();
        std::process::exit(0);
    }

    let sdt = self::acpi::Sdt::new(rxsdt_raw_data).expect("acpid: failed to parse [RX]SDT");

    let mut thirty_two_bit;
    let mut sixty_four_bit;

    let physaddrs_iter = match &sdt.signature {
        b"RSDT" => {
            thirty_two_bit = sdt
                .data()
                .chunks(size_of::<u32>())
                // TODO: With const generics, the compiler has some way of doing this for static sizes.
                .map(|chunk| <[u8; size_of::<u32>()]>::try_from(chunk).unwrap())
                .map(|chunk| u32::from_le_bytes(chunk))
                .map(u64::from);

            &mut thirty_two_bit as &mut dyn Iterator<Item = u64>
        }
        b"XSDT" => {
            sixty_four_bit = sdt
                .data()
                .chunks(size_of::<u64>())
                .map(|chunk| <[u8; size_of::<u64>()]>::try_from(chunk).unwrap())
                .map(|chunk| u64::from_le_bytes(chunk));

            &mut sixty_four_bit as &mut dyn Iterator<Item = u64>
        }
        _ => panic!("acpid: expected [RX]SDT from kernel to be either of those"),
    };

    let region_handlers: Vec<(RegionSpace, Box<dyn RegionHandler + 'static>)> = vec![
        #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
        (RegionSpace::EmbeddedControl, Box::new(ec::Ec::new())),
    ];
    let acpi_context = self::acpi::AcpiContext::init(physaddrs_iter, region_handlers);

    // TODO: I/O permission bitmap?
    #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
    common::acquire_port_io_rights().expect("acpid: failed to set I/O privilege level to Ring 3");
    #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
    ec_probe(&acpi_context, "before ACPI enable");
    #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
    acpi_context.enable_acpi_mode();
    #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
    ec_probe(&acpi_context, "after ACPI enable");
    // Wake the EC the way Linux's first EC transaction does (see Ec::wake).
    #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
    if { use common::io::{Io, Pio}; Pio::<u8>::new(0x66).read() } != 0xFF {
        let acked = ec::Ec::new().wake();
        log::info!("EC burst handshake: {}", if acked { "acked" } else { "no ack" });
        ec_probe(&acpi_context, "after EC burst handshake");
    }

    let shutdown_pipe = kernel_acpi_handle
        .openat("kstop", libredox::flag::O_CLOEXEC, 0)
        .expect("acpid: failed to open kstop handle");

    let mut event_queue = RawEventQueue::new().expect("acpid: failed to create event queue");
    let socket = Socket::nonblock().expect("acpid: failed to create disk scheme");

    let mut scheme = self::scheme::AcpiScheme::new(&acpi_context, &socket);
    let mut handler = Blocking::new(&socket, 16);

    event_queue
        .subscribe(shutdown_pipe.raw() as usize, 0, EventFlags::READ)
        .expect("acpid: failed to register shutdown pipe for event queue");
    event_queue
        .subscribe(socket.inner().raw(), 1, EventFlags::READ)
        .expect("acpid: failed to register scheme socket for event queue");

    register_sync_scheme(&socket, "acpi", &mut scheme)
        .expect("acpid: failed to register acpi scheme to namespace");

    // EC events (lid, battery, AC) are polled: no SCI/GPE handling yet.
    // Opened before entering the null namespace.
    #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
    let mut ec_tick = std::fs::File::options()
        .read(true)
        .write(true)
        .open(format!("/scheme/time/{}", syscall::CLOCK_MONOTONIC))
        .ok();
    #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
    if let Some(t) = ec_tick.as_mut() {
        use std::os::fd::AsRawFd;
        event_queue
            .subscribe(t.as_raw_fd() as usize, 2, EventFlags::READ)
            .expect("acpid: failed to register EC poll timer");
        arm_ec_tick(t);
    }

    // SCI (A4): power button and the EC GPE on the interrupt instead of
    // only the poll. The 200 ms poll stays as a safety net. The IRQ is opened
    // now (before the null namespace) but enabled from the EC tick once the
    // AML namespace was initialized with PCI access (pcid's register_pci):
    // evaluating EC0._GPE here would initialize it without PCI access.
    #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
    let mut sci = match (
        self::sci::Sci::new(&acpi_context, None),
        acpi_context.fadt().map(|f| f.sci_interrupt),
    ) {
        (Some(sci), Some(irq)) => match std::fs::File::options()
            .read(true)
            .write(true)
            .open(format!("/scheme/irq/{irq}"))
        {
            Ok(file) => {
                use std::os::fd::AsRawFd;
                event_queue
                    .subscribe(file.as_raw_fd() as usize, 3, EventFlags::READ)
                    .expect("acpid: failed to register SCI");
                Some((sci, file))
            }
            Err(e) => {
                log::warn!("SCI: cannot open IRQ {irq}: {e}");
                None
            }
        },
        _ => None,
    };
    #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
    let mut sci_enabled = false;
    // No EC/SCI outside x86: the event loop's fd checks see nothing.
    #[cfg(not(any(target_arch = "x86", target_arch = "x86_64")))]
    let (sci, ec_tick): (Option<()>, Option<std::fs::File>) = (None, None);

    // The Surface Pro 3's volume and Windows buttons arrive as EC
    // notifications here; they go to inputd as key events, so open the
    // producer before entering the null namespace.
    side_buttons_init();

    libredox::call::setrens(0, 0).expect("acpid: failed to enter null namespace");

    daemon.ready();
    log::info!("acpid ready");

    let mut mounted = true;
    while mounted {
        let Some(event) = event_queue
            .next()
            .transpose()
            .expect("acpid: failed to read event file")
        else {
            break;
        };

        if event.fd == socket.inner().raw() {
            loop {
                match handler
                    .process_requests_nonblocking(&mut scheme)
                    .expect("acpid: failed to process requests")
                {
                    ControlFlow::Continue(()) => {}
                    ControlFlow::Break(()) => break,
                }
            }
        } else if event.fd == shutdown_pipe.raw() {
            if shutdown_pipe
                .call_ro(
                    &mut [],
                    CallFlags::empty(),
                    &[AcpiVerb::CheckShutdown as u64],
                )
                .expect("acpid: failed to get shutdown status")
                == 0
            {
                continue;
            }
            log::info!("Received shutdown request from kernel.");
            mounted = false;
        } else if sci_fd(&sci) == Some(event.fd) {
            #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
            if let Some((sci, file)) = sci.as_mut() {
                use std::io::{Read, Write};
                let mut count = [0u8; 8];
                let pending = matches!(file.read(&mut count), Ok(8));
                let ev = sci.handle(&acpi_context);
                if ev.power_button {
                    log::info!("SCI: power button pressed");
                }
                if ev.ec {
                    poll_ec_events(&acpi_context);
                }
                if pending {
                    // Unmasks the level-triggered SCI.
                    let _ = file.write(&count);
                }
            }
        } else if ec_tick_fd(&ec_tick) == Some(event.fd) {
            #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
            if let Some(t) = ec_tick.as_mut() {
                use std::io::Read;
                let mut buf = [0u8; core::mem::size_of::<syscall::TimeSpec>()];
                let _ = t.read(&mut buf);
                poll_ec_events(&acpi_context);
                arm_ec_tick(t);
            }
            #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
            if !sci_enabled && acpi_context.aml_ready() {
                sci_enabled = true;
                if let Some((sci, _)) = sci.as_mut() {
                    use std::str::FromStr;
                    sci.ec_gpe = ::acpi::aml::namespace::AmlName::from_str("\\_SB.PCI0.SBRG.EC0._GPE")
                        .ok()
                        .and_then(|n| acpi_context.aml_eval(n, Vec::new()).ok())
                        .and_then(|v| match v {
                            amlserde::AmlSerdeValue::Integer(g) => u8::try_from(g).ok(),
                            _ => None,
                        });
                    sci.enable();
                    ec_probe(&acpi_context, "after namespace init");
                }
            }
        } else {
            log::debug!("Received request to unknown fd: {}", event.fd);
            continue;
        }
    }

    drop(shutdown_pipe);
    drop(event_queue);

    acpi_context.set_global_s_state(5);

    unreachable!("System should have shut down before this is entered");
}

#[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
fn sci_fd(s: &Option<(self::sci::Sci, std::fs::File)>) -> Option<usize> {
    use std::os::fd::AsRawFd;
    s.as_ref().map(|(_, f)| f.as_raw_fd() as usize)
}
#[cfg(not(any(target_arch = "x86", target_arch = "x86_64")))]
fn sci_fd(_s: &Option<()>) -> Option<usize> {
    None
}

#[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
fn ec_tick_fd(t: &Option<std::fs::File>) -> Option<usize> {
    use std::os::fd::AsRawFd;
    t.as_ref().map(|f| f.as_raw_fd() as usize)
}
#[cfg(not(any(target_arch = "x86", target_arch = "x86_64")))]
fn ec_tick_fd(_t: &Option<std::fs::File>) -> Option<usize> {
    None
}

/// Re-arm the EC poll timer 200 ms from now.
#[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
fn arm_ec_tick(t: &mut std::fs::File) {
    use std::io::{Read, Write};
    let mut now = syscall::TimeSpec::default();
    let buf = unsafe {
        core::slice::from_raw_parts_mut(
            &mut now as *mut _ as *mut u8,
            core::mem::size_of::<syscall::TimeSpec>(),
        )
    };
    if t.read(buf).is_ok() {
        now.tv_nsec += 200_000_000;
        if now.tv_nsec >= 1_000_000_000 {
            now.tv_nsec -= 1_000_000_000;
            now.tv_sec += 1;
        }
        let out = unsafe {
            core::slice::from_raw_parts(
                &now as *const _ as *const u8,
                core::mem::size_of::<syscall::TimeSpec>(),
            )
        };
        let _ = t.write(out);
    }
}

/// SP3 EC diagnostic: EC byte 0x04 (0x71 under Linux, 0x19 under Redox),
/// and whether an EC read latches the EC GPE (0x38) status bit, as it does
/// on every transaction step under Linux.
#[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
fn ec_probe(ctx: &self::acpi::AcpiContext, tag: &str) {
    use common::io::{Io, Pio};
    let Some(fadt) = ctx.fadt() else { return };
    let gpe0 = fadt.gpe0_block as u16;
    if gpe0 == 0 || fadt.gpe0_ength < 16 {
        return;
    }
    let mut sts = Pio::<u8>::new(gpe0 + 7);
    let ec = ec::Ec::new();
    let sc0 = Pio::<u8>::new(0x66).read();
    let before = sts.read();
    sts.write(1); // clear GPE 0x38 status (RW1C)
    let cleared = sts.read();
    let b4 = ec.read(4);
    let after = sts.read();
    let b9 = ec.read(9);
    let after2 = sts.read();
    log::info!(
        "EC probe ({tag}): EC_SC {sc0:#04x}, byte 0x04 {b4:02x?}, 0x09 {b9:02x?}; GPE0 byte 7 {before:#04x} -> cleared {cleared:#04x} -> after RD_EC {after:#04x}, {after2:#04x}"
    );
}

/// Run the EC's _Qxx handlers for pending EC events (SCI_EVT), as an OSPM
/// does on the EC's GPE. On the SP3 _Q36/_Q37 update the lid state LIDS.
#[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
fn poll_ec_events(ctx: &self::acpi::AcpiContext) {
    use std::str::FromStr;
    use std::sync::atomic::{AtomicU32, Ordering};
    static EVENTS: AtomicU32 = AtomicU32::new(0);
    let mut ec = ec::Ec::new();
    for _ in 0..8 {
        if !ec.sci_event_pending() {
            return;
        }
        let q = ec.queue_query();
        let n = EVENTS.fetch_add(1, Ordering::Relaxed) + 1;
        if q == 0 {
            // SCI_EVT was set but the EC had nothing queued.
            if n <= 8 {
                log::info!("EC event #{n}: empty query");
            }
            return;
        }
        let path = format!("\\_SB.PCI0.SBRG.EC0._Q{q:02X}");
        // Every query and failure is logged: a silent failure here looked
        // like "the EC never raises lid events" on the Surface Pro 3.
        match ::acpi::aml::namespace::AmlName::from_str(&path) {
            Ok(name) => match ctx.aml_eval(name, Vec::new()) {
                Ok(_) => {
                    log::info!("EC event #{n} {q:#04x}: ran {path}");
                    for (dev, value) in ::acpi::aml::take_notifications() {
                        log::info!("EC event #{n}: Notify({dev}, {value:#x})");
                        power_button(&dev.to_string(), value);
                        side_button(&dev.to_string(), value);
                    }
                }
                Err(err) => log::warn!("EC event #{n} {q:#04x}: {path} failed: {err:?}"),
            },
            Err(_) => log::warn!("EC event #{n} {q:#04x}: bad method name {path}"),
        }
    }
}

/// When acpid started (button events from before then are stale).
fn acpid_started() -> std::time::Instant {
    static T: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    *T.get_or_init(std::time::Instant::now)
}

static SIDE_BUTTONS: std::sync::Mutex<Option<inputd::ProducerHandle>> = std::sync::Mutex::new(None);

fn side_buttons_init() {
    match inputd::ProducerHandle::new() {
        Ok(p) => *SIDE_BUTTONS.lock().unwrap() = Some(p),
        Err(e) => log::warn!("side buttons: no inputd producer: {e}"),
    }
}

/// The Surface Pro 3's side buttons (Microsoft MSHW0028 behind the EC):
/// Notify(VGBI) with 0xC0/0xC1 volume up press/release, 0xC2/0xC3 volume
/// down, 0xC4/0xC5 the Windows button. They become the same media and
/// Super key events a USB keyboard sends; Orbital turns the volume keys into
/// /scheme/audio/volume changes.
fn side_button(dev: &str, value: u64) {
    if !dev.ends_with("VGBI") {
        return;
    }
    let (scancode, pressed) = match value {
        0xC0 => (orbclient::K_VOLUME_UP, true),
        0xC1 => (orbclient::K_VOLUME_UP, false),
        0xC2 => (orbclient::K_VOLUME_DOWN, true),
        0xC3 => (orbclient::K_VOLUME_DOWN, false),
        0xC4 => (orbclient::K_LEFT_SUPER, true),
        0xC5 => (orbclient::K_LEFT_SUPER, false),
        _ => return,
    };
    if let Some(p) = SIDE_BUTTONS.lock().unwrap().as_mut() {
        let ev = orbclient::KeyEvent { character: '\0', scancode, pressed };
        if let Err(e) = p.write_event(ev.to_event()) {
            log::warn!("side buttons: {e}");
        }
    }
}

/// The Surface Pro 3's power button: the EC's _Q60/_Q61 notify VGBI with
/// 0xC6 (press) and 0xC7 (release). A full press and release shuts the
/// system down (there is no sleep state to offer: the firmware has no S3,
/// only modern standby). The press that powered the machine on is still
/// queued in the EC at boot, so presses in the first 10 s are ignored and
/// a release alone does nothing.
fn power_button(dev: &str, value: u64) {
    use std::sync::atomic::{AtomicBool, Ordering};
    static PRESSED: AtomicBool = AtomicBool::new(false);
    if !dev.ends_with("VGBI") {
        return;
    }
    match value {
        0xC6 => {
            let armed = acpid_started().elapsed() > std::time::Duration::from_secs(10);
            PRESSED.store(armed, Ordering::SeqCst);
            if !armed {
                log::info!("power button: press ignored (just booted)");
            }
        }
        0xC7 if PRESSED.swap(false, Ordering::SeqCst) => {
            log::warn!("power button: shutting down");
            if let Err(err) = std::process::Command::new("/usr/bin/shutdown").spawn() {
                log::error!("power button: cannot run /usr/bin/shutdown: {err}");
            }
        }
        _ => {}
    }
}

fn main() {
    common::init();
    acpid_started();
    daemon::Daemon::new(daemon);
}
