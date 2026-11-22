use std::io::{Read, Write};
use std::os::unix::io::AsRawFd;
use std::process;

use common::MemoryType;
use event::{user_data, EventQueue};
use pcid_interface::irq_helpers::pci_allocate_interrupt_vector;
use pcid_interface::PciFunctionHandle;
use redox_scheme::scheme::register_sync_scheme;
use redox_scheme::Socket;
use scheme_utils::ReadinessBased;

pub mod hda;

/*
VEND:PROD
Virtualbox   8086:2668
QEMU ICH9    8086:293E
82801H ICH8  8086:284B
*/

fn main() {
    pcid_interface::pci_daemon(daemon);
}

fn daemon(daemon: daemon::Daemon, mut pcid_handle: PciFunctionHandle) -> ! {
    let pci_config = pcid_handle.config();

    let mut name = pci_config.func.name();
    name.push_str("_ihda");

    common::setup_logging(
        "audio",
        "pci",
        &name,
        common::output_level(),
        common::file_level(),
    );

    log::info!("IHDA {}", pci_config.func.display());

    let address = unsafe { pcid_handle.map_bar(0, MemoryType::Uncacheable) }
        .ptr
        .as_ptr()
        .expose_provenance();

    // Intel PCH HD Audio (datasheet): the sample buffers are write-back
    // cached DMA memory, so the controller must snoop CPU caches. Clear
    // DEVC.NSNPEN (config 0x78, bit 11), and TCSEL (config 0x44, bits 0-2)
    // to traffic class 0. With no-snoop DMA the SP3 played stale samples:
    // a 440 Hz test tone came out buzzy.
    if pci_config.func.full_device_id.vendor_id == 0x8086 {
        unsafe {
            let devc = pcid_handle.read_config(0x78);
            if devc & (1 << 11) != 0 {
                pcid_handle.write_config(0x78, devc & !(1 << 11));
            }
            let tcsel = pcid_handle.read_config(0x44);
            pcid_handle.write_config(0x44, tcsel & !0x7);
            log::info!(
                "Intel HDA: DEVC {:#010x} -> {:#010x} (snoop on), TCSEL {:#x} -> TC0",
                devc,
                pcid_handle.read_config(0x78),
                tcsel & 0xff
            );
        }
    }

    let irq_file = pci_allocate_interrupt_vector(&mut pcid_handle, "ihdad");

    // Report readiness before touching the codec: pcid-spawner waits for
    // each driver, so a codec that hangs initialization (seen on the Surface
    // Pro 3's ALC288) used to block the whole boot. Audio is optional;
    // audiod copes with audiohw appearing late or not at all.
    daemon.ready();

    {
        let vend_prod: u32 = (u32::from(pci_config.func.full_device_id.vendor_id) << 16)
            | u32::from(pci_config.func.full_device_id.device_id);

        user_data! {
            enum Source {
                Irq,
                Scheme,
            }
        }

        let event_queue =
            EventQueue::<Source>::new().expect("ihdad: Could not create event queue.");
        let socket = Socket::nonblock().expect("ihdad: failed to create socket");
        let mut device = match unsafe { hda::IntelHDA::new(address, vend_prod) } {
            Ok(ok) => ok,
            Err(err) => {
                log::error!("failed to initialize HDA: {}", err);
                process::exit(1);
            }
        };
        let mut readiness_based = ReadinessBased::new(Box::new(socket), 16);

        if let Err(err) = register_sync_scheme(readiness_based.socket(), "audiohw", &mut device) {
            // Another controller already owns audiohw. The output stream is
            // already running; exiting without stopping it leaves the DMA
            // engine playing freed memory (heard as loud static on the SP3).
            log::error!("failed to register audiohw scheme: {}; stopping controller", err);
            device.shutdown();
            process::exit(1);
        }
        log::info!("audiohw registered");

        event_queue
            .subscribe(
                readiness_based.socket().inner().raw(),
                Source::Scheme,
                event::EventFlags::READ,
            )
            .unwrap();
        event_queue
            .subscribe(
                irq_file.irq_handle().as_raw_fd() as usize,
                Source::Irq,
                event::EventFlags::READ,
            )
            .unwrap();

        // libredox::call::setrens(0, 0).expect("ihdad: failed to enter null namespace"); Opens shm later!

        let all = [Source::Irq, Source::Scheme];

        for event in all
            .into_iter()
            .chain(event_queue.map(|e| e.expect("failed to get next event").user_data))
        {
            match event {
                Source::Irq => {
                    let mut irq = [0; 8];
                    irq_file.irq_handle().read(&mut irq).unwrap();

                    if !device.irq() {
                        continue;
                    }
                    irq_file.irq_handle().write(&mut irq).unwrap();

                    device.process_audio_queue();
                    readiness_based
                        .poll_all_requests(&mut device)
                        .expect("ihdad: failed to poll requests");
                    readiness_based
                        .write_responses()
                        .expect("ihdad: failed to write to socket");

                    /*
                    let next_read = device_irq.next_read();
                    if next_read > 0 {
                    return Ok(Some(next_read));
                    }
                    */
                }
                Source::Scheme => {
                    readiness_based
                        .read_and_process_requests(&mut device)
                        .expect("ihdad: failed to read from socket");
                    readiness_based
                        .write_responses()
                        .expect("ihdad: failed to write to socket");

                    /*
                    let next_read = device.borrow().next_read();
                    if next_read > 0 {
                    return Ok(Some(next_read));
                    }
                    */
                }
            }
        }

        std::process::exit(0);
    }
}
