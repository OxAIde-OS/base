use std::collections::BTreeMap;
use std::env;

use driver_block::{Disk, DiskScheme, ExecutorTrait};
use syscall::{Error, EIO};
use xhcid_interface::{ConfigureEndpointsReq, PortId, XhciClientHandle};

pub mod protocol;
pub mod scsi;

use crate::protocol::Protocol;
use crate::scsi::Scsi;

fn main() {
    // Spawned by xhcid, not init, so there is no INIT_NOTIFY pipe.
    daemon::Daemon::new_unsupervised(daemon);
}
fn daemon(daemon: daemon::Daemon) -> ! {
    let mut args = env::args().skip(1);

    const USAGE: &str = "usbscsid <scheme> <port> <protocol>";

    let scheme = args.next().expect(USAGE);
    let port = args
        .next()
        .expect(USAGE)
        .parse::<PortId>()
        .expect("Expected port ID");
    let protocol = args
        .next()
        .expect(USAGE)
        .parse::<u8>()
        .expect("protocol has to be a number 0-255");

    println!(
        "USB SCSI driver spawned with scheme `{}`, port {}, protocol {}",
        scheme, port, protocol
    );

    let disk_scheme_name = format!("disk.usb-{scheme}+{port}-scsi");

    // TODO: Use eventfds.
    let handle =
        XhciClientHandle::new(scheme.to_owned(), port).expect("Failed to open XhciClientHandle");

    let desc = handle
        .get_standard_descs()
        .expect("Failed to get standard descriptors");

    // TODO: Perhaps the drivers should just be given the config, interface, and alternate setting
    // from xhcid.
    let (conf_desc, configuration_value, (if_desc, interface_num, alternate_setting)) = desc
        .config_descs
        .iter()
        .find_map(|config_desc| {
            let interface_desc = config_desc.interface_descs.iter().find_map(|if_desc| {
                if if_desc.class == 8 && if_desc.sub_class == 6 && if_desc.protocol == 0x50 {
                    Some((if_desc.clone(), if_desc.number, if_desc.alternate_setting))
                } else {
                    None
                }
            })?;
            Some((
                config_desc.clone(),
                config_desc.configuration_value,
                interface_desc,
            ))
        })
        .expect("Failed to find suitable configuration");

    handle
        .configure_endpoints(&ConfigureEndpointsReq {
            config_desc: configuration_value,
            interface_desc: Some(interface_num),
            alternate_setting: Some(alternate_setting),
            hub_ports: None,
        })
        .expect("Failed to configure endpoints");

    let mut protocol = protocol::setup(&handle, protocol, &desc, &conf_desc, &if_desc)
        .expect("Failed to setup protocol");

    // TODO: Let all of the USB drivers fork or be managed externally, and xhcid won't have to keep
    // track of all the drivers.
    let mut scsi = match Scsi::new(&mut *protocol) {
        Ok(scsi) => scsi,
        Err(err) => {
            // No usable device: say so and exit (no panic, no backtrace).
            eprintln!("usbscsid: failed to set up SCSI: {err}; exiting, no disk is registered");
            std::process::exit(1);
        }
    };
    println!("SCSI initialized");
    println!(
        "usbscsid: {} blocks of {} bytes ({} MiB)",
        scsi.block_count,
        scsi.block_size,
        scsi.block_count * u64::from(scsi.block_size) / (1024 * 1024)
    );

    let event_queue = event::EventQueue::new().unwrap();

    event::user_data! {
        enum Event {
            Scheme,
        }
    };

    let mut scheme = DiskScheme::new(
        None,
        disk_scheme_name,
        BTreeMap::from([(
            0,
            UsbDisk {
                scsi: &mut scsi,
                protocol: &mut *protocol,
            },
        )]),
        &driver_block::FuturesExecutor,
    );

    // FIXME should this wait notifying readiness until the disk scheme is created?
    daemon.ready();

    //libredox::call::setrens(0, 0).expect("usbscsid: failed to enter null namespace");

    event_queue
        .subscribe(
            scheme.event_handle().raw(),
            Event::Scheme,
            event::EventFlags::READ,
        )
        .unwrap();

    for event in event_queue {
        match event.unwrap().user_data {
            Event::Scheme => driver_block::FuturesExecutor
                .block_on(scheme.tick())
                .unwrap(),
        }
    }

    std::process::exit(0);
}

struct UsbDisk<'a> {
    scsi: &'a mut Scsi,
    protocol: &'a mut dyn Protocol,
}

impl Disk for UsbDisk<'_> {
    fn block_size(&self) -> u32 {
        self.scsi.block_size
    }

    fn size(&self) -> u64 {
        self.scsi.get_disk_size()
    }

    async fn read(&mut self, block: u64, buffer: &mut [u8]) -> syscall::Result<usize> {
        match self.scsi.read(self.protocol, block, buffer) {
            Ok(bytes_read) => Ok(bytes_read as usize),
            Err(err) => {
                eprintln!("usbscsid: READ IO ERROR: {err}");
                Err(Error::new(EIO))
            }
        }
    }

    async fn write(&mut self, block: u64, buffer: &[u8]) -> syscall::Result<usize> {
        match self.scsi.write(self.protocol, block, buffer) {
            Ok(bytes_written) => {
                // USBSCSID_VERIFY=1: read every write back and compare (silent write corruption, #6).
                if verify_writes() {
                    let mut back = vec![0u8; buffer.len()];
                    match self.scsi.read(self.protocol, block, &mut back) {
                        Ok(_) if back[..] == buffer[..] => {}
                        Ok(_) => {
                            let first = back.iter().zip(buffer).position(|(a, b)| a != b).unwrap_or(0);
                            eprintln!(
                                "usbscsid: VERIFY MISMATCH at block {block} (+{first} bytes, {} bytes written)",
                                buffer.len()
                            );
                            return Err(Error::new(EIO));
                        }
                        Err(err) => {
                            eprintln!("usbscsid: VERIFY read-back failed at block {block}: {err}");
                            return Err(Error::new(EIO));
                        }
                    }
                }
                Ok(bytes_written as usize)
            }
            Err(err) => {
                eprintln!("usbscsid: WRITE IO ERROR: {err}");
                Err(Error::new(EIO))
            }
        }
    }
}

fn verify_writes() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| std::env::var_os("USBSCSID_VERIFY").is_some())
}
