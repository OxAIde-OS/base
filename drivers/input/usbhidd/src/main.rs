use std::{env, time};

use anyhow::{Context, Result};
use inputd::ProducerHandle;
use rehid::report_desc::ReportTy;
use xhcid_interface::PortId;

use crate::device::profiles::xbox360;
use crate::device::{interface, report_reader, requests};

mod device;

fn main() -> Result<()> {
    let mut args = env::args().skip(1);

    const USAGE: &str = "usbhidd <scheme> <port> <interface>";

    let scheme = args.next().expect(USAGE);
    let port = args
        .next()
        .expect(USAGE)
        .parse::<PortId>()
        .expect("Expected port ID");
    let interface_num = args
        .next()
        .expect(USAGE)
        .parse::<u8>()
        .expect("Expected integer as input of interface");
    let mut report_desc_override = None;
    let override_name_opt = args.next();
    if let Some(override_name) = &override_name_opt {
        for (name, bytes) in xbox360::OVERRIDES.iter() {
            if name == override_name {
                report_desc_override = Some(bytes.to_vec());
                break;
            }
        }
    }

    let name = format!("{}_{}_{}_hid", scheme, port, interface_num);
    common::setup_logging(
        "usb",
        "usbhid",
        &name,
        common::output_level(),
        common::file_level(),
    );

    log::info!(
        "USB HID driver spawned with scheme `{}`, port {}, interface {}",
        scheme,
        port,
        interface_num
    );

    let (handle, desc) = interface::open(scheme, port)?;
    let (conf_desc, (if_desc, endp_int_in_opt, endp_int_out_opt, hid_desc_opt)) =
        interface::select(&desc, interface_num)?;
    interface::configure(&handle, &conf_desc, &if_desc, interface_num)?;

    let report_desc_bytes = if let Some(hid_desc) = hid_desc_opt {
        interface::get_report_descriptor(&handle, interface_num, hid_desc)?
    } else {
        report_desc_override.expect("failed to find report descriptor")
    };

    // Report handling is shared with i2chidd and btusbd (the hidinput crate).
    let mut hid = hidinput::HidInput::new(&report_desc_bytes).map_err(anyhow::Error::msg)?;

    let report_len = report_reader::report_len(endp_int_in_opt, &hid.handler);

    let mut display = ProducerHandle::new().context("Failed to open input socket")?;

    xbox360::initialize_led(&handle, &override_name_opt, endp_int_out_opt);

    let mut endpoint_opt = match endp_int_in_opt {
        Some((endp_num, endp_desc)) => match {
            log::info!(
                "interrupt IN endpoint {endp_num}: bInterval {}, wMaxPacketSize {}, attributes {:#x}",
                endp_desc.interval,
                { endp_desc.max_packet_size },
                endp_desc.attributes
            );
            handle.open_endpoint(endp_num as u8)
        } {
            Ok(ok) => Some(ok),
            Err(err) => {
                log::warn!("failed to open endpoint {endp_num}: {err}");
                None
            }
        },
        None => None,
    };

    let mut report_buffer = vec![0u8; report_len];
    let report_ty = ReportTy::Input;

    // Keyboard LED state (bit 0 Num, 1 Caps, 2 Scroll Lock). Start with all
    // off, as Linux does: a compact keyboard left in Num Lock mode by the
    // firmware types digits from its embedded number pad.
    let leds: u8 = 0;
    if if_desc.protocol == 1 {
        if let Err(err) = requests::set_report(
            &handle,
            ReportTy::Output,
            0,
            u16::from(interface_num),
            &[leds],
        ) {
            log::warn!("failed to reset keyboard LEDs: {}", err);
        }
    }
    let report_id = 0;

    log::info!(
        "reading reports: {} bytes per read, {} input report kinds",
        report_len,
        hid.handler.descriptor.input_reports().len()
    );
    let dev_info = format!(
        "{:?} bInterval {} maxpkt {}",
        desc.product_str.as_deref().unwrap_or(""),
        endp_int_in_opt.as_ref().map_or(0, |(_, d)| d.interval),
        endp_int_in_opt.as_ref().map_or(0, |(_, d)| { d.max_packet_size })
    );
    let mut stat_since = time::Instant::now();
    let (mut stat_n, mut stat_read, mut stat_max) = (0u32, time::Duration::ZERO, time::Duration::ZERO);
    loop {
        let timer = time::Instant::now();
        report_reader::read(
            &timer,
            &mut endpoint_opt,
            &handle,
            report_ty,
            report_id,
            interface_num,
            &mut report_buffer,
        )?;

        // Per-device report rate and latency (touchpad vs mouse comparisons): every 5 s while active.
        {
            let spent = timer.elapsed();
            stat_n += 1;
            stat_read += spent;
            stat_max = stat_max.max(spent);
            if stat_since.elapsed() >= time::Duration::from_secs(5) {
                log::info!(
                    "{} [{}]: {:.1} reports/s, avg {:.2} ms per read (incl. 1 ms pacing), max {:.1} ms",
                    name,
                    dev_info,
                    f64::from(stat_n) / stat_since.elapsed().as_secs_f64(),
                    stat_read.as_secs_f64() * 1e3 / f64::from(stat_n.max(1)),
                    stat_max.as_secs_f64() * 1e3
                );
                stat_since = time::Instant::now();
                stat_n = 0;
                stat_read = time::Duration::ZERO;
                stat_max = time::Duration::ZERO;
            }
        }
        hid.handle_report(&report_buffer, &mut display, &mut |leds| {
            if let Err(err) = requests::set_report(
                &handle,
                ReportTy::Output,
                0,
                u16::from(interface_num),
                &[leds],
            ) {
                log::warn!("failed to set keyboard LEDs to {:#x}: {}", leds, err);
            }
        });
    }
}
