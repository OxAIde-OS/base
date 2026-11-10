use std::{env, thread, time};

use anyhow::{Context, Result};
use inputd::ProducerHandle;
use rehid::report_desc::{ReportTy, REPORT_DESC_TY};
use xhcid_interface::{
    ConfigureEndpointsReq, DevDesc, EndpDirection, EndpointTy, PortId, PortReqRecipient,
    XhciClientHandle,
};

use crate::descs::HidDescriptor;

mod descs;
mod overrides;
mod reqs;

fn main() -> Result<()> {
    let mut args = env::args().skip(1);

    const USAGE: &'static str = "usbhidd <scheme> <port> <interface>";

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
        for (name, bytes) in overrides::OVERRIDES.iter() {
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

    let handle = XhciClientHandle::new(scheme, port).context("Failed to open XhciClientHandle")?;
    let desc: DevDesc = handle
        .get_standard_descs()
        .context("Failed to get standard descriptors")?;

    log::info!(
        "USB HID driver: {:?} serial {:?}",
        desc.product_str.as_ref().map(|s| s.as_str()).unwrap_or(""),
        desc.serial_str.as_ref().map(|s| s.as_str()).unwrap_or(""),
    );

    log::debug!("{:X?}", desc);

    let mut endp_count = 0;
    let (conf_desc, (if_desc, endp_int_in_opt, endp_int_out_opt, hid_desc_opt)) = desc
        .config_descs
        .iter()
        .find_map(|conf_desc| {
            let if_desc = conf_desc.interface_descs.iter().find_map(|if_desc| {
                if if_desc.number == interface_num {
                    let mut endp_int_in_opt = None;
                    let mut endp_int_out_opt = None;
                    for endp_desc in if_desc.endpoints.iter() {
                        endp_count += 1;
                        match (endp_desc.ty(), endp_desc.direction()) {
                            (EndpointTy::Interrupt, EndpDirection::In)
                                if endp_int_in_opt.is_none() =>
                            {
                                log::warn!(
                                    "using endpoint 0x{:x} {:?} {:?}",
                                    endp_desc.address,
                                    endp_desc.ty(),
                                    endp_desc.direction()
                                );
                                endp_int_in_opt = Some((endp_count, endp_desc.clone()));
                            }
                            (EndpointTy::Interrupt, EndpDirection::Out)
                                if endp_int_out_opt.is_none() =>
                            {
                                log::warn!(
                                    "using endpoint 0x{:x} {:?} {:?}",
                                    endp_desc.address,
                                    endp_desc.ty(),
                                    endp_desc.direction()
                                );
                                endp_int_out_opt = Some((endp_count, endp_desc.clone()));
                            }
                            _ => {
                                log::warn!(
                                    "ignoring endpoint 0x{:x} {:?} {:?}",
                                    endp_desc.address,
                                    endp_desc.ty(),
                                    endp_desc.direction()
                                );
                            }
                        }
                    }
                    let hid_desc_opt = if_desc.unknown_descs.iter().find_map(|unknown_desc| {
                        //TODO: should we do any filtering?
                        HidDescriptor::from_bytes(&unknown_desc.all_bytes).ok()
                    });
                    Some((
                        if_desc.clone(),
                        endp_int_in_opt,
                        endp_int_out_opt,
                        hid_desc_opt,
                    ))
                } else {
                    endp_count += if_desc.endpoints.len();
                    None
                }
            })?;
            Some((conf_desc.clone(), if_desc))
        })
        .context("Failed to find suitable configuration")?;

    handle
        .configure_endpoints(&ConfigureEndpointsReq {
            config_desc: conf_desc.configuration_value,
            interface_desc: Some(interface_num),
            alternate_setting: Some(if_desc.alternate_setting),
            hub_ports: None,
        })
        .context("Failed to configure endpoints")?;

    //TODO: do we need to set protocol to report? It fails for mice.

    //TODO: dynamically create good values, fix xhcid so it does not block on each request
    // This sets all reports to a duration of 4ms
    if let Err(err) = reqs::set_idle(&handle, 1, 0, interface_num as u16) {
        log::warn!("failed to set idle: {}", err);
    }

    let report_desc_bytes = if let Some(hid_desc) = hid_desc_opt {
        let report_desc_len = hid_desc.get_report_desc()?.desc_len;

        let mut report_desc_bytes = vec![0u8; report_desc_len as usize];
        handle
            .get_descriptor(
                PortReqRecipient::Interface,
                REPORT_DESC_TY,
                0,
                //TODO: should this be an index into interface_descs?
                interface_num as u16,
                &mut report_desc_bytes,
            )
            .context("Failed to retrieve report descriptor")?;

        report_desc_bytes
    } else {
        report_desc_override.expect("failed to find report descriptor")
    };
    let mut hid = hidinput::HidInput::new(&report_desc_bytes).map_err(anyhow::Error::msg)?;

    let report_len = match endp_int_in_opt {
        Some((_endp_num, endp_desc)) => endp_desc.max_packet_size as usize,
        None => hid.handler.total_byte_length as usize,
    };

    let mut display = ProducerHandle::new().context("Failed to open input socket")?;

    // Set LEDs on xbox 360 controller
    //TODO: set based on controller ID
    if override_name_opt.as_ref().map(|x| x.as_str()) == Some("xbox-360") {
        match endp_int_out_opt {
            Some((endp_num, _endp_desc)) => {
                log::debug!("opening endpoint {}", endp_num);
                match handle.open_endpoint(endp_num as u8) {
                    Ok(mut endpoint) => {
                        // First LED solid = 0x06
                        let cmd = [0x01, 0x03, 0x06];
                        log::debug!("sending LED packet {:X?}", cmd);
                        match endpoint.transfer_write(&cmd) {
                            Ok(status) => {
                                log::debug!("sent LED packet: {:?}", status);
                            }
                            Err(err) => {
                                log::warn!("failed to send LED packet: {}", err);
                            }
                        }
                    }
                    Err(err) => {
                        log::warn!("failed to open endpoint {endp_num}: {err}");
                    }
                }
            }
            None => {
                log::warn!("no endpoint to send LED packet");
            }
        }
    }

    let mut endpoint_opt = match endp_int_in_opt {
        Some((endp_num, _endp_desc)) => match handle.open_endpoint(endp_num as u8) {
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
        if let Err(err) =
            reqs::set_report(&handle, ReportTy::Output, 0, interface_num as u16, &[leds])
        {
            log::warn!("failed to reset keyboard LEDs: {}", err);
        }
    }
    let report_id = 0;

    log::info!(
        "reading reports: {} bytes per read, {} input report kinds",
        report_len,
        hid.handler.descriptor.input_reports().len()
    );
    loop {
        //TODO: get frequency from device
        //TODO: use sleeps when accuracy is better: thread::sleep(time::Duration::from_millis(10));
        let timer = time::Instant::now();
        while timer.elapsed() < time::Duration::from_millis(1) {
            thread::yield_now();
        }

        if let Some(endpoint) = &mut endpoint_opt {
            // interrupt transfer
            endpoint
                .transfer_read(&mut report_buffer)
                .context("failed to get report")?;
        } else {
            // control transfer
            reqs::get_report(
                &handle,
                report_ty,
                report_id,
                //TODO: should this be an index into interface_descs?
                interface_num as u16,
                &mut report_buffer,
            )
            .context("failed to get report")?;
        }

        hid.handle_report(&report_buffer, &mut display, &mut |leds| {
            if let Err(err) =
                reqs::set_report(&handle, ReportTy::Output, 0, interface_num as u16, &[leds])
            {
                log::warn!("failed to set keyboard LEDs to {:#x}: {}", leds, err);
            }
        });
    }
}
