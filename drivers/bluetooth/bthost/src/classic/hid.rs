//! Classic HID host side (Bluetooth HID Profile): the report descriptor
//! from SDP, and the control (PSM 0x11) and interrupt (PSM 0x13) channels.
//! Interrupt channel messages are `0xA1` (DATA | Input) + report.

use std::rc::Rc;

use super::l2cap::{Channel, PSM_HID_CONTROL, PSM_HID_INTERRUPT};
use super::sdp::{self, Element};
use super::{Error, Host, Result};

pub const DATA_INPUT: u8 = 0xa1;
pub const DATA_OUTPUT: u8 = 0xa2;
/// SET_PROTOCOL(report) on the control channel.
pub const SET_PROTOCOL_REPORT: u8 = 0x71;

/// The HID report descriptor from the device's SDP record (attribute
/// HIDDescriptorList: { { 0x22, descriptor } }).
pub async fn descriptor(host: &Rc<Host>, handle: u16) -> Result<Vec<u8>> {
    let records = sdp::search(host, handle, sdp::UUID_HID).await?;
    for r in &records {
        if let Some(list) = r.get(sdp::ATTR_HID_DESCRIPTOR_LIST) {
            for d in list.items() {
                let it = d.items();
                if let (Some(Element::Uint(0x22)), Some(Element::Text(bytes))) = (it.first(), it.get(1)) {
                    return Ok(bytes.clone());
                }
            }
        }
    }
    Err(Error::Sdp("no HID record with a report descriptor".into()))
}

/// Open control then interrupt channel (the order the profile requires).
pub async fn connect(host: &Rc<Host>, handle: u16) -> Result<(Channel, Channel)> {
    let ctrl = host.l2cap_connect(handle, PSM_HID_CONTROL).await?;
    let intr = match host.l2cap_connect(handle, PSM_HID_INTERRUPT).await {
        Ok(c) => c,
        Err(e) => {
            ctrl.close().await;
            return Err(e);
        }
    };
    Ok((ctrl, intr))
}

/// Output report (keyboard LEDs) on the interrupt channel.
pub async fn send_output(intr: &Channel, report: &[u8]) -> Result<()> {
    let mut m = vec![DATA_OUTPUT];
    m.extend_from_slice(report);
    intr.send(&m).await
}
