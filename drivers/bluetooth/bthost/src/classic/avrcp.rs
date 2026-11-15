//! AVRCP target (AVRCP 1.4 category 1, AVCTP 1.4 on PSM 0x17): the
//! headphones' buttons. PASS THROUGH commands become key events (volume,
//! play/pause, stop, next/previous); UNIT INFO and SUBUNIT INFO are
//! answered; vendor dependent commands (metadata, absolute volume) are
//! answered NOT IMPLEMENTED, which sinks take as "AVRCP 1.0 target".

use super::Channel;

pub const PSM_AVCTP: u16 = 0x0017;
const PID_AV_REMOTE: u16 = 0x110e;

const CTYPE_NOT_IMPLEMENTED: u8 = 0x08;
const CTYPE_ACCEPTED: u8 = 0x09;
const CTYPE_STABLE: u8 = 0x0c;

const OP_VENDOR_DEPENDENT: u8 = 0x00;
const OP_UNIT_INFO: u8 = 0x30;
const OP_SUBUNIT_INFO: u8 = 0x31;
const OP_PASS_THROUGH: u8 = 0x7c;

/// The button behind a PASS THROUGH operation id.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Button {
    VolumeUp,
    VolumeDown,
    Mute,
    Play,
    Pause,
    Stop,
    Next,
    Previous,
    FastForward,
    Rewind,
}

fn button(op: u8) -> Option<Button> {
    Some(match op {
        0x41 => Button::VolumeUp,
        0x42 => Button::VolumeDown,
        0x43 => Button::Mute,
        0x44 => Button::Play,
        0x45 => Button::Stop,
        0x46 => Button::Pause,
        0x48 => Button::Rewind,
        0x49 => Button::FastForward,
        0x4b => Button::Next,
        0x4c => Button::Previous,
        _ => return None,
    })
}

/// Response for one AVCTP message; the button pressed or released, if any.
fn handle(m: &[u8]) -> (Option<Vec<u8>>, Option<(Button, bool)>) {
    if m.len() < 3 {
        return (None, None);
    }
    let label = m[0] >> 4;
    let is_cmd = m[0] & 0x02 == 0;
    if !is_cmd || (m[0] >> 2) & 0x03 != 0 {
        return (None, None); // responses, fragmented messages
    }
    let pid = u16::from_be_bytes([m[1], m[2]]);
    let mut hdr = vec![(label << 4) | 0x02, m[1], m[2]];
    if pid != PID_AV_REMOTE {
        hdr[0] |= 0x01; // invalid PID
        return (Some(hdr), None);
    }
    let av = &m[3..];
    if av.len() < 3 {
        return (None, None);
    }
    let (subunit, opcode) = (av[1], av[2]);
    let mut rsp = hdr;
    let mut pressed = None;
    match opcode {
        OP_UNIT_INFO | OP_SUBUNIT_INFO => {
            rsp.extend_from_slice(&[CTYPE_STABLE, subunit, opcode, 0x07, 0x48, 0xff, 0xff, 0xff]);
        }
        OP_PASS_THROUGH if av.len() >= 5 => {
            let (released, op) = (av[3] & 0x80 != 0, av[3] & 0x7f);
            pressed = button(op).map(|b| (b, !released));
            let ctype = if pressed.is_some() { CTYPE_ACCEPTED } else { CTYPE_NOT_IMPLEMENTED };
            rsp.push(ctype);
            rsp.extend_from_slice(&av[1..]);
        }
        OP_VENDOR_DEPENDENT | _ => {
            rsp.push(CTYPE_NOT_IMPLEMENTED);
            rsp.extend_from_slice(&av[1..]);
        }
    }
    (Some(rsp), pressed)
}

/// Serve one AVCTP control channel until it closes.
pub async fn serve(mut ch: Channel, on_button: &mut dyn FnMut(Button, bool)) {
    while let Some(m) = ch.recv().await {
        log::info!("bthost: AVCTP in {:02x?}", &m[..m.len().min(16)]);
        let (rsp, pressed) = handle(&m);
        if let Some((b, down)) = pressed {
            log::info!("bthost: AVRCP {b:?} {}", if down { "pressed" } else { "released" });
            on_button(b, down);
        }
        if let Some(r) = rsp {
            if ch.send(&r).await.is_err() {
                break;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pass_through_volume_up() {
        // label 3, command, PID 0x110e; CONTROL, panel, PASS THROUGH, press 0x41
        let m = [0x30, 0x11, 0x0e, 0x00, 0x48, 0x7c, 0x41, 0x00];
        let (rsp, b) = handle(&m);
        assert_eq!(b, Some((Button::VolumeUp, true)));
        assert_eq!(rsp.unwrap(), vec![0x32, 0x11, 0x0e, CTYPE_ACCEPTED, 0x48, 0x7c, 0x41, 0x00]);
    }
}
