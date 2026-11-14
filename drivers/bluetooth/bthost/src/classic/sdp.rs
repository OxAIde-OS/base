//! SDP client (Core spec Vol 3 Part B): Service Search Attribute requests
//! with continuation, and the data element encoding.

use std::rc::Rc;

use super::l2cap::{Channel, PSM_SDP};
use super::{Error, Host, Result};

pub const UUID_PUBLIC_BROWSE_GROUP: u16 = 0x1002;
pub const UUID_L2CAP: u16 = 0x0100;
pub const UUID_RFCOMM: u16 = 0x0003;
pub const UUID_HID: u16 = 0x1124;
pub const UUID_AUDIO_SINK: u16 = 0x110b;

pub const ATTR_SERVICE_CLASS_ID_LIST: u16 = 0x0001;
pub const ATTR_PROTOCOL_DESCRIPTOR_LIST: u16 = 0x0004;
pub const ATTR_ADDITIONAL_PROTOCOL_DESCRIPTOR_LISTS: u16 = 0x000d;
pub const ATTR_SERVICE_NAME: u16 = 0x0100;
pub const ATTR_HID_DESCRIPTOR_LIST: u16 = 0x0206;

/// An SDP data element.
#[derive(Clone, Debug, PartialEq)]
pub enum Element {
    Nil,
    Uint(u64),
    Int(i64),
    /// 16- and 32-bit UUIDs as their value; 128-bit as the full bytes.
    Uuid(u32),
    Uuid128([u8; 16]),
    Text(Vec<u8>),
    Bool(bool),
    Seq(Vec<Element>),
    Alt(Vec<Element>),
    Url(Vec<u8>),
}

impl Element {
    pub fn parse(b: &[u8]) -> Option<(Element, &[u8])> {
        let h = *b.first()?;
        let (ty, size) = (h >> 3, h & 7);
        let (len, hdr) = match size {
            0..=4 => (if ty == 0 { 0 } else { 1usize << size }, 1),
            5 => (*b.get(1)? as usize, 2),
            6 => (u16::from_be_bytes([*b.get(1)?, *b.get(2)?]) as usize, 3),
            _ => (u32::from_be_bytes([*b.get(1)?, *b.get(2)?, *b.get(3)?, *b.get(4)?]) as usize, 5),
        };
        let body = b.get(hdr..hdr + len)?;
        let rest = &b[hdr + len..];
        let uint = |d: &[u8]| d.iter().fold(0u64, |a, x| a << 8 | *x as u64);
        let e = match ty {
            0 => Element::Nil,
            1 => Element::Uint(uint(body)),
            2 => {
                let v = uint(body);
                let bits = body.len() * 8;
                Element::Int(if bits < 64 { ((v << (64 - bits)) as i64) >> (64 - bits) } else { v as i64 })
            }
            3 if len == 16 => Element::Uuid128(body.try_into().ok()?),
            3 => Element::Uuid(uint(body) as u32),
            4 => Element::Text(body.to_vec()),
            5 => Element::Bool(body.first().copied().unwrap_or(0) != 0),
            6 | 7 => {
                let mut items = Vec::new();
                let mut p = body;
                while !p.is_empty() {
                    let (e, r) = Element::parse(p)?;
                    items.push(e);
                    p = r;
                }
                if ty == 6 {
                    Element::Seq(items)
                } else {
                    Element::Alt(items)
                }
            }
            8 => Element::Url(body.to_vec()),
            _ => return None,
        };
        Some((e, rest))
    }

    pub fn items(&self) -> &[Element] {
        match self {
            Element::Seq(v) | Element::Alt(v) => v,
            _ => &[],
        }
    }

    pub fn uint(&self) -> Option<u64> {
        match self {
            Element::Uint(v) => Some(*v),
            _ => None,
        }
    }

    pub fn uuid16(&self) -> Option<u32> {
        match self {
            Element::Uuid(v) => Some(*v),
            // Bluetooth base UUID 0000xxxx-0000-1000-8000-00805F9B34FB.
            Element::Uuid128(b) if b[4..] == [0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0x80, 0x5f, 0x9b, 0x34, 0xfb] => {
                Some(u32::from_be_bytes([b[0], b[1], b[2], b[3]]))
            }
            _ => None,
        }
    }

    pub fn text(&self) -> Option<String> {
        match self {
            Element::Text(t) => Some(String::from_utf8_lossy(t.split(|&c| c == 0).next().unwrap_or(&[])).into_owned()),
            _ => None,
        }
    }
}

fn seq(body: &[u8]) -> Vec<u8> {
    let mut v = vec![0x35, body.len() as u8];
    v.extend_from_slice(body);
    v
}

/// One service record: attribute id -> value.
#[derive(Clone, Debug, Default)]
pub struct Record {
    pub attrs: Vec<(u16, Element)>,
}

impl Record {
    pub fn get(&self, id: u16) -> Option<&Element> {
        self.attrs.iter().find(|(a, _)| *a == id).map(|(_, e)| e)
    }

    pub fn classes(&self) -> Vec<u32> {
        self.get(ATTR_SERVICE_CLASS_ID_LIST)
            .map(|e| e.items().iter().filter_map(|u| u.uuid16()).collect())
            .unwrap_or_default()
    }

    pub fn name(&self) -> Option<String> {
        self.get(ATTR_SERVICE_NAME).and_then(|e| e.text())
    }

    /// The L2CAP PSM and, if present, RFCOMM channel of the main protocol
    /// stack.
    pub fn psm_and_channel(&self) -> (Option<u16>, Option<u8>) {
        let mut psm = None;
        let mut chan = None;
        if let Some(list) = self.get(ATTR_PROTOCOL_DESCRIPTOR_LIST) {
            for proto in list.items() {
                let p = proto.items();
                match (p.first().and_then(|u| u.uuid16()), p.get(1).and_then(|v| v.uint())) {
                    (Some(u), Some(v)) if u == UUID_L2CAP as u32 => psm = Some(v as u16),
                    (Some(u), Some(v)) if u == UUID_RFCOMM as u32 => chan = Some(v as u8),
                    _ => {}
                }
            }
        }
        (psm, chan)
    }
}

pub fn class_name(uuid: u32) -> &'static str {
    match uuid {
        0x1000 => "Service Discovery",
        0x1101 => "Serial Port",
        0x1103 => "Dial-up Networking",
        0x1105 => "Object Push",
        0x1106 => "File Transfer",
        0x1108 => "Headset",
        0x110a => "Audio Source",
        0x110b => "Audio Sink",
        0x110c => "A/V Remote Control Target",
        0x110e => "A/V Remote Control",
        0x110f => "A/V Remote Control Controller",
        0x1112 => "Headset Audio Gateway",
        0x1115 => "PAN User",
        0x1116 => "Network Access Point",
        0x1117 => "Group Ad-hoc Network",
        0x111e => "Handsfree",
        0x111f => "Handsfree Audio Gateway",
        0x112f => "Phonebook Access Server",
        0x1124 => "Human Interface Device",
        0x1132 => "Message Access Server",
        0x1200 => "PnP Information",
        0x1203 => "Generic Audio",
        _ => "",
    }
}

/// Query all records matching `uuid` on a connected device.
pub async fn search(host: &Rc<Host>, handle: u16, uuid: u16) -> Result<Vec<Record>> {
    let mut ch = host.l2cap_connect(handle, PSM_SDP).await?;
    let r = search_on(&mut ch, uuid).await;
    ch.close().await;
    r
}

async fn search_on(ch: &mut Channel, uuid: u16) -> Result<Vec<Record>> {
    let pattern = seq(&[0x19, (uuid >> 8) as u8, uuid as u8]);
    // All attributes: one uint32 range 0x0000-0xffff.
    let attrs = seq(&[0x0a, 0x00, 0x00, 0xff, 0xff]);
    let mut lists = Vec::new();
    let mut cont: Vec<u8> = vec![0];
    for tid in 1u16..=64 {
        let mut params = pattern.clone();
        params.extend_from_slice(&0xffffu16.min(ch.remote_mtu.saturating_sub(16)).to_be_bytes());
        params.extend_from_slice(&attrs);
        params.extend_from_slice(&cont);
        let mut pdu = vec![0x06];
        pdu.extend_from_slice(&tid.to_be_bytes());
        pdu.extend_from_slice(&(params.len() as u16).to_be_bytes());
        pdu.extend_from_slice(&params);
        ch.send(&pdu).await?;
        let rsp = ch.recv_timeout(10).await?;
        if rsp.len() < 5 {
            return Err(Error::Sdp("short response".into()));
        }
        match rsp[0] {
            0x07 => {}
            0x01 if rsp.len() >= 7 => {
                return Err(Error::Sdp(format!("error response {:#06x}", u16::from_be_bytes([rsp[5], rsp[6]]))));
            }
            other => return Err(Error::Sdp(format!("unexpected PDU {other:#04x}"))),
        }
        let count = u16::from_be_bytes([rsp[5], rsp[6]]) as usize;
        let body = rsp.get(7..7 + count).ok_or(Error::Sdp("truncated attribute lists".into()))?;
        lists.extend_from_slice(body);
        let c = &rsp[7 + count..];
        if c.is_empty() || c[0] == 0 {
            return parse_lists(&lists);
        }
        cont = c[..(1 + c[0] as usize).min(c.len())].to_vec();
    }
    Err(Error::Sdp("too many continuations".into()))
}

fn parse_lists(b: &[u8]) -> Result<Vec<Record>> {
    if b.is_empty() {
        return Ok(Vec::new());
    }
    let (all, _) = Element::parse(b).ok_or(Error::Sdp("malformed attribute lists".into()))?;
    let mut out = Vec::new();
    for rec in all.items() {
        let items = rec.items();
        let mut r = Record::default();
        for pair in items.chunks(2) {
            if let [Element::Uint(id), v] = pair {
                r.attrs.push((*id as u16, v.clone()));
            }
        }
        out.push(r);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_nested_sequences() {
        // DES { uint16 0x0001, DES { UUID16 0x1124 } }
        let b = [0x35, 0x08, 0x09, 0x00, 0x01, 0x35, 0x03, 0x19, 0x11, 0x24];
        let (e, rest) = Element::parse(&b).unwrap();
        assert!(rest.is_empty());
        assert_eq!(e.items()[0], Element::Uint(1));
        assert_eq!(e.items()[1].items()[0].uuid16(), Some(0x1124));
    }
}
