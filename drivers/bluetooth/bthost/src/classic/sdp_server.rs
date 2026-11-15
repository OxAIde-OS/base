//! SDP server (Core Vol 3 Part B): our service records, so peers know we
//! are an A2DP source and an AVRCP target/controller. Headphones look for
//! these before they reconnect to us or open AVRCP.

use super::sdp::Element;
use super::Channel;

const PDU_ERROR: u8 = 0x01;
const PDU_SEARCH_REQ: u8 = 0x02;
const PDU_SEARCH_RSP: u8 = 0x03;
const PDU_ATTR_REQ: u8 = 0x04;
const PDU_ATTR_RSP: u8 = 0x05;
const PDU_SEARCH_ATTR_REQ: u8 = 0x06;
const PDU_SEARCH_ATTR_RSP: u8 = 0x07;

fn u16e(v: u16) -> Vec<u8> {
    let mut e = vec![0x09];
    e.extend_from_slice(&v.to_be_bytes());
    e
}
fn u32e(v: u32) -> Vec<u8> {
    let mut e = vec![0x0a];
    e.extend_from_slice(&v.to_be_bytes());
    e
}
fn uuid(v: u16) -> Vec<u8> {
    let mut e = vec![0x19];
    e.extend_from_slice(&v.to_be_bytes());
    e
}
fn text(s: &str) -> Vec<u8> {
    let mut e = vec![0x25, s.len() as u8];
    e.extend_from_slice(s.as_bytes());
    e
}
fn seq(items: &[Vec<u8>]) -> Vec<u8> {
    let body: Vec<u8> = items.concat();
    let mut e = if body.len() < 256 { vec![0x35, body.len() as u8] } else { let mut v = vec![0x36]; v.extend_from_slice(&(body.len() as u16).to_be_bytes()); v };
    e.extend_from_slice(&body);
    e
}

struct Record {
    handle: u32,
    uuids: Vec<u16>,
    /// (attribute id, encoded value), ascending ids.
    attrs: Vec<(u16, Vec<u8>)>,
}

fn records() -> Vec<Record> {
    let browse = (0x0005, seq(&[uuid(0x1002)]));
    let avctp = |psm: u16| seq(&[seq(&[uuid(0x0100), u16e(psm)]), seq(&[uuid(0x0017), u16e(0x0104)])]);
    vec![
        Record {
            handle: 0x0001_0000,
            uuids: vec![0x110a, 0x0100, 0x0019, 0x110d, 0x1002],
            attrs: vec![
                (0x0000, u32e(0x0001_0000)),
                (0x0001, seq(&[uuid(0x110a)])),
                (0x0004, seq(&[seq(&[uuid(0x0100), u16e(0x0019)]), seq(&[uuid(0x0019), u16e(0x0103)])])),
                browse.clone(),
                (0x0009, seq(&[seq(&[uuid(0x110d), u16e(0x0103)])])),
                (0x0100, text("Audio Source")),
                (0x0311, u16e(0x0001)), // player
            ],
        },
        Record {
            handle: 0x0001_0001,
            uuids: vec![0x110c, 0x0100, 0x0017, 0x110e, 0x1002],
            attrs: vec![
                (0x0000, u32e(0x0001_0001)),
                (0x0001, seq(&[uuid(0x110c)])),
                (0x0004, avctp(0x0017)),
                browse.clone(),
                (0x0009, seq(&[seq(&[uuid(0x110e), u16e(0x0104)])])),
                (0x0100, text("AVRCP Target")),
                (0x0311, u16e(0x0001)), // category 1: player/recorder
            ],
        },
        Record {
            handle: 0x0001_0002,
            uuids: vec![0x110e, 0x110f, 0x0100, 0x0017, 0x1002],
            attrs: vec![
                (0x0000, u32e(0x0001_0002)),
                (0x0001, seq(&[uuid(0x110e), uuid(0x110f)])),
                (0x0004, avctp(0x0017)),
                browse,
                (0x0009, seq(&[seq(&[uuid(0x110e), u16e(0x0104)])])),
                (0x0100, text("AVRCP Controller")),
                (0x0311, u16e(0x0002)), // category 2: monitor/amplifier
            ],
        },
    ]
}

fn wanted_uuids(e: &Element) -> Vec<u32> {
    e.items().iter().filter_map(|u| match u {
        Element::Uuid(v) => Some(*v),
        _ => None,
    }).collect()
}

fn attr_ranges(e: &Element) -> Vec<(u16, u16)> {
    e.items().iter().filter_map(|a| match a {
        Element::Uint(v) if *v > 0xffff => Some(((*v >> 16) as u16, *v as u16)),
        Element::Uint(v) => Some((*v as u16, *v as u16)),
        _ => None,
    }).collect()
}

fn matching(recs: &[Record], uuids: &[u32]) -> Vec<usize> {
    (0..recs.len())
        .filter(|&i| !uuids.is_empty() && uuids.iter().all(|u| recs[i].uuids.iter().any(|r| *r as u32 == *u)))
        .collect()
}

fn attr_list(r: &Record, ranges: &[(u16, u16)]) -> Vec<u8> {
    let mut items = Vec::new();
    for (id, v) in &r.attrs {
        if ranges.iter().any(|(lo, hi)| id >= lo && id <= hi) {
            items.push(u16e(*id));
            items.push(v.clone());
        }
    }
    seq(&items)
}

fn pdu(id: u8, tid: u16, params: &[u8]) -> Vec<u8> {
    let mut p = vec![id];
    p.extend_from_slice(&tid.to_be_bytes());
    p.extend_from_slice(&(params.len() as u16).to_be_bytes());
    p.extend_from_slice(params);
    p
}

/// Byte-count limited response with our 2-byte continuation (an offset).
fn chunked(full: &[u8], max: usize, cont: &[u8]) -> Vec<u8> {
    let off = if cont.first() == Some(&2) && cont.len() >= 3 { u16::from_be_bytes([cont[1], cont[2]]) as usize } else { 0 };
    let off = off.min(full.len());
    let n = (full.len() - off).min(max.max(16));
    let mut p = (n as u16).to_be_bytes().to_vec();
    p.extend_from_slice(&full[off..off + n]);
    if off + n < full.len() {
        p.push(2);
        p.extend_from_slice(&((off + n) as u16).to_be_bytes());
    } else {
        p.push(0);
    }
    p
}

fn handle_request(req: &[u8]) -> Option<Vec<u8>> {
    if req.len() < 5 {
        return None;
    }
    let (id, tid) = (req[0], u16::from_be_bytes([req[1], req[2]]));
    let params = &req[5..];
    let recs = records();
    let err = |code: u16| pdu(PDU_ERROR, tid, &code.to_be_bytes());
    Some(match id {
        PDU_SEARCH_REQ => {
            let Some((pat, rest)) = Element::parse(params) else { return Some(err(3)) };
            let max = rest.get(..2).map_or(16, |b| u16::from_be_bytes([b[0], b[1]]) as usize);
            let hits: Vec<usize> = matching(&recs, &wanted_uuids(&pat)).into_iter().take(max).collect();
            let mut p = (hits.len() as u16).to_be_bytes().to_vec();
            p.extend_from_slice(&(hits.len() as u16).to_be_bytes());
            for i in &hits {
                p.extend_from_slice(&recs[*i].handle.to_be_bytes());
            }
            p.push(0);
            pdu(PDU_SEARCH_RSP, tid, &p)
        }
        PDU_ATTR_REQ => {
            if params.len() < 6 {
                return Some(err(3));
            }
            let h = u32::from_be_bytes([params[0], params[1], params[2], params[3]]);
            let max = u16::from_be_bytes([params[4], params[5]]) as usize;
            let Some((ids, cont)) = Element::parse(&params[6..]) else { return Some(err(3)) };
            let Some(r) = recs.iter().find(|r| r.handle == h) else { return Some(err(2)) };
            pdu(PDU_ATTR_RSP, tid, &chunked(&attr_list(r, &attr_ranges(&ids)), max, cont))
        }
        PDU_SEARCH_ATTR_REQ => {
            let Some((pat, rest)) = Element::parse(params) else { return Some(err(3)) };
            if rest.len() < 2 {
                return Some(err(3));
            }
            let max = u16::from_be_bytes([rest[0], rest[1]]) as usize;
            let Some((ids, cont)) = Element::parse(&rest[2..]) else { return Some(err(3)) };
            let ranges = attr_ranges(&ids);
            let lists: Vec<Vec<u8>> = matching(&recs, &wanted_uuids(&pat)).iter().map(|&i| attr_list(&recs[i], &ranges)).collect();
            pdu(PDU_SEARCH_ATTR_RSP, tid, &chunked(&seq(&lists), max, cont))
        }
        _ => err(3),
    })
}

/// Serve SDP requests on one incoming channel until it closes.
pub async fn serve(mut ch: Channel) {
    while let Some(req) = ch.recv().await {
        if let Some(rsp) = handle_request(&req) {
            log::debug!("bthost: SDP request {:#04x} answered ({} bytes)", req[0], rsp.len());
            if ch.send(&rsp).await.is_err() {
                break;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn search_attr_finds_a2dp_source() {
        // ServiceSearchAttributeRequest: pattern {0x110a}, max 0xffff, all attributes.
        let req = [0x06, 0, 1, 0, 15, 0x35, 3, 0x19, 0x11, 0x0a, 0xff, 0xff, 0x35, 5, 0x0a, 0, 0, 0xff, 0xff, 0];
        let rsp = handle_request(&req).unwrap();
        assert_eq!(rsp[0], PDU_SEARCH_ATTR_RSP);
        let (lists, _) = Element::parse(&rsp[7..]).unwrap();
        assert_eq!(lists.items().len(), 1);
    }
}
