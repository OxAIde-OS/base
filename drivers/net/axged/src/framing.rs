//! Bulk transfer framing for the AX88178A/179 family.
//!
//! RX: one bulk-in transfer carries several Ethernet frames. The last four
//! bytes are a little-endian trailer: low 16 bits = packet count, high 16 bits
//! = offset of the per-packet header array. Each per-packet header is a
//! little-endian u32 status word with the frame length in bits 16..29. Frames
//! start at offset 0 and are each padded to an 8 byte boundary. Newer firmware
//! interleaves zero-length dummy headers which must be skipped.
//!
//! TX: each frame is preceded by two little-endian u32 words: the frame length
//! and an MSS/flags word. If header + frame would be an exact multiple of the
//! endpoint's max packet size, the transfer would need a zero length packet to
//! terminate. Instead, the PADDING flag is set and one extra byte is appended,
//! which the chip discards.
//!
//! Layout follows FreeBSD sys/dev/usb/net/if_axge.c (axge_rx_frame,
//! axge_bulk_write_callback), BSD-2-Clause, Copyright (c) 2013-2014 Kevin Lo.

use crate::regs::*;

pub const ETHER_HDR_LEN: usize = 14;
pub const ETHER_MIN_LEN_NO_CRC: usize = 60;
/// Largest frame accepted from the chip (FreeBSD: MCLBYTES - ETHER_ALIGN).
pub const MAX_RX_FRAME: usize = 2046;

#[derive(Debug, Default, PartialEq, Eq)]
pub struct RxStats {
    pub frames: usize,
    pub errors: usize,
    pub malformed: bool,
}

fn le32(buf: &[u8], off: usize) -> Option<u32> {
    let b = buf.get(off..off + 4)?;
    Some(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}

/// Split one bulk-in transfer into Ethernet frames, calling `emit` for each.
pub fn parse_rx(buf: &[u8], mut emit: impl FnMut(&[u8])) -> RxStats {
    let mut stats = RxStats::default();
    let len = buf.len();
    let Some(trailer) = len.checked_sub(4).and_then(|off| le32(buf, off)) else {
        stats.malformed = len != 0;
        return stats;
    };

    let mut pkt_cnt = trailer & 0xFFFF;
    let pkt_end = ((trailer >> 16) & 0xFFFF) as usize;
    let mut hdr_off = pkt_end;
    let mut pos = 0usize;

    while pkt_cnt > 0 {
        pkt_cnt -= 1;
        let Some(status) = le32(buf, hdr_off) else {
            stats.malformed = true;
            break;
        };
        hdr_off += 4;

        let pktlen = ((status & RX_LEN_MASK) >> RX_LEN_SHIFT) as usize;
        if pktlen == 0 {
            // Dummy header from newer firmware.
            continue;
        }
        if pos + pktlen > pkt_end {
            stats.malformed = true;
            break;
        }
        if status & (RX_CRC_ERR | RX_DROP_PKT) != 0
            || pktlen < ETHER_HDR_LEN
            || pktlen > MAX_RX_FRAME
        {
            stats.errors += 1;
        } else {
            emit(&buf[pos..pos + pktlen]);
            stats.frames += 1;
        }
        pos += (pktlen + 7) & !7;
    }
    stats
}

/// Build the bulk-out payload for one Ethernet frame (without FCS).
pub fn build_tx(frame: &[u8], max_packet_size: usize, out: &mut Vec<u8>) {
    out.clear();
    let body_len = frame.len().max(ETHER_MIN_LEN_NO_CRC);
    let mut mss_word = 0u32;
    let needs_pad = max_packet_size != 0 && (TX_HDR_LEN + body_len) % max_packet_size == 0;
    if needs_pad {
        mss_word |= TX_PADDING;
    }

    out.extend_from_slice(&((body_len as u32) & TXLEN_MASK).to_le_bytes());
    out.extend_from_slice(&mss_word.to_le_bytes());
    out.extend_from_slice(frame);
    out.resize(TX_HDR_LEN + body_len, 0);
    if needs_pad {
        out.push(0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rx_hdr(len: usize, flags: u32) -> [u8; 4] {
        (((len as u32) << RX_LEN_SHIFT) | flags).to_le_bytes()
    }

    fn make_rx(frames: &[(&[u8], u32)], dummies_after_each: bool) -> Vec<u8> {
        let mut buf = Vec::new();
        for (f, _) in frames {
            buf.extend_from_slice(f);
            while buf.len() % 8 != 0 {
                buf.push(0xEE);
            }
        }
        let pkt_end = buf.len();
        let mut count = 0u32;
        for (f, flags) in frames {
            buf.extend_from_slice(&rx_hdr(f.len(), *flags));
            count += 1;
            if dummies_after_each {
                buf.extend_from_slice(&[0, 0, 0, 0]);
                count += 1;
            }
        }
        let trailer = ((pkt_end as u32) << 16) | count;
        buf.extend_from_slice(&trailer.to_le_bytes());
        buf
    }

    #[test]
    fn rx_two_frames_with_alignment() {
        let a = vec![0xAA; 60];
        let b = vec![0xBB; 101];
        let buf = make_rx(&[(&a, 0), (&b, 0)], false);
        let mut got = Vec::new();
        let stats = parse_rx(&buf, |f| got.push(f.to_vec()));
        assert_eq!(got, vec![a, b]);
        assert_eq!(stats, RxStats { frames: 2, errors: 0, malformed: false });
    }

    #[test]
    fn rx_skips_dummy_headers() {
        let a = vec![1; 64];
        let b = vec![2; 1514];
        let buf = make_rx(&[(&a, 0), (&b, 0)], true);
        let mut got = Vec::new();
        let stats = parse_rx(&buf, |f| got.push(f.to_vec()));
        assert_eq!(got, vec![a, b]);
        assert_eq!(stats.frames, 2);
        assert!(!stats.malformed);
    }

    #[test]
    fn rx_drops_errored_and_runt_frames() {
        let good = vec![3; 70];
        let crc = vec![4; 70];
        let runt = vec![5; 10];
        let buf = make_rx(&[(&crc, RX_CRC_ERR), (&runt, 0), (&good, 0)], false);
        let mut got = Vec::new();
        let stats = parse_rx(&buf, |f| got.push(f.to_vec()));
        assert_eq!(got, vec![good]);
        assert_eq!(stats.errors, 2);
    }

    #[test]
    fn rx_rejects_truncated_and_bogus_input() {
        let mut calls = 0;
        assert!(parse_rx(&[1, 2], |_| calls += 1).malformed);
        assert!(!parse_rx(&[], |_| calls += 1).malformed);
        // Header offset points past the end.
        let mut buf = vec![0u8; 16];
        buf.extend_from_slice(&((1000u32 << 16) | 1).to_le_bytes());
        assert!(parse_rx(&buf, |_| calls += 1).malformed);
        // Frame length claims more data than precedes the headers.
        let mut buf = vec![0u8; 8];
        buf.extend_from_slice(&rx_hdr(100, 0));
        buf.extend_from_slice(&((8u32 << 16) | 1).to_le_bytes());
        assert!(parse_rx(&buf, |_| calls += 1).malformed);
        assert_eq!(calls, 0);
    }

    #[test]
    fn tx_header_and_min_padding() {
        let mut out = Vec::new();
        build_tx(&[9; 42], 512, &mut out);
        assert_eq!(&out[0..4], &60u32.to_le_bytes());
        assert_eq!(&out[4..8], &0u32.to_le_bytes());
        assert_eq!(out.len(), 8 + 60);
        assert!(out[8..50].iter().all(|&b| b == 9));
        assert!(out[50..].iter().all(|&b| b == 0));
    }

    #[test]
    fn tx_avoids_zero_length_packet() {
        let mut out = Vec::new();
        // 8 + 1016 = 1024, exactly one SuperSpeed max packet.
        build_tx(&[7; 1016], 1024, &mut out);
        assert_eq!(&out[0..4], &1016u32.to_le_bytes());
        assert_eq!(&out[4..8], &TX_PADDING.to_le_bytes());
        assert_eq!(out.len(), 1025);
        // 8 + 504 = 512 on high speed.
        build_tx(&[7; 504], 512, &mut out);
        assert_eq!(out.len(), 513);
        // Not a multiple: no padding.
        build_tx(&[7; 505], 512, &mut out);
        assert_eq!(&out[4..8], &0u32.to_le_bytes());
        assert_eq!(out.len(), 513);
    }
}
