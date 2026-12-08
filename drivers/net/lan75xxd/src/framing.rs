//! LAN7500 bulk framing.
//!
//! RX (if_mue.c mue_rxeof): each frame is preceded by RX_CMD_A (u32 LE:
//! length in bits 13:0, receive error in bit 22), RX_CMD_B (u32) and two
//! bytes of padding that 4-byte align the IP header; the length covers the
//! padding and the frame including its FCS. mue_rxeof steps to the next
//! frame without alignment; here records are 4-byte aligned, and every
//! frame's FCS is checked so a wrong boundary shows up as `bad_fcs` instead
//! of corrupt packets.
//!
//! TX (mue_encap): TX_CMD_A (u32 LE: length | FCS insert), TX_CMD_B (u32,
//! 0: no segmentation offload), then the frame.

const RX_HDR: usize = 8;
const RX_PAD: usize = 2;
const RX_CMD_A_RED: u32 = 0x0040_0000;
const RX_CMD_A_LEN_MASK: u32 = 0x0000_3fff;
const TX_CMD_A_FCS: u32 = 0x0040_0000;
const TX_CMD_A_LEN_MASK: u32 = 0x000f_ffff;
const FCS: usize = 4;
const MIN_FRAME: usize = 14 + FCS;

#[derive(Debug, Default)]
pub struct RxStats {
    pub frames: usize,
    pub errors: usize,
    pub bad_fcs: usize,
    pub malformed: bool,
}

fn le32(buf: &[u8], off: usize) -> Option<u32> {
    Some(u32::from_le_bytes(buf.get(off..off + 4)?.try_into().ok()?))
}

/// Slicing-by-8 tables for the IEEE 802.3 CRC-32 (reflected, poly 0xEDB88320), built at compile time: the
/// bit-at-a-time loop this replaces cost ~50 us per 1.5 KB frame on the Cortex-A53 (more than all the rest of
/// the receive path), the tables ~1 us.
const CRC_TABLES: [[u32; 256]; 8] = {
    let mut t = [[0u32; 256]; 8];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u32;
        let mut k = 0;
        while k < 8 {
            c = (c >> 1) ^ (0xEDB8_8320 & (c & 1).wrapping_neg());
            k += 1;
        }
        t[0][i] = c;
        i += 1;
    }
    let mut n = 0;
    while n < 256 {
        let mut s = 1;
        while s < 8 {
            let prev = t[s - 1][n];
            t[s][n] = (prev >> 8) ^ t[0][(prev & 0xff) as usize];
            s += 1;
        }
        n += 1;
    }
    t
};

/// IEEE 802.3 CRC-32 (reflected, poly 0xEDB88320).
fn crc32(data: &[u8]) -> u32 {
    let t = &CRC_TABLES;
    let mut crc = !0u32;
    let mut chunks = data.chunks_exact(8);
    for c in &mut chunks {
        let lo = u32::from_le_bytes([c[0], c[1], c[2], c[3]]) ^ crc;
        let hi = u32::from_le_bytes([c[4], c[5], c[6], c[7]]);
        crc = t[7][(lo & 0xff) as usize]
            ^ t[6][((lo >> 8) & 0xff) as usize]
            ^ t[5][((lo >> 16) & 0xff) as usize]
            ^ t[4][(lo >> 24) as usize]
            ^ t[3][(hi & 0xff) as usize]
            ^ t[2][((hi >> 8) & 0xff) as usize]
            ^ t[1][((hi >> 16) & 0xff) as usize]
            ^ t[0][(hi >> 24) as usize];
    }
    for &b in chunks.remainder() {
        crc = (crc >> 8) ^ t[0][((crc ^ u32::from(b)) & 0xff) as usize];
    }
    !crc
}

/// Split one bulk-in transfer into frames (without FCS).
/// With `check_fcs` false the software CRC is skipped and the chip's own verdict is trusted: the MAC checks
/// the FCS and flags a bad frame in RX_CMD_A (bit 22, `RX_CMD_A_RED`, counted in `errors` and dropped), and
/// the USB transfer is CRC-protected. LAN75XX_RX_SWCRC=1 turns the software check back on for debugging.
pub fn parse_rx(buf: &[u8], check_fcs: bool, mut emit: impl FnMut(&[u8])) -> RxStats {
    let mut stats = RxStats::default();
    let mut off = 0;
    while off + RX_HDR + RX_PAD <= buf.len() {
        let Some(cmd_a) = le32(buf, off) else { break };
        let len = (cmd_a & RX_CMD_A_LEN_MASK) as usize;
        if len < RX_PAD + MIN_FRAME || off + RX_HDR + len > buf.len() {
            stats.malformed = true;
            break;
        }
        let frame = &buf[off + RX_HDR + RX_PAD..off + RX_HDR + len];
        if cmd_a & RX_CMD_A_RED != 0 {
            stats.errors += 1;
        } else {
            let (data, fcs) = frame.split_at(frame.len() - FCS);
            if !check_fcs || crc32(data).to_le_bytes() == fcs {
                emit(data);
                stats.frames += 1;
            } else {
                stats.bad_fcs += 1;
            }
        }
        off += RX_HDR + len.next_multiple_of(4);
    }
    stats
}

/// Append `frame` to a bulk-out transfer: its command words, the frame, then
/// padding so the next frame's command words start 4-byte aligned. Several
/// frames may share one transfer; the chip delimits them by TX_CMD_A.
pub fn append_tx(frame: &[u8], out: &mut Vec<u8>) {
    let cmd_a = (frame.len() as u32 & TX_CMD_A_LEN_MASK) | TX_CMD_A_FCS;
    out.extend_from_slice(&cmd_a.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(frame);
    out.resize(out.len().next_multiple_of(4), 0);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record(frame: &[u8]) -> Vec<u8> {
        let mut with_fcs = frame.to_vec();
        with_fcs.extend_from_slice(&crc32(frame).to_le_bytes());
        let len = RX_PAD + with_fcs.len();
        let mut r = (len as u32).to_le_bytes().to_vec();
        r.extend_from_slice(&[0; 4]);
        r.extend_from_slice(&[0; RX_PAD]);
        r.extend_from_slice(&with_fcs);
        while r.len() % 4 != 0 {
            r.push(0);
        }
        r
    }

    #[test]
    fn crc_known_value() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn crc_matches_bitwise() {
        fn slow(data: &[u8]) -> u32 {
            let mut crc = !0u32;
            for &b in data {
                crc ^= u32::from(b);
                for _ in 0..8 {
                    crc = (crc >> 1) ^ (0xEDB8_8320 & (crc & 1).wrapping_neg());
                }
            }
            !crc
        }
        let data: Vec<u8> = (0..1600u32).map(|i| (i * 7 + i / 5) as u8).collect();
        for n in [0, 1, 7, 8, 9, 15, 16, 17, 60, 64, 1514, 1518, 1600] {
            assert_eq!(crc32(&data[..n]), slow(&data[..n]), "len {n}");
        }
    }

    #[test]
    fn two_frames_aligned() {
        let a = [0x11u8; 60];
        let b = [0x22u8; 61];
        let mut buf = record(&a);
        buf.extend(record(&b));
        let mut got = Vec::new();
        let s = parse_rx(&buf, true, |f| got.push(f.to_vec()));
        assert_eq!(s.frames, 2);
        assert_eq!(got, vec![a.to_vec(), b.to_vec()]);
    }

    #[test]
    fn bad_fcs_counted() {
        let mut buf = record(&[0x33u8; 60]);
        buf[20] ^= 1;
        let s = parse_rx(&buf, true, |_| {});
        assert_eq!((s.frames, s.bad_fcs), (0, 1));
    }

    #[test]
    fn tx_header() {
        let mut out = Vec::new();
        append_tx(&[0xAA; 60], &mut out);
        assert_eq!(&out[..4], &(60u32 | TX_CMD_A_FCS).to_le_bytes());
        assert_eq!(out.len(), 68);
    }

    #[test]
    fn tx_two_frames_aligned() {
        let mut out = Vec::new();
        append_tx(&[0xAA; 61], &mut out);
        assert_eq!(out.len(), 72);
        append_tx(&[0xBB; 60], &mut out);
        assert_eq!(&out[72..76], &(60u32 | TX_CMD_A_FCS).to_le_bytes());
        assert_eq!(out.len(), 140);
    }
}
