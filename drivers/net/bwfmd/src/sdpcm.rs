/*
 * Copyright (c) 2010-2016 Broadcom Corporation
 * Copyright (c) 2018 Patrick Wildt <patrick@blueri.se>
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

//! SDPCM framing and protocol implementation.
//! Ported from OpenBSD sys/dev/ic/if_bwfm_sdio.c.

pub const SDPCM_CHANNEL_CONTROL: u8 = 0;
pub const SDPCM_CHANNEL_EVENT: u8 = 1;
pub const SDPCM_CHANNEL_DATA: u8 = 2;
#[allow(dead_code)]
pub const SDPCM_CHANNEL_GLOM: u8 = 3;
pub const SDPCM_CHANNEL_MASK: u8 = 0x0f;

pub const SDPCM_HW_HDR_LEN: usize = 4;
pub const SDPCM_SW_HDR_LEN: usize = 8;
pub const SDPCM_HDR_LEN: usize = SDPCM_HW_HDR_LEN + SDPCM_SW_HDR_LEN; // 12 bytes

/// Initial TX sequence number per OpenBSD bwfm_sdio (0xff wraps to 0 on first frame).
pub const SDPCM_TX_SEQ_INIT: u8 = 0xff;
/// Initial TX max sequence number per OpenBSD bwfm_sdio (yielding 1 initial credit: 0 - 0xff = 1).
pub const SDPCM_TX_MAX_INIT: u8 = 0x00;

/// Hardware header (4 bytes, little-endian).
#[repr(C, packed)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SdpcmHwHeader {
    pub frmlen: u16,
    pub cksum: u16,
}

impl SdpcmHwHeader {
    pub fn new(len: u16) -> Self {
        Self {
            frmlen: len.to_le(),
            cksum: (!len).to_le(),
        }
    }

    #[allow(dead_code)]
    pub fn is_valid(&self) -> bool {
        let flen = u16::from_le(self.frmlen);
        let csum = u16::from_le(self.cksum);
        if flen == 0 && csum == 0 {
            return false;
        }
        (flen ^ csum) == 0xffff
    }

    #[allow(dead_code)]
    pub fn length(&self) -> usize {
        u16::from_le(self.frmlen) as usize
    }
}

/// Software header (8 bytes).
/// Matches OpenBSD struct bwfm_sdio_swhdr:
/// `seqnr (u8)`, `chanflag (u8)`, `nextlen (u8)`, `dataoff (u8)`,
/// `flowctl (u8)`, `maxseqnr (u8)`, `res0 (u16)`.
#[repr(C, packed)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SdpcmSwHeader {
    pub seqnr: u8,
    pub chanflag: u8,
    pub nextlen: u8,
    pub dataoff: u8,
    pub flowctl: u8,
    pub maxseqnr: u8,
    pub res0: u16,
}

impl SdpcmSwHeader {
    pub fn new(seq: u8, channel: u8) -> Self {
        Self {
            seqnr: seq,
            chanflag: channel & SDPCM_CHANNEL_MASK,
            nextlen: 0,
            dataoff: SDPCM_HDR_LEN as u8,
            flowctl: 0,
            maxseqnr: 0,
            res0: 0,
        }
    }

    #[allow(dead_code)]
    pub fn new_control(seq: u8) -> Self {
        Self::new(seq, SDPCM_CHANNEL_CONTROL)
    }
}

/// Optimization switch: Pad all TX frames > 64 bytes to 512-byte blocks.
/// Disabled by default (M6.1 suspect 4): OpenBSD baseline only pads frames > 512 bytes,
/// while frames <= 512 bytes use 4-byte padding.
pub const OPT_TX_512_BLOCK_PADDING: bool = false;

/// Pack an arbitrary SDPCM frame with HW and SW headers into a padded buffer ready for transfer.
pub fn pack_frame(seq: u8, channel: u8, payload: &[u8]) -> Vec<u8> {
    pack_frame_internal(seq, channel, payload, OPT_TX_512_BLOCK_PADDING)
}

/// Internal frame packing helper allowing explicit selection of block padding mode.
pub fn pack_frame_internal(seq: u8, channel: u8, payload: &[u8], opt_tx_512_block_padding: bool) -> Vec<u8> {
    let unpadded_len = SDPCM_HDR_LEN + payload.len();
    let roundto = if opt_tx_512_block_padding {
        if unpadded_len > 64 { 512 } else { 4 }
    } else {
        if unpadded_len > 512 && (unpadded_len % 512) != 0 { 512 } else { 4 }
    };
    let padded_len = (unpadded_len + roundto - 1) / roundto * roundto;

    let mut buf = vec![0u8; padded_len];

    // Hardware header
    let hw = SdpcmHwHeader::new(unpadded_len as u16);
    buf[0..2].copy_from_slice(&hw.frmlen.to_ne_bytes());
    buf[2..4].copy_from_slice(&hw.cksum.to_ne_bytes());

    // Software header:
    // Byte 4: seqnr
    // Byte 5: chanflag
    // Byte 6: nextlen
    // Byte 7: dataoff
    // Byte 8: flowctl
    // Byte 9: maxseqnr
    // Byte 10..12: res0
    let sw = SdpcmSwHeader::new(seq, channel);
    buf[4] = sw.seqnr;
    buf[5] = sw.chanflag;
    buf[6] = sw.nextlen;
    buf[7] = sw.dataoff;
    buf[8] = sw.flowctl;
    buf[9] = sw.maxseqnr;
    buf[10..12].copy_from_slice(&sw.res0.to_le_bytes());

    // Payload
    buf[SDPCM_HDR_LEN..unpadded_len].copy_from_slice(payload);

    buf
}

/// Pack a control frame with SDPCM headers into a padded buffer ready for transfer.
pub fn pack_control_frame(seq: u8, payload: &[u8]) -> Vec<u8> {
    pack_frame(seq, SDPCM_CHANNEL_CONTROL, payload)
}

/// Classify 802.1D priority from an Ethernet frame for BDC header priority field.
/// Matches OpenBSD ieee80211_classify: IP DSCP/TOS bits 7..5 or 0.
pub fn classify_priority(ethernet_frame: &[u8]) -> u8 {
    if ethernet_frame.len() >= 14 + 20 {
        let ethertype = u16::from_be_bytes([ethernet_frame[12], ethernet_frame[13]]);
        if ethertype == 0x0800 {
            // IPv4: TOS/DSCP byte is at offset 1 in the IP header (byte 15 of frame)
            let tos = ethernet_frame[15];
            return (tos >> 5) & 0x07;
        }
    }
    0
}

/// Pack a network data frame on channel 2 with BDC header into an SDPCM buffer.
pub fn pack_data_frame(seq: u8, ifidx: u8, ethernet_frame: &[u8]) -> Vec<u8> {
    // BDC header (4 bytes, matching OpenBSD struct bwfm_proto_bcdc_hdr):
    // Byte 0: flags = (BWFM_BCDC_FLAG_PROTO_VER << 4) = 0x20
    // Byte 1: priority = 0..7 (classified from IP header)
    // Byte 2: flags2 = ifidx & 0x0f (interface index, 0 for primary)
    // Byte 3: data_offset = 0 (Ethernet data follows immediately after 4-byte BDC header)
    let prio = classify_priority(ethernet_frame);
    let bdc_hdr = [0x20u8, prio, ifidx & 0x0f, 0x00u8];
    let mut payload = Vec::with_capacity(4 + ethernet_frame.len());
    payload.extend_from_slice(&bdc_hdr);
    payload.extend_from_slice(ethernet_frame);
    pack_frame(seq, SDPCM_CHANNEL_DATA, &payload)
}

/// Unpack an incoming SDPCM data payload, stripping the BDC header and returning the raw Ethernet frame.
pub fn unpack_data_payload(payload: &[u8]) -> Result<&[u8], &'static str> {
    if payload.len() < 4 {
        return Err("payload too short for BDC header");
    }
    let data_offset = payload[3] as usize;
    let bdc_len = 4 + (data_offset << 2);
    if payload.len() < bdc_len {
        return Err("payload shorter than BDC offset");
    }
    Ok(&payload[bdc_len..])
}

/// Unpack an incoming SDPCM frame, returning (channel, seqnr, maxseqnr, payload).
pub fn unpack_frame_info(buf: &[u8]) -> Result<(u8, u8, u8, Vec<u8>), &'static str> {
    if buf.len() < SDPCM_HDR_LEN {
        return Err("buffer too short for SDPCM header");
    }

    let frmlen = u16::from_le_bytes([buf[0], buf[1]]);
    let cksum = u16::from_le_bytes([buf[2], buf[3]]);

    if (frmlen ^ cksum) != 0xffff {
        return Err("SDPCM header checksum mismatch");
    }

    let flen = frmlen as usize;
    if flen < SDPCM_HDR_LEN || flen > buf.len() {
        return Err("invalid SDPCM frame length");
    }

    let seqnr = buf[4];
    let chanflag = buf[5] & SDPCM_CHANNEL_MASK;
    let dataoff = buf[7] as usize;
    // Byte 8 is flowctl; byte 9 is maxseqnr (firmware credit window edge)
    let maxseqnr = buf[9];

    if dataoff < SDPCM_HDR_LEN || dataoff > flen {
        return Err("invalid data offset in SDPCM software header");
    }

    let payload = buf[dataoff..flen].to_vec();
    Ok((chanflag, seqnr, maxseqnr, payload))
}

/// Parse the fixed 12-byte SDPCM header from the start of a received buffer.
/// Returns `(channel, seqnr, maxseqnr, frmlen, nextlen_bytes)` where
/// `nextlen_bytes` is `sw_header.nextlen * 16` — the round-up length of the
/// *next* frame the firmware wants to send (0 = no prefetch hint).
/// Per OpenBSD `bwfm_sdio_rx_frames`: the caller reads this header first,
/// then uses `nextlen_bytes` to size the subsequent full-frame read.
#[allow(dead_code)]
pub fn parse_sdpcm_header(buf: &[u8]) -> Result<(u8, u8, u8, u16, usize), &'static str> {
    if buf.len() < SDPCM_HDR_LEN {
        return Err("buffer too short for SDPCM header");
    }
    let frmlen = u16::from_le_bytes([buf[0], buf[1]]);
    let cksum = u16::from_le_bytes([buf[2], buf[3]]);
    if (frmlen ^ cksum) != 0xffff {
        return Err("SDPCM header checksum mismatch");
    }
    let chanflag = buf[5] & SDPCM_CHANNEL_MASK;
    let seqnr = buf[4];
    let nextlen_bytes = (buf[6] as usize) << 4; // nextlen field × 16
    let maxseqnr = buf[9];
    Ok((chanflag, seqnr, maxseqnr, frmlen, nextlen_bytes))
}

/// Round `n` up to the nearest multiple of `align` (must be a power of two).
#[allow(dead_code)]
#[inline]
pub fn round_up_4(n: usize) -> usize {
    (n + 3) & !3
}

/// Check if the host has TX credit available to transmit on SDPCM.
/// Matches OpenBSD bwfm_sdio_tx_ok:
/// `(tx_max - tx_seq) != 0 && ((tx_max - tx_seq) & 0x80) == 0`.
pub fn tx_has_credits(tx_seq: u8, tx_max: u8) -> bool {
    let diff = tx_max.wrapping_sub(tx_seq);
    diff != 0 && (diff & 0x80) == 0
}

/// Compute signed credit count (positive if credits available, 0 or negative if exhausted).
pub fn tx_credits(tx_seq: u8, tx_max: u8) -> i8 {
    tx_max.wrapping_sub(tx_seq) as i8
}

/// Unpack an incoming SDPCM frame, verifying checksum and extracting channel and payload.
#[allow(dead_code)]
pub fn unpack_frame(buf: &[u8]) -> Result<(u8, u8, Vec<u8>), &'static str> {
    let (chan, seq, _maxseq, payload) = unpack_frame_info(buf)?;
    Ok((chan, seq, payload))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_sdpcm_header_packing() {
        let payload = b"Hello Broadcom";
        let frame = pack_control_frame(1, payload);

        let unpadded_len = SDPCM_HDR_LEN + payload.len();
        assert_eq!(unpadded_len, 12 + 14); // 26 bytes
        assert_eq!(frame.len(), 28); // 4-byte aligned

        let (chan, seq, maxseq, rx_payload) = unpack_frame_info(&frame).expect("unpack");
        assert_eq!(chan, SDPCM_CHANNEL_CONTROL);
        assert_eq!(seq, 1);
        assert_eq!(maxseq, 0);
        assert_eq!(rx_payload, payload);
    }

    #[test]
    fn test_sdpcm_data_frame_and_bdc() {
        let eth_frame = [0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x08, 0x00];
        let frame = pack_data_frame(5, 0, &eth_frame);

        let (chan, seq, _, payload) = unpack_frame_info(&frame).expect("unpack");
        assert_eq!(chan, SDPCM_CHANNEL_DATA);
        assert_eq!(seq, 5);

        let stripped_eth = unpack_data_payload(&payload).expect("unpack bdc");
        assert_eq!(stripped_eth, &eth_frame[..]);
    }

    #[test]
    fn test_sdpcm_checksum_validation() {
        let hw = SdpcmHwHeader::new(100);
        assert!(hw.is_valid());
        assert_eq!(hw.length(), 100);

        let mut invalid_hw = hw;
        invalid_hw.cksum ^= 1;
        assert!(!invalid_hw.is_valid());
    }

    #[test]
    fn test_sdpcm_maxseq_at_byte_9() {
        // Construct a frame where byte 8 (flowctl) is 0, but byte 9 (maxseqnr) is 42
        let payload = b"credit update";
        let mut frame = pack_control_frame(5, payload);
        frame[8] = 0x00; // flowctl
        frame[9] = 42;   // maxseqnr

        let (chan, seq, maxseq, _) = unpack_frame_info(&frame).expect("unpack");
        assert_eq!(chan, SDPCM_CHANNEL_CONTROL);
        assert_eq!(seq, 5);
        assert_eq!(maxseq, 42, "maxseqnr must be read from byte 9, not byte 8");
    }

    #[test]
    fn test_sdpcm_credit_calculation() {
        // Initial state per OpenBSD bwfm_sdio (seq=0xff, max=0) yields 1 credit
        assert!(tx_has_credits(SDPCM_TX_SEQ_INIT, SDPCM_TX_MAX_INIT));
        assert_eq!(tx_credits(SDPCM_TX_SEQ_INIT, SDPCM_TX_MAX_INIT), 1);

        // When tx_seq == tx_max, 0 credits
        assert!(!tx_has_credits(5, 5));
        assert_eq!(tx_credits(5, 5), 0);

        // Available credit in normal sequence (seq=2, max=6 -> 4 credits)
        assert!(tx_has_credits(2, 6));
        assert_eq!(tx_credits(2, 6), 4);

        // Wrap-around modulo 256 (seq=254, max=2 -> 4 credits: 254, 255, 0, 1)
        assert!(tx_has_credits(254, 2));
        assert_eq!(tx_credits(254, 2), 4);

        // Negative credit / overrun (seq=6, max=5 -> -1 credit)
        assert!(!tx_has_credits(6, 5));
        assert_eq!(tx_credits(6, 5), -1);

        // Half-window boundary (diff >= 128 is treated as negative/exhausted)
        assert!(!tx_has_credits(0, 128));
        assert!(tx_has_credits(0, 127));
    }

    #[test]
    fn test_bdc_priority_classification() {
        // ARP packet (not IPv4) -> priority 0
        let arp_frame = [
            0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x08, 0x06,
        ];
        assert_eq!(classify_priority(&arp_frame), 0);

        // IPv4 packet with DSCP CS6 (TOS 0xc0 -> bits 7..5 = 6) -> priority 6
        let mut ip_frame = vec![0u8; 14 + 20];
        ip_frame[12..14].copy_from_slice(&0x0800u16.to_be_bytes());
        ip_frame[15] = 0xc0; // DSCP CS6
        assert_eq!(classify_priority(&ip_frame), 6);

        // IPv4 packet with default DSCP (TOS 0x00) -> priority 0
        ip_frame[15] = 0x00;
        assert_eq!(classify_priority(&ip_frame), 0);

        // Pack data frame and verify BDC header byte 1 contains classified priority
        let packed = pack_data_frame(10, 0, &ip_frame);
        // Byte 12 is BDC byte 0 (flags 0x20)
        assert_eq!(packed[12], 0x20);
        // Byte 13 is BDC byte 1 (priority 0)
        assert_eq!(packed[13], 0x00);
        // Byte 15 is BDC byte 3 (data_offset 0)
        assert_eq!(packed[15], 0x00);
    }

    #[test]
    fn test_sdpcm_block_mode_padding() {
        // Frame <= 64 bytes is padded to 4-byte boundary
        let small_payload = vec![0xaa; 20]; // 12 + 20 = 32 bytes
        let small_frame = pack_frame(1, SDPCM_CHANNEL_DATA, &small_payload);
        assert_eq!(small_frame.len(), 32);

        // Frame with default baseline (OPT_TX_512_BLOCK_PADDING = false)
        let med_payload = vec![0xbb; 88]; // 12 + 88 = 100 bytes (> 64)
        let med_frame = pack_frame(2, SDPCM_CHANNEL_DATA, &med_payload);
        if OPT_TX_512_BLOCK_PADDING {
            assert_eq!(med_frame.len(), 512, "with block padding, frames > 64 bytes padded to 512");
        } else {
            assert_eq!(med_frame.len(), 100, "baseline: frames <= 512 bytes use 4-byte padding");
        }

        // Test explicit OPT_TX_512_BLOCK_PADDING = true mode
        let med_frame_padded = pack_frame_internal(2, SDPCM_CHANNEL_DATA, &med_payload, true);
        assert_eq!(med_frame_padded.len(), 512, "explicit block padding pads to 512 bytes");

        // Verify hardware header records exact unpadded length (100)
        let hw_len = u16::from_le_bytes([med_frame[0], med_frame[1]]);
        assert_eq!(hw_len, 100);

        // Frame > 512 bytes (e.g. 1500 bytes MTU) is padded to multiple of 512 (1536) in both modes
        let large_payload = vec![0xcc; 1504]; // 12 + 1504 = 1516 bytes
        let large_frame = pack_frame(3, SDPCM_CHANNEL_DATA, &large_payload);
        assert_eq!(large_frame.len(), 1536, "1516-byte frame must be padded to 3*512 = 1536");
        let large_hw_len = u16::from_le_bytes([large_frame[0], large_frame[1]]);
        assert_eq!(large_hw_len, 1516);
    }

    #[test]
    fn test_parse_sdpcm_header() {
        let payload = vec![0x55; 40];
        let mut frame = pack_frame(7, SDPCM_CHANNEL_DATA, &payload);
        frame[6] = 32; // nextlen = 32 (meaning 32 * 16 = 512 bytes)
        frame[9] = 15; // maxseqnr = 15

        let (chan, seq, maxseq, frmlen, nextlen_bytes) = parse_sdpcm_header(&frame).expect("parse header");
        assert_eq!(chan, SDPCM_CHANNEL_DATA);
        assert_eq!(seq, 7);
        assert_eq!(maxseq, 15);
        assert_eq!(frmlen, 52); // 12 + 40
        assert_eq!(nextlen_bytes, 512); // 32 * 16
    }
}
