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
#[repr(C, packed)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SdpcmSwHeader {
    pub seqnr: u8,
    pub chanflag: u8,
    pub nextlen: u8,
    pub dataoff: u8,
    pub maxseqnr: u8,
    pub reserved: [u8; 3],
}

impl SdpcmSwHeader {
    pub fn new(seq: u8, channel: u8) -> Self {
        Self {
            seqnr: seq,
            chanflag: channel & SDPCM_CHANNEL_MASK,
            nextlen: 0,
            dataoff: SDPCM_HDR_LEN as u8,
            maxseqnr: 0,
            reserved: [0; 3],
        }
    }

    #[allow(dead_code)]
    pub fn new_control(seq: u8) -> Self {
        Self::new(seq, SDPCM_CHANNEL_CONTROL)
    }
}

/// Pack an arbitrary SDPCM frame with HW and SW headers into a padded buffer ready for transfer.
pub fn pack_frame(seq: u8, channel: u8, payload: &[u8]) -> Vec<u8> {
    let unpadded_len = SDPCM_HDR_LEN + payload.len();
    let roundto = if unpadded_len > 512 && (unpadded_len % 512) != 0 {
        512
    } else {
        4
    };
    let padded_len = (unpadded_len + roundto - 1) / roundto * roundto;

    let mut buf = vec![0u8; padded_len];

    // Hardware header
    let hw = SdpcmHwHeader::new(unpadded_len as u16);
    buf[0..2].copy_from_slice(&hw.frmlen.to_ne_bytes());
    buf[2..4].copy_from_slice(&hw.cksum.to_ne_bytes());

    // Software header
    let sw = SdpcmSwHeader::new(seq, channel);
    buf[4] = sw.seqnr;
    buf[5] = sw.chanflag;
    buf[6] = sw.nextlen;
    buf[7] = sw.dataoff;
    buf[8] = sw.maxseqnr;

    // Payload
    buf[SDPCM_HDR_LEN..unpadded_len].copy_from_slice(payload);

    buf
}

/// Pack a control frame with SDPCM headers into a padded buffer ready for transfer.
pub fn pack_control_frame(seq: u8, payload: &[u8]) -> Vec<u8> {
    pack_frame(seq, SDPCM_CHANNEL_CONTROL, payload)
}

/// Pack a network data frame on channel 2 with BDC header into an SDPCM buffer.
pub fn pack_data_frame(seq: u8, ifidx: u8, ethernet_frame: &[u8]) -> Vec<u8> {
    // BDC header (4 bytes):
    // Byte 0: flags = (2 << 4) = 0x20 (BDC proto ver 2)
    // Byte 1: priority = 0
    // Byte 2: flags2 = ifidx (interface index, 0 for primary)
    // Byte 3: data_offset = 0 (data immediately follows BDC header)
    let bdc_hdr = [0x20u8, 0x00u8, ifidx, 0x00u8];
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
    let maxseqnr = buf[8];

    if dataoff < SDPCM_HDR_LEN || dataoff > flen {
        return Err("invalid data offset in SDPCM software header");
    }

    let payload = buf[dataoff..flen].to_vec();
    Ok((chanflag, seqnr, maxseqnr, payload))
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
}
