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

//! BCDC (Broadcom Control & Data Channel) protocol implementation.
//! Ported from OpenBSD sys/dev/ic/bwfm.c.

pub const BWFM_C_GET_VAR: u32 = 262;
pub const BWFM_C_SET_VAR: u32 = 263;

pub const BWFM_BCDC_DCMD_ERROR: u32 = 0x0001;
pub const BWFM_BCDC_DCMD_SET: u32 = 0x0002;
pub const BWFM_BCDC_DCMD_GET: u32 = 0x0000;

pub const BWFM_DLOAD_FLAG_BEGIN: u16 = 1 << 1;
pub const BWFM_DLOAD_FLAG_END: u16 = 1 << 2;
pub const BWFM_DLOAD_FLAG_HANDLER_VER_1: u16 = 1 << 12;
pub const BWFM_DLOAD_TYPE_CLM: u16 = 2;
pub const BWFM_DLOAD_MAX_LEN: usize = 1400;

/// BCDC DCMD header (16 bytes).
#[repr(C, packed)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BcdcDcmdHeader {
    pub cmd: u32,
    pub len: u32,
    pub flags: u32,
    pub status: u32,
}

impl BcdcDcmdHeader {
    pub fn new_get(cmd: u32, reqid: u16, ifidx: u8, len: u32) -> Self {
        let mut flags = BWFM_BCDC_DCMD_GET;
        flags |= (reqid as u32 & 0xffff) << 16;
        flags |= (ifidx as u32 & 0x00ff) << 12;
        Self {
            cmd: cmd.to_le(),
            len: len.to_le(),
            flags: flags.to_le(),
            status: 0,
        }
    }

    pub fn new_set(cmd: u32, reqid: u16, ifidx: u8, len: u32) -> Self {
        let mut flags = BWFM_BCDC_DCMD_SET;
        flags |= (reqid as u32 & 0xffff) << 16;
        flags |= (ifidx as u32 & 0x00ff) << 12;
        Self {
            cmd: cmd.to_le(),
            len: len.to_le(),
            flags: flags.to_le(),
            status: 0,
        }
    }
}

/// Create a BCDC DCMD message buffer for getting a firmware variable (iovar).
pub fn create_iovar_get(name: &str, reqid: u16, out_len: usize) -> Vec<u8> {
    let name_bytes = name.as_bytes();
    let payload_len = (name_bytes.len() + 1).max(out_len);
    let hdr = BcdcDcmdHeader::new_get(BWFM_C_GET_VAR, reqid, 0, payload_len as u32);

    let mut buf = Vec::with_capacity(16 + payload_len);
    buf.extend_from_slice(&hdr.cmd.to_ne_bytes());
    buf.extend_from_slice(&hdr.len.to_ne_bytes());
    buf.extend_from_slice(&hdr.flags.to_ne_bytes());
    buf.extend_from_slice(&hdr.status.to_ne_bytes());

    buf.extend_from_slice(name_bytes);
    buf.push(0); // NUL terminator
    if buf.len() < 16 + payload_len {
        buf.resize(16 + payload_len, 0);
    }
    buf
}

/// Create a BCDC DCMD message buffer for setting a firmware variable (iovar).
pub fn create_iovar_set(name: &str, reqid: u16, data: &[u8]) -> Vec<u8> {
    let name_bytes = name.as_bytes();
    let payload_len = name_bytes.len() + 1 + data.len();
    let hdr = BcdcDcmdHeader::new_set(BWFM_C_SET_VAR, reqid, 0, payload_len as u32);

    let mut buf = Vec::with_capacity(16 + payload_len);
    buf.extend_from_slice(&hdr.cmd.to_ne_bytes());
    buf.extend_from_slice(&hdr.len.to_ne_bytes());
    buf.extend_from_slice(&hdr.flags.to_ne_bytes());
    buf.extend_from_slice(&hdr.status.to_ne_bytes());

    buf.extend_from_slice(name_bytes);
    buf.push(0); // NUL terminator
    buf.extend_from_slice(data);
    buf
}

/// Parse a received BCDC DCMD response, returning status and payload.
pub fn parse_dcmd_response(buf: &[u8]) -> Result<(u32, Vec<u8>), &'static str> {
    if buf.len() < 16 {
        return Err("response buffer too short for BCDC header");
    }

    let _cmd = u32::from_le_bytes(buf[0..4].try_into().unwrap());
    let len = u32::from_le_bytes(buf[4..8].try_into().unwrap()) as usize;
    let flags = u32::from_le_bytes(buf[8..12].try_into().unwrap());
    let status = u32::from_le_bytes(buf[12..16].try_into().unwrap());

    if flags & BWFM_BCDC_DCMD_ERROR != 0 {
        return Ok((status, Vec::new()));
    }

    let data_end = (16 + len).min(buf.len());
    let data = buf[16..data_end].to_vec();
    Ok((status, data))
}

/// Create a CLM load chunk.
pub fn create_clmload_chunk(reqid: u16, chunk: &[u8], is_first: bool, is_last: bool) -> Vec<u8> {
    let mut flag = BWFM_DLOAD_FLAG_HANDLER_VER_1;
    if is_first {
        flag |= BWFM_DLOAD_FLAG_BEGIN;
    }
    if is_last {
        flag |= BWFM_DLOAD_FLAG_END;
    }

    let mut dload_header = Vec::with_capacity(12 + chunk.len());
    dload_header.extend_from_slice(&flag.to_le_bytes());
    dload_header.extend_from_slice(&BWFM_DLOAD_TYPE_CLM.to_le_bytes());
    dload_header.extend_from_slice(&(chunk.len() as u32).to_le_bytes());
    dload_header.extend_from_slice(&0u32.to_le_bytes()); // CRC = 0
    dload_header.extend_from_slice(chunk);

    create_iovar_set("clmload", reqid, &dload_header)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_iovar_get_formatting() {
        let msg = create_iovar_get("ver", 42, 256);
        assert_eq!(msg.len(), 16 + 256);
        let cmd = u32::from_le_bytes(msg[0..4].try_into().unwrap());
        assert_eq!(cmd, BWFM_C_GET_VAR);

        let reqid = (u32::from_le_bytes(msg[8..12].try_into().unwrap()) >> 16) as u16;
        assert_eq!(reqid, 42);

        assert_eq!(&msg[16..20], b"ver\0");
    }

    #[test]
    fn test_dcmd_response_parsing() {
        let mut resp = Vec::new();
        resp.extend_from_slice(&BWFM_C_GET_VAR.to_le_bytes());
        resp.extend_from_slice(&5u32.to_le_bytes()); // len
        resp.extend_from_slice(&0u32.to_le_bytes()); // flags (success)
        resp.extend_from_slice(&0u32.to_le_bytes()); // status
        resp.extend_from_slice(b"7.45\0");

        let (status, data) = parse_dcmd_response(&resp).expect("parse response");
        assert_eq!(status, 0);
        assert_eq!(data, b"7.45\0");
    }
}
