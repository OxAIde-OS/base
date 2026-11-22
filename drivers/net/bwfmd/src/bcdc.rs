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
//! Ported from OpenBSD sys/dev/ic/bwfm.c and sys/dev/ic/bwfmreg.h.

#![allow(dead_code)]

pub const BWFM_C_GET_VERSION: u32 = 1;
pub const BWFM_C_UP: u32 = 2;
pub const BWFM_C_DOWN: u32 = 3;
pub const BWFM_C_SET_INFRA: u32 = 20;
pub const BWFM_C_SET_AUTH: u32 = 21;
pub const BWFM_C_SET_SSID: u32 = 26;
pub const BWFM_C_SET_PM: u32 = 86;
pub const BWFM_C_SET_AP: u32 = 118;
pub const BWFM_C_SET_WSEC: u32 = 134;
pub const BWFM_C_SET_WPA_AUTH: u32 = 165;
pub const BWFM_C_SET_SCAN_CHANNEL_TIME: u32 = 185;
pub const BWFM_C_SET_SCAN_UNASSOC_TIME: u32 = 187;
pub const BWFM_C_SET_SCAN_PASSIVE_TIME: u32 = 258;
pub const BWFM_C_GET_VAR: u32 = 262;
pub const BWFM_C_SET_VAR: u32 = 263;
pub const BWFM_C_SET_WSEC_PMK: u32 = 268;

// Security and authentication modes
pub const BWFM_AUTH_OPEN: u32 = 0;
pub const BWFM_WSEC_NONE: u32 = 0;
pub const BWFM_WSEC_WEP: u32 = 1;
pub const BWFM_WSEC_TKIP: u32 = 2;
pub const BWFM_WSEC_AES: u32 = 4;
pub const BWFM_WPA_AUTH_DISABLED: u32 = 0;
pub const BWFM_WPA_AUTH_PSK: u32 = 0x0004;
pub const BWFM_WPA2_AUTH_PSK: u32 = 0x0080;
pub const BWFM_WSEC_PASSPHRASE: u16 = 1;

pub const BWFM_BCDC_DCMD_ERROR: u32 = 0x0001;
pub const BWFM_BCDC_DCMD_SET: u32 = 0x0002;
pub const BWFM_BCDC_DCMD_GET: u32 = 0x0000;

pub const BWFM_DLOAD_FLAG_BEGIN: u16 = 1 << 1;
pub const BWFM_DLOAD_FLAG_END: u16 = 1 << 2;
pub const BWFM_DLOAD_FLAG_HANDLER_VER_1: u16 = 1 << 12;
pub const BWFM_DLOAD_TYPE_CLM: u16 = 2;
pub const BWFM_DLOAD_MAX_LEN: usize = 1400;

// Event codes ported from OpenBSD sys/dev/ic/bwfmreg.h enum bwfm_fweh_event_code
pub const BWFM_E_SET_SSID: u32 = 0;
pub const BWFM_E_JOIN: u32 = 1;
pub const BWFM_E_AUTH: u32 = 3;
pub const BWFM_E_AUTH_IND: u32 = 4;
pub const BWFM_E_DEAUTH: u32 = 5;
pub const BWFM_E_DEAUTH_IND: u32 = 6;
pub const BWFM_E_ASSOC: u32 = 7;
pub const BWFM_E_ASSOC_IND: u32 = 8;
pub const BWFM_E_DISASSOC: u32 = 11;
pub const BWFM_E_DISASSOC_IND: u32 = 12;
pub const BWFM_E_LINK: u32 = 16;
pub const BWFM_E_EAPOL_MSG: u32 = 25;
pub const BWFM_E_IF: u32 = 54;
pub const BWFM_E_ESCAN_RESULT: u32 = 69;
pub const BWFM_E_LAST: u32 = 139;

pub const BWFM_EVENT_MASK_LEN: usize = (BWFM_E_LAST as usize + 7) / 8; // 18 bytes

// Event status ported from OpenBSD sys/dev/ic/bwfmreg.h enum bwfm_fweh_event_status
pub const BWFM_E_STATUS_SUCCESS: u32 = 0;
pub const BWFM_E_STATUS_FAIL: u32 = 1;
pub const BWFM_E_STATUS_TIMEOUT: u32 = 2;
pub const BWFM_E_STATUS_NO_NETWORKS: u32 = 3;
pub const BWFM_E_STATUS_ABORT: u32 = 4;
pub const BWFM_E_STATUS_PARTIAL: u32 = 8;

pub const BWFM_SCANTYPE_ACTIVE: u8 = 0;
pub const BWFM_SCANTYPE_PASSIVE: u8 = 1;

pub const BWFM_ESCAN_REQ_VERSION: u32 = 1;
pub const BWFM_ESCAN_REQ_VERSION_V2: u32 = 2;
pub const WL_ESCAN_ACTION_START: u16 = 1;
pub const DOT11_BSSTYPE_ANY: u8 = 2;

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

/// Helper to set an integer firmware variable (iovar).
pub fn create_iovar_set_u32(name: &str, reqid: u16, val: u32) -> Vec<u8> {
    create_iovar_set(name, reqid, &val.to_le_bytes())
}

/// Create a BCDC DCMD message buffer for an arbitrary DCMD GET command (ioctl).
pub fn create_dcmd_get(cmd: u32, reqid: u16, out_len: usize) -> Vec<u8> {
    let hdr = BcdcDcmdHeader::new_get(cmd, reqid, 0, out_len as u32);
    let mut buf = Vec::with_capacity(16 + out_len);
    buf.extend_from_slice(&hdr.cmd.to_ne_bytes());
    buf.extend_from_slice(&hdr.len.to_ne_bytes());
    buf.extend_from_slice(&hdr.flags.to_ne_bytes());
    buf.extend_from_slice(&hdr.status.to_ne_bytes());
    buf.resize(16 + out_len, 0);
    buf
}

/// Create a BCDC DCMD message buffer for an arbitrary DCMD SET command (ioctl).
pub fn create_dcmd_set(cmd: u32, reqid: u16, data: &[u8]) -> Vec<u8> {
    let hdr = BcdcDcmdHeader::new_set(cmd, reqid, 0, data.len() as u32);
    let mut buf = Vec::with_capacity(16 + data.len());
    buf.extend_from_slice(&hdr.cmd.to_ne_bytes());
    buf.extend_from_slice(&hdr.len.to_ne_bytes());
    buf.extend_from_slice(&hdr.flags.to_ne_bytes());
    buf.extend_from_slice(&hdr.status.to_ne_bytes());
    buf.extend_from_slice(data);
    buf
}

/// Helper to set an integer via a DCMD SET command (ioctl).
pub fn create_dcmd_set_u32(cmd: u32, reqid: u16, val: u32) -> Vec<u8> {
    create_dcmd_set(cmd, reqid, &val.to_le_bytes())
}

/// Build an 18-byte event bitmask for the "event_msgs" iovar.
pub fn build_event_mask(events: &[u32]) -> [u8; BWFM_EVENT_MASK_LEN] {
    let mut mask = [0u8; BWFM_EVENT_MASK_LEN];
    for &ev in events {
        let ev_idx = ev as usize;
        if ev_idx < BWFM_EVENT_MASK_LEN * 8 {
            mask[ev_idx / 8] |= 1 << (ev_idx % 8);
        }
    }
    mask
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

/// Broadcom Escan parameters v0 (72 bytes).
/// Ported from OpenBSD struct bwfm_escan_params_v0.
#[repr(C, packed)]
#[derive(Clone, Copy, Debug)]
pub struct BwfmEscanParamsV0 {
    pub version: u32,
    pub action: u16,
    pub sync_id: u16,
    pub ssid_len: u32,
    pub ssid: [u8; 32],
    pub bssid: [u8; 6],
    pub bss_type: u8,
    pub scan_type: u8,
    pub nprobes: u32,
    pub active_time: u32,
    pub passive_time: u32,
    pub home_time: u32,
    pub channel_num: u32,
}

impl BwfmEscanParamsV0 {
    pub fn new_all_channel(sync_id: u16, scan_type: u8) -> Self {
        Self {
            version: BWFM_ESCAN_REQ_VERSION.to_le(),
            action: WL_ESCAN_ACTION_START.to_le(),
            sync_id: sync_id.to_le(),
            ssid_len: 0,
            ssid: [0u8; 32],
            bssid: [0xff; 6],
            bss_type: DOT11_BSSTYPE_ANY,
            scan_type,
            nprobes: 0xffffffffu32.to_le(),
            active_time: 0xffffffffu32.to_le(),
            passive_time: 0xffffffffu32.to_le(),
            home_time: 0xffffffffu32.to_le(),
            channel_num: 0,
        }
    }

    pub fn to_bytes(&self) -> [u8; 72] {
        let mut buf = [0u8; 72];
        unsafe {
            core::ptr::copy_nonoverlapping(
                self as *const Self as *const u8,
                buf.as_mut_ptr(),
                72,
            );
        }
        buf
    }
}

/// Broadcom Escan parameters v2 (80 bytes).
/// Ported from OpenBSD struct bwfm_escan_params_v2.
#[repr(C, packed)]
#[derive(Clone, Copy, Debug)]
pub struct BwfmEscanParamsV2 {
    pub version: u32,
    pub action: u16,
    pub sync_id: u16,
    pub scan_params_ver: u16,
    pub scan_params_len: u16,
    pub ssid_len: u32,
    pub ssid: [u8; 32],
    pub bssid: [u8; 6],
    pub bss_type: u8,
    pub pad: u8,
    pub scan_type: u32,
    pub nprobes: u32,
    pub active_time: u32,
    pub passive_time: u32,
    pub home_time: u32,
    pub channel_num: u32,
}

impl BwfmEscanParamsV2 {
    pub fn new_all_channel(sync_id: u16, scan_type: u8) -> Self {
        Self {
            version: BWFM_ESCAN_REQ_VERSION_V2.to_le(),
            action: WL_ESCAN_ACTION_START.to_le(),
            sync_id: sync_id.to_le(),
            scan_params_ver: 2u16.to_le(),
            scan_params_len: 80u16.to_le(),
            ssid_len: 0,
            ssid: [0u8; 32],
            bssid: [0xff; 6],
            bss_type: DOT11_BSSTYPE_ANY,
            pad: 0,
            scan_type: (scan_type as u32).to_le(),
            nprobes: 0xffffffffu32.to_le(),
            active_time: 0xffffffffu32.to_le(),
            passive_time: 0xffffffffu32.to_le(),
            home_time: 0xffffffffu32.to_le(),
            channel_num: 0,
        }
    }

    pub fn to_bytes(&self) -> [u8; 80] {
        let mut buf = [0u8; 80];
        unsafe {
            core::ptr::copy_nonoverlapping(
                self as *const Self as *const u8,
                buf.as_mut_ptr(),
                80,
            );
        }
        buf
    }
}

/// Broadcom WPA Pre-Shared Key structure (68 bytes).
/// Ported from wsec_pmk_t in wlioctl.h.
#[repr(C, packed)]
#[derive(Clone, Copy, Debug)]
pub struct BwfmWsecPmk {
    pub key_len: u16,
    pub flags: u16,
    pub key: [u8; 64],
}

impl BwfmWsecPmk {
    pub fn new(psk: &str) -> Result<Self, &'static str> {
        let bytes = psk.as_bytes();
        if bytes.len() < 8 || bytes.len() > 63 {
            return Err("WPA PSK passphrase must be between 8 and 63 ASCII characters");
        }
        let mut key = [0u8; 64];
        key[..bytes.len()].copy_from_slice(bytes);
        Ok(Self {
            key_len: (bytes.len() as u16).to_le(),
            flags: BWFM_WSEC_PASSPHRASE.to_le(),
            key,
        })
    }

    pub fn to_bytes(&self) -> [u8; 68] {
        let mut buf = [0u8; 68];
        unsafe {
            core::ptr::copy_nonoverlapping(
                self as *const Self as *const u8,
                buf.as_mut_ptr(),
                68,
            );
        }
        buf
    }
}

/// Broadcom SSID configuration structure (36 bytes).
/// Ported from wlc_ssid_t in wlioctl.h.
#[repr(C, packed)]
#[derive(Clone, Copy, Debug)]
pub struct BwfmSsid {
    pub len: u32,
    pub ssid: [u8; 32],
}

impl BwfmSsid {
    pub fn new(ssid: &str) -> Result<Self, &'static str> {
        let bytes = ssid.as_bytes();
        if bytes.is_empty() || bytes.len() > 32 {
            return Err("SSID must be between 1 and 32 bytes");
        }
        let mut arr = [0u8; 32];
        arr[..bytes.len()].copy_from_slice(bytes);
        Ok(Self {
            len: (bytes.len() as u32).to_le(),
            ssid: arr,
        })
    }

    pub fn to_bytes(&self) -> [u8; 36] {
        let mut buf = [0u8; 36];
        unsafe {
            core::ptr::copy_nonoverlapping(
                self as *const Self as *const u8,
                buf.as_mut_ptr(),
                36,
            );
        }
        buf
    }
}

/// Broadcom 12-byte regulatory country code structure.
/// Ported from OpenBSD struct bwfm_country in bwfm.c.
#[repr(C, packed)]
#[derive(Clone, Copy, Debug)]
pub struct BwfmCountry {
    pub ccode0: [u8; 4],
    pub rev: i32,
    pub ccode1: [u8; 4],
}

impl BwfmCountry {
    pub fn new(country: &str, rev: i32) -> Self {
        let mut c0 = [0u8; 4];
        let mut c1 = [0u8; 4];
        let bytes = country.as_bytes();
        let copy_len = bytes.len().min(3);
        c0[..copy_len].copy_from_slice(&bytes[..copy_len]);
        c1[..copy_len].copy_from_slice(&bytes[..copy_len]);
        Self {
            ccode0: c0,
            rev: rev.to_le(),
            ccode1: c1,
        }
    }

    pub fn to_bytes(&self) -> [u8; 12] {
        let mut buf = [0u8; 12];
        unsafe {
            core::ptr::copy_nonoverlapping(
                self as *const Self as *const u8,
                buf.as_mut_ptr(),
                12,
            );
        }
        buf
    }
}

/// Parse /etc/net/wifi.toml configuration format:
/// ssid = "..."
/// psk = "..."
pub fn parse_wifi_config(content: &str) -> Result<(String, String), &'static str> {
    let mut ssid = None;
    let mut psk = None;

    for line in content.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') || line.starts_with("//") {
            continue;
        }

        if let Some((key, val)) = line.split_once('=') {
            let key = key.trim();
            let val = val.trim().trim_matches('"').trim_matches('\'');
            if key == "ssid" {
                ssid = Some(val.to_string());
            } else if key == "psk" {
                psk = Some(val.to_string());
            }
        }
    }

    match (ssid, psk) {
        (Some(s), Some(p)) if !s.is_empty() => Ok((s, p)),
        (None, _) => Err("missing 'ssid' in wifi.toml"),
        (_, None) => Err("missing 'psk' in wifi.toml"),
        _ => Err("empty 'ssid' in wifi.toml"),
    }
}

/// Convert Broadcom chanspec to primary 20 MHz channel number.
/// Ported from OpenBSD bwfm_spec2chan / bwfm_spec2chan_d11ac / bwfm_spec2chan_d11n.
pub fn chanspec_to_channel(chanspec: u16) -> u8 {
    let chan = (chanspec & 0xff) as u8;

    // Check 11ac channel bandwidth and sideband
    let bw = chanspec & (0x7 << 11);
    let sb = chanspec & (0x7 << 8);
    if bw == (0x3 << 11) {
        // 40 MHz
        match sb {
            0x000 => chan.saturating_sub(2), // LLL: lower
            0x100 => chan.saturating_add(2), // LLU: upper
            _ => chan,
        }
    } else if bw == (0x4 << 11) {
        // 80 MHz
        match sb {
            0x000 => chan.saturating_sub(6), // LLL
            0x100 => chan.saturating_sub(2), // LLU
            0x200 => chan.saturating_add(2), // LUL
            0x300 => chan.saturating_add(6), // LUU
            _ => chan,
        }
    } else {
        // 20 MHz or 11n
        let bw_n = chanspec & (0x3 << 10);
        let sb_n = chanspec & (0x3 << 8);
        if bw_n == (0x3 << 10) {
            match sb_n {
                0x100 => chan.saturating_sub(2),
                0x200 => chan.saturating_add(2),
                _ => chan,
            }
        } else {
            chan
        }
    }
}

/// Parsed BCM Event Header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BwfmEventHeader {
    pub event_type: u32,
    pub status: u32,
    pub reason: u32,
    pub auth_type: u32,
    pub datalen: usize,
}

/// Parse an incoming SDPCM event payload (after SDPCM software header).
/// Returns the parsed event header and a slice of the event body (e.g. escan results).
pub fn parse_event_payload(payload: &[u8]) -> Result<(BwfmEventHeader, &[u8]), &'static str> {
    if payload.len() < 4 {
        return Err("payload too short for BCDC header");
    }
    let data_offset = payload[3] as usize;
    let bcdc_hdr_len = 4 + (data_offset << 2);
    if payload.len() < bcdc_hdr_len + 72 {
        return Err("payload too short for bwfm_event header");
    }

    let ev_data = &payload[bcdc_hdr_len..];

    // Check Broadcom OUI 00:10:18 at offset 19..22
    if &ev_data[19..22] != [0x00, 0x10, 0x18] {
        return Err("not a Broadcom event frame (OUI mismatch)");
    }

    // ev_data[24..72] is struct bwfm_event_msg (network byte order / big-endian)
    let event_type = u32::from_be_bytes(ev_data[28..32].try_into().unwrap());
    let status = u32::from_be_bytes(ev_data[32..36].try_into().unwrap());
    let reason = u32::from_be_bytes(ev_data[36..40].try_into().unwrap());
    let auth_type = u32::from_be_bytes(ev_data[40..44].try_into().unwrap());
    let datalen = u32::from_be_bytes(ev_data[44..48].try_into().unwrap()) as usize;

    let hdr = BwfmEventHeader {
        event_type,
        status,
        reason,
        auth_type,
        datalen,
    };

    let event_body = &ev_data[72..];
    Ok((hdr, event_body))
}

/// Parse escan results from an event body.
/// Returns a list of decoded channel numbers (one per BSS record).
/// NOTE: To comply with privacy rules, this NEVER extracts or logs SSID, BSSID, or keys.
pub fn parse_escan_channels(body: &[u8]) -> Result<Vec<u8>, &'static str> {
    if body.len() < 12 {
        return Err("body too short for bwfm_escan_results header");
    }

    let _buflen = u32::from_le_bytes(body[0..4].try_into().unwrap());
    let _version = u32::from_le_bytes(body[4..8].try_into().unwrap());
    let _sync_id = u16::from_le_bytes(body[8..10].try_into().unwrap());
    let bss_count = u16::from_le_bytes(body[10..12].try_into().unwrap()) as usize;

    let mut channels = Vec::with_capacity(bss_count);
    let mut offset = 12;

    while offset + 74 <= body.len() {
        let bss_len = u32::from_le_bytes(body[offset + 4..offset + 8].try_into().unwrap()) as usize;
        if bss_len < 74 || offset + bss_len > body.len() {
            break;
        }
        let chanspec = u16::from_le_bytes(body[offset + 72..offset + 74].try_into().unwrap());
        let chan = chanspec_to_channel(chanspec);
        if chan > 0 {
            channels.push(chan);
        }
        offset += bss_len;
    }

    Ok(channels)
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

    #[test]
    fn test_dcmd_set_formatting() {
        let msg = create_dcmd_set_u32(BWFM_C_UP, 10, 0);
        assert_eq!(msg.len(), 16 + 4);
        let cmd = u32::from_le_bytes(msg[0..4].try_into().unwrap());
        assert_eq!(cmd, BWFM_C_UP);
        let reqid = (u32::from_le_bytes(msg[8..12].try_into().unwrap()) >> 16) as u16;
        assert_eq!(reqid, 10);
        let val = u32::from_le_bytes(msg[16..20].try_into().unwrap());
        assert_eq!(val, 0);
    }

    #[test]
    fn test_event_mask_builder() {
        let mask = build_event_mask(&[BWFM_E_AUTH, BWFM_E_IF, BWFM_E_ESCAN_RESULT]);
        assert_eq!(mask.len(), 18);
        assert_ne!(mask[BWFM_E_AUTH as usize / 8] & (1 << (BWFM_E_AUTH % 8)), 0);
        assert_ne!(mask[BWFM_E_IF as usize / 8] & (1 << (BWFM_E_IF % 8)), 0);
        assert_ne!(mask[BWFM_E_ESCAN_RESULT as usize / 8] & (1 << (BWFM_E_ESCAN_RESULT % 8)), 0);
        assert_eq!(mask[BWFM_E_DEAUTH as usize / 8] & (1 << (BWFM_E_DEAUTH % 8)), 0);
    }

    #[test]
    fn test_escan_params_sizes() {
        let p0 = BwfmEscanParamsV0::new_all_channel(0x1234, BWFM_SCANTYPE_PASSIVE);
        let bytes0 = p0.to_bytes();
        assert_eq!(bytes0.len(), 72);
        assert_eq!(core::mem::size_of::<BwfmEscanParamsV0>(), 72);

        let p2 = BwfmEscanParamsV2::new_all_channel(0x1234, BWFM_SCANTYPE_PASSIVE);
        let bytes2 = p2.to_bytes();
        assert_eq!(bytes2.len(), 80);
        assert_eq!(core::mem::size_of::<BwfmEscanParamsV2>(), 80);
    }

    #[test]
    fn test_chanspec_to_channel() {
        assert_eq!(chanspec_to_channel(1), 1);
        assert_eq!(chanspec_to_channel(6), 6);
        assert_eq!(chanspec_to_channel(11), 11);
        assert_eq!(chanspec_to_channel(36), 36);
        assert_eq!(chanspec_to_channel(149), 149);

        // 40 MHz channel (e.g. channel 38 lower -> 36)
        let chanspec_40mhz_lower = 38 | (0x3 << 11) | (0x0 << 8);
        assert_eq!(chanspec_to_channel(chanspec_40mhz_lower), 36);

        // 40 MHz channel (e.g. channel 38 upper -> 40)
        let chanspec_40mhz_upper = 38 | (0x3 << 11) | (0x1 << 8);
        assert_eq!(chanspec_to_channel(chanspec_40mhz_upper), 40);
    }

    #[test]
    fn test_parse_event_payload_and_escan() {
        // Construct dummy BCDC header (4 bytes) + bwfm_event (72 bytes) + escan_results
        let mut frame = vec![0u8; 4 + 72];
        frame[3] = 0; // data_offset = 0 -> bcdc_hdr_len = 4

        let ev_start = 4;
        // Broadcom OUI at ev_start + 19..22
        frame[ev_start + 19..ev_start + 22].copy_from_slice(&[0x00, 0x10, 0x18]);
        // usr_subtype at ev_start + 22..24
        frame[ev_start + 22..ev_start + 24].copy_from_slice(&1u16.to_be_bytes());
        // event_type = BWFM_E_ESCAN_RESULT (69)
        frame[ev_start + 28..ev_start + 32].copy_from_slice(&69u32.to_be_bytes());
        // status = BWFM_E_STATUS_PARTIAL (8)
        frame[ev_start + 32..ev_start + 36].copy_from_slice(&8u32.to_be_bytes());
        // datalen = 12 + 80 + 80 = 172
        frame[ev_start + 44..ev_start + 48].copy_from_slice(&172u32.to_be_bytes());

        // Escan results header: buflen (172), version (1), sync_id (0x1234), bss_count (2)
        frame.extend_from_slice(&172u32.to_le_bytes());
        frame.extend_from_slice(&1u32.to_le_bytes());
        frame.extend_from_slice(&0x1234u16.to_le_bytes());
        frame.extend_from_slice(&2u16.to_le_bytes());

        // BSS 1: length 80, chanspec = 6
        let mut bss1 = vec![0u8; 80];
        bss1[4..8].copy_from_slice(&80u32.to_le_bytes());
        bss1[72..74].copy_from_slice(&6u16.to_le_bytes());
        frame.extend_from_slice(&bss1);

        // BSS 2: length 80, chanspec = 36
        let mut bss2 = vec![0u8; 80];
        bss2[4..8].copy_from_slice(&80u32.to_le_bytes());
        bss2[72..74].copy_from_slice(&36u16.to_le_bytes());
        frame.extend_from_slice(&bss2);

        let (hdr, body) = parse_event_payload(&frame).expect("parse event payload");
        assert_eq!(hdr.event_type, BWFM_E_ESCAN_RESULT);
        assert_eq!(hdr.status, BWFM_E_STATUS_PARTIAL);

        let channels = parse_escan_channels(body).expect("parse escan channels");
        assert_eq!(channels, vec![6, 36]);
    }

    #[test]
    fn test_wsec_pmk_and_ssid_structs() {
        let pmk = BwfmWsecPmk::new("SecretKey123").expect("pmk new");
        let pmk_bytes = pmk.to_bytes();
        assert_eq!(pmk_bytes.len(), 68);
        assert_eq!(u16::from_le(pmk.key_len), 12);
        assert_eq!(u16::from_le(pmk.flags), BWFM_WSEC_PASSPHRASE);
        assert_eq!(&pmk.key[..12], b"SecretKey123");

        let ssid = BwfmSsid::new("RedoxWifi").expect("ssid new");
        let ssid_bytes = ssid.to_bytes();
        assert_eq!(ssid_bytes.len(), 36);
        assert_eq!(u32::from_le(ssid.len), 9);
        assert_eq!(&ssid.ssid[..9], b"RedoxWifi");

        let country = BwfmCountry::new("US", 0);
        let country_bytes = country.to_bytes();
        assert_eq!(country_bytes.len(), 12);
        assert_eq!(&country.ccode0[..2], b"US");
        assert_eq!(&country.ccode1[..2], b"US");
    }

    #[test]
    fn test_parse_wifi_config() {
        let sample = r#"
# Sample wifi config
ssid = "TestSSID"
psk = "SuperSecretPassword"
"#;
        let (s, p) = parse_wifi_config(sample).expect("parse config");
        assert_eq!(s, "TestSSID");
        assert_eq!(p, "SuperSecretPassword");
    }
}
