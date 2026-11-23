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
pub const BWFM_C_SET_PROMISC: u32 = 10;
pub const BWFM_C_GET_RATE: u32 = 12;
pub const BWFM_C_GET_INFRA: u32 = 19;
pub const BWFM_C_SET_INFRA: u32 = 20;
pub const BWFM_C_GET_AUTH: u32 = 21;
pub const BWFM_C_SET_AUTH: u32 = 22;
pub const BWFM_C_GET_BSSID: u32 = 23;
pub const BWFM_C_GET_SSID: u32 = 25;
pub const BWFM_C_SET_SSID: u32 = 26;
pub const BWFM_C_GET_CHANNEL: u32 = 29;
pub const BWFM_C_SET_KEY: u32 = 45;
pub const BWFM_C_GET_PM: u32 = 85;
pub const BWFM_C_SET_PM: u32 = 86;
pub const BWFM_C_SET_AP: u32 = 118;
pub const BWFM_C_GET_RSSI: u32 = 127;
pub const BWFM_C_GET_WSEC: u32 = 133;
pub const BWFM_C_SET_WSEC: u32 = 134;
pub const BWFM_C_GET_BANDLIST: u32 = 140;
pub const BWFM_C_GET_BAND: u32 = 141;
pub const BWFM_C_SET_BAND: u32 = 142;
pub const BWFM_C_SET_WPA_AUTH: u32 = 165;
pub const BWFM_C_SET_SCAN_CHANNEL_TIME: u32 = 185;
pub const BWFM_C_SET_SCAN_UNASSOC_TIME: u32 = 187;
pub const BWFM_C_SET_SCAN_PASSIVE_TIME: u32 = 258;
pub const BWFM_C_GET_VAR: u32 = 262;
pub const BWFM_C_SET_VAR: u32 = 263;
pub const BWFM_C_SET_WSEC_PMK: u32 = 268;

// Power management modes
pub const BWFM_PM_CAM: u32 = 0; // Constantly Awake Mode (no power save)
pub const BWFM_PM_PS: u32 = 1;  // Power Save mode
pub const BWFM_PM_FAST_PS: u32 = 2; // Fast Power Save mode

// Band selection modes (WLC_GET_BAND / WLC_SET_BAND)
pub const BWFM_BAND_AUTO: u32 = 0; // Dual-band Auto
pub const BWFM_BAND_5G: u32 = 1;   // 5 GHz only
pub const BWFM_BAND_2G: u32 = 2;   // 2.4 GHz only
pub const BWFM_BAND_ALL: u32 = 3;

// Join preference band constants
pub const BWFM_JOIN_PREF_RSSI: u8 = 1;
pub const BWFM_JOIN_PREF_WPA: u8 = 2;
pub const BWFM_JOIN_PREF_BAND: u8 = 3;
pub const BWFM_JOIN_PREF_RSSI_DELTA: u8 = 4;

// Security and authentication modes
pub const BWFM_AUTH_OPEN: u32 = 0;
pub const BWFM_WSEC_NONE: u32 = 0;
pub const BWFM_WSEC_WEP: u32 = 1;
pub const BWFM_WSEC_TKIP: u32 = 2;
pub const BWFM_WSEC_AES: u32 = 4;
pub const BWFM_CRYPTO_ALGO_AES_CCM: u32 = 4;
pub const BWFM_WSEC_PRIMARY_KEY: u32 = 1 << 1;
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
pub const BWFM_E_START: u32 = 2;
pub const BWFM_E_AUTH: u32 = 3;
pub const BWFM_E_AUTH_IND: u32 = 4;
pub const BWFM_E_DEAUTH: u32 = 5;
pub const BWFM_E_DEAUTH_IND: u32 = 6;
pub const BWFM_E_ASSOC: u32 = 7;
pub const BWFM_E_ASSOC_IND: u32 = 8;
pub const BWFM_E_REASSOC: u32 = 9;
pub const BWFM_E_REASSOC_IND: u32 = 10;
pub const BWFM_E_DISASSOC: u32 = 11;
pub const BWFM_E_DISASSOC_IND: u32 = 12;
pub const BWFM_E_LINK: u32 = 16;
pub const BWFM_E_MIC_ERROR: u32 = 17;
pub const BWFM_E_ROAM: u32 = 19;
pub const BWFM_E_TXFAIL: u32 = 20;
pub const BWFM_E_PMKID_CACHE: u32 = 21;
pub const BWFM_E_EAPOL_MSG: u32 = 25;
pub const BWFM_E_SCAN_COMPLETE: u32 = 26;
pub const BWFM_E_BCNLOST_MSG: u32 = 31;
pub const BWFM_E_RADIO: u32 = 40;
pub const BWFM_E_PSM_WATCHDOG: u32 = 41;
pub const BWFM_E_ICV_ERROR: u32 = 49;
pub const BWFM_E_UNICAST_DECODE_ERROR: u32 = 50;
pub const BWFM_E_MULTICAST_DECODE_ERROR: u32 = 51;
pub const BWFM_E_IF: u32 = 54;
pub const BWFM_E_RSSI: u32 = 56;
pub const BWFM_E_ESCAN_RESULT: u32 = 69;
pub const BWFM_E_LAST: u32 = 139;

/// Return human-readable name for an 802.11 firmware event code.
pub fn event_name(event: u32) -> &'static str {
    match event {
        BWFM_E_SET_SSID => "SET_SSID",
        BWFM_E_JOIN => "JOIN",
        BWFM_E_START => "START",
        BWFM_E_AUTH => "AUTH",
        BWFM_E_AUTH_IND => "AUTH_IND",
        BWFM_E_DEAUTH => "DEAUTH",
        BWFM_E_DEAUTH_IND => "DEAUTH_IND",
        BWFM_E_ASSOC => "ASSOC",
        BWFM_E_ASSOC_IND => "ASSOC_IND",
        BWFM_E_REASSOC => "REASSOC",
        BWFM_E_REASSOC_IND => "REASSOC_IND",
        BWFM_E_DISASSOC => "DISASSOC",
        BWFM_E_DISASSOC_IND => "DISASSOC_IND",
        BWFM_E_LINK => "LINK",
        BWFM_E_MIC_ERROR => "MIC_ERROR",
        BWFM_E_ROAM => "ROAM",
        BWFM_E_TXFAIL => "TXFAIL",
        BWFM_E_PMKID_CACHE => "PMKID_CACHE",
        BWFM_E_EAPOL_MSG => "EAPOL_MSG",
        BWFM_E_SCAN_COMPLETE => "SCAN_COMPLETE",
        BWFM_E_BCNLOST_MSG => "BCNLOST_MSG",
        BWFM_E_RADIO => "RADIO",
        BWFM_E_PSM_WATCHDOG => "PSM_WATCHDOG",
        BWFM_E_ICV_ERROR => "ICV_ERROR",
        BWFM_E_UNICAST_DECODE_ERROR => "UNICAST_DECODE_ERROR",
        BWFM_E_MULTICAST_DECODE_ERROR => "MULTICAST_DECODE_ERROR",
        BWFM_E_IF => "IF",
        BWFM_E_RSSI => "RSSI",
        BWFM_E_ESCAN_RESULT => "ESCAN_RESULT",
        _ => "OTHER",
    }
}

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

/// Create a BCDC DCMD message buffer for a GET command with an SCB (MAC address) parameter,
/// such as BWFM_C_GET_RSSI.
/// The input payload consists of struct bwfm_scb_val:
///   val: i32 (0 on input, populated with RSSI in dBm on output)
///   ea: [u8; 6] (MAC address / BSSID)
///   pad: [u8; 2] (alignment to 12 bytes)
pub fn create_scb_dcmd_get(cmd: u32, reqid: u16, bssid: [u8; 6]) -> Vec<u8> {
    create_scb_dcmd_get_len(cmd, reqid, bssid, 12)
}

/// Create a BCDC DCMD message buffer for a GET command with an SCB parameter of arbitrary length.
pub fn create_scb_dcmd_get_len(cmd: u32, reqid: u16, bssid: [u8; 6], len: usize) -> Vec<u8> {
    let mut payload = vec![0u8; len];
    if payload.len() >= 10 {
        payload[4..10].copy_from_slice(&bssid);
    }
    let hdr = BcdcDcmdHeader::new_get(cmd, reqid, 0, len as u32);
    let mut buf = Vec::with_capacity(16 + len);
    buf.extend_from_slice(&hdr.cmd.to_ne_bytes());
    buf.extend_from_slice(&hdr.len.to_ne_bytes());
    buf.extend_from_slice(&hdr.flags.to_ne_bytes());
    buf.extend_from_slice(&hdr.status.to_ne_bytes());
    buf.extend_from_slice(&payload);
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

/// Return human-readable name for a BCDC DCMD command ID.
pub fn dcmd_name(cmd: u32) -> &'static str {
    match cmd {
        BWFM_C_GET_VERSION => "BWFM_C_GET_VERSION",
        BWFM_C_UP => "BWFM_C_UP",
        BWFM_C_DOWN => "BWFM_C_DOWN",
        BWFM_C_SET_PROMISC => "BWFM_C_SET_PROMISC",
        BWFM_C_GET_RATE => "BWFM_C_GET_RATE",
        BWFM_C_GET_INFRA => "BWFM_C_GET_INFRA",
        BWFM_C_SET_INFRA => "BWFM_C_SET_INFRA",
        BWFM_C_GET_AUTH => "BWFM_C_GET_AUTH",
        BWFM_C_SET_AUTH => "BWFM_C_SET_AUTH",
        BWFM_C_GET_BSSID => "BWFM_C_GET_BSSID",
        BWFM_C_GET_SSID => "BWFM_C_GET_SSID",
        BWFM_C_SET_SSID => "BWFM_C_SET_SSID",
        BWFM_C_GET_CHANNEL => "BWFM_C_GET_CHANNEL",
        BWFM_C_GET_PM => "BWFM_C_GET_PM",
        BWFM_C_SET_PM => "BWFM_C_SET_PM",
        BWFM_C_SET_AP => "BWFM_C_SET_AP",
        BWFM_C_GET_RSSI => "BWFM_C_GET_RSSI",
        BWFM_C_GET_WSEC => "BWFM_C_GET_WSEC",
        BWFM_C_SET_WSEC => "BWFM_C_SET_WSEC",
        BWFM_C_GET_BANDLIST => "BWFM_C_GET_BANDLIST",
        BWFM_C_GET_BAND => "BWFM_C_GET_BAND",
        BWFM_C_SET_BAND => "BWFM_C_SET_BAND",
        BWFM_C_SET_WPA_AUTH => "BWFM_C_SET_WPA_AUTH",
        BWFM_C_SET_SCAN_CHANNEL_TIME => "BWFM_C_SET_SCAN_CHANNEL_TIME",
        BWFM_C_SET_SCAN_UNASSOC_TIME => "BWFM_C_SET_SCAN_UNASSOC_TIME",
        BWFM_C_SET_SCAN_PASSIVE_TIME => "BWFM_C_SET_SCAN_PASSIVE_TIME",
        BWFM_C_GET_VAR => "BWFM_C_GET_VAR",
        BWFM_C_SET_VAR => "BWFM_C_SET_VAR",
        BWFM_C_SET_WSEC_PMK => "BWFM_C_SET_WSEC_PMK",
        _ => "BWFM_C_UNKNOWN",
    }
}

/// Return Broadcom BCME_* status name for an error code.
pub fn status_name(status: u32) -> &'static str {
    match status as i32 {
        0 => "BCME_OK",
        -1 => "BCME_ERROR",
        -2 => "BCME_BADARG",
        -3 => "BCME_BADOPTION",
        -4 => "BCME_NOTUP",
        -5 => "BCME_NOTDOWN",
        -6 => "BCME_NOTAP",
        -7 => "BCME_NOTSTA",
        -8 => "BCME_BADKEYIDX",
        -9 => "BCME_RADIOOFF",
        -10 => "BCME_NOTBANDLOCKED",
        -11 => "BCME_NOCLK",
        -12 => "BCME_BADRATESET",
        -13 => "BCME_BADBAND",
        -14 => "BCME_BUFTOOSHORT",
        -15 => "BCME_BUFTOOLONG",
        -16 => "BCME_BUSY",
        -17 => "BCME_NOTASSOCIATED",
        -18 => "BCME_BADSSIDLEN",
        -19 => "BCME_OUTOFRANGECHAN",
        -20 => "BCME_BADCHAN",
        -21 => "BCME_BADADDR",
        -22 => "BCME_NORESOURCE",
        -23 => "BCME_UNSUPPORTED",
        -24 => "BCME_SCANINPROG",
        -25 => "BCME_NOTFOUND",
        _ => "BCME_OTHER",
    }
}

/// Helper to set an integer via a DCMD SET command (ioctl).
pub fn create_dcmd_set_u32(cmd: u32, reqid: u16, val: u32) -> Vec<u8> {
    create_dcmd_set(cmd, reqid, &val.to_le_bytes())
}

/// Create a BCDC DCMD message buffer for setting a BSS-specific firmware variable (bsscfg:name).
/// Buffer format: "bsscfg:<name>\0" + bssidx (4 bytes le) + data payload.
pub fn create_bsscfg_iovar_set(name: &str, reqid: u16, bssidx: u32, data: &[u8]) -> Vec<u8> {
    let full_name = if name.starts_with("bsscfg:") {
        name.to_string()
    } else {
        format!("bsscfg:{name}")
    };
    let name_bytes = full_name.as_bytes();
    let payload_len = name_bytes.len() + 1 + 4 + data.len();
    let hdr = BcdcDcmdHeader::new_set(BWFM_C_SET_VAR, reqid, 0, payload_len as u32);

    let mut buf = Vec::with_capacity(16 + payload_len);
    buf.extend_from_slice(&hdr.cmd.to_ne_bytes());
    buf.extend_from_slice(&hdr.len.to_ne_bytes());
    buf.extend_from_slice(&hdr.flags.to_ne_bytes());
    buf.extend_from_slice(&hdr.status.to_ne_bytes());

    buf.extend_from_slice(name_bytes);
    buf.push(0); // NUL terminator
    buf.extend_from_slice(&bssidx.to_le_bytes());
    buf.extend_from_slice(data);
    buf
}

/// Helper to set an integer via a BSS-specific iovar (bsscfg:name with BSS index).
pub fn create_bsscfg_iovar_set_u32(name: &str, reqid: u16, bssidx: u32, val: u32) -> Vec<u8> {
    create_bsscfg_iovar_set(name, reqid, bssidx, &val.to_le_bytes())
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

/// Broadcom WPA Pre-Shared Key structure (68 bytes Broadcom, 70 bytes OpenBSD).
/// Ported from wsec_pmk_t in wlioctl.h (68 bytes) and struct bwfm_wsec_pmk in OpenBSD bwfmreg.h (70 bytes).
#[repr(C, packed)]
#[derive(Clone, Copy, Debug)]
pub struct BwfmWsecPmk {
    pub key_len: u16,
    pub flags: u16,
    pub key: [u8; 65],
    pub _pad: u8,
}

impl BwfmWsecPmk {
    pub fn new(psk: &str) -> Result<Self, &'static str> {
        let bytes = psk.as_bytes();
        if bytes.len() == 64 && bytes.iter().all(|b| b.is_ascii_hexdigit()) {
            let mut key = [0u8; 65];
            key[..64].copy_from_slice(bytes);
            Ok(Self {
                key_len: 64u16.to_le(),
                flags: 0u16.to_le(),
                key,
                _pad: 0,
            })
        } else if bytes.len() >= 8 && bytes.len() <= 63 {
            let mut key = [0u8; 65];
            key[..bytes.len()].copy_from_slice(bytes);
            Ok(Self {
                key_len: (bytes.len() as u16).to_le(),
                flags: BWFM_WSEC_PASSPHRASE.to_le(),
                key,
                _pad: 0,
            })
        } else {
            Err("WPA PSK must be an 8-63 character passphrase or a 64-hex-digit PMK")
        }
    }

    /// Return true if this key is a raw 64-hex-digit PMK rather than a passphrase.
    pub fn is_pmk(&self) -> bool {
        let flags = u16::from_le(self.flags);
        flags & BWFM_WSEC_PASSPHRASE == 0
    }

    /// Return key type label for logging ("pmk" or "passphrase").
    pub fn key_type(&self) -> &'static str {
        if self.is_pmk() {
            "pmk"
        } else {
            "passphrase"
        }
    }

    /// Return 68-byte Broadcom wsec_pmk_t layout (key_len[2] + flags[2] + key[64]).
    pub fn to_bytes_broadcom(&self) -> [u8; 68] {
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

    /// Return 70-byte OpenBSD struct bwfm_wsec_pmk layout (key_len[2] + flags[2] + key[65] + pad[1]).
    pub fn to_bytes_openbsd(&self) -> [u8; 70] {
        let mut buf = [0u8; 70];
        unsafe {
            core::ptr::copy_nonoverlapping(
                self as *const Self as *const u8,
                buf.as_mut_ptr(),
                70,
            );
        }
        buf
    }

    pub fn to_bytes(&self) -> [u8; 68] {
        self.to_bytes_broadcom()
    }
}

/// Broadcom / Cypress WSEC key structure (164 bytes).
/// Matches `struct bwfm_wsec_key` in OpenBSD bwfmreg.h / Broadcom FullMAC firmware.
#[repr(C, packed)]
#[derive(Clone, Copy, Debug)]
pub struct BwfmWsecKey {
    pub index: u32,
    pub len: u32,
    pub data: [u8; 32],
    pub pad_1: [u32; 18],
    pub algo: u32,
    pub flags: u32,
    pub pad_2: [u32; 3],
    pub iv_initialized: u32,
    pub pad_3: u32,
    pub rxiv_hi: u32,
    pub rxiv_lo: u16,
    pub rxiv_pad: u16,
    pub pad_5: [u32; 2],
    pub ea: [u8; 6],
    pub _pad_end: [u8; 2],
}

impl BwfmWsecKey {
    /// Create a pairwise key configuration (index 0, algo AES-CCM, AP MAC).
    pub fn new_pairwise(ap_mac: [u8; 6], tk: &[u8; 16]) -> Self {
        let mut key = Self::zeroed();
        key.index = 0u32.to_le();
        key.len = 16u32.to_le();
        key.data[..16].copy_from_slice(tk);
        key.algo = BWFM_CRYPTO_ALGO_AES_CCM.to_le();
        key.flags = 0u32.to_le();
        key.ea = ap_mac;
        key
    }

    /// Create a group key configuration (index 1..3, algo AES-CCM, primary key, broadcast MAC).
    pub fn new_group(gtk_id: u8, gtk: &[u8; 16]) -> Self {
        let mut key = Self::zeroed();
        key.index = (gtk_id as u32).to_le();
        key.len = 16u32.to_le();
        key.data[..16].copy_from_slice(gtk);
        key.algo = BWFM_CRYPTO_ALGO_AES_CCM.to_le();
        key.flags = BWFM_WSEC_PRIMARY_KEY.to_le();
        key
    }

    fn zeroed() -> Self {
        Self {
            index: 0,
            len: 0,
            data: [0u8; 32],
            pad_1: [0u32; 18],
            algo: 0,
            flags: 0,
            pad_2: [0u32; 3],
            iv_initialized: 0,
            pad_3: 0,
            rxiv_hi: 0,
            rxiv_lo: 0,
            rxiv_pad: 0,
            pad_5: [0u32; 2],
            ea: [0u8; 6],
            _pad_end: [0u8; 2],
        }
    }

    pub fn to_bytes(&self) -> Vec<u8> {
        let size = std::mem::size_of::<Self>();
        let ptr = self as *const Self as *const u8;
        unsafe { std::slice::from_raw_parts(ptr, size) }.to_vec()
    }
}

/// Create a BCDC set request for iovar "wsec_key".
pub fn create_wsec_key_set(reqid: u16, key: &BwfmWsecKey) -> Vec<u8> {
    create_iovar_set("wsec_key", reqid, &key.to_bytes())
}

/// Create a BCDC set request for DCMD BWFM_C_SET_KEY (45).
pub fn create_wsec_key_dcmd(reqid: u16, key: &BwfmWsecKey) -> Vec<u8> {
    create_dcmd_set(BWFM_C_SET_KEY, reqid, &key.to_bytes())
}

/// Broadcom SSID configuration structure (36 bytes).
/// Ported from wlc_ssid_t in wlioctl.h and struct bwfm_ssid in OpenBSD bwfmreg.h.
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

/// Broadcom association parameters structure (12 bytes without channel list).
/// Ported from struct bwfm_assoc_params in OpenBSD bwfmreg.h.
#[repr(C, packed)]
#[derive(Clone, Copy, Debug)]
pub struct BwfmAssocParams {
    pub bssid: [u8; 6],
    pub pad: u16,
    pub chanspec_num: u32,
}

impl BwfmAssocParams {
    pub fn new_any() -> Self {
        Self {
            bssid: [0xff; 6],
            pad: 0,
            chanspec_num: 0,
        }
    }

    pub fn new_bssid(bssid: [u8; 6]) -> Self {
        Self {
            bssid,
            pad: 0,
            chanspec_num: 0,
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

/// Broadcom join parameters structure (48 bytes: 36-byte SSID + 12-byte assoc params).
/// Ported from struct bwfm_join_params in OpenBSD bwfmreg.h and wl_join_params_t in wlioctl.h.
#[repr(C, packed)]
#[derive(Clone, Copy, Debug)]
pub struct BwfmJoinParams {
    pub ssid: BwfmSsid,
    pub assoc: BwfmAssocParams,
}

impl BwfmJoinParams {
    pub fn new(ssid: &str) -> Result<Self, &'static str> {
        let ssid_struct = BwfmSsid::new(ssid)?;
        Ok(Self {
            ssid: ssid_struct,
            assoc: BwfmAssocParams::new_any(),
        })
    }

    pub fn with_bssid(ssid: &str, bssid: [u8; 6]) -> Result<Self, &'static str> {
        let ssid_struct = BwfmSsid::new(ssid)?;
        Ok(Self {
            ssid: ssid_struct,
            assoc: BwfmAssocParams::new_bssid(bssid),
        })
    }

    pub fn to_bytes(&self) -> [u8; 48] {
        let mut buf = [0u8; 48];
        unsafe {
            core::ptr::copy_nonoverlapping(
                self as *const Self as *const u8,
                buf.as_mut_ptr(),
                48,
            );
        }
        buf
    }
}

/// Create serialized join parameters buffer with SSID, optional BSSID, and optional chanspec.
/// If chanspec is specified, chanspec_num = 1 and the 16-bit chanspec is appended to the assoc params.
pub fn create_join_buf(ssid: &str, bssid: Option<[u8; 6]>, chanspec: Option<u16>) -> Result<Vec<u8>, &'static str> {
    let ssid_struct = BwfmSsid::new(ssid)?;
    let mut buf = Vec::with_capacity(52);
    buf.extend_from_slice(&ssid_struct.to_bytes()); // 36 bytes

    let target_bssid = bssid.unwrap_or([0xff; 6]);
    buf.extend_from_slice(&target_bssid); // 6 bytes
    buf.extend_from_slice(&0u16.to_le_bytes()); // 2 bytes pad

    if let Some(cs) = chanspec {
        buf.extend_from_slice(&1u32.to_le_bytes()); // chanspec_num = 1 (4 bytes)
        buf.extend_from_slice(&cs.to_le_bytes());   // chanspec_list[0] (2 bytes)
        buf.extend_from_slice(&0u16.to_le_bytes()); // pad to 4 bytes (2 bytes)
    } else {
        buf.extend_from_slice(&0u32.to_le_bytes()); // chanspec_num = 0 (4 bytes)
    }
    Ok(buf)
}

/// Create a BCDC DCMD set message buffer for BWFM_C_SET_SSID (26) with optional BSSID and chanspec.
pub fn create_join_dcmd(reqid: u16, ssid: &str, bssid: Option<[u8; 6]>, chanspec: Option<u16>) -> Result<Vec<u8>, &'static str> {
    let join_buf = create_join_buf(ssid, bssid, chanspec)?;
    Ok(create_dcmd_set(BWFM_C_SET_SSID, reqid, &join_buf))
}

/// Create an 8-byte join_pref buffer prioritizing a specific band (e.g. BWFM_BAND_2G).
pub fn create_join_pref_band(band: u8) -> [u8; 8] {
    let mut buf = [0u8; 8];
    // Entry 0: Prefer specified band
    buf[0] = BWFM_JOIN_PREF_BAND;
    buf[1] = 2; // len
    buf[2] = 0; // rssi_gain
    buf[3] = band;
    // Entry 1: RSSI fallback
    buf[4] = BWFM_JOIN_PREF_RSSI;
    buf[5] = 2; // len
    buf[6] = 0; // rssi_gain
    buf[7] = 0; // band auto
    buf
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

/// d11ac chanspec for a plain 20 MHz channel: 2.4 GHz = 0x1000 | ch (ch 6 -> 0x1006),
/// 5 GHz = 0xc000 | 0x1000 | ch (ch 48 -> 0xd030). The scan reports the BSS's operating
/// chanspec (e.g. 0x1904 = 40 MHz, upper side band), which the firmware does not accept
/// as a join channel hint, so joins are restricted to the 20 MHz control channel instead.
pub fn chanspec_20mhz(channel: u8) -> u16 {
    let band: u16 = if channel <= 14 { 0x0000 } else { 0xc000 };
    band | 0x1000 | channel as u16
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
    pub flags: u16,
    pub event_type: u32,
    pub status: u32,
    pub reason: u32,
    pub auth_type: u32,
    pub datalen: usize,
    pub addr: [u8; 6],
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
    let flags = u16::from_be_bytes(ev_data[26..28].try_into().unwrap());
    let event_type = u32::from_be_bytes(ev_data[28..32].try_into().unwrap());
    let status = u32::from_be_bytes(ev_data[32..36].try_into().unwrap());
    let reason = u32::from_be_bytes(ev_data[36..40].try_into().unwrap());
    let auth_type = u32::from_be_bytes(ev_data[40..44].try_into().unwrap());
    let datalen = u32::from_be_bytes(ev_data[44..48].try_into().unwrap()) as usize;
    let mut addr = [0u8; 6];
    addr.copy_from_slice(&ev_data[48..54]);

    let hdr = BwfmEventHeader {
        flags,
        event_type,
        status,
        reason,
        auth_type,
        datalen,
        addr,
    };

    let event_body = &ev_data[72..];
    Ok((hdr, event_body))
}

/// Discovered BSS candidate information from an escan batch.
/// NOTE: SSID and BSSID are stored strictly for internal candidate matching and association,
/// and must NEVER be logged or leaked to obey privacy constraints.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BssCandidate {
    pub ssid: String,
    pub bssid: [u8; 6],
    pub channel: u8,
    pub chanspec: u16,
    pub rssi: i16,
    pub capability: u16,
}

/// Parse escan candidate BSS records from an event body.
pub fn parse_escan_candidates(body: &[u8]) -> Result<Vec<BssCandidate>, &'static str> {
    if body.len() < 12 {
        return Err("body too short for bwfm_escan_results header");
    }

    let _buflen = u32::from_le_bytes(body[0..4].try_into().unwrap());
    let _version = u32::from_le_bytes(body[4..8].try_into().unwrap());
    let _sync_id = u16::from_le_bytes(body[8..10].try_into().unwrap());
    let bss_count = u16::from_le_bytes(body[10..12].try_into().unwrap()) as usize;

    let mut candidates = Vec::with_capacity(bss_count);
    let mut offset = 12;

    while offset + 74 <= body.len() {
        let bss_len = u32::from_le_bytes(body[offset + 4..offset + 8].try_into().unwrap()) as usize;
        if bss_len < 74 || offset + bss_len > body.len() {
            break;
        }

        let mut bssid = [0u8; 6];
        bssid.copy_from_slice(&body[offset + 8..offset + 14]);

        let capability = u16::from_le_bytes(body[offset + 16..offset + 18].try_into().unwrap());

        let ssid_len = body[offset + 18] as usize;
        let ssid = if ssid_len <= 32 && offset + 19 + ssid_len <= body.len() {
            String::from_utf8_lossy(&body[offset + 19..offset + 19 + ssid_len]).into_owned()
        } else {
            String::new()
        };

        let chanspec = u16::from_le_bytes(body[offset + 72..offset + 74].try_into().unwrap());
        let channel = chanspec_to_channel(chanspec);

        let rssi = if offset + 80 <= body.len() {
            i16::from_le_bytes(body[offset + 78..offset + 80].try_into().unwrap())
        } else {
            0
        };

        if channel > 0 {
            candidates.push(BssCandidate {
                ssid,
                bssid,
                channel,
                chanspec,
                rssi,
                capability,
            });
        }
        offset += bss_len;
    }

    Ok(candidates)
}

/// Parse escan results from an event body.
/// Returns a list of decoded channel numbers (one per BSS record).
/// NOTE: To comply with privacy rules, this NEVER extracts or logs SSID, BSSID, or keys.
pub fn parse_escan_channels(body: &[u8]) -> Result<Vec<u8>, &'static str> {
    let candidates = parse_escan_candidates(body)?;
    Ok(candidates.into_iter().map(|c| c.channel).collect())
}

/// Broadcom FullMAC hardware and firmware performance/error statistics counters
/// retrieved via the "counters" iovar (wl_cnt_t / wl_cnt_ver_11_t).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct FirmwareCounters {
    pub version: u16,
    pub length: u16,
    pub txframe: u32,
    pub txbyte: u32,
    pub txretrans: u32,
    pub txerror: u32,
    pub txctl: u32,
    pub rxframe: u32,
    pub rxbyte: u32,
    pub rxerror: u32,
    pub rxctl: u32,
    pub rxnobuf: u32,
    pub rxoflo: u32,
    pub rxbadfcs: u32,
    pub rxcrsglitch: u32,
    pub rxstrt: u32,
    pub rxucast: u32,
    pub rxbcast: u32,
    pub rxmulti: u32,
    pub rxbeacon: u32,
}

impl FirmwareCounters {
    pub fn parse(buf: &[u8]) -> Option<Self> {
        if buf.len() < 4 {
            return None;
        }
        let version = u16::from_le_bytes([buf[0], buf[1]]);
        let length = u16::from_le_bytes([buf[2], buf[3]]);

        let read_u32 = |offset: usize| -> u32 {
            if offset + 4 <= buf.len() {
                u32::from_le_bytes([buf[offset], buf[offset + 1], buf[offset + 2], buf[offset + 3]])
            } else {
                0
            }
        };

        // Offsets in wl_cnt_t / wl_cnt_ver_11_t:
        // tx counters starting at offset 4:
        let txframe = read_u32(4);
        let txbyte = read_u32(8);
        let txretrans = read_u32(12);
        let txerror = read_u32(16);
        let txctl = read_u32(20);

        // rx counters starting at offset 64:
        let rxframe = read_u32(64);
        let rxbyte = read_u32(68);
        let rxerror = read_u32(72);
        let rxctl = read_u32(76);
        let rxnobuf = read_u32(80);
        let rxoflo = read_u32(128);

        // MAC / PHY error and frame counters (from txallfrm offset 196 in wl_cnt_t):
        // Word 19 (offset 196 + 19*4 = 272): rxbadfcs
        // Word 21 (offset 196 + 21*4 = 280): rxcrsglitch
        // Word 22 (offset 196 + 22*4 = 284): rxstrt
        // Word 23 (offset 196 + 23*4 = 288): rxdfrmucastmbss (rxucast data)
        // Word 29 (offset 196 + 29*4 = 312): rxdfrmmcast (rxbcast/multicast data)
        // Word 30 (offset 196 + 30*4 = 316): rxmfrmmcast (multicast mgmt)
        // Word 32 (offset 196 + 32*4 = 324): rxbeaconmbss (beacons received)
        let rxbadfcs = read_u32(272);
        let rxcrsglitch = read_u32(280);
        let rxstrt = read_u32(284);
        let rxucast = read_u32(288);
        let rxbcast = read_u32(312);
        let rxmulti = read_u32(312) + read_u32(316);
        let rxbeacon = read_u32(324);

        Some(Self {
            version,
            length,
            txframe,
            txbyte,
            txretrans,
            txerror,
            txctl,
            rxframe,
            rxbyte,
            rxerror,
            rxctl,
            rxnobuf,
            rxoflo,
            rxbadfcs,
            rxcrsglitch,
            rxstrt,
            rxucast,
            rxbcast,
            rxmulti,
            rxbeacon,
        })
    }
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
        let pmk_bytes_bc = pmk.to_bytes_broadcom();
        assert_eq!(pmk_bytes_bc.len(), 68);
        assert_eq!(u16::from_le(pmk.key_len), 12);
        assert_eq!(u16::from_le(pmk.flags), BWFM_WSEC_PASSPHRASE);
        assert_eq!(&pmk_bytes_bc[4..16], b"SecretKey123");

        let pmk_bytes_obsd = pmk.to_bytes_openbsd();
        assert_eq!(pmk_bytes_obsd.len(), 70);
        assert_eq!(&pmk_bytes_obsd[4..16], b"SecretKey123");

        let ssid = BwfmSsid::new("RedoxWifi").expect("ssid new");
        let ssid_bytes = ssid.to_bytes();
        assert_eq!(ssid_bytes.len(), 36);
        assert_eq!(u32::from_le(ssid.len), 9);
        assert_eq!(&ssid.ssid[..9], b"RedoxWifi");

        let join = BwfmJoinParams::new("RedoxWifi").expect("join new");
        let join_bytes = join.to_bytes();
        assert_eq!(join_bytes.len(), 48);
        assert_eq!(u32::from_le(join.ssid.len), 9);
        assert_eq!(&join.ssid.ssid[..9], b"RedoxWifi");
        assert_eq!(join.assoc.bssid, [0xff; 6]);
        let pad = join.assoc.pad;
        assert_eq!(pad, 0);
        let chanspec_num = join.assoc.chanspec_num;
        assert_eq!(chanspec_num, 0);

        let country = BwfmCountry::new("US", 0);
        let country_bytes = country.to_bytes();
        assert_eq!(country_bytes.len(), 12);
        assert_eq!(&country.ccode0[..2], b"US");
        assert_eq!(&country.ccode1[..2], b"US");
    }

    #[test]
    fn test_bsscfg_iovar_formatting() {
        let req = create_bsscfg_iovar_set_u32("wsec", 15, 0, 4);
        assert_eq!(req.len(), 16 + "bsscfg:wsec\0".len() + 4 + 4);
        let cmd = u32::from_ne_bytes(req[0..4].try_into().unwrap());
        assert_eq!(cmd, BWFM_C_SET_VAR);
        let name_bytes = &req[16..16 + 12];
        assert_eq!(name_bytes, b"bsscfg:wsec\0");
        let bssidx = u32::from_le_bytes(req[28..32].try_into().unwrap());
        assert_eq!(bssidx, 0);
        let val = u32::from_le_bytes(req[32..36].try_into().unwrap());
        assert_eq!(val, 4);
    }

    #[test]
    fn test_wsec_pmk_raw_hex() {
        let hex_pmk = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";
        assert_eq!(hex_pmk.len(), 64);
        let pmk = BwfmWsecPmk::new(hex_pmk).expect("pmk 64-hex");
        assert_eq!(pmk.key_type(), "pmk");
        assert!(pmk.is_pmk());
        let key_len = u16::from_le(pmk.key_len);
        assert_eq!(key_len, 64);
        let flags = u16::from_le(pmk.flags);
        assert_eq!(flags, 0);
        let bytes_bc = pmk.to_bytes_broadcom();
        assert_eq!(bytes_bc.len(), 68);
        assert_eq!(&bytes_bc[4..68], hex_pmk.as_bytes());

        let bytes_obsd = pmk.to_bytes_openbsd();
        assert_eq!(bytes_obsd.len(), 70);
        assert_eq!(&bytes_obsd[4..68], hex_pmk.as_bytes());
        assert_eq!(bytes_obsd[68], 0);

        // Also verify standard 8..=63 passphrase behavior
        let pass = BwfmWsecPmk::new("SecretPassword123").expect("passphrase");
        assert_eq!(pass.key_type(), "passphrase");
        assert!(!pass.is_pmk());
        let pass_flags = u16::from_le(pass.flags);
        assert_eq!(pass_flags, BWFM_WSEC_PASSPHRASE);
        let pass_len = u16::from_le(pass.key_len);
        assert_eq!(pass_len, 17);

        // Reject invalid length or non-hex 64-char string
        assert!(BwfmWsecPmk::new("short").is_err());
        let non_hex_64 = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdeg";
        assert!(BwfmWsecPmk::new(non_hex_64).is_err());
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

    #[test]
    fn test_wsec_key_struct_size() {
        let tk = [0x11u8; 16];
        let ap_mac = [0x00, 0x11, 0x22, 0x33, 0x44, 0x55];
        let pkey = BwfmWsecKey::new_pairwise(ap_mac, &tk);
        let pbytes = pkey.to_bytes();
        assert_eq!(pbytes.len(), 164);
        assert_eq!(core::mem::size_of::<BwfmWsecKey>(), 164);
        assert_eq!(u32::from_le(pkey.index), 0);
        assert_eq!(u32::from_le(pkey.len), 16);
        assert_eq!(&pkey.data[..16], &tk);
        assert_eq!(u32::from_le(pkey.algo), BWFM_CRYPTO_ALGO_AES_CCM);
        assert_eq!(u32::from_le(pkey.flags), 0);
        assert_eq!(pkey.ea, ap_mac);

        let gtk = [0x22u8; 16];
        let gkey = BwfmWsecKey::new_group(1, &gtk);
        let gbytes = gkey.to_bytes();
        assert_eq!(gbytes.len(), 164);
        assert_eq!(u32::from_le(gkey.index), 1);
        assert_eq!(u32::from_le(gkey.len), 16);
        assert_eq!(&gkey.data[..16], &gtk);
        assert_eq!(u32::from_le(gkey.algo), BWFM_CRYPTO_ALGO_AES_CCM);
        assert_eq!(u32::from_le(gkey.flags), BWFM_WSEC_PRIMARY_KEY);
        assert_eq!(gkey.ea, [0u8; 6]);
    }

    #[test]
    fn test_event_name_and_pm_modes() {
        assert_eq!(event_name(BWFM_E_SET_SSID), "SET_SSID");
        assert_eq!(event_name(BWFM_E_LINK), "LINK");
        assert_eq!(event_name(BWFM_E_DEAUTH), "DEAUTH");
        assert_eq!(event_name(BWFM_E_DEAUTH_IND), "DEAUTH_IND");
        assert_eq!(event_name(BWFM_E_DISASSOC), "DISASSOC");
        assert_eq!(event_name(BWFM_E_DISASSOC_IND), "DISASSOC_IND");
        assert_eq!(event_name(BWFM_E_BCNLOST_MSG), "BCNLOST_MSG");
        assert_eq!(event_name(BWFM_E_PSM_WATCHDOG), "PSM_WATCHDOG");
        assert_eq!(event_name(999), "OTHER");

        assert_eq!(BWFM_PM_CAM, 0);
        assert_eq!(BWFM_PM_PS, 1);
        assert_eq!(BWFM_PM_FAST_PS, 2);
        assert_eq!(dcmd_name(BWFM_C_GET_PM), "BWFM_C_GET_PM");
        assert_eq!(dcmd_name(BWFM_C_SET_PM), "BWFM_C_SET_PM");
        assert_eq!(dcmd_name(BWFM_C_GET_CHANNEL), "BWFM_C_GET_CHANNEL");
        assert_eq!(dcmd_name(BWFM_C_GET_RSSI), "BWFM_C_GET_RSSI");
    }

    #[test]
    fn test_firmware_counters_parsing() {
        let mut buf = vec![0u8; 400];
        // version 11, length 400
        buf[0..2].copy_from_slice(&11u16.to_le_bytes());
        buf[2..4].copy_from_slice(&400u16.to_le_bytes());

        // txframe = 100, txbyte = 15000, txerror = 2
        buf[4..8].copy_from_slice(&100u32.to_le_bytes());
        buf[8..12].copy_from_slice(&15000u32.to_le_bytes());
        buf[16..20].copy_from_slice(&2u32.to_le_bytes());

        // rxframe = 250, rxerror = 5, rxoflo = 1
        buf[64..68].copy_from_slice(&250u32.to_le_bytes());
        buf[72..76].copy_from_slice(&5u32.to_le_bytes());
        buf[128..132].copy_from_slice(&1u32.to_le_bytes());

        // rxbadfcs = 3, rxcrsglitch = 12, rxstrt = 300, rxucast = 450
        buf[272..276].copy_from_slice(&3u32.to_le_bytes());
        buf[280..284].copy_from_slice(&12u32.to_le_bytes());
        buf[284..288].copy_from_slice(&300u32.to_le_bytes());
        buf[288..292].copy_from_slice(&450u32.to_le_bytes());

        // rxbcast = 40 (rxdfrmmcast at 312), rxmulti = 40 + 15 (rxmfrmmcast at 316 = 15), rxbeacon = 800 (at 324)
        buf[312..316].copy_from_slice(&40u32.to_le_bytes());
        buf[316..320].copy_from_slice(&15u32.to_le_bytes());
        buf[324..328].copy_from_slice(&800u32.to_le_bytes());

        let cnt = FirmwareCounters::parse(&buf).expect("parse counters");
        assert_eq!(cnt.version, 11);
        assert_eq!(cnt.length, 400);
        assert_eq!(cnt.txframe, 100);
        assert_eq!(cnt.txbyte, 15000);
        assert_eq!(cnt.txerror, 2);
        assert_eq!(cnt.rxframe, 250);
        assert_eq!(cnt.rxerror, 5);
        assert_eq!(cnt.rxoflo, 1);
        assert_eq!(cnt.rxbadfcs, 3);
        assert_eq!(cnt.rxcrsglitch, 12);
        assert_eq!(cnt.rxstrt, 300);
        assert_eq!(cnt.rxucast, 450);
        assert_eq!(cnt.rxbcast, 40);
        assert_eq!(cnt.rxmulti, 55);
        assert_eq!(cnt.rxbeacon, 800);
    }

    #[test]
    fn test_parse_escan_candidates_and_scb_dcmd() {
        let mut bss = vec![0u8; 80];
        // length = 80
        bss[4..8].copy_from_slice(&80u32.to_le_bytes());
        // bssid = 00:11:22:33:44:55
        bss[8..14].copy_from_slice(&[0x00, 0x11, 0x22, 0x33, 0x44, 0x55]);
        // capability = 0x0431
        bss[16..18].copy_from_slice(&0x0431u16.to_le_bytes());
        // ssid_len = 8, ssid = "TestNet8"
        bss[18] = 8;
        bss[19..27].copy_from_slice(b"TestNet8");
        // chanspec = 11
        bss[72..74].copy_from_slice(&11u16.to_le_bytes());
        // rssi = -42 dBm (i16)
        bss[78..80].copy_from_slice(&(-42i16).to_le_bytes());

        let mut body = vec![0u8; 12];
        body[0..4].copy_from_slice(&92u32.to_le_bytes());
        body[4..8].copy_from_slice(&1u32.to_le_bytes());
        body[8..10].copy_from_slice(&0x1234u16.to_le_bytes());
        body[10..12].copy_from_slice(&1u16.to_le_bytes());
        body.extend_from_slice(&bss);

        let cands = parse_escan_candidates(&body).expect("parse candidates");
        assert_eq!(cands.len(), 1);
        assert_eq!(cands[0].ssid, "TestNet8");
        assert_eq!(cands[0].bssid, [0x00, 0x11, 0x22, 0x33, 0x44, 0x55]);
        assert_eq!(cands[0].channel, 11);
        assert_eq!(cands[0].chanspec, 11);
        assert_eq!(cands[0].rssi, -42);
        assert_eq!(cands[0].capability, 0x0431);

        // Test create_scb_dcmd_get (16-byte BCDC header + 12-byte scb_val)
        let scb_req = create_scb_dcmd_get(BWFM_C_GET_RSSI, 302, [0x00, 0x11, 0x22, 0x33, 0x44, 0x55]);
        assert_eq!(scb_req.len(), 28);
        assert_eq!(&scb_req[20..26], &[0x00, 0x11, 0x22, 0x33, 0x44, 0x55]);
    }

    #[test]
    fn test_chanspec_20mhz() {
        assert_eq!(chanspec_20mhz(6), 0x1006);
        assert_eq!(chanspec_20mhz(11), 0x100b);
        assert_eq!(chanspec_20mhz(48), 0xd030);
        assert_eq!(chanspec_to_channel(chanspec_20mhz(6)), 6);
        assert_eq!(chanspec_to_channel(chanspec_20mhz(48)), 48);
    }

    #[test]
    fn test_join_params_and_band_locking() {
        // Test create_join_buf with wildcard
        let j_wild = create_join_buf("TestSsid", None, None).expect("join wild");
        assert_eq!(j_wild.len(), 48); // 36 SSID + 12 assoc

        // Test create_join_buf with specific BSSID and chanspec
        let bssid = [0x12, 0x34, 0x56, 0x78, 0x9a, 0xbc];
        let j_spec = create_join_buf("TestSsid", Some(bssid), Some(0x1006)).expect("join spec");
        assert_eq!(j_spec.len(), 52); // 36 SSID + 16 assoc (with chanspec_num=1)
        assert_eq!(&j_spec[36..42], &bssid);
        let cs_num = u32::from_le_bytes(j_spec[44..48].try_into().unwrap());
        assert_eq!(cs_num, 1);
        let cs_val = u16::from_le_bytes(j_spec[48..50].try_into().unwrap());
        assert_eq!(cs_val, 0x1006);

        // Test create_join_pref_band
        let pref_2g = create_join_pref_band(BWFM_BAND_2G as u8);
        assert_eq!(pref_2g.len(), 8);
        assert_eq!(pref_2g[0], BWFM_JOIN_PREF_BAND);
        assert_eq!(pref_2g[3], BWFM_BAND_2G as u8);
        assert_eq!(pref_2g[4], BWFM_JOIN_PREF_RSSI);

        // Test band command names
        assert_eq!(dcmd_name(BWFM_C_GET_BAND), "BWFM_C_GET_BAND");
        assert_eq!(dcmd_name(BWFM_C_SET_BAND), "BWFM_C_SET_BAND");
    }
}
