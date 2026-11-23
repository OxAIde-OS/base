/*
 * Atmel WILC3000 802.11 b/g/n and Bluetooth Combo driver
 *
 * Copyright (c) 2015 Atmel Corporation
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

//! Atmel/Microchip WILC1000/3000 Wireless Interface Definition (WID) Protocol.
//!
//! Sourced from Atmel WILC3000 Linux driver release v11.3 (wilc_wlan_cfg.c, core_configurator.c).

#![allow(dead_code)]

use std::collections::BTreeMap;
#[allow(unused_imports)]
use syscall::{Error, Result, EBADMSG};

// Message types in WILC host interface
pub const MSG_TYPE_CONFIG_REPLY: u8 = b'R'; // 0x52
pub const MSG_TYPE_STATUS_INFO: u8 = b'I';  // 0x49
pub const MSG_TYPE_NETWORK_INFO: u8 = b'N'; // 0x4E
pub const MSG_TYPE_SCAN_COMPLETE: u8 = b'S'; // 0x53

// WID Command types
pub const CMD_TYPE_WRITE: u8 = b'W'; // 0x57 (Set)
pub const CMD_TYPE_QUERY: u8 = b'Q'; // 0x51 (Get)

// WID Type masks (encoded in bits 12..14 of WID ID)
pub const WID_TYPE_CHAR: u8 = 0;     // 8-bit integer
pub const WID_TYPE_SHORT: u8 = 1;    // 16-bit integer
pub const WID_TYPE_INT: u8 = 2;      // 32-bit integer
pub const WID_TYPE_STR: u8 = 3;      // String
pub const WID_TYPE_BIN_DATA: u8 = 4; // Binary data

// Common WID IDs (wilc_wlan_cfg.h / core_configurator.h)
pub const WID_NIL: u16 = 0x0000;
pub const WID_BSS_TYPE: u16 = 0x0000;
pub const WID_CURRENT_TX_RATE: u16 = 0x0001;
pub const WID_CURRENT_CHANNEL: u16 = 0x0002;
pub const WID_PREAMBLE: u16 = 0x0003;
pub const WID_11G_OPERATING_MODE: u16 = 0x0004;
pub const WID_STATUS: u16 = 0x0005;
pub const WID_SCAN_TYPE: u16 = 0x0007;
pub const WID_PRIVACY_INVOKED: u16 = 0x0008;
pub const WID_KEY_ID: u16 = 0x0009;
pub const WID_QOS_ENABLE: u16 = 0x000A;
pub const WID_POWER_MANAGEMENT: u16 = 0x000B;
pub const WID_802_11I_MODE: u16 = 0x000C;
pub const WID_11I_MODE: u16 = 0x000C;
pub const WID_AUTH_TYPE: u16 = 0x000D;
pub const WID_SITE_SURVEY: u16 = 0x000E;
pub const WID_LISTEN_INTERVAL: u16 = 0x000F;
pub const WID_DTIM_PERIOD: u16 = 0x0010;
pub const WID_ACK_POLICY: u16 = 0x0011;
pub const WID_RESET: u16 = 0x0012;
pub const WID_START_SCAN_REQ: u16 = 0x001E;
pub const WID_RSSI: u16 = 0x001F;
pub const WID_JOIN_REQ: u16 = 0x0020;

pub const WID_ACTIVE_SCAN_TIME: u16 = 0x100C;
pub const WID_PASSIVE_SCAN_TIME: u16 = 0x100D;
pub const WID_SITE_SURVEY_SCAN_TIME: u16 = 0x100E;

pub const WID_SSID: u16 = 0x3000;
pub const WID_FIRMWARE_VERSION: u16 = 0x3001;
pub const WID_BSSID: u16 = 0x3003;
pub const WID_11I_PSK: u16 = 0x3008;
pub const WID_SSID_PROBE_REQ: u16 = 0x3997;
pub const WID_MAC_ADDR: u16 = 0x300C;
pub const WID_DISCONNECT: u16 = 0x0016;
pub const WID_FAILED_COUNT: u16 = 0x2000;
pub const WID_RECEIVED_FRAGMENT_COUNT: u16 = 0x2005;
pub const WID_SUCCESS_FRAME_COUNT: u16 = 0x2008;
pub const WID_INFO_ELEMENT_ASSOCIATE: u16 = 0x4086;
pub const WID_ASSOC_RES_INFO: u16 = 0x3020;
pub const WID_SET_DRV_HANDLER: u16 = 0x3079;
pub const WID_SET_OPERATION_MODE: u16 = 0x2086;
pub const WID_PC_TEST_MODE: u16 = 0x00C8;
pub const WID_BSS_TYPE_CFG: u16 = 0x0000;
pub const WID_11N_PROT_MECH: u16 = 0x0080;
pub const WID_11N_ERP_PROT_TYPE: u16 = 0x0081;
pub const WID_11N_ENABLE: u16 = 0x0082;
pub const WID_11N_OPERATING_MODE: u16 = 0x0083;
pub const WID_11N_OBSS_NONHT_DETECTION: u16 = 0x0084;
pub const WID_11N_HT_PROT_TYPE: u16 = 0x0085;
pub const WID_11N_RIFS_PROT_ENABLE: u16 = 0x0086;
pub const WID_11N_SMPS_MODE: u16 = 0x0087;
pub const WID_11N_CURRENT_TX_MCS: u16 = 0x0088;
pub const WID_11N_IMMEDIATE_BA_ENABLED: u16 = 0x00AF;
pub const WID_11N_TXOP_PROT_DISABLE: u16 = 0x00B0;
pub const WID_ACK_POLICY_CFG: u16 = 0x0011;
pub const WID_BCAST_SSID: u16 = 0x0015;
pub const WID_TX_POWER_LEVEL_11A: u16 = 0x0018;
pub const WID_SHORT_SLOT_ALLOWED: u16 = 0x001A;
pub const WID_TX_POWER_LEVEL_11B: u16 = 0x001D;
pub const WID_USER_CONTROL_ON_TX_POWER: u16 = 0x0027;
pub const WID_RTS_THRESHOLD: u16 = 0x1000;
pub const WID_FRAG_THRESHOLD: u16 = 0x1001;
pub const WID_BEACON_INTERVAL: u16 = 0x1006;
pub const WID_RSSI_CFG: u16 = 0x001F;
pub const WID_ADD_PTK: u16 = 0x301B;
pub const WID_ADD_RX_GTK: u16 = 0x301C;
pub const WID_FIRMWARE_INFO: u16 = 0x3010;
pub const WID_SITE_SURVEY_RESULTS: u16 = 0x3012;
pub const WID_JOIN_REQ_EXTENDED: u16 = 0x3998;
pub const WID_SCAN_CHANNEL_LIST: u16 = 0x4084;
pub const WID_NETWORK_INFO: u16 = 0x4005;

/// Extract the WID type from bits 12..14 of the WID ID.
#[inline]
pub fn wid_type(wid: u16) -> u8 {
    ((wid >> 12) & 0x07) as u8
}

/// Represents the value of a WID.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum WidVal {
    Char(u8),
    Short(u16),
    Int(u32),
    Str(Vec<u8>),
    Bin(Vec<u8>),
}

impl WidVal {
    pub fn wid_type(&self) -> u8 {
        match self {
            WidVal::Char(_) => WID_TYPE_CHAR,
            WidVal::Short(_) => WID_TYPE_SHORT,
            WidVal::Int(_) => WID_TYPE_INT,
            WidVal::Str(_) => WID_TYPE_STR,
            WidVal::Bin(_) => WID_TYPE_BIN_DATA,
        }
    }
}

/// 8-byte configuration command header (`wilc_cfg_cmd_hdr`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WilcCmdHdr {
    pub cmd_type: u8,
    pub seq_no: u8,
    pub total_len: u16,
    pub driver_handler: u32,
}

impl WilcCmdHdr {
    pub const SIZE: usize = 8;

    pub fn to_bytes(self) -> [u8; 8] {
        let mut b = [0u8; 8];
        b[0] = self.cmd_type;
        b[1] = self.seq_no;
        b[2..4].copy_from_slice(&self.total_len.to_le_bytes());
        b[4..8].copy_from_slice(&self.driver_handler.to_le_bytes());
        b
    }

    pub fn from_bytes(b: &[u8]) -> Option<Self> {
        if b.len() < 8 {
            return None;
        }
        Some(Self {
            cmd_type: b[0],
            seq_no: b[1],
            total_len: u16::from_le_bytes(b[2..4].try_into().unwrap()),
            driver_handler: u32::from_le_bytes(b[4..8].try_into().unwrap()),
        })
    }
}

/// Append one SET element (WID id, 16-bit length, value) to `payload`.
/// Sourced from v11.3 `wilc_wlan_cfg.c:154-262`: All elements encode 16-bit length.
fn encode_set_element(payload: &mut Vec<u8>, wid: u16, val: WidVal) {
    payload.extend_from_slice(&wid.to_le_bytes());

    match val {
        WidVal::Char(v) => {
            // wilc_wlan_cfg_set_byte: buf[2]=1, buf[3]=0, buf[4]=val8 (5 bytes total)
            payload.extend_from_slice(&1u16.to_le_bytes());
            payload.push(v);
        }
        WidVal::Short(v) => {
            // wilc_wlan_cfg_set_hword: buf[2]=2, buf[3]=0, buf[4..5]=val16 (6 bytes total)
            payload.extend_from_slice(&2u16.to_le_bytes());
            payload.extend_from_slice(&v.to_le_bytes());
        }
        WidVal::Int(v) => {
            // wilc_wlan_cfg_set_word: buf[2]=4, buf[3]=0, buf[4..7]=val32 (8 bytes total)
            payload.extend_from_slice(&4u16.to_le_bytes());
            payload.extend_from_slice(&v.to_le_bytes());
        }
        WidVal::Str(s) => {
            // wilc_wlan_cfg_set_str: buf[2..3]=size, buf[4..4+size]=str
            payload.extend_from_slice(&(s.len() as u16).to_le_bytes());
            payload.extend_from_slice(&s);
        }
        WidVal::Bin(b) => {
            // wilc_wlan_cfg_set_bin: buf[2..3]=size, buf[4..4+size]=b, buf[4+size]=checksum
            payload.extend_from_slice(&(b.len() as u16).to_le_bytes());
            payload.extend_from_slice(&b);
            let mut checksum: u8 = 0;
            for &byte in &b {
                checksum = checksum.wrapping_add(byte);
            }
            payload.push(checksum);
        }
    }
}

/// Build a SET ('W') configuration frame for a single WID element.
pub fn build_set_cmd(seq: u8, wid: u16, val: WidVal) -> Vec<u8> {
    let mut payload = Vec::new();
    encode_set_element(&mut payload, wid, val);
    build_frame(CMD_TYPE_WRITE, seq, &payload)
}

/// Build one SET ('W') frame carrying several WID elements (as the reference does for a connect).
pub fn build_set_multi_cmd(seq: u8, elements: Vec<(u16, WidVal)>) -> Vec<u8> {
    let mut payload = Vec::new();
    for (wid, val) in elements {
        encode_set_element(&mut payload, wid, val);
    }
    build_frame(CMD_TYPE_WRITE, seq, &payload)
}

/// Build a QUERY ('Q') configuration frame for a single WID element.
/// Sourced from v11.3 `wilc_wlan_cfg.c:399-412` (`wilc_wlan_cfg_get_wid`).
pub fn build_query_cmd(seq: u8, wid: u16) -> Vec<u8> {
    let payload = wid.to_le_bytes().to_vec();
    build_frame(CMD_TYPE_QUERY, seq, &payload)
}

/// Build a QUERY ('Q') configuration frame for multiple WID elements.
pub fn build_multi_query_cmd(seq: u8, wids: &[u16]) -> Vec<u8> {
    let mut payload = Vec::with_capacity(wids.len() * 2);
    for &wid in wids {
        payload.extend_from_slice(&wid.to_le_bytes());
    }
    build_frame(CMD_TYPE_QUERY, seq, &payload)
}

/// Construct a full 4-byte-aligned configuration packet with 8-byte header.
/// Sourced from v11.3 `wilc_wlan.c:1956`: `total_len = p->cfg_frame_offset + 4 + DRIVER_HANDLER_SIZE`.
/// `hdr.total_len` carries the exact unpadded packet length, while the buffer is padded to 4 bytes for SDIO.
/// Driver handler id carried in the 8-byte config header (bytes 4..8 of the config message). The Linux
/// capture shows 01 00 00 00 in EVERY config packet from the first one (wlan0 = handler 1); 0 selected the
/// firmware's other/default interface context. /etc/net/wilc-handler overrides.
pub static DRIVER_HANDLER: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(1);

fn build_frame(cmd_type: u8, seq: u8, payload: &[u8]) -> Vec<u8> {
    let raw_len = WilcCmdHdr::SIZE + payload.len();
    let total_len = raw_len as u16;
    let padded_len = (raw_len + 3) & !3;

    let hdr = WilcCmdHdr {
        cmd_type,
        seq_no: seq,
        total_len,
        driver_handler: DRIVER_HANDLER.load(std::sync::atomic::Ordering::Relaxed),
    };

    let mut frame = Vec::with_capacity(padded_len);
    frame.extend_from_slice(&hdr.to_bytes());
    frame.extend_from_slice(payload);
    frame.resize(padded_len, 0); // 4-byte padding
    frame
}

/// Parse WID elements from a configuration reply payload preserving all elements in order.
/// Sourced from v11.3 `wilc_wlan_cfg.c:264-350` (`wilc_wlan_parse_response_frame`).
pub fn parse_response_wids_list(payload: &[u8]) -> Result<Vec<(u16, Vec<u8>)>> {
    let mut res = Vec::new();
    let mut curr = 0;

    while curr + 4 <= payload.len() {
        let wid = u16::from_le_bytes(payload[curr..curr + 2].try_into().unwrap());
        if wid == 0 || wid == 0xFFFF {
            break;
        }
        let len = u16::from_le_bytes(payload[curr + 2..curr + 4].try_into().unwrap()) as usize;
        curr += 4;

        if curr + len > payload.len() {
            log::warn!(
                "wilcd: WID {wid:#06x} len {len} > remaining payload bytes ({}); preserving available bytes",
                payload.len() - curr
            );
            let val_bytes = if payload.len() > curr {
                payload[curr..].to_vec()
            } else {
                Vec::new()
            };
            res.push((wid, val_bytes));
            break;
        }

        let val_bytes = payload[curr..curr + len].to_vec();
        curr += len;

        // Binary WID responses carry a 1-byte checksum after the data
        if wid_type(wid) == WID_TYPE_BIN_DATA && curr < payload.len() {
            curr += 1;
        }

        res.push((wid, val_bytes));
    }

    Ok(res)
}

/// Parse WID elements from a configuration reply payload into a map.
/// Note: if duplicate WIDs exist (e.g. multi-fragment survey results), the last one wins;
/// use `parse_response_wids_list` to retain all fragments.
pub fn parse_response_wids(payload: &[u8]) -> Result<BTreeMap<u16, Vec<u8>>> {
    let list = parse_response_wids_list(payload)?;
    let mut map = BTreeMap::new();
    for (wid, val) in list {
        map.insert(wid, val);
    }
    Ok(map)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_wid_type_extraction() {
        assert_eq!(wid_type(WID_SCAN_TYPE), WID_TYPE_CHAR);
        assert_eq!(wid_type(WID_SITE_SURVEY), WID_TYPE_CHAR);
        assert_eq!(wid_type(WID_START_SCAN_REQ), WID_TYPE_CHAR);
        assert_eq!(wid_type(WID_FIRMWARE_VERSION), WID_TYPE_STR);
        assert_eq!(wid_type(WID_SITE_SURVEY_RESULTS), WID_TYPE_STR);
    }

    #[test]
    fn test_build_set_char() {
        let cmd = build_set_cmd(1, WID_SCAN_TYPE, WidVal::Char(1));
        assert_eq!(cmd.len() % 4, 0);
        assert_eq!(cmd[0], CMD_TYPE_WRITE);
        assert_eq!(cmd[1], 1);
        let total_len = u16::from_le_bytes(cmd[2..4].try_into().unwrap());
        // 8-byte header + 2-byte WID + 2-byte len + 1-byte val = 13 bytes (unpadded total_len)
        assert_eq!(total_len, 13);
        assert_eq!(cmd.len(), 16); // padded to 4 bytes for SDIO
        assert_eq!(cmd[8..10], WID_SCAN_TYPE.to_le_bytes());
        assert_eq!(cmd[10..12], 1u16.to_le_bytes()); // 16-bit length = 1
        assert_eq!(cmd[12], 1); // val = 1
    }

    #[test]
    fn test_build_query_wid() {
        let cmd = build_query_cmd(2, WID_FIRMWARE_VERSION);
        assert_eq!(cmd.len() % 4, 0);
        assert_eq!(cmd[0], CMD_TYPE_QUERY);
        assert_eq!(cmd[1], 2);
        let total_len = u16::from_le_bytes(cmd[2..4].try_into().unwrap());
        assert_eq!(total_len, 10); // 8 header + 2 element (unpadded per wilc_wlan.c:1956)
        assert_eq!(cmd[8..10], WID_FIRMWARE_VERSION.to_le_bytes());
        assert_eq!(cmd.len(), 12); // 4-byte aligned for SDIO CMD53
    }

    #[test]
    fn test_parse_response_elements() {
        let mut sample = Vec::new();
        // Element 1: WID_STATUS (char, len 1, val 5)
        sample.extend_from_slice(&WID_STATUS.to_le_bytes());
        sample.extend_from_slice(&1u16.to_le_bytes());
        sample.push(5);

        // Element 2: WID_FIRMWARE_VERSION (str, len 4, "test")
        sample.extend_from_slice(&WID_FIRMWARE_VERSION.to_le_bytes());
        sample.extend_from_slice(&4u16.to_le_bytes());
        sample.extend_from_slice(b"test");

        let map = parse_response_wids(&sample).expect("parse wids");
        assert_eq!(map.get(&WID_STATUS), Some(&vec![5]));
        assert_eq!(map.get(&WID_FIRMWARE_VERSION), Some(&b"test".to_vec()));
    }

    #[test]
    fn test_parse_response_wids_list_trailing_padding() {
        let mut sample = Vec::new();
        // Element 1: WID_STATUS (char, len 1, val 5)
        sample.extend_from_slice(&WID_STATUS.to_le_bytes());
        sample.extend_from_slice(&1u16.to_le_bytes());
        sample.push(5);

        // Trailing 4 bytes of zeros (e.g. 4-byte frame alignment padding)
        sample.extend_from_slice(&[0, 0, 0, 0]);

        let list = parse_response_wids_list(&sample).expect("parse wids with padding");
        assert_eq!(list.len(), 1);
        assert_eq!(list[0].0, WID_STATUS);
        assert_eq!(list[0].1, vec![5]);
    }
}
