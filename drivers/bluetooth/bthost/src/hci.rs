//! HCI packet constants and helpers (Bluetooth Core spec, Vol 4 Part E).
//!
//! Packets are handled as raw bytes without the H4 indicator:
//! commands = opcode(2) len(1) params, events = code(1) len(1) params,
//! ACL = handle+flags(2) len(2) data.

use std::fmt;

pub mod op {
    // Link control (OGF 1)
    pub const INQUIRY: u16 = 0x0401;
    pub const INQUIRY_CANCEL: u16 = 0x0402;
    pub const CREATE_CONNECTION: u16 = 0x0405;
    pub const DISCONNECT: u16 = 0x0406;
    pub const ACCEPT_CONNECTION_REQUEST: u16 = 0x0409;
    pub const REJECT_CONNECTION_REQUEST: u16 = 0x040a;
    pub const LINK_KEY_REQUEST_REPLY: u16 = 0x040b;
    pub const LINK_KEY_REQUEST_NEGATIVE_REPLY: u16 = 0x040c;
    pub const PIN_CODE_REQUEST_REPLY: u16 = 0x040d;
    pub const PIN_CODE_REQUEST_NEGATIVE_REPLY: u16 = 0x040e;
    pub const AUTHENTICATION_REQUESTED: u16 = 0x0411;
    pub const SET_CONNECTION_ENCRYPTION: u16 = 0x0413;
    pub const REMOTE_NAME_REQUEST: u16 = 0x0419;
    pub const READ_REMOTE_FEATURES: u16 = 0x041b;
    pub const IO_CAPABILITY_REQUEST_REPLY: u16 = 0x042b;
    pub const USER_CONFIRMATION_REQUEST_REPLY: u16 = 0x042c;
    pub const USER_CONFIRMATION_REQUEST_NEGATIVE_REPLY: u16 = 0x042d;
    pub const USER_PASSKEY_REQUEST_NEGATIVE_REPLY: u16 = 0x042f;
    pub const IO_CAPABILITY_REQUEST_NEGATIVE_REPLY: u16 = 0x0434;
    // Link policy (OGF 2)
    pub const WRITE_DEFAULT_LINK_POLICY: u16 = 0x080f;
    // Controller and baseband (OGF 3)
    pub const SET_EVENT_MASK: u16 = 0x0c01;
    pub const RESET: u16 = 0x0c03;
    pub const SET_CONTROLLER_TO_HOST_FLOW_CONTROL: u16 = 0x0c31;
    pub const HOST_BUFFER_SIZE: u16 = 0x0c33;
    pub const WRITE_LOCAL_NAME: u16 = 0x0c13;
    pub const READ_LOCAL_NAME: u16 = 0x0c14;
    pub const WRITE_PAGE_TIMEOUT: u16 = 0x0c18;
    pub const WRITE_SCAN_ENABLE: u16 = 0x0c1a;
    pub const WRITE_CLASS_OF_DEVICE: u16 = 0x0c24;
    pub const WRITE_INQUIRY_MODE: u16 = 0x0c45;
    pub const WRITE_SIMPLE_PAIRING_MODE: u16 = 0x0c56;
    pub const SET_EVENT_MASK_PAGE_2: u16 = 0x0c63;
    pub const WRITE_LE_HOST_SUPPORTED: u16 = 0x0c6d;
    pub const WRITE_SECURE_CONNECTIONS_HOST_SUPPORT: u16 = 0x0c7a;
    // Informational (OGF 4)
    pub const READ_LOCAL_VERSION: u16 = 0x1001;
    pub const READ_LOCAL_FEATURES: u16 = 0x1003;
    pub const READ_BUFFER_SIZE: u16 = 0x1005;
    pub const READ_BD_ADDR: u16 = 0x1009;
    // Testing (OGF 6)
    pub const WRITE_LOOPBACK_MODE: u16 = 0x1802;
    // LE (OGF 8)
    pub const LE_READ_BUFFER_SIZE: u16 = 0x2002;
}

pub mod ev {
    pub const INQUIRY_COMPLETE: u8 = 0x01;
    pub const INQUIRY_RESULT: u8 = 0x02;
    pub const CONNECTION_COMPLETE: u8 = 0x03;
    pub const CONNECTION_REQUEST: u8 = 0x04;
    pub const DISCONNECTION_COMPLETE: u8 = 0x05;
    pub const AUTHENTICATION_COMPLETE: u8 = 0x06;
    pub const REMOTE_NAME_REQUEST_COMPLETE: u8 = 0x07;
    pub const ENCRYPTION_CHANGE: u8 = 0x08;
    pub const READ_REMOTE_FEATURES_COMPLETE: u8 = 0x0b;
    pub const READ_REMOTE_VERSION_COMPLETE: u8 = 0x0c;
    pub const COMMAND_COMPLETE: u8 = 0x0e;
    pub const COMMAND_STATUS: u8 = 0x0f;
    pub const HARDWARE_ERROR: u8 = 0x10;
    pub const ROLE_CHANGE: u8 = 0x12;
    pub const NUMBER_OF_COMPLETED_PACKETS: u8 = 0x13;
    pub const MODE_CHANGE: u8 = 0x14;
    pub const PIN_CODE_REQUEST: u8 = 0x16;
    pub const LINK_KEY_REQUEST: u8 = 0x17;
    pub const LINK_KEY_NOTIFICATION: u8 = 0x18;
    pub const MAX_SLOTS_CHANGE: u8 = 0x1b;
    pub const INQUIRY_RESULT_RSSI: u8 = 0x22;
    pub const READ_REMOTE_EXT_FEATURES_COMPLETE: u8 = 0x23;
    pub const EXTENDED_INQUIRY_RESULT: u8 = 0x2f;
    pub const ENCRYPTION_KEY_REFRESH_COMPLETE: u8 = 0x30;
    pub const IO_CAPABILITY_REQUEST: u8 = 0x31;
    pub const IO_CAPABILITY_RESPONSE: u8 = 0x32;
    pub const USER_CONFIRMATION_REQUEST: u8 = 0x33;
    pub const USER_PASSKEY_REQUEST: u8 = 0x34;
    pub const SIMPLE_PAIRING_COMPLETE: u8 = 0x36;
    pub const LE_META: u8 = 0x3e;
    pub const AUTHENTICATED_PAYLOAD_TIMEOUT_EXPIRED: u8 = 0x57;
    pub const ENCRYPTION_CHANGE_V2: u8 = 0x59;
    pub const VENDOR: u8 = 0xff;

    // LE meta subevents
    pub const LE_CONNECTION_COMPLETE: u8 = 0x01;
    pub const LE_ENHANCED_CONNECTION_COMPLETE: u8 = 0x0a;
    pub const LE_ENHANCED_CONNECTION_COMPLETE_V2: u8 = 0x29;
}

/// A Bluetooth device address, stored little-endian as on the wire.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Default, PartialOrd, Ord)]
pub struct BdAddr(pub [u8; 6]);

impl BdAddr {
    pub fn from_slice(b: &[u8]) -> Option<Self> {
        Some(BdAddr(b.get(..6)?.try_into().ok()?))
    }

    /// Full address, for devices the user owns or named explicitly.
    pub fn full(&self) -> String {
        let a = self.0;
        format!("{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}", a[5], a[4], a[3], a[2], a[1], a[0])
    }

    pub fn parse(s: &str) -> Option<Self> {
        let mut out = [0u8; 6];
        let parts: Vec<&str> = s.split(':').collect();
        if parts.len() != 6 {
            return None;
        }
        for (i, p) in parts.iter().enumerate() {
            out[5 - i] = u8::from_str_radix(p, 16).ok()?;
        }
        Some(BdAddr(out))
    }
}

/// Logs show only the last two bytes: neighbours' addresses must never be
/// logged in full.
impl fmt::Display for BdAddr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "..:{:02X}:{:02X}", self.0[1], self.0[0])
    }
}

impl fmt::Debug for BdAddr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Display::fmt(self, f)
    }
}

pub fn command(opcode: u16, params: &[u8]) -> Vec<u8> {
    let mut p = Vec::with_capacity(3 + params.len());
    p.extend_from_slice(&opcode.to_le_bytes());
    p.push(params.len() as u8);
    p.extend_from_slice(params);
    p
}

pub fn opcode_of(cmd: &[u8]) -> u16 {
    u16::from_le_bytes([cmd[0], cmd[1]])
}

/// A synthesised Command Complete event: [0x0e, len, ncmd, op, op, status, ret...].
pub fn command_complete(opcode: u16, status: u8, ret: &[u8]) -> Vec<u8> {
    let mut e = vec![ev::COMMAND_COMPLETE, (4 + ret.len()) as u8, 1];
    e.extend_from_slice(&opcode.to_le_bytes());
    e.push(status);
    e.extend_from_slice(ret);
    e
}

/// ACL packet: handle (12 bits) + packet boundary flag (2 bits) + broadcast flag.
pub fn acl(handle: u16, first: bool, data: &[u8]) -> Vec<u8> {
    // PB: 0b10 first automatically-flushable packet, 0b01 continuation.
    // BTUSBD_PB0: first fragment as PB=00 (non-flushable start), as Linux sends.
    let pb: u16 = if first {
        if std::env::var_os("BTUSBD_PB0").is_some() { 0b00 } else { 0b10 }
    } else {
        0b01
    };
    let hf = (handle & 0x0fff) | (pb << 12);
    let mut p = Vec::with_capacity(4 + data.len());
    p.extend_from_slice(&hf.to_le_bytes());
    p.extend_from_slice(&(data.len() as u16).to_le_bytes());
    p.extend_from_slice(data);
    p
}

pub fn acl_handle(pkt: &[u8]) -> u16 {
    u16::from_le_bytes([pkt[0], pkt[1]]) & 0x0fff
}

pub fn acl_pb(pkt: &[u8]) -> u8 {
    (pkt[1] >> 4) & 3
}

pub fn le16(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}

pub fn status_name(s: u8) -> &'static str {
    match s {
        0x00 => "success",
        0x01 => "unknown command",
        0x02 => "unknown connection",
        0x04 => "page timeout",
        0x05 => "authentication failure",
        0x06 => "PIN or key missing",
        0x08 => "connection timeout",
        0x0c => "command disallowed",
        0x0d => "rejected: limited resources",
        0x0e => "rejected: security",
        0x0f => "rejected: unacceptable address",
        0x11 => "unsupported",
        0x12 => "invalid parameters",
        0x13 => "remote user terminated",
        0x16 => "terminated by local host",
        0x18 => "pairing not allowed",
        0x1a => "unsupported remote feature",
        0x22 => "LMP response timeout",
        0x23 => "LMP transaction collision",
        0x29 => "pairing with unit key not supported",
        0x3e => "connection failed to be established",
        _ => "error",
    }
}
