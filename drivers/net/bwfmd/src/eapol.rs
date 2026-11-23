//! IEEE 802.11i / IEEE 802.11-2016 WPA2-PSK 4-way and group key handshake supplicant.
//!
//! Handles EAPOL-Key frames (ethertype 0x888E) exchanged over the SDPCM data path.
//! Derived from IEEE 802.11-2016 clause 12.7 and RFC 3394.

use crate::crypto::{aes_unwrap_key, derive_ptk, hmac_sha1};
use std::time::{SystemTime, UNIX_EPOCH};

pub const ETHERTYPE_EAPOL: u16 = 0x888e;

pub const EAPOL_VERSION_1: u8 = 1;
pub const EAPOL_TYPE_KEY: u8 = 3;

pub const KEY_DESC_IEEE80211: u8 = 2;

pub const KEY_INFO_VERSION_2: u16 = 2; // HMAC-SHA1-128 MIC + AES Key Wrap
pub const KEY_INFO_KEY_TYPE_PAIRWISE: u16 = 1 << 3;
#[allow(dead_code)]
pub const KEY_INFO_INSTALL: u16 = 1 << 6;
pub const KEY_INFO_KEY_ACK: u16 = 1 << 7;
pub const KEY_INFO_KEY_MIC: u16 = 1 << 8;
pub const KEY_INFO_SECURE: u16 = 1 << 9;
pub const KEY_INFO_ENCRYPTED: u16 = 1 << 12;

/// Standard 22-byte RSN Information Element for WPA2-PSK (AES-CCMP).
pub const WPA2_RSN_IE: [u8; 22] = [
    0x30, 0x14, // Tag 0x30 (RSN), length 20
    0x01, 0x00, // Version 1
    0x00, 0x0f, 0xac, 0x04, // Group cipher: AES-CCMP
    0x01, 0x00, // Pairwise cipher count: 1
    0x00, 0x0f, 0xac, 0x04, // Pairwise cipher: AES-CCMP
    0x01, 0x00, // AKM count: 1
    0x00, 0x0f, 0xac, 0x02, // AKM suite: PSK
    0x00, 0x00, // RSN capabilities
];

/// Generate 32 bytes of pseudorandom data for SNonce.
pub fn generate_nonce() -> [u8; 32] {
    let mut nonce = [0u8; 32];
    if let Ok(mut f) = std::fs::File::open("/dev/urandom") {
        use std::io::Read;
        if f.read_exact(&mut nonce).is_ok() {
            return nonce;
        }
    }
    if let Ok(mut f) = std::fs::File::open("rand:") {
        use std::io::Read;
        if f.read_exact(&mut nonce).is_ok() {
            return nonce;
        }
    }

    // Fallback: seed with system clock and cycle counter
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default();
    let mut seed = now.as_nanos();
    for chunk in nonce.chunks_exact_mut(8) {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        chunk.copy_from_slice(&seed.to_le_bytes()[..8]);
    }
    nonce
}

/// Parsed EAPOL-Key frame header fields.
#[allow(dead_code)]
pub struct EapolKeyView<'a> {
    pub dst_mac: [u8; 6],
    pub src_mac: [u8; 6],
    pub version: u8,
    pub packet_type: u8,
    pub body_len: u16,
    pub desc_type: u8,
    pub key_info: u16,
    pub key_len: u16,
    pub replay_counter: u64,
    pub key_nonce: [u8; 32],
    pub key_iv: [u8; 16],
    pub key_rsc: [u8; 8],
    pub key_mic: [u8; 16],
    pub key_data: &'a [u8],
}

impl<'a> EapolKeyView<'a> {
    pub fn parse(frame: &'a [u8]) -> Result<Self, &'static str> {
        // Ethernet header (14) + EAPOL header (4) + Key descriptor (95) = 113 bytes min
        if frame.len() < 113 {
            return Err("frame too short");
        }

        let ethertype = u16::from_be_bytes(frame[12..14].try_into().unwrap());
        if ethertype != ETHERTYPE_EAPOL {
            return Err("not an EAPOL frame");
        }

        let mut dst_mac = [0u8; 6];
        dst_mac.copy_from_slice(&frame[0..6]);
        let mut src_mac = [0u8; 6];
        src_mac.copy_from_slice(&frame[6..12]);

        let version = frame[14];
        let packet_type = frame[15];
        let body_len = u16::from_be_bytes(frame[16..18].try_into().unwrap());

        if packet_type != EAPOL_TYPE_KEY {
            return Err("not an EAPOL-Key packet");
        }
        if (body_len as usize) < 95 || frame.len() < 18 + (body_len as usize) {
            return Err("invalid EAPOL body length");
        }

        let desc_type = frame[18];
        if desc_type != KEY_DESC_IEEE80211 {
            return Err("unsupported key descriptor type");
        }

        let key_info = u16::from_be_bytes(frame[19..21].try_into().unwrap());
        let key_len = u16::from_be_bytes(frame[21..23].try_into().unwrap());
        let replay_counter = u64::from_be_bytes(frame[23..31].try_into().unwrap());

        let mut key_nonce = [0u8; 32];
        key_nonce.copy_from_slice(&frame[31..63]);

        let mut key_iv = [0u8; 16];
        key_iv.copy_from_slice(&frame[63..79]);

        let mut key_rsc = [0u8; 8];
        key_rsc.copy_from_slice(&frame[79..87]);

        let mut key_mic = [0u8; 16];
        key_mic.copy_from_slice(&frame[95..111]);

        let key_data_len = u16::from_be_bytes(frame[111..113].try_into().unwrap()) as usize;
        let expected_total = 113 + key_data_len;
        if frame.len() < expected_total {
            return Err("key data truncated");
        }

        let key_data = &frame[113..113 + key_data_len];

        Ok(Self {
            dst_mac,
            src_mac,
            version,
            packet_type,
            body_len,
            desc_type,
            key_info,
            key_len,
            replay_counter,
            key_nonce,
            key_iv,
            key_rsc,
            key_mic,
            key_data,
        })
    }
}

/// Verify Key MIC on an incoming EAPOL frame.
pub fn verify_eapol_mic(frame: &[u8], kck: &[u8; 16]) -> bool {
    if frame.len() < 113 {
        return false;
    }
    let body_len = u16::from_be_bytes(frame[16..18].try_into().unwrap()) as usize;
    let eapol_len = 4 + body_len;
    if frame.len() < 14 + eapol_len {
        return false;
    }

    let rx_mic = &frame[95..111];

    // Compute MIC over 802.1X packet (starting at byte 14) with mic field zeroed
    let mut zeroed = frame[14..14 + eapol_len].to_vec();
    // In 802.1X packet, MIC is at offset 81..97 (95 - 14 = 81)
    for b in &mut zeroed[81..97] {
        *b = 0;
    }

    let calculated = hmac_sha1(kck, &zeroed);
    calculated[0..16] == *rx_mic
}

/// Construct an outgoing EAPOL-Key frame.
pub fn build_eapol_key_frame(
    dst_mac: &[u8; 6],
    src_mac: &[u8; 6],
    key_info: u16,
    key_len: u16,
    replay_counter: u64,
    nonce: &[u8; 32],
    key_data: &[u8],
    kck: &[u8; 16],
) -> Vec<u8> {
    let key_data_len = key_data.len();
    let body_len = 95 + key_data_len;
    let total_len = 14 + 4 + body_len;

    let mut frame = vec![0u8; total_len];

    // 1. Ethernet Header (14 bytes)
    frame[0..6].copy_from_slice(dst_mac);
    frame[6..12].copy_from_slice(src_mac);
    frame[12..14].copy_from_slice(&ETHERTYPE_EAPOL.to_be_bytes());

    // 2. 802.1X Header (4 bytes)
    frame[14] = EAPOL_VERSION_1;
    frame[15] = EAPOL_TYPE_KEY;
    frame[16..18].copy_from_slice(&(body_len as u16).to_be_bytes());

    // 3. RSNA Key Descriptor Header (95 bytes)
    frame[18] = KEY_DESC_IEEE80211;
    frame[19..21].copy_from_slice(&key_info.to_be_bytes());
    frame[21..23].copy_from_slice(&key_len.to_be_bytes());
    frame[23..31].copy_from_slice(&replay_counter.to_be_bytes());
    frame[31..63].copy_from_slice(nonce);
    // bytes 63..79: key_iv (0)
    // bytes 79..87: key_rsc (0)
    // bytes 87..95: reserved (0)
    // bytes 95..111: key_mic (initially 0)
    frame[111..113].copy_from_slice(&(key_data_len as u16).to_be_bytes());

    // 4. Key Data
    if key_data_len > 0 {
        frame[113..113 + key_data_len].copy_from_slice(key_data);
    }

    // 5. Compute MIC over the 802.1X portion (bytes 14..end)
    let mic_digest = hmac_sha1(kck, &frame[14..total_len]);
    frame[95..111].copy_from_slice(&mic_digest[0..16]);

    frame
}

/// State of the WPA2-PSK supplicant.
#[allow(dead_code)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SupplicantState {
    Unassociated,
    WaitingMsg1,
    WaitingMsg3,
    Authenticated,
}

/// WPA2-PSK host supplicant state machine for station mode.
pub struct Wpa2Supplicant {
    pub sta_mac: [u8; 6],
    pub ap_mac: [u8; 6],
    pub pmk: [u8; 32],
    pub anonce: [u8; 32],
    pub snonce: [u8; 32],
    pub kck: [u8; 16],
    pub kek: [u8; 16],
    pub tk: [u8; 16],
    pub last_replay: u64,
    pub rsn_ie: Vec<u8>,
    pub state: SupplicantState,
}

impl Wpa2Supplicant {
    pub fn new(sta_mac: [u8; 6], ap_mac: [u8; 6], pmk: [u8; 32]) -> Self {
        Self {
            sta_mac,
            ap_mac,
            pmk,
            anonce: [0u8; 32],
            snonce: [0u8; 32],
            kck: [0u8; 16],
            kek: [0u8; 16],
            tk: [0u8; 16],
            last_replay: 0,
            rsn_ie: WPA2_RSN_IE.to_vec(),
            state: SupplicantState::WaitingMsg1,
        }
    }

    /// Reset PTK state and return to WaitingMsg1 for a new 4-way handshake after roaming or re-association.
    pub fn reset_for_reassoc(&mut self, new_ap_mac: [u8; 6]) {
        if new_ap_mac != [0u8; 6] && new_ap_mac != [0xff; 6] {
            self.ap_mac = new_ap_mac;
        }
        self.anonce = [0u8; 32];
        self.snonce = [0u8; 32];
        self.kck = [0u8; 16];
        self.kek = [0u8; 16];
        self.tk = [0u8; 16];
        self.last_replay = 0;
        self.state = SupplicantState::WaitingMsg1;
    }

    /// Process Message 1 of 4-way handshake from AP and generate Message 2.
    pub fn handle_msg1(&mut self, frame: &[u8]) -> Result<Vec<u8>, &'static str> {
        let view = EapolKeyView::parse(frame)?;

        // Verify this is Msg 1/4: Pairwise, Ack set, Mic not set
        if (view.key_info & KEY_INFO_KEY_TYPE_PAIRWISE) == 0 {
            return Err("not a pairwise key frame");
        }
        if (view.key_info & KEY_INFO_KEY_ACK) == 0 {
            return Err("key ack not set");
        }
        if (view.key_info & KEY_INFO_KEY_MIC) != 0 {
            return Err("key mic unexpectedly set in msg 1");
        }

        // If ap_mac was not initialized from assoc event or matched our own STA MAC,
        // sync it with the actual source MAC of the EAPOL frame from the AP
        if self.ap_mac == [0u8; 6] || self.ap_mac == self.sta_mac {
            self.ap_mac = view.src_mac;
        }
        if self.sta_mac == [0u8; 6] {
            self.sta_mac = view.dst_mac;
        }

        self.anonce = view.key_nonce;
        self.last_replay = view.replay_counter;
        self.snonce = generate_nonce();

        log::info!(
            "bwfmd: WPA2: msg 1/4 parsed: info=0x{:04x}, replay={}, key_len={}",
            view.key_info,
            view.replay_counter,
            view.key_len
        );

        // Derive PTK (384 bits for CCMP: KCK 16B, KEK 16B, TK 16B)
        let ptk = derive_ptk(
            &self.pmk,
            &self.sta_mac,
            &self.ap_mac,
            &self.snonce,
            &self.anonce,
        );
        self.kck.copy_from_slice(&ptk[0..16]);
        self.kek.copy_from_slice(&ptk[16..32]);
        self.tk.copy_from_slice(&ptk[32..48]);

        // Construct Msg 2/4:
        // Key Info: Descriptor Version 2 (HMAC-SHA1-128 MIC), Pairwise=1, MIC=1, Secure=0, Ack=0, Install=0
        let msg2_info = KEY_INFO_VERSION_2 | KEY_INFO_KEY_TYPE_PAIRWISE | KEY_INFO_KEY_MIC;
        let msg2 = build_eapol_key_frame(
            &self.ap_mac,
            &self.sta_mac,
            msg2_info,
            0,
            view.replay_counter,
            &self.snonce,
            &self.rsn_ie,
            &self.kck,
        );

        log::info!(
            "bwfmd: WPA2: built msg 2/4: info=0x{:04x}, replay={}, rsn_ie_len={}",
            msg2_info,
            view.replay_counter,
            self.rsn_ie.len()
        );

        self.state = SupplicantState::WaitingMsg3;
        Ok(msg2)
    }

    /// Process Message 3 of 4-way handshake from AP and generate Message 4.
    ///
    /// Returns: `(msg4_frame, pairwise_tk, group_gtk, gtk_id)`
    pub fn handle_msg3(
        &mut self,
        frame: &[u8],
    ) -> Result<(Vec<u8>, [u8; 16], [u8; 16], u8), &'static str> {
        let view = EapolKeyView::parse(frame)?;

        // Verify this is Msg 3/4: Pairwise, Ack set, Mic set
        if (view.key_info & KEY_INFO_KEY_TYPE_PAIRWISE) == 0 {
            return Err("not a pairwise key frame");
        }
        if (view.key_info & KEY_INFO_KEY_ACK) == 0 {
            return Err("key ack not set in msg 3");
        }
        if (view.key_info & KEY_INFO_KEY_MIC) == 0 {
            return Err("key mic not set in msg 3");
        }
        if view.key_nonce != self.anonce {
            return Err("ANonce mismatch in msg 3");
        }
        if view.replay_counter <= self.last_replay {
            return Err("replay counter did not increase");
        }

        // Verify MIC
        if !verify_eapol_mic(frame, &self.kck) {
            return Err("MIC verification failed in msg 3");
        }

        log::info!(
            "bwfmd: WPA2: msg 3/4 verified: info=0x{:04x}, replay={}, key_data_len={}",
            view.key_info,
            view.replay_counter,
            view.key_data.len()
        );

        self.last_replay = view.replay_counter;

        // Decrypt / Unwrap Key Data if encrypted
        let unwrapped_data = if (view.key_info & KEY_INFO_ENCRYPTED) != 0 {
            aes_unwrap_key(&self.kek, view.key_data)?
        } else {
            view.key_data.to_vec()
        };

        // Parse KDEs to extract GTK
        let (gtk, gtk_id) = parse_gtk_kde(&unwrapped_data)?;

        // Construct Msg 4/4
        let msg4_info = KEY_INFO_VERSION_2
            | KEY_INFO_KEY_TYPE_PAIRWISE
            | KEY_INFO_KEY_MIC
            | KEY_INFO_SECURE;
        let zero_nonce = [0u8; 32];
        let msg4 = build_eapol_key_frame(
            &self.ap_mac,
            &self.sta_mac,
            msg4_info,
            0,
            view.replay_counter,
            &zero_nonce,
            &[],
            &self.kck,
        );

        self.state = SupplicantState::Authenticated;
        Ok((msg4, self.tk, gtk, gtk_id))
    }

    /// Process a retransmitted Message 3 of 4-way handshake from AP and generate Message 4.
    ///
    /// This is called when the AP re-sends Message 3 (e.g. if Message 4 was dropped or delayed),
    /// having the same ANonce and a replay counter >= last_replay.
    /// It regenerates Message 4 without reinstalling or regenerating keys.
    ///
    /// Returns: `msg4_frame`
    pub fn handle_retransmitted_msg3(
        &mut self,
        frame: &[u8],
    ) -> Result<Vec<u8>, &'static str> {
        let view = EapolKeyView::parse(frame)?;

        // Verify this is Msg 3/4: Pairwise, Ack set, Mic set
        if (view.key_info & KEY_INFO_KEY_TYPE_PAIRWISE) == 0 {
            return Err("not a pairwise key frame");
        }
        if (view.key_info & KEY_INFO_KEY_ACK) == 0 {
            return Err("key ack not set in retransmitted msg 3");
        }
        if (view.key_info & KEY_INFO_KEY_MIC) == 0 {
            return Err("key mic not set in retransmitted msg 3");
        }
        if view.key_nonce != self.anonce {
            return Err("ANonce mismatch in retransmitted msg 3");
        }
        if view.replay_counter < self.last_replay {
            return Err("replay counter less than last replay");
        }

        // Verify MIC
        if !verify_eapol_mic(frame, &self.kck) {
            return Err("MIC verification failed in retransmitted msg 3");
        }

        log::info!(
            "bwfmd: WPA2: retransmitted msg 3/4 verified: info=0x{:04x}, replay={}, key_data_len={}",
            view.key_info,
            view.replay_counter,
            view.key_data.len()
        );

        self.last_replay = view.replay_counter;

        // Construct Msg 4/4
        let msg4_info = KEY_INFO_VERSION_2
            | KEY_INFO_KEY_TYPE_PAIRWISE
            | KEY_INFO_KEY_MIC
            | KEY_INFO_SECURE;
        let zero_nonce = [0u8; 32];
        let msg4 = build_eapol_key_frame(
            &self.ap_mac,
            &self.sta_mac,
            msg4_info,
            0,
            view.replay_counter,
            &zero_nonce,
            &[],
            &self.kck,
        );

        Ok(msg4)
    }

    /// Process Group Key Rekey Message 1 from AP and generate Group Message 2.
    ///
    /// Returns: `(group_msg2_frame, new_gtk, gtk_id)`
    pub fn handle_group_msg1(
        &mut self,
        frame: &[u8],
    ) -> Result<(Vec<u8>, [u8; 16], u8), &'static str> {
        let view = EapolKeyView::parse(frame)?;

        // Verify this is Group Msg 1: Pairwise bit is 0, Ack set, Mic set
        if (view.key_info & KEY_INFO_KEY_TYPE_PAIRWISE) != 0 {
            return Err("pairwise bit set in group key frame");
        }
        if (view.key_info & KEY_INFO_KEY_ACK) == 0 {
            return Err("key ack not set in group msg 1");
        }
        if (view.key_info & KEY_INFO_KEY_MIC) == 0 {
            return Err("key mic not set in group msg 1");
        }
        if view.replay_counter <= self.last_replay {
            return Err("replay counter did not increase");
        }

        // Verify MIC
        if !verify_eapol_mic(frame, &self.kck) {
            return Err("MIC verification failed in group msg 1");
        }

        self.last_replay = view.replay_counter;

        // Decrypt / Unwrap Key Data
        let unwrapped_data = if (view.key_info & KEY_INFO_ENCRYPTED) != 0 {
            aes_unwrap_key(&self.kek, view.key_data)?
        } else {
            view.key_data.to_vec()
        };

        let (new_gtk, gtk_id) = parse_gtk_kde(&unwrapped_data)?;

        // Construct Group Msg 2/2: Key type is Group (0), MIC set, Secure set
        let group_msg2_info = KEY_INFO_VERSION_2 | KEY_INFO_KEY_MIC | KEY_INFO_SECURE;
        let zero_nonce = [0u8; 32];
        let group_msg2 = build_eapol_key_frame(
            &self.ap_mac,
            &self.sta_mac,
            group_msg2_info,
            0,
            view.replay_counter,
            &zero_nonce,
            &[],
            &self.kck,
        );

        Ok((group_msg2, new_gtk, gtk_id))
    }
}

/// Parse elements in unwrapped key data looking for GTK KDE (Tag 0xDD, OUI 00:0F:AC, type 1).
pub fn parse_gtk_kde(data: &[u8]) -> Result<([u8; 16], u8), &'static str> {
    let mut offset = 0;
    while offset + 2 <= data.len() {
        let tag = data[offset];
        let len = data[offset + 1] as usize;
        let elem_end = offset + 2 + len;
        if elem_end > data.len() {
            break;
        }

        // Check for Vendor Specific / KDE Tag (0xDD)
        if tag == 0xdd && len >= 6 {
            let elem_body = &data[offset + 2..elem_end];
            // OUI 00:0F:AC and data type 1 (GTK KDE)
            if elem_body[0..3] == [0x00, 0x0f, 0xac] && elem_body[3] == 1 {
                if len < 6 + 16 {
                    return Err("GTK KDE too short");
                }
                let gtk_id = elem_body[4] & 3;
                let mut gtk = [0u8; 16];
                gtk.copy_from_slice(&elem_body[6..22]);
                return Ok((gtk, gtk_id));
            }
        }

        offset = elem_end;
    }

    Err("GTK KDE not found in key data")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_eapol_build_and_parse() {
        let dst = [0x00, 0x11, 0x22, 0x33, 0x44, 0x55];
        let src = [0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb];
        let nonce = [0x42u8; 32];
        let kck = [0x55u8; 16];

        let frame = build_eapol_key_frame(
            &dst,
            &src,
            KEY_INFO_VERSION_2 | KEY_INFO_KEY_TYPE_PAIRWISE | KEY_INFO_KEY_MIC,
            0,
            1,
            &nonce,
            &WPA2_RSN_IE,
            &kck,
        );

        assert!(verify_eapol_mic(&frame, &kck));

        let view = EapolKeyView::parse(&frame).expect("parse frame");
        assert_eq!(view.dst_mac, dst);
        assert_eq!(view.src_mac, src);
        assert_eq!(view.replay_counter, 1);
        assert_eq!(view.key_nonce, nonce);
        assert_eq!(view.key_data, &WPA2_RSN_IE);
    }

    #[test]
    fn test_annex_j_msg2_mic() {
        // IEEE 802.11 Annex J.3 Known-Answer Test Vector
        let aa = [0x00, 0x0b, 0x6b, 0x31, 0x6e, 0x12];
        let spa = [0x00, 0x0b, 0x6b, 0xbf, 0x86, 0xd2];
        let anonce = [
            0x52, 0x75, 0xe5, 0xd3, 0x2b, 0xe5, 0x5c, 0x06, 0x91, 0xb5, 0xc2, 0x19, 0x64, 0x2e,
            0xeb, 0x9a, 0xde, 0x16, 0x01, 0x00, 0x41, 0x2d, 0xe9, 0x41, 0xb6, 0x4a, 0x13, 0x2e,
            0xbf, 0xb5, 0x79, 0x97,
        ];
        let snonce = [
            0xcd, 0xac, 0x18, 0xfd, 0x06, 0x78, 0xdc, 0xf4, 0x5e, 0x6a, 0x88, 0xb1, 0x3d, 0x8d,
            0x85, 0xf8, 0xd0, 0x72, 0xee, 0xf0, 0xdb, 0x8e, 0x75, 0x20, 0x7e, 0xb4, 0xd3, 0x52,
            0x77, 0x57, 0x97, 0x37,
        ];
        let pmk = [
            0x0d, 0xc1, 0xc9, 0x9b, 0x0e, 0x85, 0x52, 0x80, 0xa7, 0x92, 0xab, 0x4f, 0x48, 0xde,
            0x21, 0x4e, 0x05, 0xca, 0x9f, 0x2c, 0x65, 0xc9, 0xf2, 0x99, 0x53, 0xa1, 0xf0, 0x1c,
            0x2d, 0x7d, 0x2d, 0x6f,
        ];

        // 1. Derive PTK from PMK, SPA, AA, SNonce, ANonce
        let ptk = crate::crypto::derive_ptk(&pmk, &spa, &aa, &snonce, &anonce);
        let mut kck = [0u8; 16];
        kck.copy_from_slice(&ptk[0..16]);

        let expected_kck = [
            0xec, 0x04, 0x7c, 0x60, 0x1e, 0x91, 0x27, 0x69, 0x06, 0x5f, 0xd6, 0xc8, 0x43, 0xc3,
            0x4c, 0xfd,
        ];
        assert_eq!(kck, expected_kck);

        // 2. Build full Message 2/4
        let msg2_info = KEY_INFO_VERSION_2 | KEY_INFO_KEY_TYPE_PAIRWISE | KEY_INFO_KEY_MIC;
        let replay_counter = 1u64;
        let frame = build_eapol_key_frame(
            &aa,
            &spa,
            msg2_info,
            0,
            replay_counter,
            &snonce,
            &WPA2_RSN_IE,
            &kck,
        );

        // Header and layout assertions
        assert_eq!(frame.len(), 14 + 4 + 95 + 22);
        assert_eq!(&frame[0..6], &aa);
        assert_eq!(&frame[6..12], &spa);
        assert_eq!(u16::from_be_bytes(frame[12..14].try_into().unwrap()), ETHERTYPE_EAPOL);
        assert_eq!(frame[14], EAPOL_VERSION_1);
        assert_eq!(frame[15], EAPOL_TYPE_KEY);
        assert_eq!(frame[18], KEY_DESC_IEEE80211);
        assert_eq!(u16::from_be_bytes(frame[19..21].try_into().unwrap()), msg2_info);
        assert_eq!(u64::from_be_bytes(frame[23..31].try_into().unwrap()), replay_counter);
        assert_eq!(&frame[31..63], &snonce);
        assert_eq!(&frame[113..135], &WPA2_RSN_IE);

        // Verify valid MIC check succeeds
        assert!(verify_eapol_mic(&frame, &kck));

        // Verify tampered frame fails MIC check
        let mut tampered = frame.clone();
        tampered[14] ^= 0x01; // corrupt EAPOL version
        assert!(!verify_eapol_mic(&tampered, &kck));

        let mut tampered_rsn = frame.clone();
        let last_idx = tampered_rsn.len() - 1;
        tampered_rsn[last_idx] ^= 0x01; // corrupt RSN IE
        assert!(!verify_eapol_mic(&tampered_rsn, &kck));

        let mut bad_kck = kck;
        bad_kck[0] ^= 0x01;
        assert!(!verify_eapol_mic(&frame, &bad_kck));

        // Ensure MIC is non-zero
        let mic = &frame[95..111];
        assert_ne!(mic, &[0u8; 16]);
    }

    #[test]
    fn test_reset_for_reassoc() {
        let mut supp = Wpa2Supplicant::new([1; 6], [2; 6], [3; 32]);
        supp.state = SupplicantState::Authenticated;
        supp.kck = [4; 16];
        supp.tk = [5; 16];
        supp.last_replay = 42;

        supp.reset_for_reassoc([8; 6]);
        assert_eq!(supp.state, SupplicantState::WaitingMsg1);
        assert_eq!(supp.ap_mac, [8; 6]);
        assert_eq!(supp.kck, [0; 16]);
        assert_eq!(supp.tk, [0; 16]);
        assert_eq!(supp.last_replay, 0);
    }

    #[test]
    fn test_handle_retransmitted_msg3() {
        let mut supp = Wpa2Supplicant::new([1; 6], [2; 6], [3; 32]);
        supp.state = SupplicantState::Authenticated;
        let anonce = [0x5au8; 32];
        let kck = [0x7bu8; 16];
        supp.anonce = anonce;
        supp.kck = kck;
        supp.last_replay = 4;

        // Build mock retransmitted Msg 3 with replay_counter = 5
        let msg3_info = KEY_INFO_VERSION_2 | KEY_INFO_KEY_TYPE_PAIRWISE | KEY_INFO_KEY_ACK | KEY_INFO_KEY_MIC;
        let frame = build_eapol_key_frame(
            &supp.sta_mac,
            &supp.ap_mac,
            msg3_info,
            16,
            5,
            &anonce,
            &[],
            &kck,
        );

        // Verify successful handling and Msg 4 generation
        let msg4 = supp.handle_retransmitted_msg3(&frame).expect("handle retransmitted msg 3");
        assert_eq!(supp.last_replay, 5);
        assert!(verify_eapol_mic(&msg4, &kck));

        let view4 = EapolKeyView::parse(&msg4).expect("parse msg 4");
        assert_eq!(view4.replay_counter, 5);
        assert_eq!(view4.dst_mac, supp.ap_mac);
        assert_eq!(view4.src_mac, supp.sta_mac);
        assert_eq!(
            view4.key_info,
            KEY_INFO_VERSION_2 | KEY_INFO_KEY_TYPE_PAIRWISE | KEY_INFO_KEY_MIC | KEY_INFO_SECURE
        );

        // Frame with lower replay counter should be rejected
        let old_frame = build_eapol_key_frame(
            &supp.sta_mac,
            &supp.ap_mac,
            msg3_info,
            16,
            4,
            &anonce,
            &[],
            &kck,
        );
        assert!(supp.handle_retransmitted_msg3(&old_frame).is_err());

        // Frame with wrong ANonce should be rejected
        let bad_nonce = [0x99u8; 32];
        let bad_nonce_frame = build_eapol_key_frame(
            &supp.sta_mac,
            &supp.ap_mac,
            msg3_info,
            16,
            6,
            &bad_nonce,
            &[],
            &kck,
        );
        assert!(supp.handle_retransmitted_msg3(&bad_nonce_frame).is_err());

        // Frame with invalid MIC should be rejected
        let mut bad_mic_frame = frame.clone();
        bad_mic_frame[95] ^= 0xff;
        assert!(supp.handle_retransmitted_msg3(&bad_mic_frame).is_err());
    }
}
