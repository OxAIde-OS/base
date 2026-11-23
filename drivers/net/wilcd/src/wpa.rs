//! Host-side WPA2-PSK supplicant glue for the WILC firmware.
//!
//! The firmware only does 802.11 authentication/association; EAPOL frames travel over the normal
//! data path and the host runs the 4-way / group-key handshake (reusing bwfmd's `eapol.rs` and
//! `crypto.rs`), then installs the keys with WID_ADD_PTK / WID_ADD_RX_GTK. This is the model the
//! mainline driver + wpa_supplicant use on this chip with firmware 16.1.2.
//!
//! HARD PRIVACY RULE: never log SSID, BSSID, PSK, PMK or key bytes.

use std::thread;
use std::time::Duration;

use sdhcid::sdhci::Sdhci;

use crate::crypto;
use crate::eapol::{SupplicantState, Wpa2Supplicant};
use crate::regs::ChipModel;
use crate::transport;
use crate::wid::{self, WidVal};

pub const ETHERTYPE_EAPOL: u16 = 0x888e;

/// Derive the 32-byte PMK from the configured credential: 64 hex characters are taken as the PMK,
/// anything else is a passphrase run through PBKDF2-HMAC-SHA1 (4096 rounds, salt = SSID).
pub fn derive_pmk(ssid: &str, psk: &str) -> [u8; 32] {
    if psk.len() == 64 {
        if let Some(k) = crypto::parse_hex_pmk(psk) {
            log::info!("wilcd: WPA2: PMK given as 64 hex characters");
            return k;
        }
    }
    let mut out = [0u8; 32];
    crypto::pbkdf2_sha1(psk.as_bytes(), ssid.as_bytes(), 4096, &mut out);
    log::info!("wilcd: WPA2: derived PMK via PBKDF2 (ssid_len={}, psk_len={})", ssid.len(), psk.len());
    out
}

pub fn is_eapol(eth: &[u8]) -> bool {
    eth.len() >= 14 && u16::from_be_bytes([eth[12], eth[13]]) == ETHERTYPE_EAPOL
}

/// PTK message for WID_ADD_PTK: |AP address 6|key len 1|TK 16|Rx MIC 8|Tx MIC 8| (MIC fields
/// are unused for CCMP).
pub fn build_ptk_msg(ap: &[u8; 6], tk: &[u8; 16]) -> Vec<u8> {
    let mut m = vec![0u8; 39];
    m[..6].copy_from_slice(ap);
    m[6] = 16;
    m[7..23].copy_from_slice(tk);
    m
}

/// Length of the group-key WID value. v11.3 used 40 (|AP 6|RSC 8|id 1|len 1|TK 16|RxMIC 8|); the
/// Linux trace with firmware 16.1.2 writes a 136-byte packet for it (WID value 45..48 bytes), so
/// a TxMIC field (8 zero bytes, as in the PTK message) is appended: 48. /etc/net/wilc-gtk-len
/// (e.g. "40") overrides it for experiments.
fn gtk_msg_len() -> usize {
    std::fs::read_to_string("/etc/net/wilc-gtk-len")
        .ok()
        .and_then(|t| t.trim().parse::<usize>().ok())
        .filter(|n| (40..=64).contains(n))
        .unwrap_or(48)
}

/// GTK message for WID_ADD_RX_GTK: |AP address 6|Key RSC 8|key id 1|key len 1|TK 16|Rx MIC 8|Tx MIC 8|.
pub fn build_gtk_msg(ap: &[u8; 6], gtk: &[u8; 16], key_id: u8) -> Vec<u8> {
    let mut m = vec![0u8; gtk_msg_len()];
    m[..6].copy_from_slice(ap);
    m[14] = key_id;
    m[15] = 16;
    m[16..32].copy_from_slice(gtk);
    m
}

pub struct Wpa {
    pub supp: Wpa2Supplicant,
    pub authenticated: bool,
    pub ap: [u8; 6],
}

impl Wpa {
    pub fn new(sta_mac: [u8; 6], ap: [u8; 6], pmk: [u8; 32]) -> Self {
        Self {
            supp: Wpa2Supplicant::new(sta_mac, ap, pmk),
            authenticated: false,
            ap,
        }
    }

    fn tx(&self, sdhci: &mut Sdhci, chip: ChipModel, frame: &[u8], what: &str) {
        match transport::vmm_tx_data_packet(sdhci, chip, frame, &self.ap) {
            Ok(()) => log::info!("wilcd: WPA2: sent {what} ({} bytes)", frame.len()),
            Err(e) => log::warn!("wilcd: WPA2: sending {what} failed: {e}"),
        }
    }

    fn set_key(&self, sdhci: &mut Sdhci, chip: ChipModel, wid_id: u16, msg: Vec<u8>, what: &str) -> bool {
        let seq = transport::alloc_seq();
        let msg_len = msg.len();
        let cmd = wid::build_set_cmd(seq, wid_id, WidVal::Str(msg));
        match transport::send_cmd_wait_resp(sdhci, chip, &cmd, seq, Duration::from_secs(2)) {
            Ok(resp) => {
                // The reply is a WID_STATUS element (value 1 = success in the traces); log WID ids and
                // the value bytes (no key material is echoed back).
                let status: Vec<String> = resp
                    .iter()
                    .map(|(w, v)| format!("{w:#06x}={:02x?}", &v[..v.len().min(4)]))
                    .collect();
                log::info!("wilcd: WPA2: {what} installed (msg {} bytes, reply {})", msg_len, status.join(" "));
                true
            }
            Err(e) => {
                log::error!("wilcd: WPA2: installing {what} failed: {e}");
                false
            }
        }
    }

    /// Feed one received Ethernet frame whose ethertype is EAPOL. Returns true when this call
    /// completed the pairwise handshake.
    pub fn on_eapol(&mut self, sdhci: &mut Sdhci, chip: ChipModel, eth: &[u8]) -> bool {
        match self.supp.state {
            SupplicantState::WaitingMsg1 | SupplicantState::Unassociated => match self.supp.handle_msg1(eth) {
                Ok(msg2) => {
                    log::info!("wilcd: WPA2: received msg 1/4");
                    self.tx(sdhci, chip, &msg2, "msg 2/4");
                }
                Err(e) => log::warn!("wilcd: WPA2: msg 1/4 error: {e}"),
            },
            SupplicantState::WaitingMsg3 => match self.supp.handle_msg3(eth) {
                Ok((msg4, tk, gtk, gtk_id)) => {
                    log::info!("wilcd: WPA2: received msg 3/4 (MIC ok)");
                    // msg 4/4 must leave unencrypted: send it BEFORE the pairwise key is armed.
                    self.tx(sdhci, chip, &msg4, "msg 4/4");
                    thread::sleep(Duration::from_millis(30));
                    let ap = self.ap;
                    let ok_p = self.set_key(sdhci, chip, wid::WID_ADD_PTK, build_ptk_msg(&ap, &tk), "pairwise key");
                    let ok_g = self.set_key(
                        sdhci,
                        chip,
                        wid::WID_ADD_RX_GTK,
                        build_gtk_msg(&ap, &gtk, gtk_id),
                        "group key",
                    );
                    self.authenticated = ok_p && ok_g;
                    log::info!(
                        "wilcd: WPA2: 4-way handshake complete (pairwise ok={ok_p}, group ok={ok_g}, gtk_id={gtk_id})"
                    );
                    return self.authenticated;
                }
                Err(e) => {
                    log::warn!("wilcd: WPA2: msg 3/4 error: {e}; trying as retransmitted msg 1/4");
                    if let Ok(msg2) = self.supp.handle_msg1(eth) {
                        self.tx(sdhci, chip, &msg2, "msg 2/4 (after retransmitted msg 1/4)");
                    }
                }
            },
            SupplicantState::Authenticated => {
                if let Ok(msg4) = self.supp.handle_retransmitted_msg3(eth) {
                    log::info!("wilcd: WPA2: retransmitted msg 3/4; answering with msg 4/4 again");
                    self.tx(sdhci, chip, &msg4, "msg 4/4 (retransmit)");
                } else if let Ok((g2, gtk, gtk_id)) = self.supp.handle_group_msg1(eth) {
                    log::info!("wilcd: WPA2: group rekey msg 1/2 (gtk_id={gtk_id})");
                    self.tx(sdhci, chip, &g2, "group msg 2/2");
                    let ap = self.ap;
                    self.set_key(sdhci, chip, wid::WID_ADD_RX_GTK, build_gtk_msg(&ap, &gtk, gtk_id), "rekeyed group key");
                } else if let Ok(msg2) = self.supp.handle_msg1(eth) {
                    log::info!("wilcd: WPA2: re-authentication msg 1/4");
                    self.authenticated = false;
                    self.tx(sdhci, chip, &msg2, "msg 2/4 (re-auth)");
                } else {
                    log::debug!("wilcd: WPA2: ignoring unexpected EAPOL frame");
                }
            }
        }
        false
    }
}

/// Run the handshake after association: feed frames that arrived early, then poll the RX queue
/// until the pairwise keys are installed, the firmware reports a disconnect, or `timeout` expires.
pub fn run_handshake(
    w: &mut Wpa,
    sdhci: &mut Sdhci,
    chip: ChipModel,
    pending: Vec<Vec<u8>>,
    timeout: Duration,
) -> bool {
    let start = std::time::Instant::now();
    let mut last_diag = std::time::Instant::now();
    let mut rx_packets = 0u32;
    for f in pending {
        log::info!("wilcd: WPA2: early data frame: {} bytes, eapol={}", f.len(), is_eapol(&f));
        if is_eapol(&f) && w.on_eapol(sdhci, chip, &f) {
            return true;
        }
    }
    while start.elapsed() < timeout {
        // Frames that were stashed while a command reply was awaited come first.
        let mut chunks = transport::take_stash();
        match transport::rx_packet(sdhci, chip) {
            Ok(Some(buf)) => {
                rx_packets += 1;
                chunks.extend(transport::parse_rx_chunks(&buf));
            }
            Ok(None) => {}
            Err(e) => {
                log::warn!("wilcd: WPA2: rx error during handshake: {e}");
                thread::sleep(Duration::from_millis(20));
            }
        }
        if chunks.is_empty() {
            if last_diag.elapsed() >= Duration::from_secs(1) {
                last_diag = std::time::Instant::now();
                let (flag, words) = transport::rx_status(sdhci, chip);
                log::info!(
                    "wilcd: WPA2: waiting ({:?}): rx packets so far {rx_packets}, irq flag {flag:#04x}, pending size {words} words",
                    start.elapsed()
                );
            }
            thread::sleep(Duration::from_millis(3));
            continue;
        }
        for chunk in chunks {
            if !chunk.is_cfg {
                let et = if chunk.payload.len() >= 14 {
                    u16::from_be_bytes([chunk.payload[12], chunk.payload[13]])
                } else {
                    0
                };
                log::info!("wilcd: WPA2: data frame {} bytes, ethertype {:#06x}", chunk.payload.len(), et);
                if is_eapol(&chunk.payload) && w.on_eapol(sdhci, chip, &chunk.payload) {
                    return true;
                }
            } else {
                log::info!(
                    "wilcd: WPA2: cfg message {:#04x} ('{}'), {} bytes",
                    chunk.msg_type,
                    chunk.msg_type as char,
                    chunk.payload.len()
                );
                if chunk.msg_type == wid::MSG_TYPE_STATUS_INFO
                    && chunk.payload.len() >= 8
                    && u16::from_le_bytes([chunk.payload[4], chunk.payload[5]]) == wid::WID_STATUS
                    && chunk.payload[7] == 0
                {
                    log::warn!("wilcd: WPA2: firmware reported disconnect during handshake");
                    return false;
                }
            }
        }
    }
    log::warn!("wilcd: WPA2: 4-way handshake timed out after {:?}", timeout);
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_key_messages_layout() {
        let ap = [1, 2, 3, 4, 5, 6];
        let tk = [0xaa; 16];
        let p = build_ptk_msg(&ap, &tk);
        assert_eq!(p.len(), 39);
        assert_eq!(&p[..6], &ap);
        assert_eq!(p[6], 16);
        assert_eq!(&p[7..23], &tk);
        let g = build_gtk_msg(&ap, &tk, 2);
        assert_eq!(g.len(), 48);
        assert_eq!(g[14], 2);
        assert_eq!(g[15], 16);
        assert_eq!(&g[16..32], &tk);
        assert!(g[32..].iter().all(|&b| b == 0));
    }

    #[test]
    fn test_is_eapol() {
        let mut f = vec![0u8; 14];
        f[12] = 0x88;
        f[13] = 0x8e;
        assert!(is_eapol(&f));
        f[13] = 0x00;
        assert!(!is_eapol(&f));
    }
}
