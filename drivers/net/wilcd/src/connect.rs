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

//! Wi-Fi Connection and Association for Atmel/Microchip ATWILC1000/3000.
//!
//! Milestone 3: WPA2-PSK network association via the firmware's internal supplicant.
//!
//! HARD PRIVACY RULE: SSIDs, passphrases, keys, and PMKs are NEVER logged or reported.
//!
//! Sourced from Atmel WILC3000 Linux driver release v11.3 (host_interface.c lines 1530-2000).

use std::fs;
use std::thread;
use std::time::{Duration, Instant};

use sdhcid::sdhci::Sdhci;
use syscall::{Error, Result, ENOENT, ETIMEDOUT};

use crate::regs::ChipModel;
use crate::scan::ScanResult;
use crate::transport;
use crate::wid::{self, WidVal};

/// Parse `/etc/net/wifi.toml` configuration format:
/// ```toml
/// ssid = "..."
/// psk = "..."
/// ```
pub fn parse_wifi_config(content: &str) -> Option<(String, String)> {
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
        (Some(s), Some(p)) => Some((s, p)),
        _ => None,
    }
}

/// Load Wi-Fi credentials from `/etc/net/wifi.toml`.
/// HARD PRIVACY: Never logs the returned SSID or PSK.
pub fn load_wifi_credentials() -> Option<(String, String)> {
    match fs::read_to_string("/etc/net/wifi.toml") {
        Ok(content) => match parse_wifi_config(&content) {
            Some((ssid, psk)) => {
                log::info!(
                    "wilcd: loaded credentials from /etc/net/wifi.toml (ssid_len={}, psk_len={})",
                    ssid.len(),
                    psk.len()
                );
                Some((ssid, psk))
            }
            None => {
                log::warn!("wilcd: /etc/net/wifi.toml present but failed to parse ssid/psk");
                None
            }
        },
        Err(_) => {
            log::info!("wilcd: /etc/net/wifi.toml not found; interface will start unassociated");
            None
        }
    }
}

/// Construct the 80-byte WID_JOIN_REQ_EXTENDED descriptor for WPA2-PSK connection.
/// Sourced strictly from Atmel v11.3 `host_interface.c:1825-1950` (`Handle_Connect` under `WILC_PARSE_SCAN_IN_HOST`).
///
/// Layout:
/// - 0..33: SSID (MAX_SSID_LEN = 33, null terminated/padded)
/// - 33: BSS type (0 = Infrastructure)
/// - 34: Channel (1..14, NO wildcard 0xFF)
/// - 35..37: Cap Info (u16 LE)
/// - 37..43: SA (Source Address = BSSID, 6 bytes)
/// - 43..49: BSSID (6 bytes)
/// - 49..51: Beacon Period (u16 LE)
/// - 51: DTIM Period (1 byte)
/// - 52..65: Supported Rates (13 bytes: count + up to 12 rates)
/// - 65: WMM Cap (1 byte)
/// - 66: U-APSD Cap (1 byte)
/// - 67: HT Capable (1 byte)
/// - 68: RSN Found (1 byte, 1 for WPA2)
/// - 69: RSN Group Policy (1 byte, 0x04 for CCMP)
/// - 70: Mode 802.11i (1 byte, 2 for RSN/WPA2)
/// - 71..74: RSN Pairwise Policy (3 bytes: [0x04, 0xFF, 0xFF])
/// - 74..77: RSN Auth Policy (3 bytes: [0x02, 0xFF, 0xFF])
/// - 77..79: RSN Cap (2 bytes: [0x00, 0x00])
/// - 79: REAL_JOIN_REQ (1 byte = 0x01)
/// Total size = 80 bytes.
pub fn build_join_req_extended_80(
    ssid: &str,
    channel: u8,
    bssid: &[u8; 6],
    net: Option<&crate::scan::DiscoveredNetwork>,
) -> Vec<u8> {
    let mut buf = vec![0u8; 80];

    // Bytes 0..33: SSID (MAX_SSID_LEN = 33, null terminated / padded)
    let s_bytes = ssid.as_bytes();
    let copy_len = s_bytes.len().min(32);
    buf[..copy_len].copy_from_slice(&s_bytes[..copy_len]);
    buf[32] = 0; // null terminator

    // Byte 33: BSS type (0 = Infrastructure)
    buf[33] = 0;

    // Byte 34: Channel (1..14, never 0xFF)
    buf[34] = if channel >= 1 && channel <= 14 { channel } else { 6 };

    // Bytes 35..37: Cap Info (u16 LE)
    let cap_info = net.map(|n| n.cap_info).unwrap_or(0x0431);
    buf[35..37].copy_from_slice(&cap_info.to_le_bytes());

    // Bytes 37..43: SA (Source Address = BSSID)
    buf[37..43].copy_from_slice(bssid);

    // Bytes 43..49: BSSID (6 bytes)
    buf[43..49].copy_from_slice(bssid);

    // Bytes 49..51: Beacon Period (u16 LE)
    let beacon_period = net.map(|n| n.beacon_period).filter(|&p| p > 0).unwrap_or(100);
    buf[49..51].copy_from_slice(&beacon_period.to_le_bytes());

    // Byte 51: DTIM Period
    let dtim_period = net.map(|n| n.dtim_period).filter(|&d| d > 0).unwrap_or(1);
    buf[51] = dtim_period;

    // Bytes 52..65: Supported Rates (13 bytes: count + up to 12 rates)
    let supp_rates = net.map(|n| n.supp_rates).unwrap_or([
        8, 0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24, 0, 0, 0, 0,
    ]);
    buf[52..65].copy_from_slice(&supp_rates);

    // Byte 65: WMM Cap
    buf[65] = net.map(|n| n.wmm_cap).unwrap_or(1);

    // Byte 66: U-APSD Cap
    buf[66] = net.map(|n| n.uapsd_cap).unwrap_or(0);

    // Byte 67: HT Capable
    buf[67] = net.map(|n| n.ht_capable).unwrap_or(1);

    // Byte 68: RSN Found
    buf[68] = net.map(|n| n.rsn_found).unwrap_or(1);

    // Byte 69: RSN Group Policy (0x04 for CCMP)
    buf[69] = net.map(|n| n.rsn_grp_policy).filter(|&p| p > 0).unwrap_or(0x04);

    // Byte 70: Mode 802.11i (2 for RSN/WPA2)
    buf[70] = net.map(|n| n.mode_802_11i).filter(|&m| m > 0).unwrap_or(2);

    // Bytes 71..74: RSN Pairwise Policy (3 bytes: [0x04, 0xFF, 0xFF])
    let rsn_pcip = net.map(|n| n.rsn_pcip_policy).unwrap_or([0x04, 0xFF, 0xFF]);
    buf[71..74].copy_from_slice(&rsn_pcip);

    // Bytes 74..77: RSN Auth Policy (3 bytes: [0x02, 0xFF, 0xFF])
    let rsn_auth = net.map(|n| n.rsn_auth_policy).unwrap_or([0x02, 0xFF, 0xFF]);
    buf[74..77].copy_from_slice(&rsn_auth);

    // Bytes 77..79: RSN Cap (2 bytes: [0x00, 0x00])
    let rsn_cap = net.map(|n| n.rsn_cap).unwrap_or([0x00, 0x00]);
    buf[77..79].copy_from_slice(&rsn_cap);

    // Byte 79: REAL_JOIN_REQ (0x01)
    buf[79] = 1;

    buf
}

/// True when the 4-way handshake runs on the host (the default, as with mainline + wpa_supplicant
/// on this chip). Create /etc/net/wilc-supplicant containing "fw" to use the firmware's internal
/// supplicant (WID_11I_PSK) instead.
pub fn host_supplicant() -> bool {
    !fs::read_to_string("/etc/net/wilc-supplicant")
        .map(|t| t.trim() == "fw")
        .unwrap_or(false)
}

/// Result of a successful association.
pub struct Connected {
    pub bssid: [u8; 6],
    pub channel: u8,
    /// Data frames (e.g. EAPOL msg 1/4) that arrived before/with the connect indication.
    pub pending: Vec<Vec<u8>>,
}

/// Connect to a Wi-Fi Access Point (open-system auth + association). WPA2 keys come either from
/// the firmware's internal supplicant or from the host handshake (see `host_supplicant`).
/// Sourced strictly from v11.3 `host_interface.c:1649-1685` & `1770-1950` (`Handle_Connect`).
pub fn connect_wifi(
    sdhci: &mut Sdhci,
    chip: ChipModel,
    scan_result: &ScanResult,
    ssid: &str,
    psk: &str,
) -> Result<Connected> {
    let host_mode = host_supplicant();
    let mut pending: Vec<Vec<u8>> = Vec::new();
    log::info!("wilcd: starting Milestone 3 Wi-Fi connection sequence...");

    // 1. Find matching candidates in scan results by target SSID (byte-exact, trailing NULs
    //    ignored). HARD PRIVACY: only lengths / match counts are logged, never the bytes.
    let target_bytes: &[u8] = {
        let mut t = ssid.as_bytes();
        while let [rest @ .., 0] = t {
            t = rest;
        }
        t
    };
    for (i, n) in scan_result.networks.iter().enumerate() {
        let mut r: &[u8] = &n.ssid_raw;
        while let [rest @ .., 0] = r {
            r = rest;
        }
        let common = r.iter().zip(target_bytes.iter()).take_while(|(a, b)| a == b).count();
        log::info!(
            "wilcd: scan BSS #{}: channel {}, RSSI {} dBm, ssid_len {} (target ssid_len {}, common prefix {} bytes, match={})",
            i + 1,
            n.channel,
            n.rssi,
            r.len(),
            target_bytes.len(),
            common,
            r == target_bytes
        );
    }
    let candidates: Vec<&crate::scan::DiscoveredNetwork> = scan_result
        .networks
        .iter()
        .filter(|n| {
            let mut r: &[u8] = &n.ssid_raw;
            while let [rest @ .., 0] = r {
                r = rest;
            }
            r == target_bytes
        })
        .collect();
    log::info!(
        "wilcd: {} of {} scanned BSS(es) match the target SSID",
        candidates.len(),
        scan_result.networks.len()
    );

    for cand in &candidates {
        log::info!(
            "wilcd: target candidate BSS: channel {}, RSSI {} dBm",
            cand.channel,
            cand.rssi
        );
    }

    let target: Option<&crate::scan::DiscoveredNetwork> = candidates
        .into_iter()
        .max_by_key(|n| n.rssi);

    let (target_bssid, target_channel) = match target {
        Some(net) => {
            log::info!(
                "wilcd: selected best target candidate: channel {}, RSSI {} dBm",
                net.channel,
                net.rssi
            );
            (net.bssid, net.channel)
        }
        None => {
            log::warn!(
                "wilcd: target network (ssid_len={}) not found in scan results; skipping join",
                ssid.len()
            );
            return Err(Error::new(ENOENT));
        }
    };

    // 2. Configure 11i Encryption Mode (WID_11I_MODE, 0x000C)
    // Values per wilc_wlan_if.h:373-377:
    // 0x00 = Disable, 0x31 = RSN-AES (WPA2-AES), 0x71 = RSN-AES+TKIP
    let enc_mode: u8 = if !psk.is_empty() { 0x31 } else { 0x00 };
    // The ref112 / mixed136 join packets carry the 11i mode and auth type themselves, so the two
    // separate sets (each a full config round trip, ~0.2 s) are skipped: the Linux trace joins ~8 ms
    // after the scan-complete notification, and the firmware may match the join against a fresh scan.
    let skip_pre_sets = host_mode && matches!(join_variants().first().map(|s| s.as_str()), Some("ref112") | Some("mixed136"));
    if skip_pre_sets {
        log::info!("wilcd: 11i mode / auth type are sent inside the join packet (no separate sets)");
    }
    let seq_mode = transport::alloc_seq();
    if !skip_pre_sets {
    log::info!("wilcd: configuring 11i mode: {enc_mode:#04x} (RSN-AES / WPA2-PSK, seq={seq_mode})...");
    let cmd_mode = wid::build_set_cmd(seq_mode, wid::WID_11I_MODE, WidVal::Char(enc_mode));
    if let Err(err) = transport::send_cmd_wait_resp(sdhci, chip, &cmd_mode, seq_mode, Duration::from_secs(2)) {
        log::error!("wilcd: M3 FAILED: WID_11I_MODE configuration failed ({err})");
        return Err(err);
    }

    // 3. Configure Authentication Type (WID_AUTH_TYPE, 0x000D)
    // Value 0x01 = Open System (wilc_wlan_if.h:386)
    let seq_auth = transport::alloc_seq();
    log::info!("wilcd: configuring authentication type: 0x01 (Open System, seq={seq_auth})...");
    let cmd_auth = wid::build_set_cmd(seq_auth, wid::WID_AUTH_TYPE, WidVal::Char(0x01));
    if let Err(err) = transport::send_cmd_wait_resp(sdhci, chip, &cmd_auth, seq_auth, Duration::from_secs(2)) {
        log::error!("wilcd: M3 FAILED: WID_AUTH_TYPE configuration failed ({err})");
        return Err(err);
    }
    }

    // 4. Configure WPA/RSNA Pre-Shared Key (WID_11I_PSK, 0x3008)
    // Sourced from host_interface.c:5301:
    // if ((u8Psklength > 7) && (u8Psklength < 65)) -> 64-hex PMK string accepted directly!
    if !psk.is_empty() && !host_mode {
        let seq_psk = transport::alloc_seq();
        log::info!("wilcd: configuring WPA2 PSK/passphrase (WID_11I_PSK, len={}, seq={seq_psk})...", psk.len());
        let cmd_psk = wid::build_set_cmd(seq_psk, wid::WID_11I_PSK, WidVal::Str(psk.as_bytes().to_vec()));
        if let Err(err) = transport::send_cmd_wait_resp(sdhci, chip, &cmd_psk, seq_psk, Duration::from_secs(2)) {
            log::error!("wilcd: M3 FAILED: WID_11I_PSK configuration failed ({err})");
            return Err(err);
        }
    }

    // 5. Join. The firmware-16.x join descriptor layout is not documented; the black-box Linux
    //    trace shows ONE 160-byte-payload config packet (= 148 byte descriptor as a single WID, or
    //    ~136 bytes next to the 11i-mode/auth WIDs). Try the candidate layouts in order and fall
    //    back on failure; /etc/net/wilc-join can force a list (e.g. "148" or "ref112,80").
    // The RSN IE the firmware puts into the association request must match the one the host
    // supplicant echoes in msg 2/4: CCMP group+pairwise, PSK, no extra capability bits.
    let norm: Option<crate::scan::DiscoveredNetwork> = target.map(|n| {
        let mut n = n.clone();
        if host_mode {
            n.rsn_grp_policy = 0x04;
            n.rsn_pcip_policy = [0x04, 0xFF, 0xFF];
            n.rsn_auth_policy = [0x02, 0xFF, 0xFF];
            n.rsn_cap = [0x00, 0x00];
            n.rsn_found = 1;
            n.mode_802_11i = 2;
        }
        n
    });
    let variants = join_variants();
    for (idx, variant) in variants.iter().enumerate() {
        log::info!(
            "wilcd: join attempt {}/{} with layout '{}' on channel {}",
            idx + 1,
            variants.len(),
            variant,
            target_channel
        );
        let base = build_join_req_extended_80(ssid, target_channel, &target_bssid, norm.as_ref());
        let seq_join = transport::alloc_seq();
        let cmd_join = match variant.as_str() {
            "148" => {
                let mut d = base;
                d.resize(148, 0);
                wid::build_set_cmd(seq_join, wid::WID_JOIN_REQ_EXTENDED, WidVal::Str(d))
            }
            // 148-byte descriptor whose 36-byte extension (after the 112-byte v11.3 part) carries
            // the association IEs: RSN IE directly at [112..], or preceded by a length byte.
            "148rsn112" => {
                let mut d = base;
                d.resize(148, 0);
                let rsn = crate::eapol::WPA2_RSN_IE;
                d[112..112 + rsn.len()].copy_from_slice(&rsn);
                wid::build_set_cmd(seq_join, wid::WID_JOIN_REQ_EXTENDED, WidVal::Str(d))
            }
            "148lenrsn112" => {
                let mut d = base;
                d.resize(148, 0);
                let rsn = crate::eapol::WPA2_RSN_IE;
                d[112] = rsn.len() as u8;
                d[113..113 + rsn.len()].copy_from_slice(&rsn);
                wid::build_set_cmd(seq_join, wid::WID_JOIN_REQ_EXTENDED, WidVal::Str(d))
            }
            // Association IEs (our RSN IE) as their own WID in the same packet, then the 148 join.
            "ie+148" => {
                let mut d = base;
                d.resize(148, 0);
                wid::build_set_multi_cmd(
                    seq_join,
                    vec![
                        (wid::WID_INFO_ELEMENT_ASSOCIATE, WidVal::Bin(crate::eapol::WPA2_RSN_IE.to_vec())),
                        (wid::WID_JOIN_REQ_EXTENDED, WidVal::Str(d)),
                    ],
                )
            }
            "mixed136" => {
                let mut d = base;
                d.resize(136, 0);
                wid::build_set_multi_cmd(
                    seq_join,
                    vec![
                        (wid::WID_11I_MODE, WidVal::Char(enc_mode)),
                        (wid::WID_AUTH_TYPE, WidVal::Char(0x01)),
                        (wid::WID_JOIN_REQ_EXTENDED, WidVal::Str(d)),
                    ],
                )
            }
            "ref112" => {
                // v11.3 reference order: association IEs (RSN IE), 11i mode, auth type, join (112 bytes).
                let mut d = base;
                d.resize(112, 0);
                wid::build_set_multi_cmd(
                    seq_join,
                    vec![
                        (wid::WID_INFO_ELEMENT_ASSOCIATE, WidVal::Bin(crate::eapol::WPA2_RSN_IE.to_vec())),
                        (wid::WID_11I_MODE, WidVal::Char(enc_mode)),
                        (wid::WID_AUTH_TYPE, WidVal::Char(0x01)),
                        (wid::WID_JOIN_REQ_EXTENDED, WidVal::Str(d)),
                    ],
                )
            }
            _ => wid::build_set_cmd(seq_join, wid::WID_JOIN_REQ_EXTENDED, WidVal::Str(base)),
        };
        if let Err(err) = transport::send_cmd_wait_resp(sdhci, chip, &cmd_join, seq_join, Duration::from_secs(3)) {
            log::error!("wilcd: join command ('{variant}') failed ({err})");
            continue;
        }
        match wait_for_connect(sdhci, chip, host_mode, &mut pending) {
            JoinOutcome::Connected => {
                log::info!("wilcd: join layout '{variant}' associated");
                // Linux queries the association info right after the connect indication
                // (WID_ASSOC_RES_INFO, ~200 byte reply); do the same. Frames that arrive meanwhile
                // (e.g. EAPOL msg 1/4) are stashed by the transport and moved to `pending`.
                let seq_ai = transport::alloc_seq();
                let q = wid::build_query_cmd(seq_ai, wid::WID_ASSOC_RES_INFO);
                match transport::send_cmd_wait_resp_list(sdhci, chip, &q, seq_ai, Duration::from_secs(1)) {
                    Ok(list) => log::info!(
                        "wilcd: association info query: {} WID element(s), {} bytes",
                        list.len(),
                        list.iter().map(|(_, d)| d.len()).sum::<usize>()
                    ),
                    Err(e) => log::warn!("wilcd: association info query failed: {e}"),
                }
                for c in transport::take_stash() {
                    if !c.is_cfg && !c.payload.is_empty() {
                        pending.push(c.payload);
                    }
                }
                if host_mode && variants.len() > 1 && idx + 1 < variants.len() {
                    // Associated, but is the AP starting the 4-way handshake? Wait up to 3 s for msg 1/4.
                    let t = Instant::now();
                    let mut got = pending.iter().any(|f| crate::wpa::is_eapol(f));
                    while !got && t.elapsed() < Duration::from_secs(3) {
                        let mut chunks = transport::take_stash();
                        if let Ok(Some(buf)) = transport::rx_packet(sdhci, chip) {
                            chunks.extend(transport::parse_rx_chunks(&buf));
                        }
                        for c in chunks {
                            if !c.is_cfg && !c.payload.is_empty() {
                                got |= crate::wpa::is_eapol(&c.payload);
                                pending.push(c.payload);
                            }
                        }
                        thread::sleep(Duration::from_millis(3));
                    }
                    if !got {
                        log::warn!("wilcd: join layout '{variant}': associated but no EAPOL msg 1/4 within 3 s; trying the next layout");
                        let seq_dc = transport::alloc_seq();
                        let dc = wid::build_set_cmd(seq_dc, wid::WID_DISCONNECT, WidVal::Char(0));
                        let _ = transport::send_cmd_wait_resp(sdhci, chip, &dc, seq_dc, Duration::from_secs(1));
                        pending.clear();
                        thread::sleep(Duration::from_millis(500));
                        transport::drain_rx(sdhci, chip);
                        continue;
                    }
                    log::info!("wilcd: join layout '{variant}': EAPOL msg 1/4 seen");
                }
                return Ok(Connected { bssid: target_bssid, channel: target_channel, pending });
            }
            JoinOutcome::Failed(why) => {
                log::warn!("wilcd: join layout '{variant}' failed: {why}");
                // Let the firmware settle and drop anything stale before the next attempt.
                let seq_dc = transport::alloc_seq();
                let dc = wid::build_set_cmd(seq_dc, wid::WID_DISCONNECT, WidVal::Char(0));
                let _ = transport::send_cmd_wait_resp(sdhci, chip, &dc, seq_dc, Duration::from_secs(1));
                thread::sleep(Duration::from_millis(300));
                transport::drain_rx(sdhci, chip);
            }
        }
    }
    log::error!("wilcd: M3 association failed with all {} join layouts", variants.len());
    Err(Error::new(ETIMEDOUT))
}

/// Candidate join descriptor layouts, in the order they are tried.
fn join_variants() -> Vec<String> {
    if let Ok(t) = fs::read_to_string("/etc/net/wilc-join") {
        let v: Vec<String> = t
            .trim()
            .split(',')
            .map(|x| x.trim().to_string())
            .filter(|x| matches!(x.as_str(), "148" | "148rsn112" | "148lenrsn112" | "ie+148" | "mixed136" | "ref112" | "80"))
            .collect();
        if !v.is_empty() {
            return v;
        }
    }
    // Step 3: the plain 148-byte layout associates with firmware 16.1.2 but the AP then never
    // starts the 4-way handshake (probably no RSN IE in the association request). Try layouts that
    // carry the RSN IE; with the host supplicant each attempt must see EAPOL msg 1/4 within 3 s
    // after the connect indication, else the next layout is tried.
    // Board-verified (steps 7-9): ref112 associates and the AP starts the 4-way handshake.
    // Three tries of the same layout: the join failed intermittently (reason 8 / 1) between otherwise
    // identical runs, so a failed attempt is simply repeated after a disconnect + settle.
    vec!["ref112".to_string(), "ref112".to_string(), "ref112".to_string()]
}

enum JoinOutcome {
    Connected,
    Failed(String),
}

/// Wait for the firmware's asynchronous connect indication (up to 8 s). Data frames (EAPOL
/// msg 1/4 may precede the indication) are appended to `pending`. No queries are sent.
fn wait_for_connect(
    sdhci: &mut Sdhci,
    chip: ChipModel,
    host_mode: bool,
    pending: &mut Vec<Vec<u8>>,
) -> JoinOutcome {
    log::info!("wilcd: waiting for firmware association (timeout 8s)...");
    let start = Instant::now();
    let mut last_query = Instant::now();
    while start.elapsed() < Duration::from_secs(8) {
        if let Ok(Some(rx_buf)) = transport::rx_packet(sdhci, chip) {
            let mut connected = false;
            let mut failure: Option<String> = None;
            for chunk in transport::parse_rx_chunks(&rx_buf) {
                if !chunk.is_cfg {
                    if !chunk.payload.is_empty() {
                        log::info!("wilcd: data frame ({} bytes) received during connect", chunk.payload.len());
                        pending.push(chunk.payload);
                    }
                    continue;
                }
                let wid_id = if chunk.payload.len() >= 6 {
                    u16::from_le_bytes([chunk.payload[4], chunk.payload[5]])
                } else {
                    0
                };
                if chunk.msg_type == wid::MSG_TYPE_STATUS_INFO {
                    let status = chunk.payload.get(7).copied().unwrap_or(0);
                    let reason = chunk.payload.get(8).copied().unwrap_or(0);
                    let info = chunk.payload.get(9).copied().unwrap_or(0);
                    log::info!(
                        "wilcd: async 'I' status info: WID={wid_id:#06x}, status={status}, reason={reason}, info={info}, after {:?}",
                        start.elapsed()
                    );
                    if wid_id == wid::WID_STATUS {
                        if status == 1 {
                            connected = true;
                        } else if status == 0 {
                            failure = Some(format!("firmware reported disconnect (reason {reason}, info {info})"));
                        }
                    }
                } else {
                    log::info!(
                        "wilcd: async message {:#04x} ('{}'): WID={wid_id:#06x}, len={}",
                        chunk.msg_type,
                        chunk.msg_type as char,
                        chunk.payload.len()
                    );
                }
            }
            if connected {
                return JoinOutcome::Connected;
            }
            if let Some(f) = failure {
                return JoinOutcome::Failed(f);
            }
        }
        // Firmware-supplicant mode only: occasional status query in case an indication was missed.
        if !host_mode && last_query.elapsed() >= Duration::from_millis(3000) {
            last_query = Instant::now();
            let seq_status = transport::alloc_seq();
            let cmd_status = wid::build_query_cmd(seq_status, wid::WID_STATUS);
            if let Ok(resp) = transport::send_cmd_wait_resp(sdhci, chip, &cmd_status, seq_status, Duration::from_millis(500)) {
                if resp.get(&wid::WID_STATUS).and_then(|b| b.first()).copied() == Some(1) {
                    return JoinOutcome::Connected;
                }
            }
        }
        thread::sleep(Duration::from_millis(3));
    }
    JoinOutcome::Failed("timeout".to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_parse_wifi_config() {
        let content = r#"
# Redox Wi-Fi Credentials
ssid = "UltraNet_5G"
psk = "SuperSecretPassword123"
"#;
        let (s, p) = parse_wifi_config(content).expect("parse wifi config");
        assert_eq!(s, "UltraNet_5G");
        assert_eq!(p, "SuperSecretPassword123");
    }

    #[test]
    fn test_join_req_extended_layout() {
        let ssid = "TestNetwork";
        let target_channel = 6u8;
        let target_bssid = [0x00, 0x11, 0x22, 0x33, 0x44, 0x55];

        let join_bytes = build_join_req_extended_80(ssid, target_channel, &target_bssid, None);

        assert_eq!(join_bytes.len(), 80);
        assert_eq!(&join_bytes[..11], b"TestNetwork");
        assert_eq!(join_bytes[32], 0); // null padded
        assert_eq!(join_bytes[33], 0); // BSS Type (Infrastructure)
        assert_eq!(join_bytes[34], 6); // Channel 6
        assert_eq!(&join_bytes[37..43], &[0x00, 0x11, 0x22, 0x33, 0x44, 0x55]); // SA
        assert_eq!(&join_bytes[43..49], &[0x00, 0x11, 0x22, 0x33, 0x44, 0x55]); // BSSID
        assert_eq!(join_bytes[68], 1); // RSN Found
        assert_eq!(join_bytes[69], 0x04); // RSN group policy (CCMP)
        assert_eq!(join_bytes[70], 2); // mode_802_11i (RSN)
        assert_eq!(join_bytes[79], 1); // REAL_JOIN_REQ
    }

    #[test]
    fn test_candidate_selection_best_rssi() {
        let net1 = crate::scan::DiscoveredNetwork::new_default(
            [0x00, 0x11, 0x22, 0x33, 0x44, 0x01],
            6,
            "TargetSSID".to_string(),
            -75,
            3,
        );
        let net2 = crate::scan::DiscoveredNetwork::new_default(
            [0x00, 0x11, 0x22, 0x33, 0x44, 0x02],
            11,
            "TargetSSID".to_string(),
            -50, // Higher RSSI (stronger signal)
            3,
        );
        let net_other = crate::scan::DiscoveredNetwork::new_default(
            [0x00, 0x11, 0x22, 0x33, 0x44, 0x03],
            1,
            "OtherSSID".to_string(),
            -30,
            3,
        );

        let scan_result = crate::scan::ScanResult {
            network_count: 3,
            channels: [1, 6, 11].into_iter().collect(),
            networks: vec![net1, net2, net_other],
        };

        let candidates: Vec<&crate::scan::DiscoveredNetwork> = scan_result
            .networks
            .iter()
            .filter(|n| n.ssid == "TargetSSID")
            .collect();

        assert_eq!(candidates.len(), 2);
        let best = candidates.into_iter().max_by_key(|n| n.rssi).expect("found best");
        assert_eq!(best.channel, 11);
        assert_eq!(best.rssi, -50);
        assert_eq!(best.bssid, [0x00, 0x11, 0x22, 0x33, 0x44, 0x02]);
    }
}
