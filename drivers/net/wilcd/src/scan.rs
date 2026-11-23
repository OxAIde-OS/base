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

//! Wi-Fi Scanning implementation for Atmel/Microchip ATWILC1000/3000.
//!
//! Milestone 2: Host Interface (WID) command framing over SDIO Function 1,
//! channel scanning, and network discovery reporting.
//!
//! HARD PRIVACY RULE: SSIDs and security keys are NEVER logged or reported.
//!
//! Sourced from Atmel WILC3000 Linux driver release v11.3 (host_interface.c, core_configurator.c).

use std::collections::{BTreeMap, BTreeSet};
use std::thread;
use std::time::{Duration, Instant};

use sdhcid::sdhci::Sdhci;
use syscall::Result;

use crate::regs::ChipModel;
use crate::transport;
use crate::wid::{self, WidVal};

/// Discovered network information.
/// HARD PRIVACY: `ssid` is used strictly for internal target network matching. NEVER log `ssid`!
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DiscoveredNetwork {
    pub bssid: [u8; 6],
    pub channel: u8,
    pub ssid: String,
    /// Raw SSID bytes exactly as received (for byte-exact target matching). NEVER log.
    pub ssid_raw: Vec<u8>,
    pub rssi: i8,
    pub security: u8,
    pub cap_info: u16,
    pub beacon_period: u16,
    pub dtim_period: u8,
    pub supp_rates: [u8; 13],
    pub wmm_cap: u8,
    pub uapsd_cap: u8,
    pub ht_capable: u8,
    pub rsn_found: u8,
    pub rsn_grp_policy: u8,
    pub mode_802_11i: u8,
    pub rsn_pcip_policy: [u8; 3],
    pub rsn_auth_policy: [u8; 3],
    pub rsn_cap: [u8; 2],
}

impl DiscoveredNetwork {
    pub fn new_default(bssid: [u8; 6], channel: u8, ssid: String, rssi: i8, security: u8) -> Self {
        Self {
            bssid,
            channel,
            ssid_raw: ssid.as_bytes().to_vec(),
            ssid,
            rssi,
            security,
            cap_info: 0x0431, // ESS, Privacy, Short Slot Time
            beacon_period: 100,
            dtim_period: 1,
            supp_rates: [8, 0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24, 0, 0, 0, 0],
            wmm_cap: 1,
            uapsd_cap: 0,
            ht_capable: 1,
            rsn_found: 1,
            rsn_grp_policy: 0x04, // CCMP
            mode_802_11i: 2,      // RSN/WPA2
            rsn_pcip_policy: [0x04, 0xFF, 0xFF],
            rsn_auth_policy: [0x02, 0xFF, 0xFF],
            rsn_cap: [0x00, 0x00],
        }
    }
}

/// Discovered network scan summary.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ScanResult {
    pub network_count: usize,
    pub channels: BTreeSet<u8>,
    pub networks: Vec<DiscoveredNetwork>,
}

/// Execute a full Wi-Fi channel scan via the ATWILC3000/1000 firmware.
pub fn run_scan(sdhci: &mut Sdhci, chip: ChipModel, target_ssid: Option<&str>) -> Result<ScanResult> {
    log::info!("wilcd: starting Milestone 2 Wi-Fi scan sequence across channels 1..14...");

    // 1. Drain any pending messages from startup
    let drained = transport::drain_rx(sdhci, chip);
    if drained > 0 {
        log::info!("wilcd: drained {drained} pending startup packet(s) from chip RX queue");
    }

    // 2. Configure Scan Dwell Times per channel (WID_ACTIVE_SCAN_TIME, WID_PASSIVE_SCAN_TIME)
    // Sourced from v11.3 host_interface.h:61-79 & host_interface.c:1225-1235
    // Default active scan time (10ms) is too short to reliably capture all APs across 14 channels.
    // Setting active scan dwell time to 100ms per channel ensures probe responses and beacons are received.
    let seq_act_time = transport::alloc_seq();
    log::info!("wilcd: configuring active scan dwell time = 100ms (seq {seq_act_time})...");
    let cmd_act_time = wid::build_set_cmd(seq_act_time, wid::WID_ACTIVE_SCAN_TIME, WidVal::Short(100));
    if let Err(err) = transport::send_cmd_wait_resp(sdhci, chip, &cmd_act_time, seq_act_time, Duration::from_secs(2)) {
        log::warn!("wilcd: WID_ACTIVE_SCAN_TIME configuration returned ({err}); continuing");
    }

    let seq_pas_time = transport::alloc_seq();
    let cmd_pas_time = wid::build_set_cmd(seq_pas_time, wid::WID_PASSIVE_SCAN_TIME, WidVal::Short(250));
    let _ = transport::send_cmd_wait_resp(sdhci, chip, &cmd_pas_time, seq_pas_time, Duration::from_secs(2));

    // 3. Configure Site Survey mode (WID_SITE_SURVEY = 1: SITE_SURVEY_ALL_CH)
    let seq_survey = transport::alloc_seq();
    log::info!("wilcd: configuring site survey mode (WID_SITE_SURVEY = 1, seq {seq_survey})...");
    let cmd_survey = wid::build_set_cmd(seq_survey, wid::WID_SITE_SURVEY, WidVal::Char(1));
    if let Err(err) = transport::send_cmd_wait_resp(sdhci, chip, &cmd_survey, seq_survey, Duration::from_secs(2)) {
        log::error!("wilcd: M2 FAILED: WID_SITE_SURVEY configuration failed ({err})");
        return Err(err);
    }

    // 4. Configure Active Scan mode (WID_SCAN_TYPE = 1)
    let seq_scantype = transport::alloc_seq();
    log::info!("wilcd: configuring active scan mode (WID_SCAN_TYPE = 1, seq {seq_scantype})...");
    let cmd_scantype = wid::build_set_cmd(seq_scantype, wid::WID_SCAN_TYPE, WidVal::Char(1));
    if let Err(err) = transport::send_cmd_wait_resp(sdhci, chip, &cmd_scantype, seq_scantype, Duration::from_secs(2)) {
        log::error!("wilcd: M2 FAILED: WID_SCAN_TYPE configuration failed ({err})");
        return Err(err);
    }

    // 5. Configure Probe Request SSIDs (WID_SSID_PROBE_REQ = 0x3009)
    // Sourced from v11.3 host_interface.c:1352-1376:
    // [0x00] for broadcast probe request, or [1, ssid_len, ...ssid_bytes] for targeted probe
    let seq_probe = transport::alloc_seq();
    log::info!("wilcd: configuring probe request parameters (WID_SSID_PROBE_REQ, seq {seq_probe})...");
    let probe_bytes = if let Some(target) = target_ssid {
        let mut b = Vec::with_capacity(2 + target.len());
        b.push(1); // 1 SSID
        b.push(target.len() as u8);
        b.extend_from_slice(target.as_bytes());
        b
    } else {
        vec![0] // broadcast probe
    };
    let cmd_probe = wid::build_set_cmd(seq_probe, wid::WID_SSID_PROBE_REQ, WidVal::Str(probe_bytes));
    if let Err(err) = transport::send_cmd_wait_resp(sdhci, chip, &cmd_probe, seq_probe, Duration::from_secs(2)) {
        log::error!("wilcd: M2 FAILED: WID_SSID_PROBE_REQ failed ({err})");
        return Err(err);
    }

    // 6. Configure Scan Channel List (WID_SCAN_CHANNEL_LIST = 0x4002, BIN_DATA)
    // Sourced strictly from v11.3 host_interface.c:1396-1412 (Bug 4648: 0-indexed channels 0..13)
    let seq_chan = transport::alloc_seq();
    log::info!("wilcd: configuring scan channel list for all 14 2.4 GHz channels (WID_SCAN_CHANNEL_LIST, seq {seq_chan})...");
    let channels_0indexed: Vec<u8> = (0..14).collect();
    let cmd_chan = wid::build_set_cmd(seq_chan, wid::WID_SCAN_CHANNEL_LIST, WidVal::Bin(channels_0indexed));
    if let Err(err) = transport::send_cmd_wait_resp(sdhci, chip, &cmd_chan, seq_chan, Duration::from_secs(2)) {
        log::error!("wilcd: M2 FAILED: WID_SCAN_CHANNEL_LIST failed ({err})");
        return Err(err);
    }

    // 7. Trigger Scan Request (WID_START_SCAN_REQ = 1)
    let seq_start = transport::alloc_seq();
    log::info!("wilcd: triggering Wi-Fi scan request (WID_START_SCAN_REQ = 1, seq {seq_start})...");
    let cmd_start = wid::build_set_cmd(seq_start, wid::WID_START_SCAN_REQ, WidVal::Char(1));
    if let Err(err) = transport::send_cmd_wait_resp(sdhci, chip, &cmd_start, seq_start, Duration::from_secs(2)) {
        log::error!("wilcd: M2 FAILED: WID_START_SCAN_REQ failed ({err})");
        return Err(err);
    }

    // 7. Listen for asynchronous network discoveries ('N') and scan completion ('S')
    log::info!("wilcd: listening for scan notifications across channels (timeout 10s)...");
    let mut discovered_networks: BTreeMap<[u8; 6], DiscoveredNetwork> = BTreeMap::new();
    let mut discovered_channels: BTreeSet<u8> = BTreeSet::new();

    let start_scan = Instant::now();
    let scan_timeout = Duration::from_secs(10);
    let mut scan_complete_received = false;

    while start_scan.elapsed() < scan_timeout {
        let mut got_packet = false;
        while let Ok(Some(rx_buf)) = transport::rx_packet(sdhci, chip) {
            got_packet = true;
            let chunks = transport::parse_rx_chunks(&rx_buf);
            for chunk in chunks {
                match chunk.msg_type {
                    wid::MSG_TYPE_NETWORK_INFO => {
                        // Sourced strictly from v11.3 core_configurator.c:541-620 (ParseNetworkInfo)
                        // payload[0]: 'N'
                        // payload[1]: msg_id
                        // payload[2..4]: msg_len (u16)
                        // payload[4..6]: wid_id = 0x4005 (WID_NETWORK_INFO, u16)
                        // payload[6..8]: wid_len (u16)
                        // payload[8]: rssi (s8)
                        // payload[9..]: pu8msa (802.11 management frame: Beacon / Probe Response)
                        if chunk.payload.len() >= 9 {
                            let rssi = chunk.payload[8] as i8;
                            let raw_rssi = chunk.payload[8];
                            let pu8msa = &chunk.payload[9..];

                            if let Some(net) = parse_network_info_frame(pu8msa, rssi) {
                                if net.channel >= 1 && net.channel <= 14 {
                                    discovered_channels.insert(net.channel);
                                }
                                log::info!(
                                    "wilcd: async 'N' message: channel {}, RSSI {} dBm (raw byte 0x{:02x} / {})",
                                    net.channel,
                                    net.rssi,
                                    raw_rssi,
                                    raw_rssi as i8
                                );
                                discovered_networks.insert(net.bssid, net);
                            }
                        }
                    }
                    wid::MSG_TYPE_SCAN_COMPLETE => {
                        log::info!("wilcd: firmware signaled scan complete ('S')!");
                        scan_complete_received = true;
                    }
                    wid::MSG_TYPE_STATUS_INFO => {
                        log::debug!("wilcd: received status info ('I')");
                    }
                    _ => {
                        log::debug!("wilcd: received message type {:#04x}", chunk.msg_type);
                    }
                }
            }
        }

        if scan_complete_received {
            // Drain remaining packets from the chip queue for 150 ms (the Linux trace joins ~8 ms after scan complete)
            let drain_end = Instant::now() + Duration::from_millis(150);
            while Instant::now() < drain_end {
                let mut drained_any = false;
                while let Ok(Some(rx_buf)) = transport::rx_packet(sdhci, chip) {
                    drained_any = true;
                    for chunk in transport::parse_rx_chunks(&rx_buf) {
                        if chunk.msg_type == wid::MSG_TYPE_NETWORK_INFO && chunk.payload.len() >= 9 {
                            let rssi = chunk.payload[8] as i8;
                            let raw_rssi = chunk.payload[8];
                            let pu8msa = &chunk.payload[9..];
                            if let Some(net) = parse_network_info_frame(pu8msa, rssi) {
                                if net.channel >= 1 && net.channel <= 14 {
                                    discovered_channels.insert(net.channel);
                                }
                                log::info!(
                                    "wilcd: post-scan 'N' message: channel {}, RSSI {} dBm (raw byte 0x{:02x} / {})",
                                    net.channel,
                                    net.rssi,
                                    raw_rssi,
                                    raw_rssi as i8
                                );
                                discovered_networks.insert(net.bssid, net);
                            }
                        }
                    }
                }
                if !drained_any {
                    thread::sleep(Duration::from_millis(10));
                }
            }
            break;
        }

        if !got_packet {
            thread::sleep(Duration::from_millis(5));
        }
    }

    // 8. Site survey table query (WID 0x3012). The firmware's reply is delivered split across
    // several DMA transfers and every BSS already arrived as an asynchronous 'N' message, so
    // this is skipped unless WILC_SURVEY=1 is set in the environment.
    if std::env::var("WILC_SURVEY").map(|v| v == "1").unwrap_or(false) {
        // 8. Query Site Survey Results (WID 0x3012) to retrieve firmware AP table
        // Sourced from v11.3 host_interface.c:5430-5440: queries both fragments.
        let seq_results = transport::alloc_seq();
        log::info!("wilcd: querying site survey results (WID 0x3012, seq {seq_results})...");
        let cmd_results = wid::build_multi_query_cmd(
            seq_results,
            &[wid::WID_SITE_SURVEY_RESULTS, wid::WID_SITE_SURVEY_RESULTS],
        );
        match transport::send_cmd_wait_resp_list(sdhci, chip, &cmd_results, seq_results, Duration::from_secs(3)) {
            Ok(resp_list) => {
                for (wid_id, data) in resp_list {
                    if wid_id == wid::WID_SITE_SURVEY_RESULTS {
                        parse_site_survey_results(&data, &mut discovered_networks, &mut discovered_channels);
                    } else if wid_id == wid::WID_NETWORK_INFO {
                        // Firmware replied with WID_NETWORK_INFO (0x4005) frame
                        if data.len() >= 2 {
                            let rssi = data[0] as i8;
                            let pu8msa = &data[1..];
                            if let Some(net) = parse_network_info_frame(pu8msa, rssi) {
                                if net.channel >= 1 && net.channel <= 14 {
                                    discovered_channels.insert(net.channel);
                                }
                                log::info!(
                                    "wilcd: survey query 'N' result: channel {}, RSSI {} dBm",
                                    net.channel,
                                    net.rssi
                                );
                                discovered_networks.insert(net.bssid, net);
                            }
                        }
                    }
                }
            }
            Err(err) => {
                log::warn!("wilcd: query site survey results (WID 0x3012) returned error: {err}");
            }
        }

        // Poll for any additional site survey response packets/fragments (timeout 500ms)
        let survey_drain_end = Instant::now() + Duration::from_millis(500);
        while Instant::now() < survey_drain_end {
            if let Ok(Some(rx_buf)) = transport::rx_packet(sdhci, chip) {
                let chunks = transport::parse_rx_chunks(&rx_buf);
                for chunk in chunks {
                    if chunk.msg_type == wid::MSG_TYPE_NETWORK_INFO && chunk.payload.len() >= 9 {
                        let rssi = chunk.payload[8] as i8;
                        let pu8msa = &chunk.payload[9..];
                        if let Some(net) = parse_network_info_frame(pu8msa, rssi) {
                            if net.channel >= 1 && net.channel <= 14 {
                                discovered_channels.insert(net.channel);
                            }
                            log::info!(
                                "wilcd: survey extra 'N' packet: channel {}, RSSI {} dBm",
                                net.channel,
                                net.rssi
                            );
                            discovered_networks.insert(net.bssid, net);
                        }
                    } else if chunk.msg_type == wid::MSG_TYPE_CONFIG_REPLY && chunk.payload.len() >= 4 {
                        if let Ok(resp_list) = wid::parse_response_wids_list(&chunk.payload[4..]) {
                            for (wid_id, data) in resp_list {
                                if wid_id == wid::WID_SITE_SURVEY_RESULTS {
                                    parse_site_survey_results(&data, &mut discovered_networks, &mut discovered_channels);
                                } else if wid_id == wid::WID_NETWORK_INFO && data.len() >= 2 {
                                    let rssi = data[0] as i8;
                                    let pu8msa = &data[1..];
                                    if let Some(net) = parse_network_info_frame(pu8msa, rssi) {
                                        if net.channel >= 1 && net.channel <= 14 {
                                            discovered_channels.insert(net.channel);
                                        }
                                        log::info!(
                                            "wilcd: survey extra 'R' network: channel {}, RSSI {} dBm",
                                            net.channel,
                                            net.rssi
                                        );
                                        discovered_networks.insert(net.bssid, net);
                                    }
                                }
                            }
                        }
                    }
                }
            }
            thread::sleep(Duration::from_millis(10));
        }
    }

    // 9. Log discovered network and channel counts with RSSI (NEVER SSIDs or keys!)
    let ch_list: Vec<u8> = discovered_channels.iter().copied().collect();
    log::info!(
        "wilcd: M2 scan complete: discovered {} networks across {} channels (channels: {:?})",
        discovered_networks.len(),
        discovered_channels.len(),
        ch_list
    );

    let net_list: Vec<DiscoveredNetwork> = discovered_networks.into_values().collect();
    for (idx, net) in net_list.iter().enumerate() {
        log::info!(
            "wilcd: network #{}: channel {}, RSSI {} dBm",
            idx + 1,
            net.channel,
            net.rssi
        );
    }
    Ok(ScanResult {
        network_count: net_list.len(),
        channels: discovered_channels,
        networks: net_list,
    })
}

/// Parse full 802.11 management frame from 'N' (WID_NETWORK_INFO) packet.
/// Sourced strictly from v11.3 core_configurator.c:541-620 & host_interface.c:7230-7405.
pub fn parse_network_info_frame(pu8msa: &[u8], rssi: i8) -> Option<DiscoveredNetwork> {
    if pu8msa.len() < 36 {
        return None;
    }

    // BSSID extraction per core_configurator.c:330-338
    let to_ds = (pu8msa[1] & 0x01) != 0;
    let from_ds = (pu8msa[1] & 0x02) != 0;
    let mut bssid = [0u8; 6];
    if from_ds && !to_ds && pu8msa.len() >= 16 {
        bssid.copy_from_slice(&pu8msa[10..16]);
    } else if pu8msa.len() >= 22 {
        bssid.copy_from_slice(&pu8msa[16..22]);
    }

    if bssid == [0u8; 6] || bssid == [0xFF; 6] {
        return None;
    }

    let beacon_period = u16::from_le_bytes([pu8msa[32], pu8msa[33]]);
    let cap_info = u16::from_le_bytes([pu8msa[34], pu8msa[35]]);

    let mut channel = 0u8;
    let mut ssid = String::new();
    let mut ssid_raw: Vec<u8> = Vec::new();
    let mut dtim_period = 1u8;
    let mut supp_rates = [0u8; 13];
    let mut wmm_cap = 0u8;
    let mut uapsd_cap = 0u8;
    let mut ht_capable = 0u8;
    let mut rsn_found = 0u8;
    let mut rsn_grp_policy = 0x04u8; // default CCMP
    let mut mode_802_11i = 0u8;
    let mut rsn_pcip_policy = [0x04u8, 0xFF, 0xFF];
    let mut rsn_auth_policy = [0x02u8, 0xFF, 0xFF];
    let mut rsn_cap = [0u8; 2];

    let mut offset = 36;
    while offset + 2 <= pu8msa.len() {
        let tag_id = pu8msa[offset];
        let tag_len = pu8msa[offset + 1] as usize;
        let data_start = offset + 2;
        let data_end = data_start + tag_len;
        if data_end > pu8msa.len() {
            break;
        }
        let tag_data = &pu8msa[data_start..data_end];

        match tag_id {
            0 if tag_len > 0 && tag_len <= 32 && ssid_raw.is_empty() => {
                ssid_raw = tag_data.to_vec();
                let s = String::from_utf8_lossy(tag_data).trim_matches('\0').trim().to_string();
                if !s.is_empty() {
                    ssid = s;
                }
            }
            1 => {
                // Supported Rates (IE 1)
                let count = tag_len.min(8);
                supp_rates[0] = count as u8;
                supp_rates[1..1 + count].copy_from_slice(&tag_data[..count]);
            }
            3 if tag_len >= 1 => {
                // DS Parameter Set (Channel)
                let ch = tag_data[0];
                if ch >= 1 && ch <= 14 {
                    channel = ch;
                }
            }
            5 if tag_len >= 2 => {
                // TIM (Traffic Indication Map)
                dtim_period = tag_data[1];
            }
            45 => {
                // HT Capability
                ht_capable = 1;
            }
            48 => {
                // RSN IE (WPA2)
                rsn_found = 1;
                mode_802_11i = 2; // RSN/WPA2
                if tag_len >= 6 {
                    rsn_grp_policy = tag_data[5];
                }
                if tag_len >= 10 {
                    let pcount = u16::from_le_bytes([tag_data[6], tag_data[7]]) as usize;
                    if pcount > 0 && tag_len >= 12 {
                        rsn_pcip_policy[0] = tag_data[11];
                    }
                    let akm_offset = 8 + pcount * 4;
                    if tag_len >= akm_offset + 4 {
                        let acount = u16::from_le_bytes([tag_data[akm_offset], tag_data[akm_offset + 1]]) as usize;
                        if acount > 0 && tag_len >= akm_offset + 6 {
                            rsn_auth_policy[0] = tag_data[akm_offset + 5];
                        }
                        let cap_offset = akm_offset + 2 + acount * 4;
                        if tag_len >= cap_offset + 2 {
                            rsn_cap = [tag_data[cap_offset], tag_data[cap_offset + 1]];
                        }
                    }
                }
            }
            50 => {
                // Extended Supported Rates (IE 50)
                let curr = supp_rates[0] as usize;
                if curr < 12 {
                    let add = tag_len.min(12 - curr);
                    supp_rates[0] += add as u8;
                    supp_rates[1 + curr..1 + curr + add].copy_from_slice(&tag_data[..add]);
                }
            }
            61 if tag_len >= 1 && channel == 0 => {
                // HT Operation (Primary Channel)
                let ch = tag_data[0];
                if ch >= 1 && ch <= 14 {
                    channel = ch;
                }
            }
            221 if tag_len >= 4 => {
                // Vendor Specific (WMM / WPA)
                if tag_data.starts_with(&[0x00, 0x50, 0xF2, 0x02]) {
                    wmm_cap = 1;
                    if tag_len >= 7 && (tag_data[6] & 0x80) != 0 {
                        uapsd_cap = 1;
                    }
                } else if tag_data.starts_with(&[0x00, 0x50, 0xF2, 0x01]) {
                    if mode_802_11i == 0 {
                        mode_802_11i = 1;
                        rsn_found = 1;
                    }
                }
            }
            _ => {}
        }

        offset = data_end;
    }

    if supp_rates[0] == 0 {
        supp_rates = [8, 0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24, 0, 0, 0, 0];
    }

    Some(DiscoveredNetwork {
        bssid,
        channel,
        ssid,
        ssid_raw,
        rssi,
        security: if rsn_found != 0 { 3 } else { 0 },
        cap_info,
        beacon_period,
        dtim_period,
        supp_rates,
        wmm_cap,
        uapsd_cap,
        ht_capable,
        rsn_found,
        rsn_grp_policy,
        mode_802_11i,
        rsn_pcip_policy,
        rsn_auth_policy,
        rsn_cap,
    })
}

/// Search IEEE 802.11 management frame Information Elements for Channel and SSID.
/// Sourced from v11.3 core_configurator.c:31, 340-363, 483-500.
pub fn parse_mgmt_ies(mgmt: &[u8]) -> (Option<u8>, String) {
    if mgmt.len() < 38 {
        return (None, String::new());
    }
    let mut offset = 36;
    let mut channel = None;
    let mut ssid = String::new();

    while offset + 2 <= mgmt.len() {
        let tag_id = mgmt[offset];
        let tag_len = mgmt[offset + 1] as usize;
        let data_start = offset + 2;
        let data_end = data_start + tag_len;
        if data_end > mgmt.len() {
            break;
        }
        let tag_data = &mgmt[data_start..data_end];

        if tag_id == 0 && tag_len > 0 && tag_len <= 32 && ssid.is_empty() {
            let s = String::from_utf8_lossy(tag_data).trim_matches('\0').trim().to_string();
            if !s.is_empty() {
                ssid = s;
            }
        } else if tag_id == 3 && tag_len >= 1 {
            let ch = tag_data[0];
            if ch >= 1 && ch <= 14 {
                channel = Some(ch);
            }
        } else if tag_id == 61 && tag_len >= 1 && channel.is_none() {
            let ch = tag_data[0];
            if ch >= 1 && ch <= 14 {
                channel = Some(ch);
            }
        }

        offset = data_end;
    }

    (channel, ssid)
}

/// Parse WID_SITE_SURVEY_RESULTS table into discovered network and channel sets.
/// Sourced strictly from v11.3 `core_configurator.c:733-768` (`ParseSurveyResults`)
/// and `core_configurator.h:212-220` (`struct wid_site_survey_reslts`).
pub fn parse_site_survey_results(
    data: &[u8],
    networks: &mut BTreeMap<[u8; 6], DiscoveredNetwork>,
    channels: &mut BTreeSet<u8>,
) {
    if data.len() < 2 {
        return;
    }

    let survey_bytes_len = data[0] as usize;
    let frag_no = data[1];
    log::info!("wilcd: site survey results table fragment #{frag_no}: {survey_bytes_len} bytes");

    // Each struct wid_site_survey_reslts entry layout: 44 bytes
    const ENTRY_SIZE: usize = 44;

    let payload = &data[2..];
    let available_len = payload.len().min(survey_bytes_len);
    let count = available_len / ENTRY_SIZE;

    for i in 0..count {
        let entry_start = i * ENTRY_SIZE;
        let entry = &payload[entry_start..entry_start + ENTRY_SIZE];

        let mut bssid = [0u8; 6];
        bssid.copy_from_slice(&entry[36..42]);

        let ch = entry[34];
        let sec = entry[35];
        let rssi = entry[42] as i8;

        // Keep SSID internally for matching target AP; NEVER LOG IT!
        let ssid_raw = &entry[0..33];
        let ssid_len = ssid_raw.iter().position(|&b| b == 0).unwrap_or(33);
        let ssid = String::from_utf8_lossy(&ssid_raw[..ssid_len]).to_string();

        if ch >= 1 && ch <= 14 {
            channels.insert(ch);
        }
        if bssid != [0u8; 6] && bssid != [0xFF; 6] {
            log::info!("wilcd: survey table entry: channel {ch}, RSSI {rssi} dBm");
            networks.entry(bssid).or_insert_with(|| {
                DiscoveredNetwork::new_default(bssid, ch, ssid, rssi, sec)
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_parse_site_survey_results_44byte_layout() {
        let mut data = Vec::new();
        data.push(44u8); // survey_bytes_len = 44 (1 entry)
        data.push(0u8);  // frag_no = 0

        // Entry 0: 44 bytes
        // 0..33: SSID
        data.extend_from_slice(b"TestNetwork\0");
        data.extend_from_slice(&[0u8; 21]);
        // 33: BssType
        data.push(1u8);
        // 34: Channel (channel 6)
        data.push(6u8);
        // 35: SecurityStatus (WPA2 personal = 3)
        data.push(3u8);
        // 36..42: BSSID
        data.extend_from_slice(&[0x00, 0x11, 0x22, 0x33, 0x44, 0x55]);
        // 42: RxPower (-50 dBm)
        data.push(206u8); // -50 as u8
        // 43: Reserved
        data.push(0u8);

        assert_eq!(data.len(), 46);

        let mut networks = BTreeMap::new();
        let mut channels = BTreeSet::new();

        parse_site_survey_results(&data, &mut networks, &mut channels);

        assert_eq!(networks.len(), 1);
        let net = networks.get(&[0x00, 0x11, 0x22, 0x33, 0x44, 0x55]).expect("network");
        assert_eq!(net.channel, 6);
        assert_eq!(net.ssid, "TestNetwork");
        assert_eq!(channels.len(), 1);
        assert!(channels.contains(&6));
    }

    #[test]
    fn test_parse_network_info_layout() {
        // Build mock 'N' message chunk
        // Sourced from core_configurator.c:541-599
        let mut payload = Vec::new();
        payload.push(b'N');
        payload.push(1u8); // msg_id
        payload.extend_from_slice(&60u16.to_le_bytes()); // msg_len
        payload.extend_from_slice(&wid::WID_NETWORK_INFO.to_le_bytes()); // 0x4005!
        payload.extend_from_slice(&52u16.to_le_bytes()); // wid_len
        payload.push(210u8); // rssi (-46)

        // pu8msa starts at payload[9]:
        // 802.11 management header (24 bytes)
        let mut mgmt = vec![0u8; 24 + 8 + 2 + 2]; // 36 bytes header
        // Address 3 (BSSID) at offset 16..22
        mgmt[16..22].copy_from_slice(&[0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF]);

        // Tag 0 (SSID): len 4, "Home"
        mgmt.extend_from_slice(&[0, 4, b'H', b'o', b'm', b'e']);
        // Tag 3 (DS Parameter Set): len 1, channel 11
        mgmt.extend_from_slice(&[3, 1, 11]);

        payload.extend_from_slice(&mgmt);

        let (ch, ssid) = parse_mgmt_ies(&payload[9..]);
        assert_eq!(ch, Some(11));
        assert_eq!(ssid, "Home");
    }

    #[test]
    fn test_parse_network_info_trailing_zeros() {
        // pu8msa with 802.11 management header (36 bytes), SSID "MyNet", channel 6, and DMA trailing zeroes
        let mut mgmt = vec![0u8; 36];
        mgmt[16..22].copy_from_slice(&[0x11, 0x22, 0x33, 0x44, 0x55, 0x66]);
        // Element 0: SSID "MyNet"
        mgmt.extend_from_slice(&[0, 5, b'M', b'y', b'N', b'e', b't']);
        // Element 3: Channel 6
        mgmt.extend_from_slice(&[3, 1, 6]);
        // Trailing DMA padding zeroes (would be parsed as tag_id=0, tag_len=0)
        mgmt.extend_from_slice(&[0, 0, 0, 0, 0, 0]);

        let (ch, ssid) = parse_mgmt_ies(&mgmt);
        assert_eq!(ch, Some(6));
        assert_eq!(ssid, "MyNet");

        let net = parse_network_info_frame(&mgmt, -50).expect("parse frame");
        assert_eq!(net.channel, 6);
        assert_eq!(net.ssid, "MyNet");
        assert_eq!(net.rssi, -50);
    }
}
