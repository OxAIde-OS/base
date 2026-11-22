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

use std::collections::BTreeSet;
use std::thread;
use std::time::{Duration, Instant};

use sdhcid::sdhci::Sdhci;
use syscall::Result;

use crate::regs::ChipModel;
use crate::transport;
use crate::wid::{self, WidVal};

/// Discovered network scan summary.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ScanResult {
    pub network_count: usize,
    pub channels: BTreeSet<u8>,
}

/// Execute a full Wi-Fi channel scan via the ATWILC3000/1000 firmware.
pub fn run_scan(sdhci: &mut Sdhci, chip: ChipModel) -> Result<ScanResult> {
    log::info!("wilcd: starting Milestone 2 Wi-Fi scan sequence...");

    // 1. Drain any pending messages from startup
    let drained = transport::drain_rx(sdhci, chip);
    if drained > 0 {
        log::info!("wilcd: drained {drained} pending startup packet(s) from chip RX queue");
    }

    // 2. Query firmware version (WID 0x3001) to verify bidirectional WID communication
    log::info!("wilcd: verifying WID framing: querying firmware version (WID 0x3001)...");
    let cmd_ver = wid::build_query_cmd(1, wid::WID_FIRMWARE_VERSION);
    match transport::send_cmd_wait_resp(sdhci, chip, &cmd_ver, 1, Duration::from_secs(2)) {
        Ok(resp) => {
            if let Some(v) = resp.get(&wid::WID_FIRMWARE_VERSION) {
                let s = String::from_utf8_lossy(v);
                let ver_str = s.trim_matches(char::from(0));
                log::info!("wilcd: firmware responsive: version \"{ver_str}\"");
            } else {
                log::info!("wilcd: firmware acknowledged version query");
            }
        }
        Err(err) => {
            log::error!("wilcd: M2 FAILED: firmware version query timed out ({err})");
            return Err(err);
        }
    }

    // 3. Configure Site Survey mode (WID_SITE_SURVEY = 1)
    log::info!("wilcd: configuring site survey mode (WID_SITE_SURVEY = 1)...");
    let cmd_survey = wid::build_set_cmd(2, wid::WID_SITE_SURVEY, WidVal::Char(1));
    if let Err(err) = transport::send_cmd_wait_resp(sdhci, chip, &cmd_survey, 2, Duration::from_secs(2)) {
        log::error!("wilcd: M2 FAILED: WID_SITE_SURVEY configuration failed ({err})");
        return Err(err);
    }

    // 4. Configure Active Scan mode (WID_SCAN_TYPE = 1)
    log::info!("wilcd: configuring active scan mode (WID_SCAN_TYPE = 1)...");
    let cmd_scantype = wid::build_set_cmd(3, wid::WID_SCAN_TYPE, WidVal::Char(1));
    if let Err(err) = transport::send_cmd_wait_resp(sdhci, chip, &cmd_scantype, 3, Duration::from_secs(2)) {
        log::error!("wilcd: M2 FAILED: WID_SCAN_TYPE configuration failed ({err})");
        return Err(err);
    }

    // 5. Trigger Scan Request (WID_START_SCAN_REQ = 1)
    log::info!("wilcd: triggering Wi-Fi scan request (WID_START_SCAN_REQ = 1)...");
    let cmd_start = wid::build_set_cmd(4, wid::WID_START_SCAN_REQ, WidVal::Char(1));
    if let Err(err) = transport::send_cmd_wait_resp(sdhci, chip, &cmd_start, 4, Duration::from_secs(2)) {
        log::error!("wilcd: M2 FAILED: WID_START_SCAN_REQ failed ({err})");
        return Err(err);
    }

    // 6. Listen for asynchronous network discoveries ('N') and scan completion ('S')
    log::info!("wilcd: listening for scan notifications across channels (timeout 8s)...");
    let mut discovered_networks: BTreeSet<[u8; 6]> = BTreeSet::new();
    let mut discovered_channels: BTreeSet<u8> = BTreeSet::new();

    let start_scan = Instant::now();
    let scan_timeout = Duration::from_secs(8);
    let mut scan_complete_received = false;
    let mut last_scan_log = Instant::now();
    let mut poll_count: u32 = 0;

    while start_scan.elapsed() < scan_timeout {
        poll_count += 1;
        if let Ok(Some(rx_buf)) = transport::rx_packet(sdhci, chip) {
            let chunks = transport::parse_rx_chunks(&rx_buf);
            for chunk in chunks {
                match chunk.msg_type {
                    wid::MSG_TYPE_NETWORK_INFO => {
                        // Network discovery message ('N')
                        // chunk.payload layout:
                        // payload[0]: 'N'
                        // payload[1]: msg_id / seq
                        // payload[2..4]: unused
                        // payload[4]: rssi (s8)
                        // payload[5]: channel (u8)
                        // payload[6..8]: frame_len (u16)
                        // payload[8..]: 802.11 management frame (beacon / probe response)
                        if chunk.payload.len() >= 6 {
                            let ch = chunk.payload[5];
                            if ch > 0 && ch <= 165 {
                                discovered_channels.insert(ch);
                            }

                            // Extract BSSID from 802.11 management header (offset 16..22 of mgmt frame)
                            // In chunk.payload, mgmt frame starts at offset 8, so BSSID is at 24..30
                            if chunk.payload.len() >= 30 {
                                let mut bssid = [0u8; 6];
                                bssid.copy_from_slice(&chunk.payload[24..30]);
                                if bssid != [0u8; 6] && bssid != [0xFF; 6] {
                                    discovered_networks.insert(bssid);
                                }
                            }

                            // Also inspect Information Elements for DS Parameter Set (Tag 3 = channel)
                            if chunk.payload.len() >= 46 {
                                if let Some(tag3_ch) = find_ds_channel(&chunk.payload[8..]) {
                                    if tag3_ch > 0 && tag3_ch <= 165 {
                                        discovered_channels.insert(tag3_ch);
                                    }
                                }
                            }
                        }
                    }
                    wid::MSG_TYPE_SCAN_COMPLETE => {
                        log::info!("wilcd: firmware signaled scan complete ('S')!");
                        scan_complete_received = true;
                        break;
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
            break;
        }

        if last_scan_log.elapsed() >= Duration::from_secs(2) {
            last_scan_log = Instant::now();
            log::info!(
                "wilcd: scan in progress ({:?} elapsed, {} networks found so far across {} channels, {} polls)...",
                start_scan.elapsed(),
                discovered_networks.len(),
                discovered_channels.len(),
                poll_count
            );
        }

        thread::sleep(Duration::from_millis(10));
    }

    // 7. Query Site Survey Results (WID 0x3012) to retrieve firmware AP table
    log::info!("wilcd: querying site survey results (WID 0x3012)...");
    let cmd_results = wid::build_query_cmd(5, wid::WID_SITE_SURVEY_RESULTS);
    match transport::send_cmd_wait_resp(sdhci, chip, &cmd_results, 5, Duration::from_secs(3)) {
        Ok(resp) => {
            if let Some(data) = resp.get(&wid::WID_SITE_SURVEY_RESULTS) {
                parse_site_survey_results(data, &mut discovered_networks, &mut discovered_channels);
            }
        }
        Err(err) => {
            log::warn!("wilcd: query site survey results (WID 0x3012) returned error: {err}");
        }
    }

    // 8. Log discovered network and channel counts (NEVER SSIDs or keys!)
    let ch_list: Vec<u8> = discovered_channels.iter().copied().collect();
    log::info!(
        "wilcd: M2 scan complete: discovered {} networks across {} channels (channels: {:?})",
        discovered_networks.len(),
        discovered_channels.len(),
        ch_list
    );

    Ok(ScanResult {
        network_count: discovered_networks.len(),
        channels: discovered_channels,
    })
}

/// Search IEEE 802.11 management frame Information Elements for Tag 3 (DS Parameter Set).
fn find_ds_channel(mgmt: &[u8]) -> Option<u8> {
    if mgmt.len() < 38 {
        return None;
    }
    let mut offset = 36;
    while offset + 2 <= mgmt.len() {
        let tag_id = mgmt[offset];
        let tag_len = mgmt[offset + 1] as usize;
        let data_start = offset + 2;
        let data_end = data_start + tag_len;
        if data_end > mgmt.len() {
            break;
        }

        if tag_id == 3 && tag_len >= 1 {
            return Some(mgmt[data_start]);
        }

        offset = data_end;
    }
    None
}

/// Parse WID_SITE_SURVEY_RESULTS table into discovered network and channel sets.
fn parse_site_survey_results(
    data: &[u8],
    networks: &mut BTreeSet<[u8; 6]>,
    channels: &mut BTreeSet<u8>,
) {
    if data.is_empty() {
        return;
    }

    let num_ap = data[0] as usize;
    log::info!("wilcd: site survey results table reports {num_ap} AP entry/entries");

    // Each tstrNetworkInfo entry layout (v11.3 host_interface.h line 160):
    // offset 0: ssid_len (u8)
    // offset 1..33: ssid (32 bytes)
    // offset 33..39: bssid (6 bytes)
    // offset 39..41: beacon_period (u16)
    // offset 41: channel (u8)
    // offset 42..44: caps (2 bytes)
    // offset 44..46: rssi (i16)
    // offset 46: security_mode (u8)
    // offset 47: network_type (u8)
    // Total struct size = 48 bytes
    const ENTRY_SIZE: usize = 48;

    let available = (data.len() - 1) / ENTRY_SIZE;
    let count = num_ap.min(available);

    for i in 0..count {
        let entry_start = 1 + (i * ENTRY_SIZE);
        if entry_start + ENTRY_SIZE > data.len() {
            break;
        }

        let entry = &data[entry_start..entry_start + ENTRY_SIZE];
        let mut bssid = [0u8; 6];
        bssid.copy_from_slice(&entry[33..39]);

        let ch = entry[41];
        if ch > 0 && ch <= 165 {
            channels.insert(ch);
        }
        if bssid != [0u8; 6] && bssid != [0xFF; 6] {
            networks.insert(bssid);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_parse_site_survey_results() {
        let mut data = Vec::new();
        data.push(1u8); // 1 AP

        // Entry 0: 48 bytes
        data.push(8u8); // ssid_len = 8
        data.extend_from_slice(&[b'T', b'e', b's', b't', b'N', b'e', b't', 0]);
        data.extend_from_slice(&[0u8; 24]);
        data.extend_from_slice(&[0x00, 0x11, 0x22, 0x33, 0x44, 0x55]); // bssid
        data.extend_from_slice(&[100, 0]); // beacon_period
        data.push(6u8); // channel
        data.extend_from_slice(&[0x11, 0x00]); // caps
        data.extend_from_slice(&[0xd0, 0xff]); // rssi (-48 dBm)
        data.push(3u8); // security_mode
        data.push(1u8); // network_type

        assert_eq!(data.len(), 49);

        let mut networks = BTreeSet::new();
        let mut channels = BTreeSet::new();

        parse_site_survey_results(&data, &mut networks, &mut channels);

        assert_eq!(networks.len(), 1);
        assert!(networks.contains(&[0x00, 0x11, 0x22, 0x33, 0x44, 0x55]));
        assert_eq!(channels.len(), 1);
        assert!(channels.contains(&6));
    }
}
