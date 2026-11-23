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

//! Userspace driver daemon for Atmel/Microchip WILC1000/3000 SDIO Wi-Fi controllers.
//!
//! Revision 18: Site-survey & network info parsing fix, RX ack / IRQ=0 polling fix,
//! WPA2-PSK network association via firmware supplicant, and network.wlan0 scheme.

#[allow(dead_code)]
#[path = "../../bwfmd/src/crypto.rs"]
mod crypto;
mod alog;
mod bus;
mod connect;
#[allow(dead_code)]
#[path = "../../bwfmd/src/eapol.rs"]
mod eapol;
mod fw;
mod net;
mod regs;
mod scan;
mod transport;
mod wid;
mod wpa;

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process;
use std::thread;
use std::time::Duration;

use dt_interface::{DtDevice, Tree};
use sdhcid::sdhci::{IrqWait, Sdhci};
use crate::bus::Bus;

use crate::regs::ChipModel;

fn find_firmware(chip: ChipModel, explicit_path: Option<&str>) -> Option<PathBuf> {
    if let Some(path_str) = explicit_path {
        let p = PathBuf::from(path_str);
        if p.exists() {
            return Some(p);
        }
    }

    let default_names: &[&str] = match chip {
        ChipModel::Wilc3000(_) => &[
            "atmel/wilc3000_wifi_firmware.bin",
            "microchip/wilc3000_wifi_firmware.bin",
            "mchp/wilc3000_wifi_firmware.bin",
            "wilc3000_wifi_firmware.bin",
        ],
        ChipModel::Wilc1000(_) => &[
            "atmel/wilc1000_wifi_firmware.bin",
            "microchip/wilc1000_wifi_firmware.bin",
            "mchp/wilc1000_wifi_firmware.bin",
            "wilc1000_wifi_firmware.bin",
        ],
    };

    let search_dirs = [
        Path::new("/usr/lib/firmware"),
        Path::new("/lib/firmware"),
        Path::new("/etc/firmware"),
    ];

    for dir in &search_dirs {
        for name in default_names {
            let p = dir.join(name);
            if p.exists() {
                return Some(p);
            }
        }
    }

    None
}

fn chip_pre_probe_wakeup(sdhci: &mut Sdhci) -> Result<(), syscall::Error> {
    let f0_init = sdhci.bus_cmd52_read(0, regs::WILC_SDIO_WAKEUP_REG).unwrap_or(0);
    let _ = sdhci.bus_cmd52_write(0, regs::WILC_SDIO_WAKEUP_REG, f0_init | regs::WILC_SDIO_WAKEUP_BIT);

    for _ in 0..10 {
        thread::sleep(Duration::from_millis(1));
        let r_f0 = sdhci.bus_cmd52_read(0, regs::WILC3000_CLK_STATUS_REG).unwrap_or(0);
        let r_f1 = sdhci.bus_cmd52_read(0, regs::WILC1000_CLK_STATUS_REG).unwrap_or(0);
        if (r_f0 & regs::WILC3000_CLK_STATUS_BIT) != 0 || (r_f1 & regs::WILC1000_CLK_STATUS_BIT) != 0 {
            break;
        }
    }

    Ok(())
}

fn daemon(daemon: daemon::Daemon) -> ! {
    alog::setup("net", "wilc", "wilcd");
    log::info!("wilcd: starting Atmel WILC SDIO Wi-Fi driver (Rev 22: Correct config framing, active scan queue drain, SSID padding fix, factory efuse MAC)");

    bus::init_trace();
    // A panic would otherwise only reach the (possibly stuck) async logger: also write it to a file.
    std::panic::set_hook(Box::new(|info| {
        bus::note(&format!("PANIC: {info}"));
    }));
    if let Some(h) = fs::read_to_string("/etc/net/wilc-handler").ok().and_then(|t| t.trim().parse::<u32>().ok()) {
        wid::DRIVER_HANDLER.store(h, std::sync::atomic::Ordering::Relaxed);
    }
    log::info!("wilcd: config driver handler id {}", wid::DRIVER_HANDLER.load(std::sync::atomic::Ordering::Relaxed));
    let device = DtDevice::from_env().expect("wilcd: not started by hwd (no HWD_DT_PATH)");
    let dt_clock = dt_interface::read_dtb().ok().and_then(|dtb| {
        let tree = Tree::parse(&dtb).ok()?;
        let node = tree.find_path(&device.path)?;

        // Log DT node properties relevant to IRQ variant determination
        // In-band vs OOB GPIO IRQ: check for 'irq-gpio'/'interrupt-gpios' in this or child nodes
        log::info!("wilcd: DT node {}: checking interrupt configuration...", device.path);
        let irq_gpio_present = tree.nodes.iter().any(|n| {
            n.props.iter().any(|(name, _)| *name == "irq-gpio" || *name == "interrupt-gpios")
        });
        if irq_gpio_present {
            log::warn!("wilcd: DT has irq-gpio/interrupt-gpios: out-of-band GPIO IRQ variant would apply");
        } else {
            log::info!("wilcd: DT has NO irq-gpio/interrupt-gpios: in-band SDIO IRQ variant applies (Makefile default: CONFIG_WILC3000_HW_OOB_INTR=n)");
        }
        // Log child node names and key properties
        let children: Vec<_> = tree.nodes[node].children.iter()
            .map(|&ci| &tree.nodes[ci])
            .collect();
        if children.is_empty() {
            log::info!("wilcd: DT node {} has no child nodes (confirms no WILC-specific DT configuration)", device.path);
        } else {
            for child in children {
                log::info!("wilcd: DT child node: {}", child.name);
                for (pname, pval) in &child.props {
                    if pval.len() <= 32 {
                        log::info!("wilcd:   prop {}: {:02x?}", pname, pval);
                    } else {
                        log::info!("wilcd:   prop {}: ({} bytes)", pname, pval.len());
                    }
                }
            }
        }

        tree.prop_u32(node, "clock-frequency")
    });

    let base = unsafe { device.map_reg(0) }.expect("wilcd: failed to map SDHCI registers");

    let irq = match device.open_irq(0).map_err(|e| e.to_string()).and_then(|f| {
        IrqWait::new(f).map_err(|e| format!("{}: irq wait: {e}", device.path))
    }) {
        Ok(irq) => Some(irq),
        Err(err) => {
            log::warn!("wilcd: {err}; using polled mode");
            None
        }
    };
    log::info!(
        "wilcd: {}: {}",
        device.path,
        if irq.is_some() { "interrupt driven" } else { "polled" }
    );

    // 1. Initialize SDHCI controller and SDIO bus to transfer state
    let mut sdhci = match Sdhci::init_sdio(base, dt_clock, irq) {
        Ok(sdhci) => sdhci,
        Err(err) => {
            log::error!("wilcd: failed to initialize SDIO interface: {err}");
            daemon.ready();
            process::exit(1);
        }
    };

    // 2. Wake up chip and clock
    let _ = chip_pre_probe_wakeup(&mut sdhci);

    // 3. Read Chip ID
    let chip_id_3000 = sdhci.bus_wilc_read_reg(regs::WILC3000_CHIP_ID_REG);
    let chip = match chip_id_3000 {
        Ok(id) if ChipModel::from_id(id).is_some() => ChipModel::from_id(id).unwrap(),
        Ok(id) => {
            log::warn!("wilcd: 0x3B0000 read {id:#010x}, trying 0x1000");
            match sdhci.bus_wilc_read_reg(regs::WILC1000_CHIP_ID_REG) {
                Ok(id2) if ChipModel::from_id(id2).is_some() => ChipModel::from_id(id2).unwrap(),
                Ok(id2) => {
                    log::error!("wilcd: unrecognized chip id (0x3B0000={id:#010x}, 0x1000={id2:#010x})");
                    daemon.ready();
                    process::exit(1);
                }
                Err(err) => {
                    log::error!("wilcd: failed to read WILC1000 chip id: {err}");
                    daemon.ready();
                    process::exit(1);
                }
            }
        }
        Err(err) => {
            log::warn!("wilcd: 0x3B0000 read failed: {err}; trying 0x1000");
            let chip_id_1000 = sdhci.bus_wilc_read_reg(regs::WILC1000_CHIP_ID_REG);
            match chip_id_1000 {
                Ok(id) if ChipModel::from_id(id).is_some() => ChipModel::from_id(id).unwrap(),
                Ok(id) => {
                    log::error!("wilcd: unrecognized chip id: {id:#010x}");
                    daemon.ready();
                    process::exit(1);
                }
                Err(err) => {
                    log::error!("wilcd: failed to read chip id: {err}");
                    daemon.ready();
                    process::exit(1);
                }
            }
        }
    };

    log::info!(
        "wilcd: detected {} (hardware chip ID {:#010x})",
        chip.name(),
        chip.raw_id()
    );

    // 4. Locate firmware binary
    let explicit_fw = env::args().nth(1);
    let fw_path = match (0..120).find_map(|i| {
        if i > 0 {
            thread::sleep(Duration::from_secs(1));
        }
        find_firmware(chip, explicit_fw.as_deref())
    }) {
        Some(p) => p,
        None => {
            log::error!(
                "wilcd: firmware file for {} not found on rootfs or initfs",
                chip.name()
            );
            process::exit(1);
        }
    };

    let fw_bytes = match std::fs::read(&fw_path) {
        Ok(bytes) => bytes,
        Err(err) => {
            log::error!("wilcd: failed to read firmware from {}: {err}", fw_path.display());
            process::exit(1);
        }
    };
    log::info!(
        "wilcd: loaded firmware file {} ({} bytes)",
        fw_path.display(),
        fw_bytes.len()
    );

    // 5. Initialize chip hardware per v11.3 wilc_wlan.c:init_chip()
    if let Err(err) = fw::init_chip(&mut sdhci, chip) {
        log::error!("wilcd: init_chip failed: {err}");
        transport::deinit_chip(&mut sdhci, chip);
        process::exit(1);
    }

    // 6. Download firmware into chip SRAM
    let stats = match fw::download_firmware(&mut sdhci, chip, &fw_bytes) {
        Ok(s) => s,
        Err(err) => {
            log::error!("wilcd: firmware download failed: {err}");
            transport::deinit_chip(&mut sdhci, chip);
            process::exit(1);
        }
    };
    log::info!(
        "wilcd: downloaded {} bytes ({} sections) in {:?}",
        stats.total_bytes,
        stats.sections,
        stats.elapsed
    );

    // 7. Start firmware execution strictly per Atmel v11.3 driver release
    if let Err(err) = fw::start_firmware(&mut sdhci, chip) {
        log::error!("wilcd: firmware startup failed: {err}");
        transport::deinit_chip(&mut sdhci, chip);
        process::exit(1);
    }

    // 8. Query firmware version (WID 0x3001) per linux_wlan.c lines 1702-1712
    let seq_ver = transport::alloc_seq();
    log::info!("wilcd: querying firmware version (WID 0x3001, seq {seq_ver})...");
    let cmd_ver = wid::build_query_cmd(seq_ver, wid::WID_FIRMWARE_VERSION);
    let fw_version_str = match transport::send_cmd_wait_resp(&mut sdhci, chip, &cmd_ver, seq_ver, Duration::from_secs(2)) {
        Ok(resp) => {
            if let Some(v) = resp.get(&wid::WID_FIRMWARE_VERSION) {
                let s = String::from_utf8_lossy(v);
                let ver_str = s.trim_matches(char::from(0)).to_string();
                log::info!("wilcd: firmware responsive: version \"{ver_str}\"");
                ver_str
            } else {
                log::info!("wilcd: firmware acknowledged version query");
                "unknown".to_string()
            }
        }
        Err(err) => {
            log::error!("wilcd: firmware version query timed out ({err})");
            transport::deinit_chip(&mut sdhci, chip);
            process::exit(1);
        }
    };

    log::info!(
        "wilcd: M1 complete: {} firmware running successfully (version \"{}\")",
        chip.name(),
        fw_version_str
    );

    // 8. Device MAC address configuration
    // Query factory efuse MAC address from firmware (WID 0x300C)
    // Sourced from v11.3 linux_wlan.c:1826 and black-box trace (HW_HAS_EFUSED_MAC_ADDR).
    // The Ultra96-V2 ATWILC3000 chip has a factory efuse MAC address (F8:F0:05:79:71:62).
    let mut mac_addr = [0u8; 6];
    let mut mac_valid = false;
    // The firmware answers with this placeholder until a MAC is programmed; it is not a factory MAC.
    const FW_DEFAULT_MAC: [u8; 6] = [0xf8, 0xf0, 0x00, 0x00, 0x01, 0x00];
    if let Some(m) = fs::read_to_string("/etc/net/wilc-mac").ok().and_then(|t| parse_mac(t.trim())) {
        log::info!("wilcd: using MAC override from /etc/net/wilc-mac");
        mac_addr = m;
        mac_valid = true;
        let seq_set_mac = transport::alloc_seq();
        let set_mac_cmd = wid::build_set_cmd(seq_set_mac, wid::WID_MAC_ADDR, wid::WidVal::Str(m.to_vec()));
        if let Err(e) = transport::send_cmd_wait_resp(&mut sdhci, chip, &set_mac_cmd, seq_set_mac, Duration::from_secs(2)) {
            log::warn!("wilcd: failed to program override MAC ({e})");
        }
    }
    for attempt in 1..=4u32 {
        if mac_valid {
            break;
        }
        let seq_query_mac = transport::alloc_seq();
        log::info!("wilcd: querying factory efuse MAC address (WID 0x300C, seq {seq_query_mac}, attempt {attempt}/4)...");
        let cmd_mac = wid::build_query_cmd(seq_query_mac, wid::WID_MAC_ADDR);
        match transport::send_cmd_wait_resp(&mut sdhci, chip, &cmd_mac, seq_query_mac, Duration::from_secs(2)) {
            Ok(resp) => {
                if let Some(mac_bytes) = resp.get(&wid::WID_MAC_ADDR) {
                    log::info!("wilcd: WID_MAC_ADDR query response: {} bytes: {:02x?}", mac_bytes.len(), mac_bytes);
                    if mac_bytes.len() >= 6 {
                        let m: [u8; 6] = mac_bytes[..6].try_into().unwrap();
                        if m == FW_DEFAULT_MAC {
                            log::warn!("wilcd: firmware returned its unprogrammed default MAC, not a factory address");
                        } else if m.iter().any(|&b| b != 0) && m.iter().any(|&b| b != 0xFF) {
                            mac_addr = m;
                            mac_valid = true;
                        }
                    }
                }
            }
            Err(err) => {
                log::warn!("wilcd: failed to query factory MAC address: {err}");
            }
        }
        if !mac_valid {
            thread::sleep(Duration::from_millis(200));
        }
    }

    if !mac_valid {
        // Fallback: locally administered address derived from chip ID
        let chip_id_val = chip.chip_id();
        let chip_bytes = chip_id_val.to_be_bytes();
        let host_mac = [
            0x02,          // Locally administered (bit 1=1), unicast (bit 0=0)
            chip_bytes[1], // 0x30
            chip_bytes[2], // 0x00
            chip_bytes[3], // 0xd0
            0x01,          // device 1
            0x00,          // interface 0
        ];
        let seq_set_mac = transport::alloc_seq();
        log::info!("wilcd: programming fallback locally administered host MAC (seq {seq_set_mac})...");
        let set_mac_cmd = wid::build_set_cmd(seq_set_mac, wid::WID_MAC_ADDR, wid::WidVal::Str(host_mac.to_vec()));
        if let Err(e) = transport::send_cmd_wait_resp(&mut sdhci, chip, &set_mac_cmd, seq_set_mac, Duration::from_secs(2)) {
            log::warn!("wilcd: failed to program fallback host MAC address ({e})");
        }
        mac_addr = host_mac;
    }

    log::info!(
        "wilcd: device MAC address: {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
        mac_addr[0], mac_addr[1], mac_addr[2], mac_addr[3], mac_addr[4], mac_addr[5]
    );

    // 8b. Interface bring-up as the v11.3 reference does when the interface comes up
    //     (host_int_set_wfi_drv_handler + the init-config WID batch, linux_wlan_init_test_config).
    interface_up_config(&mut sdhci, chip);

    // 9. Pre-load Wi-Fi credentials from /etc/net/wifi.toml so target SSID can be probed during scan
    let creds = connect::load_wifi_credentials();
    let target_ssid = creds.as_ref().map(|(s, _)| s.as_str());

    // 10. Milestone 2: Execute Wi-Fi channel scan and report discovered network summary
    // Scan up to 3 times until the target SSID shows up (a single scan can miss a BSS).
    let mut scan_res = scan::ScanResult {
        network_count: 0,
        channels: Default::default(),
        networks: Vec::new(),
    };
    for round in 1..=3u32 {
        match scan::run_scan(&mut sdhci, chip, target_ssid) {
            Ok(scan_result) => {
                log::info!(
                    "wilcd: M2 complete (round {round}): active scan found {} networks on channels {:?}",
                    scan_result.network_count,
                    scan_result.channels
                );
                scan_res = scan_result;
            }
            Err(err) => {
                log::error!("wilcd: M2 scan failed: {err}");
            }
        }
        let found = match target_ssid {
            Some(t) => scan_res
                .networks
                .iter()
                .any(|n| n.ssid_raw.iter().take_while(|&&b| b != 0).eq(t.as_bytes().iter())),
            None => true,
        };
        if found {
            break;
        }
        log::warn!("wilcd: target SSID not seen in scan round {round}; retrying");
        thread::sleep(Duration::from_millis(500));
    }

    // 11. Milestone 3: Connect via firmware supplicant
    let mut associated = false;
    let mut connected_bssid = [0xFFu8; 6];
    let mut wpa_state: Option<wpa::Wpa> = None;
    if let Some((ssid, psk)) = creds {
        match connect::connect_wifi(&mut sdhci, chip, &scan_res, &ssid, &psk) {
            Ok(c) => {
                connected_bssid = c.bssid;
                log::info!("wilcd: M3 complete: associated on channel {}", c.channel);
                if connect::host_supplicant() {
                    let pmk = wpa::derive_pmk(&ssid, &psk);
                    let mut w = wpa::Wpa::new(mac_addr, c.bssid, pmk);
                    let ok = wpa::run_handshake(&mut w, &mut sdhci, chip, c.pending, Duration::from_secs(10));
                    associated = ok;
                    log::info!("wilcd: M3 handshake result: authenticated={ok}");
                    bus::start_recording();
                    // Optional (reference: host_int_set_power_mgmt(0) on connect): /etc/net/wilc-pm = off
                    // disables the firmware's power save after the keys are in.
                    if ok && fs::read_to_string("/etc/net/wilc-pm").map(|t| t.trim() == "off").unwrap_or(false) {
                        let seq = transport::alloc_seq();
                        let cmd = wid::build_set_cmd(seq, wid::WID_POWER_MANAGEMENT, wid::WidVal::Char(0));
                        match transport::send_cmd_wait_resp(&mut sdhci, chip, &cmd, seq, Duration::from_secs(2)) {
                            Ok(_) => log::info!("wilcd: power save disabled (WID_POWER_MANAGEMENT = 0)"),
                            Err(e) => log::warn!("wilcd: WID_POWER_MANAGEMENT failed ({e})"),
                        }
                    }
                    wpa_state = Some(w);
                } else {
                    associated = true;
                }
            }
            Err(err) => {
                log::error!("wilcd: M3 association failed: {err}; interface will start unassociated");
            }
        }
    }

    // 11. Milestone 4: Serve network scheme `network.wlan0` to the Redox network stack
    let adapter = net::WilcdAdapter::new(sdhci, chip, mac_addr, associated, connected_bssid, wpa_state);
    net::run_network_scheme(adapter, daemon);
}

/// Compile-time default for the interface bring-up config (step 10's full batch broke the join,
/// so the default is "min": driver handler + operation mode only).
const INIT_MODE_DEFAULT: &str = "min";

/// Reference interface-up sequence for a station interface. Mode from /etc/net/wilc-init
/// (or INIT_MODE_DEFAULT): "min" (driver handler + operation mode, no batch), "off" (nothing),
/// "std" (driver handler + the full init-config batch), "std:N" (batch truncated to its first N
/// WIDs) or "std:A-B" (operation mode + WIDs A..=B, 1-based) for bisecting. Failures are logged and
/// ignored.
fn interface_up_config(sdhci: &mut Sdhci, chip: ChipModel) {
    let mode = fs::read_to_string("/etc/net/wilc-init")
        .map(|t| t.trim().to_string())
        .unwrap_or_else(|_| INIT_MODE_DEFAULT.to_string());
    log::info!("wilcd: interface bring-up config mode '{mode}'");
    if mode == "off" {
        return;
    }
    // Driver handler (WID 0x3079, 5 bytes): |handler id u32 = 0|if name (wlan0 = 1) | mode << 1|;
    // STATION_MODE = 2 -> last byte 0x05.
    let seq = transport::alloc_seq();
    let cmd = {
        let mut v = wid::DRIVER_HANDLER.load(std::sync::atomic::Ordering::Relaxed).to_le_bytes().to_vec();
        v.push(0x01 | (0x02 << 1));
        wid::build_set_cmd(seq, wid::WID_SET_DRV_HANDLER, wid::WidVal::Str(v))
    };
    match transport::send_cmd_wait_resp(sdhci, chip, &cmd, seq, Duration::from_secs(2)) {
        Ok(_) => log::info!("wilcd: driver handler set (wlan0, STATION_MODE)"),
        Err(e) => log::warn!("wilcd: WID_SET_DRV_HANDLER failed ({e})"),
    }
    use wid::WidVal::{Char, Int, Short};
    let seq = transport::alloc_seq();
    let cmd = if !mode.starts_with("std") {
        wid::build_set_cmd(seq, wid::WID_SET_OPERATION_MODE, Int(2))
    } else {
        // The reference's init-config list (values from linux_wlan.c), in one packet, minus the
        // WEP key / PSK / 802.1X placeholders (nothing to configure there for a client).
        let list: Vec<(u16, wid::WidVal)> = vec![
            (wid::WID_SET_OPERATION_MODE, Int(2)), // STATION_MODE
            (wid::WID_PC_TEST_MODE, Char(0)),
            (wid::WID_BSS_TYPE_CFG, Char(0)), // INFRASTRUCTURE
            (wid::WID_CURRENT_TX_RATE, Char(0)), // RATE_AUTO
            (wid::WID_11G_OPERATING_MODE, Char(3)), // G_MIXED_11B_2_MODE
            (wid::WID_CURRENT_CHANNEL, Char(1)),
            (wid::WID_PREAMBLE, Char(0)), // G_SHORT_PREAMBLE
            (wid::WID_11N_PROT_MECH, Char(0)), // AUTO_PROT
            (wid::WID_SCAN_TYPE, Char(1)), // ACTIVE_SCAN
            (wid::WID_SITE_SURVEY, Char(2)), // SITE_SURVEY_OFF
            (wid::WID_RTS_THRESHOLD, Short(0xffff)),
            (wid::WID_FRAG_THRESHOLD, Short(2346)),
            (wid::WID_BCAST_SSID, Char(0)),
            (wid::WID_QOS_ENABLE, Char(1)),
            (wid::WID_POWER_MANAGEMENT, Char(0)), // NO_POWERSAVE
            (wid::WID_11I_MODE, Char(0)), // NO_ENCRYPT
            (wid::WID_AUTH_TYPE, Char(1)), // OPEN_SYSTEM
            (wid::WID_LISTEN_INTERVAL, Char(3)),
            (wid::WID_DTIM_PERIOD, Char(3)),
            (wid::WID_ACK_POLICY_CFG, Char(0)), // NORMAL_ACK
            (wid::WID_USER_CONTROL_ON_TX_POWER, Char(0)),
            (wid::WID_TX_POWER_LEVEL_11A, Char(48)),
            (wid::WID_TX_POWER_LEVEL_11B, Char(28)),
            (wid::WID_BEACON_INTERVAL, Short(100)),
            (wid::WID_SHORT_SLOT_ALLOWED, Char(1)),
            (wid::WID_11N_ERP_PROT_TYPE, Char(0)), // G_SELF_CTS_PROT
            (wid::WID_11N_ENABLE, Char(1)),
            (wid::WID_11N_OPERATING_MODE, Char(1)), // HT_MIXED_MODE
            (wid::WID_11N_TXOP_PROT_DISABLE, Char(1)),
            (wid::WID_11N_OBSS_NONHT_DETECTION, Char(3)), // DETECT_PROTECT_REPORT
            (wid::WID_11N_HT_PROT_TYPE, Char(0)), // RTS_CTS_NONHT_PROT
            (wid::WID_11N_RIFS_PROT_ENABLE, Char(0)),
            (wid::WID_11N_SMPS_MODE, Char(3)), // MIMO_MODE
            (wid::WID_11N_CURRENT_TX_MCS, Char(7)),
            (wid::WID_11N_IMMEDIATE_BA_ENABLED, Char(1)),
        ];
        // Bisect helpers: "std:N" = first N WIDs, "std:A-B" = operation mode + WIDs A..=B (1-based).
        let list: Vec<(u16, wid::WidVal)> = match mode.strip_prefix("std:") {
            Some(r) => {
                let (a, b) = match r.split_once('-') {
                    Some((a, b)) => (a.parse::<usize>().unwrap_or(1), b.parse::<usize>().unwrap_or(list.len())),
                    None => (1, r.parse::<usize>().unwrap_or(list.len())),
                };
                list.iter()
                    .enumerate()
                    .filter(|(i, _)| *i == 0 || (*i + 1 >= a && *i + 1 <= b))
                    .map(|(_, e)| e.clone())
                    .collect()
            }
            None => list,
        };
        log::info!("wilcd: sending init-config batch ({} WIDs, one packet)", list.len());
        wid::build_set_multi_cmd(seq, list)
    };
    match transport::send_cmd_wait_resp(sdhci, chip, &cmd, seq, Duration::from_secs(3)) {
        Ok(r) => log::info!("wilcd: init-config sent (reply: {} element(s))", r.len()),
        Err(e) => log::warn!("wilcd: init-config failed ({e})"),
    }
}

/// Parse "aa:bb:cc:dd:ee:ff" into a MAC address.
fn parse_mac(s: &str) -> Option<[u8; 6]> {
    let mut out = [0u8; 6];
    let mut n = 0;
    for part in s.split(':') {
        if n >= 6 || part.len() != 2 {
            return None;
        }
        out[n] = u8::from_str_radix(part, 16).ok()?;
        n += 1;
    }
    (n == 6).then_some(out)
}

fn main() {
    common::init();
    daemon::Daemon::new(daemon);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_chip_model_detection() {
        assert_eq!(
            ChipModel::from_id(0x0030_00D0),
            Some(ChipModel::Wilc3000(0x0030_00D0))
        );
        // SOURCED FACT: Both WILC3000 and WILC1000 use 0x10A8 for Cortus interrupt 0
        assert_eq!(
            ChipModel::Wilc3000(0x0030_00D0).doorbell_reg(),
            0x0000_10A8
        );
        assert_eq!(
            ChipModel::from_id(0x0010_03A0),
            Some(ChipModel::Wilc1000(0x0010_03A0))
        );
        assert_eq!(
            ChipModel::Wilc1000(0x0010_03A0).doorbell_reg(),
            0x0000_10A8
        );
        assert_eq!(ChipModel::from_id(0x1234_5678), None);
    }

    #[test]
    fn test_parse_firmware_headers() {
        let mut sample = Vec::new();
        // Section 1: addr 0x60000, size 4
        sample.extend_from_slice(&0x0006_0000u32.to_le_bytes());
        sample.extend_from_slice(&4u32.to_le_bytes());
        sample.extend_from_slice(&[0x11, 0x22, 0x33, 0x44]);

        // Section 2: addr 0x30068, size 2
        sample.extend_from_slice(&0x0003_0068u32.to_le_bytes());
        sample.extend_from_slice(&2u32.to_le_bytes());
        sample.extend_from_slice(&[0xaa, 0xbb]);

        let sections = fw::parse_firmware(&sample).expect("parse sections");
        assert_eq!(sections.len(), 2);
        assert_eq!(sections[0].addr, 0x0006_0000);
        assert_eq!(sections[0].data, &[0x11, 0x22, 0x33, 0x44]);
        assert_eq!(sections[1].addr, 0x0003_0068);
        assert_eq!(sections[1].data, &[0xaa, 0xbb]);
    }

    #[test]
    fn test_rev17_init_chip_constants() {
        assert_eq!(regs::WILC_CORTUS_RESET_MUX, 0x1118);
        assert_eq!(regs::WILC3000_BT_BOOT_ROM, 0x3B0090);
        assert_eq!(regs::WILC_BOOTROM_STS, 0x207AC);
        assert_eq!(regs::WILC_WIFI_BOOT_VEC, 0xC0000);
        assert_eq!(regs::WILC_BT_BOOT_VEC, 0x4F0000);
        assert_eq!(regs::WILC_CORTUS_TRAP_INST, 0x71);
    }
}
