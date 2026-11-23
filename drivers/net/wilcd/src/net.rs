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

//! Network Scheme serving for Atmel/Microchip ATWILC1000/3000 Wi-Fi.
//!
//! Milestone 4: Serves `network.wlan0` to the Redox network stack using `driver-network`.
//! Allows `dhcpd` to configure an IP address over Wi-Fi.
//!
//! Sourced from Atmel WILC3000 Linux driver release v11.3 (wilc_wlan.c:1114-1152, 1240-1300).

use std::collections::VecDeque;
use std::io::{Read, Write};
use std::os::fd::AsRawFd;
use std::process;
use std::thread;
use std::time::{Duration, Instant};

use driver_network::{NetworkAdapter, NetworkScheme};
use event::{user_data, EventFlags, EventQueue};
use sdhcid::sdhci::Sdhci;
use syscall::{Error, Result};

use crate::regs::ChipModel;
use crate::transport;
use crate::wid;

pub struct WilcdAdapter {
    pub sdhci: Sdhci,
    pub chip: ChipModel,
    pub mac: [u8; 6],
    pub associated: bool,
    pub bssid: [u8; 6],
    pub rx_queue: VecDeque<Vec<u8>>,
    pub tx_bytes: usize,
    pub rx_bytes: usize,
    pub last_stats_log: Instant,
    /// Host WPA2 supplicant (None when the firmware's internal supplicant is used).
    pub wpa: Option<crate::wpa::Wpa>,
}

impl WilcdAdapter {
    pub fn new(
        sdhci: Sdhci,
        chip: ChipModel,
        mac: [u8; 6],
        associated: bool,
        bssid: [u8; 6],
        wpa: Option<crate::wpa::Wpa>,
    ) -> Self {
        Self {
            sdhci,
            chip,
            mac,
            associated,
            bssid,
            rx_queue: VecDeque::new(),
            tx_bytes: 0,
            rx_bytes: 0,
            last_stats_log: Instant::now(),
            wpa,
        }
    }

    pub fn poll_hw(&mut self) {
        let mut packets = 0;
        while packets < 16 {
            match transport::rx_packet(&mut self.sdhci, self.chip) {
                Ok(Some(buf)) => {
                    let chunks = transport::parse_rx_chunks(&buf);
                    for chunk in chunks {
                        if !chunk.is_cfg && !chunk.payload.is_empty() {
                            if crate::wpa::is_eapol(&chunk.payload) {
                                if let Some(mut w) = self.wpa.take() {
                                    w.on_eapol(&mut self.sdhci, self.chip, &chunk.payload);
                                    self.associated = w.authenticated;
                                    self.wpa = Some(w);
                                    continue;
                                }
                            }
                            self.rx_bytes += chunk.payload.len();
                            self.rx_queue.push_back(chunk.payload);
                            packets += 1;
                        } else if chunk.is_cfg && chunk.msg_type == wid::MSG_TYPE_STATUS_INFO && chunk.payload.len() >= 8 {
                            let wid_id = u16::from_le_bytes([chunk.payload[4], chunk.payload[5]]);
                            let status = chunk.payload[7];
                            if wid_id == wid::WID_STATUS {
                                if status == 1 {
                                    // With the host supplicant the link is only usable once keys are in.
                                    self.associated = self.wpa.as_ref().map(|w| w.authenticated).unwrap_or(true);
                                } else {
                                    log::warn!("wilcd: firmware reports disconnected (status {status})");
                                    self.associated = false;
                                    if let Some(w) = self.wpa.as_mut() {
                                        w.authenticated = false;
                                    }
                                }
                            }
                        }
                    }
                }
                Ok(None) => break,
                Err(e) => {
                    log::warn!("wilcd: poll_hw error: {e}");
                    break;
                }
            }
        }

        if self.last_stats_log.elapsed() >= Duration::from_secs(10) {
            self.last_stats_log = Instant::now();
            log::info!(
                "wilcd: [STATS 10s] TX: {} bytes | RX: {} bytes | pending_rx: {} | associated: {}",
                self.tx_bytes,
                self.rx_bytes,
                self.rx_queue.len(),
                self.associated
            );
        }
    }
}

impl NetworkAdapter for WilcdAdapter {
    fn link_up(&mut self) -> Option<bool> {
        Some(self.associated)
    }

    fn mac_address(&mut self) -> [u8; 6] {
        self.mac
    }

    fn available_for_read(&mut self) -> usize {
        self.rx_queue.len()
    }

    fn read_packet(&mut self, buf: &mut [u8]) -> Result<Option<usize>> {
        if let Some(pkt) = self.rx_queue.pop_front() {
            let len = pkt.len().min(buf.len());
            buf[..len].copy_from_slice(&pkt[..len]);
            Ok(Some(len))
        } else {
            Ok(None)
        }
    }

    fn write_packet(&mut self, buf: &[u8]) -> Result<usize> {
        if !self.associated {
            return Err(Error::new(syscall::ENETDOWN));
        }

        transport::vmm_tx_data_packet(&mut self.sdhci, self.chip, buf, &self.bssid)?;
        self.tx_bytes += buf.len();
        Ok(buf.len())
    }
}

pub fn run_network_scheme(adapter: WilcdAdapter, daemon: daemon::Daemon) -> ! {
    log::info!("wilcd: starting network scheme serving network.wlan0...");

    let (mut tick_rx, mut tick_tx) = std::io::pipe().expect("wilcd: failed to create tick pipe");
    thread::Builder::new()
        .name("wilcd-tick".into())
        .spawn(move || loop {
            thread::sleep(Duration::from_millis(5));
            if tick_tx.write_all(&[0]).is_err() {
                return;
            }
        })
        .expect("wilcd: failed to spawn tick thread");

    let mut scheme = NetworkScheme::new(move || adapter, daemon, "network.wlan0".to_string());

    user_data! {
        enum Source {
            Tick,
            Scheme,
        }
    }

    let event_queue = EventQueue::<Source>::new().expect("wilcd: failed to create event queue");
    event_queue
        .subscribe(tick_rx.as_raw_fd() as usize, Source::Tick, EventFlags::READ)
        .expect("wilcd: failed to watch tick pipe");
    event_queue
        .subscribe(scheme.event_handle().raw(), Source::Scheme, EventFlags::READ)
        .expect("wilcd: failed to watch scheme");

    let _ = libredox::call::setrens(0, 0);

    scheme.adapter_mut().poll_hw();
    let _ = scheme.tick();

    let mut drain = [0u8; 64];
    let mut event_queue = event_queue;
    loop {
        let event = match event_queue.next() {
            Some(Ok(event)) => event,
            Some(Err(e)) if e.errno() == syscall::EINTR => continue,
            Some(Err(e)) => panic!("wilcd: event queue error: {e}"),
            None => break,
        };

        match event.user_data {
            Source::Tick => {
                let _ = tick_rx.read(&mut drain);
            }
            Source::Scheme => {}
        }

        scheme.adapter_mut().poll_hw();
        let _ = scheme.tick();
    }

    process::exit(0);
}
