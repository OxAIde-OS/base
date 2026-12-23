use std::collections::btree_map::Entry;
use std::collections::BTreeMap;
use std::io::ErrorKind;
use std::rc::Rc;

use smoltcp::storage::PacketMetadata;
use smoltcp::time::{Duration, Instant};
use smoltcp::wire::{
    ArpOperation, ArpPacket, ArpRepr, EthernetAddress, EthernetFrame, EthernetProtocol,
    EthernetRepr, IpAddress, IpCidr, Ipv4Address, Ipv4Cidr,
};

use super::io::{AdapterIo, BATCH_BUF};
use super::LinkDevice;

struct Neighbor {
    hardware_address: EthernetAddress,
    expires_at: Instant,
}

#[derive(Debug, Default)]
enum ArpState {
    #[default]
    Discovered,
    Discovering {
        target: Ipv4Address,
        tries: u32,
        silent_until: Instant,
    },
}

type PacketBuffer = smoltcp::storage::PacketBuffer<'static, IpAddress>;

const EMPTY_MAC: EthernetAddress = EthernetAddress([0; 6]);

pub struct EthernetLink {
    name: Rc<str>,
    neighbor_cache: BTreeMap<IpAddress, Neighbor>,
    arp_state: ArpState,
    waiting_packets: PacketBuffer,
    /// The adapter's worker thread: all scheme calls to the driver happen there, so a driver that stops answering
    /// can not block the event loop. Frames cross in the driver's batch framing, `[u16 le len][frame]...`.
    io: AdapterIo,
    hardware_address: Option<EthernetAddress>,
    ip_address: Option<Ipv4Cidr>,
    /// The batch being processed (frames are used in place; the buffer goes back to the reader when used up).
    rx_batch: Vec<u8>,
    rx_len: usize,
    rx_pos: usize,
    tx_batch: Vec<u8>,
}

impl EthernetLink {
    // TODO: Review these constants
    const MAX_WAITING_PACKET_COUNT: usize = 10;
    const MTU: usize = 1500;
    const WAITING_PACKET_BUFFER_SIZE: usize = Self::MTU * Self::MAX_WAITING_PACKET_COUNT;

    const NEIGHBOR_LIVE_TIME: Duration = Duration::from_secs(60);
    const ARP_SILENCE_TIME: Duration = Duration::from_secs(1);

    pub fn new(name: &str, io: AdapterIo) -> Self {
        let waiting_packets = PacketBuffer::new(
            vec![PacketMetadata::EMPTY; Self::MAX_WAITING_PACKET_COUNT],
            vec![0u8; Self::WAITING_PACKET_BUFFER_SIZE],
        );

        Self {
            name: name.into(),
            io,
            waiting_packets,
            hardware_address: None,
            ip_address: None,
            arp_state: Default::default(),
            neighbor_cache: Default::default(),
            rx_batch: Vec::new(),
            rx_len: 0,
            rx_pos: 0,
            tx_batch: Vec::with_capacity(BATCH_BUF),
        }
    }

    /// The next frame of the driver's batch as a range of `rx_batch`, taking the next batch the adapter's reader has
    /// finished when the current one is used up (Err(WouldBlock) when there is none). Frames are processed in
    /// place: no copy out of the batch (the driver and the netstack share the [u16 le len][frame]... layout).
    fn next_batch_frame(&mut self) -> std::io::Result<(usize, usize)> {
        loop {
            if self.rx_pos + 2 <= self.rx_len {
                let len = u16::from_le_bytes([self.rx_batch[self.rx_pos], self.rx_batch[self.rx_pos + 1]]) as usize;
                let start = self.rx_pos + 2;
                if start + len > self.rx_len {
                    // Truncated batch: drop the rest.
                    self.rx_pos = self.rx_len;
                    continue;
                }
                self.rx_pos = start + len;
                crate::prof::add(crate::prof::S::XRxFrames, 1);
                return Ok((start, len.min(Self::MTU)));
            }
            // Used up: the buffer goes back to the reader.
            self.rx_len = 0;
            self.rx_pos = 0;
            self.io.give_buf(std::mem::take(&mut self.rx_batch));
            let Some((buf, n)) = self.io.take_read() else {
                return Err(std::io::Error::from(ErrorKind::WouldBlock));
            };
            crate::prof::add(crate::prof::S::XRxBatches, 1);
            crate::prof::add(crate::prof::S::XRxBytes, n as u64);
            self.rx_batch = buf;
            self.rx_len = n;
        }
    }

    fn send_to<F>(&mut self, dst: EthernetAddress, size: usize, f: F, proto: EthernetProtocol)
    where
        F: FnOnce(&mut [u8]),
    {
        let Some(hardware_address) = self.hardware_address else {
            return;
        };

        let repr = EthernetRepr {
            src_addr: hardware_address,
            dst_addr: dst,
            ethertype: proto,
        };

        // Emit the frame straight into the batch (after its length prefix): no intermediate frame buffer.
        let total = repr.buffer_len() + size;
        let start = self.tx_batch.len();
        self.tx_batch.extend_from_slice(&(total as u16).to_le_bytes());
        self.tx_batch.resize(start + 2 + total, 0);
        let mut frame = EthernetFrame::new_unchecked(&mut self.tx_batch[start + 2..]);
        repr.emit(&mut frame);
        f(frame.payload_mut());
        crate::lat::frame("n_tx", &self.tx_batch[start + 2..]);
        crate::prof::add(crate::prof::S::XTxFrames, 1);
        if self.tx_batch.len() >= BATCH_BUF - 4096 {
            self.flush_tx();
        }
    }

    /// Queue the batch for the worker thread (never blocks: a driver that does not take frames loses them).
    fn flush_tx(&mut self) {
        if self.tx_batch.is_empty() {
            return;
        }
        crate::prof::add(crate::prof::S::XTxBatches, 1);
        crate::prof::add(crate::prof::S::XTxBytes, self.tx_batch.len() as u64);
        self.io.queue_tx(&mut self.tx_batch);
    }

    fn process_arp(&mut self, packet: &[u8], now: Instant) {
        let Some(hardware_address) = self.hardware_address else {
            return;
        };

        let Some(ip_addr) = self.ip_address else {
            return;
        };

        let Ok(repr) = ArpPacket::new_checked(packet).and_then(|packet| ArpRepr::parse(&packet))
        else {
            debug!("Dropped incomming arp packet on {} (Malformed)", self.name);
            return;
        };

        #[expect(clippy::single_match, reason = "non-exhaustive enum")]
        match repr {
            ArpRepr::EthernetIpv4 {
                operation,
                source_hardware_addr,
                source_protocol_addr,
                target_hardware_addr,
                target_protocol_addr,
            } => {
                let is_unicast_mac =
                    target_hardware_addr != EMPTY_MAC && !target_hardware_addr.is_broadcast();

                if is_unicast_mac && hardware_address != target_hardware_addr {
                    // Only process packet that are for us
                    return;
                }

                if let ArpOperation::Unknown(_) = operation {
                    return;
                }

                if !source_hardware_addr.is_unicast()
                    || source_protocol_addr.is_broadcast()
                    || source_protocol_addr.is_multicast()
                    || source_protocol_addr.is_unspecified()
                {
                    return;
                }

                if ip_addr.address() != target_protocol_addr {
                    return;
                }

                self.neighbor_cache.insert(
                    IpAddress::Ipv4(source_protocol_addr),
                    Neighbor {
                        hardware_address: source_hardware_addr,
                        expires_at: now + Self::NEIGHBOR_LIVE_TIME,
                    },
                );

                if let ArpOperation::Request = operation {
                    let response = ArpRepr::EthernetIpv4 {
                        operation: ArpOperation::Reply,
                        source_hardware_addr: hardware_address,
                        source_protocol_addr: ip_addr.address(),
                        target_hardware_addr: source_hardware_addr,
                        target_protocol_addr: source_protocol_addr,
                    };

                    self.send_to(
                        source_hardware_addr,
                        response.buffer_len(),
                        |buf| response.emit(&mut ArpPacket::new_unchecked(buf)),
                        EthernetProtocol::Arp,
                    );
                }
                self.check_waiting_packets(source_protocol_addr, source_hardware_addr, now);
            }
            _ => {}
        }
    }

    fn check_waiting_packets(&mut self, ip: Ipv4Address, mac: EthernetAddress, now: Instant) {
        let mut waiting_packets =
            std::mem::replace(&mut self.waiting_packets, PacketBuffer::new(vec![], vec![]));
        loop {
            match waiting_packets.peek() {
                Ok((IpAddress::Ipv4(dst), _)) if dst == &ip => {}
                Ok((IpAddress::Ipv4(dst), _)) => {
                    self.arp_state = ArpState::Discovering {
                        target: *dst,
                        tries: 0,
                        silent_until: Instant::ZERO,
                    };
                    self.send_arp(now);
                    break;
                }
                Err(_) => {
                    self.arp_state = ArpState::Discovered;
                    break;
                }
            }

            let (_, packet) = waiting_packets.dequeue().unwrap();
            self.send_to(
                mac,
                packet.len(),
                |buf| buf.copy_from_slice(packet),
                EthernetProtocol::Ipv4,
            );
        }

        self.waiting_packets = waiting_packets;
    }

    fn drop_waiting_packets(&mut self, ip: Ipv4Address, now: Instant) {
        loop {
            match self.waiting_packets.peek() {
                Ok((IpAddress::Ipv4(dst), _)) if dst == &ip => {}
                Ok((IpAddress::Ipv4(dst), _)) => {
                    self.arp_state = ArpState::Discovering {
                        target: *dst,
                        tries: 0,
                        silent_until: Instant::ZERO,
                    };

                    self.send_arp(now);

                    return;
                }
                Err(_) => {
                    self.arp_state = ArpState::Discovered;
                    return;
                }
            }

            let _ = self.waiting_packets.dequeue();
            debug!(
                "Dropped packet on {} because neighbor was not found",
                self.name
            )
        }
    }

    fn handle_missing_neighbor(&mut self, next_hop: IpAddress, packet: &[u8], now: Instant) {
        let Ok(buf) = self.waiting_packets.enqueue(packet.len(), next_hop) else {
            debug!(
                "Dropped packet on {} because waiting queue was full",
                self.name
            );
            return;
        };
        buf.copy_from_slice(packet);

        let IpAddress::Ipv4(next_hop) = next_hop;
        if let ArpState::Discovered = self.arp_state {
            self.arp_state = ArpState::Discovering {
                target: next_hop,
                tries: 0,
                silent_until: Instant::ZERO,
            };

            self.send_arp(now)
        }
    }

    fn send_arp(&mut self, now: Instant) {
        let Some(hardware_address) = self.hardware_address else {
            return;
        };

        let Some(ip_address) = self.ip_address else {
            return;
        };

        match self.arp_state {
            ArpState::Discovered => {}
            ArpState::Discovering { silent_until, .. } if silent_until > now => {}
            ArpState::Discovering { target, tries, .. } if tries >= 3 => {
                self.drop_waiting_packets(target, now)
            }
            ArpState::Discovering {
                target,
                ref mut tries,
                ref mut silent_until,
            } => {
                let arp_repr = ArpRepr::EthernetIpv4 {
                    operation: ArpOperation::Request,
                    source_hardware_addr: hardware_address,
                    source_protocol_addr: ip_address.address(),
                    target_hardware_addr: EthernetAddress::BROADCAST,
                    target_protocol_addr: target,
                };

                *tries += 1;
                *silent_until = now + Self::ARP_SILENCE_TIME;

                self.send_to(
                    EthernetAddress::BROADCAST,
                    arp_repr.buffer_len(),
                    |buf| arp_repr.emit(&mut ArpPacket::new_unchecked(buf)),
                    EthernetProtocol::Arp,
                );
            }
        }
    }
}

impl LinkDevice for EthernetLink {
    fn send(&mut self, next_hop: IpAddress, packet: &[u8], now: Instant) {
        let local_broadcast = match self.ip_address.and_then(|cidr| cidr.broadcast()) {
            Some(addr) => IpAddress::Ipv4(addr) == next_hop,
            None => false,
        };

        if local_broadcast || next_hop.is_broadcast() {
            self.send_to(
                EthernetAddress::BROADCAST,
                packet.len(),
                |buf| buf.copy_from_slice(packet),
                EthernetProtocol::Ipv4,
            );
            return;
        }

        match self.neighbor_cache.entry(next_hop) {
            Entry::Vacant(_) => self.handle_missing_neighbor(next_hop, packet, now),
            Entry::Occupied(e) => {
                if e.get().expires_at < now {
                    e.remove();
                    self.handle_missing_neighbor(next_hop, packet, now)
                } else {
                    let mac = e.get().hardware_address;
                    self.send_to(
                        mac,
                        packet.len(),
                        |buf| buf.copy_from_slice(packet),
                        EthernetProtocol::Ipv4,
                    )
                }
            }
        }
    }

    fn recv(&mut self, now: Instant) -> Option<&[u8]> {
        let hardware_address = self.hardware_address?;
        if let Some(e) = self.io.take_error() {
            warn!("{}: {e}", self.name);
        }

        loop {
            let (start, len) = match self.next_batch_frame() {
                Ok(r) => r,
                Err(e) => {
                    if e.kind() == ErrorKind::WouldBlock {
                        self.send_arp(now);
                    }
                    return None;
                }
            };
            // Frames stay in rx_batch: take it out so process_arp(&mut self) can run, put it back to return.
            let rx = std::mem::take(&mut self.rx_batch);
            let frame = &rx[start..start + len];
            crate::lat::frame("n_rd", frame);
            let packet = EthernetFrame::new_unchecked(frame);
            let Ok(repr) = EthernetRepr::parse(&packet) else {
                debug!("Dropped incomming frame on {} (Malformed)", self.name);
                self.rx_batch = rx;
                continue;
            };
            if !repr.dst_addr.is_broadcast()
                && repr.dst_addr != EMPTY_MAC
                && repr.dst_addr != hardware_address
            {
                self.rx_batch = rx;
                continue;
            }
            match repr.ethertype {
                EthernetProtocol::Ipv4 => {
                    self.rx_batch = rx;
                    return Some(EthernetFrame::new_unchecked(&self.rx_batch[start..start + len]).payload());
                }
                EthernetProtocol::Arp => {
                    self.process_arp(packet.payload(), now);
                    self.rx_batch = rx;
                }
                _ => self.rx_batch = rx,
            }
        }
    }

    fn name(&self) -> &Rc<str> {
        &self.name
    }

    fn is_remote(&self) -> bool {
        true
    }

    fn can_recv(&self) -> bool {
        // Frames of a batch already read from the driver, or a read the worker has finished.
        self.rx_pos + 2 <= self.rx_len || self.io.read_ready()
    }

    fn flush(&mut self) {
        self.flush_tx();
    }

    fn mac_address(&self) -> Option<EthernetAddress> {
        self.hardware_address
    }

    fn set_mac_address(&mut self, addr: EthernetAddress) {
        self.hardware_address = Some(addr)
    }

    fn ip_address(&self) -> Option<IpCidr> {
        Some(IpCidr::Ipv4(self.ip_address?))
    }

    fn set_ip_address(&mut self, addr: IpCidr) {
        let IpCidr::Ipv4(addr) = addr;
        self.ip_address = Some(addr);
    }

    fn failure(&self) -> Option<String> {
        self.io.failure()
    }

    fn request_link(&self) {
        self.io.request_link();
    }

    fn link_state(&self) -> Option<Option<bool>> {
        self.io.link()
    }
}
