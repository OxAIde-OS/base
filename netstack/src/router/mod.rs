use std::cell::RefCell;
use std::rc::Rc;

use smoltcp::phy::{Device, DeviceCapabilities, Medium};
use smoltcp::storage::PacketMetadata;
use smoltcp::time::Instant;
use smoltcp::wire::IpAddress;

use self::route_table::RouteTable;
use crate::link::DeviceList;
use crate::scheme::Smolnetd;

pub mod route_table;

pub type PacketBuffer = smoltcp::storage::PacketBuffer<'static, ()>;

pub struct Router {
    /// Unroutable packets since the last warning (at most one per 10 s:
    /// a warning per packet fed back through netlogd, which sends every
    /// log line over UDP, and flooded netstack before DHCP had run).
    no_route: (u64, Option<std::time::Instant>),
    rx_buffer: PacketBuffer,
    tx_buffer: PacketBuffer,
    devices: Rc<RefCell<DeviceList>>,
    route_table: Rc<RefCell<RouteTable>>,
    /// Remote devices to read in the next `poll` (set from network events); `sweep` reads all of them.
    pub pending: Vec<std::rc::Rc<str>>,
    pub sweep: bool,
}

impl Router {
    pub fn new(devices: Rc<RefCell<DeviceList>>, route_table: Rc<RefCell<RouteTable>>) -> Self {
        let rx_buffer = PacketBuffer::new(
            vec![PacketMetadata::EMPTY; Smolnetd::SOCKET_BUFFER_SIZE],
            vec![0u8; Router::MTU * Smolnetd::SOCKET_BUFFER_SIZE],
        );
        let tx_buffer = PacketBuffer::new(
            vec![PacketMetadata::EMPTY; Smolnetd::SOCKET_BUFFER_SIZE],
            vec![0u8; Router::MTU * Smolnetd::SOCKET_BUFFER_SIZE],
        );
        Self {
            no_route: (0, None),
            rx_buffer,
            tx_buffer,
            devices,
            route_table,
            pending: Vec::new(),
            sweep: false,
        }
    }

    pub const MTU: usize = 1486;

    pub fn can_recv(&self) -> bool {
        let mut can_recv = false;
        for dev in self.devices.borrow().iter() {
            can_recv |= dev.can_recv();
        }
        can_recv
    }

    /// A network event (or the sweep) asked for a read that did not happen or did not finish (the RX buffer was
    /// full): the driver still holds frames and will not post another event for them.
    pub fn read_wanted(&self) -> bool {
        self.sweep || !self.pending.is_empty()
    }

    pub fn poll(&mut self, now: Instant) {
        for dev in self.devices.borrow_mut().iter_mut() {
            if self.rx_buffer.is_full() {
                break;
            }

            // A remote device costs a scheme round trip per read: only read it when a network event
            // named it or on a sweep.
            if dev.is_remote() && !self.sweep && !self.pending.iter().any(|n| n == dev.name()) {
                continue;
            }
            // The event is the "driver has frames" signal: let recv() read it again.
            dev.rearm();

            loop {
                if self.rx_buffer.is_full() {
                    break;
                }

                let name = dev.name().clone();
                let Some(buf) = dev.recv(now) else {
                    break;
                };
                if let Some((dst, len)) = dhcp_reply_dst(buf) {
                    info!("{name}: DHCP reply ({len} bytes) to {dst}");
                }

                self.rx_buffer
                    .enqueue(buf.len(), ())
                    .expect("We checked if it was full")
                    .copy_from_slice(buf);
            }
        }
        // ARP replies and the like produced while reading.
        for dev in self.devices.borrow_mut().iter_mut() {
            dev.flush();
        }
        // Keep the request if the router RX buffer was full: the device still holds packets.
        if !self.rx_buffer.is_full() {
            self.pending.clear();
            self.sweep = false;
        }
    }

    pub fn dispatch(&mut self, now: Instant) {
        while let Ok(((), packet)) = self.tx_buffer.dequeue() {
            if let Ok(mut packet) = smoltcp::wire::Ipv4Packet::new_checked(packet) {
                crate::lat::ip("n_disp", packet.as_ref());
                let dst_addr = IpAddress::Ipv4(packet.dst_addr());
                if packet.dst_addr().is_broadcast() {
                    let buf = packet.into_inner();
                    let mut devices = self.devices.borrow_mut();
                    // A DHCP client broadcast belongs on the interface whose
                    // MAC it carries, or another link's server answers it.
                    if let Some(mac) = dhcp_client_mac(buf) {
                        if let Some(dev) = devices
                            .iter_mut()
                            .find(|dev| dev.mac_address() == Some(mac))
                        {
                            dev.send(dst_addr, buf, now);
                            continue;
                        }
                    }
                    for dev in devices.iter_mut() {
                        dev.send(dst_addr, buf, now)
                    }
                } else {
                    let route_table = self.route_table.borrow();
                    let src_addr = IpAddress::Ipv4(packet.src_addr());
                    let Some(rule) = route_table.lookup_rule_from(&dst_addr, &src_addr) else {
                        self.no_route.0 += 1;
                        if self
                            .no_route
                            .1
                            .map_or(true, |t| t.elapsed() >= std::time::Duration::from_secs(10))
                        {
                            warn!(
                                "No route for {} ({} unroutable packets dropped)",
                                dst_addr, self.no_route.0
                            );
                            self.no_route = (0, Some(std::time::Instant::now()));
                        }
                        continue;
                    };

                    let next_hop = match rule.via {
                        Some(via) => via,
                        None => dst_addr,
                    };

                    let mut devices = self.devices.borrow_mut();
                    let Some(dev) = devices.get_mut(&rule.dev) else {
                        warn!("Device {} not found", rule.dev);
                        // TODO: Remove route if device doesn't exist anymore ?
                        continue;
                    };

                    let IpAddress::Ipv4(src) = rule.src;
                    if src != packet.src_addr() {
                        packet.set_src_addr(src);
                        packet.fill_checksum()
                    }

                    dev.send(next_hop, packet.into_inner(), now);
                }
            }
        }
        for dev in self.devices.borrow_mut().iter_mut() {
            dev.flush();
        }
    }
}

/// Destination of an inbound DHCP server reply (IPv4/UDP to port 68).
fn dhcp_reply_dst(ip: &[u8]) -> Option<(std::net::Ipv4Addr, usize)> {
    let ihl = usize::from(*ip.first()? & 0x0f) * 4;
    if *ip.get(9)? != 17 {
        return None;
    }
    let udp = ip.get(ihl..)?;
    if u16::from_be_bytes([*udp.get(2)?, *udp.get(3)?]) != 68 {
        return None;
    }
    let d = ip.get(16..20)?;
    Some((std::net::Ipv4Addr::new(d[0], d[1], d[2], d[3]), ip.len()))
}

/// The client hardware address (BOOTP `chaddr`) of a DHCP request: an
/// IPv4/UDP packet to port 67 with an Ethernet (htype 1, hlen 6) address.
fn dhcp_client_mac(ip: &[u8]) -> Option<smoltcp::wire::EthernetAddress> {
    let ihl = usize::from(*ip.first()? & 0x0f) * 4;
    if *ip.get(9)? != 17 {
        return None;
    }
    let udp = ip.get(ihl..)?;
    if u16::from_be_bytes([*udp.get(2)?, *udp.get(3)?]) != 67 {
        return None;
    }
    let bootp = udp.get(8..)?;
    if bootp.get(0..3)? != [1, 1, 6] {
        return None;
    }
    Some(smoltcp::wire::EthernetAddress::from_bytes(bootp.get(28..34)?))
}

impl Device for Router {
    type RxToken<'a> = RxToken<'a>;

    type TxToken<'a> = TxToken<'a>;

    fn receive(
        &mut self,
        _timestamp: smoltcp::time::Instant,
    ) -> Option<(Self::RxToken<'_>, Self::TxToken<'_>)> {
        if self.rx_buffer.is_empty() || self.tx_buffer.is_full() {
            None
        } else {
            Some((
                RxToken {
                    rx_buffer: &mut self.rx_buffer,
                },
                TxToken {
                    tx_buffer: &mut self.tx_buffer,
                },
            ))
        }
    }

    fn transmit(&mut self, _timestamp: smoltcp::time::Instant) -> Option<Self::TxToken<'_>> {
        if self.tx_buffer.is_full() {
            None
        } else {
            Some(TxToken {
                tx_buffer: &mut self.tx_buffer,
            })
        }
    }

    fn capabilities(&self) -> smoltcp::phy::DeviceCapabilities {
        let mut caps = DeviceCapabilities::default();
        caps.medium = Medium::Ip;
        caps.max_transmission_unit = Router::MTU;
        caps.max_burst_size = Some(Smolnetd::SOCKET_BUFFER_SIZE);
        caps
    }
}

pub struct TxToken<'a> {
    tx_buffer: &'a mut PacketBuffer,
}

impl smoltcp::phy::TxToken for TxToken<'_> {
    fn consume<R, F>(self, len: usize, f: F) -> R
    where
        F: FnOnce(&mut [u8]) -> R,
    {
        f(self
            .tx_buffer
            .enqueue(len, ())
            .expect("This was checked before creating the TxToken"))
    }
}

pub struct RxToken<'a> {
    rx_buffer: &'a mut PacketBuffer,
}

impl<'a> smoltcp::phy::RxToken for RxToken<'a> {
    fn consume<R, F>(self, f: F) -> R
    where
        F: FnOnce(&[u8]) -> R,
    {
        let ((), buf) = self
            .rx_buffer
            .dequeue()
            .expect("This was checked before creating the RxToken");

        f(buf)
    }
}
