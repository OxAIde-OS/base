use std::str;

use libredox::flag;
use scheme_utils::FpathWriter;
use smoltcp::iface::SocketHandle;
use smoltcp::socket::udp::{
    PacketBuffer as UdpSocketBuffer, PacketMetadata as UdpPacketMetadata, Socket as UdpSocket,
};
use smoltcp::wire::{IpEndpoint, IpListenEndpoint};
use syscall::{
    self, Error as SyscallError, Result as SyscallResult, EACCES, EADDRINUSE, EINVAL, ENOENT,
    EOPNOTSUPP,
};

use super::socket::{Context, DupResult, SchemeFile, SchemeSocket, SocketFile};
use super::{SchemeWrapper, Smolnetd, SocketSet};
use crate::port_set::PortSet;
use crate::router::Router;
use crate::scheme::parse_endpoint;
use crate::scheme::socket::{InAddr, IpUnspecifiedError};

const SO_SNDBUF: usize = 7;
const SO_RCVBUF: usize = 8;

pub type UdpScheme = SchemeWrapper<UdpSocket<'static>>;

pub struct UdpData {
    local_endpoint: Option<IpListenEndpoint>,
    remote_endpoint: Option<IpEndpoint>,
}

impl UdpData {
    fn auto_bind(
        &mut self,
        socket: &mut UdpSocket,
        port_set: &mut PortSet,
        context: &Context,
        remote_endpoint: IpEndpoint,
    ) -> SyscallResult<()> {
        if self.local_endpoint.is_some() {
            return Ok(());
        }
        // local ip is 0.0.0.0, resolve it
        let route_table = context.route_table.borrow();
        let addr = route_table.lookup_src_addr(&remote_endpoint.addr);
        if addr.is_none() {
            error!("Opening a UDP connection with a probably invalid source IP as no route have been found for destination: {remote_endpoint}");
        }
        let local_endpoint = IpListenEndpoint {
            addr,
            port: port_set.get_port().ok_or(SyscallError::new(EINVAL))?,
        };
        socket
            .bind(local_endpoint)
            .expect("socket is unbound and port is non-zero");
        self.local_endpoint = Some(local_endpoint);
        Ok(())
    }
}

impl<'a> SchemeSocket for UdpSocket<'a> {
    type SchemeDataT = PortSet;
    type DataT = UdpData;
    type SettingT = ();
    type AddrT = libredox::protocol::InAddr;

    const BASE_PATH: &'static str = "/scheme/udp/";

    fn new_scheme_data() -> Self::SchemeDataT {
        PortSet::new(49_152u16, 65_535u16).expect("Wrong UDP port numbers")
    }

    fn can_send(&self) -> bool {
        self.can_send()
    }

    #[expect(
        unreachable_patterns,
        reason = "only proto-ipv4 feature enabled in smoltcp"
    )]
    fn can_recv(&mut self, data: &UdpData) -> bool {
        loop {
            // If buffer is empty, we definitely can't recv
            if !UdpSocket::can_recv(self) {
                return false;
            }

            let Some(remote_endpoint) = data.remote_endpoint else {
                // If we are not connected to a specific remote, any packet is valid
                return true;
            };

            // If we are connected, peek at the packet.
            match self.peek() {
                Ok((_, meta)) => {
                    let source = meta.endpoint;
                    let connected_addr = remote_endpoint.addr;

                    // Allow Broadcast special case (DHCP)
                    let is_broadcast = match connected_addr {
                        smoltcp::wire::IpAddress::Ipv4(ip) => {
                            ip == smoltcp::wire::Ipv4Address::BROADCAST
                        }
                        _ => false,
                    };

                    if !is_broadcast
                        // TODO: this is always true
                        // && remote_endpoint.is_specified()
                        && source.addr != remote_endpoint.addr
                        || source.port != remote_endpoint.port
                    {
                        // Bad packet detected
                        // Remove it from the buffer immediately so poll() doesn't trigger
                        let _ = self.recv();
                        continue; // Loop again to check the next packet
                    }
                    // Packet is valid
                    return true;
                }
                Err(_) => return false,
            }
        }
    }

    fn may_recv(&self) -> bool {
        true
    }

    fn hop_limit(&self) -> u8 {
        self.hop_limit().unwrap_or(64)
    }

    fn set_hop_limit(&mut self, hop_limit: u8) {
        self.set_hop_limit(Some(hop_limit));
    }

    fn get_setting(
        _file: &SocketFile<Self::DataT>,
        _setting: Self::SettingT,
        _buf: &mut [u8],
    ) -> SyscallResult<usize> {
        Ok(0)
    }

    fn set_setting(
        _file: &mut SocketFile<Self::DataT>,
        _setting: Self::SettingT,
        _buf: &[u8],
    ) -> SyscallResult<usize> {
        Ok(0)
    }

    fn bind(
        &mut self,
        file: &mut SocketFile<Self::DataT>,
        port_set: &mut Self::SchemeDataT,
        uid: u32,
        addr: Self::AddrT,
    ) -> SyscallResult<()> {
        let data = &mut file.data;
        let mut in_addr = InAddr::from(addr);
        debug!("UDP bind {in_addr:?}");

        if data.local_endpoint.is_some() {
            warn!("bind on an already bound socket");
            return Err(SyscallError::new(EINVAL));
        }

        if in_addr.port > 0 && in_addr.port < 1024 && uid != 0 {
            return Err(SyscallError::new(EACCES));
        }

        // TODO: claim port with ethernet ip address
        if in_addr.port == 0 {
            in_addr.port = port_set.get_port().ok_or(SyscallError::new(EINVAL))?;
        } else if !port_set.claim_port(in_addr.port) {
            return Err(SyscallError::new(EADDRINUSE));
        }

        let local_endpoint = in_addr.into();
        self.bind(local_endpoint)
            .expect("socket is unbound and port is non-zero");
        data.local_endpoint = Some(local_endpoint);
        Ok(())
    }

    fn connect(
        &mut self,
        file: &mut SocketFile<Self::DataT>,
        port_set: &mut Self::SchemeDataT,
        peer: Self::AddrT,
        context: &Context,
    ) -> SyscallResult<()> {
        debug!("UDP connect");
        let peer = InAddr::from(peer);
        let data = &mut file.data;

        let remote_endpoint: IpEndpoint = peer
            .try_into()
            .map_err(|IpUnspecifiedError| SyscallError::new(EINVAL))?;
        if remote_endpoint.port == 0 {
            warn!("peer port is unspecified {remote_endpoint}");
            return Err(SyscallError::new(EINVAL));
        }

        data.auto_bind(self, port_set, context, remote_endpoint)?;
        data.remote_endpoint = Some(remote_endpoint);
        Ok(())
    }

    fn listen(&mut self, _file: &mut SocketFile<Self::DataT>) -> SyscallResult<()> {
        warn!("listen on a UDP socket");
        Err(SyscallError::new(EOPNOTSUPP))
    }

    fn events(&mut self, handle: &SocketFile<Self::DataT>) -> syscall::EventFlags {
        use syscall::EventFlags;
        let mut events = EventFlags::empty();
        events.set(EventFlags::EVENT_READ, self.can_recv(&handle.data));
        events.set(EventFlags::EVENT_WRITE, self.can_send());
        events
    }

    fn new_socket(
        socket_set: &mut SocketSet,
        _uid: u32,
        path: &str,
        _ident_set: &mut Self::SchemeDataT,
    ) -> SyscallResult<(SocketHandle, Self::DataT)> {
        debug!("UDP open {path}");

        if !path.is_empty() {
            warn!("UDP open with a non-empty path {path}");
            return Err(SyscallError::new(ENOENT));
        }

        let rx_buffer = UdpSocketBuffer::new(
            vec![UdpPacketMetadata::EMPTY; Smolnetd::SOCKET_BUFFER_SIZE],
            vec![0; Router::MTU * Smolnetd::SOCKET_BUFFER_SIZE],
        );
        let tx_buffer = UdpSocketBuffer::new(
            vec![UdpPacketMetadata::EMPTY; Smolnetd::SOCKET_BUFFER_SIZE],
            vec![0; Router::MTU * Smolnetd::SOCKET_BUFFER_SIZE],
        );
        let udp_socket = UdpSocket::new(rx_buffer, tx_buffer);

        let socket_handle = socket_set.add(udp_socket);

        Ok((
            socket_handle,
            UdpData {
                local_endpoint: None,
                remote_endpoint: None,
            },
        ))
    }

    fn close_file(
        &self,
        file: &SchemeFile<Self>,
        port_set: &mut Self::SchemeDataT,
    ) -> SyscallResult<()> {
        if let SchemeFile::Socket(socket_file) = file {
            if let Some(endpoint) = socket_file.data.local_endpoint {
                port_set.release_port(endpoint.port);
            }
        }
        Ok(())
    }

    fn write_buf(
        &mut self,
        file: &mut SocketFile<Self::DataT>,
        buf: &[u8],
    ) -> SyscallResult<usize> {
        let data = &file.data;
        let Some(remote_endpoint) = data.remote_endpoint else {
            return Err(SyscallError::new(syscall::EADDRNOTAVAIL));
        };
        if !file.write_enabled {
            return Err(SyscallError::new(syscall::EPIPE));
        }
        if self.can_send() {
            self.send_slice(buf, remote_endpoint)
                .expect("Can't send slice");
            Ok(buf.len())
        } else if file.flags & syscall::O_NONBLOCK == syscall::O_NONBLOCK {
            Err(SyscallError::new(syscall::EAGAIN))
        } else {
            Err(SyscallError::new(syscall::EWOULDBLOCK)) // internally scheduled to re-read
        }
    }

    fn read_buf(
        &mut self,
        file: &mut SocketFile<Self::DataT>,
        buf: &mut [u8],
    ) -> SyscallResult<usize> {
        if !file.read_enabled {
            Ok(0)
        } else if self.can_recv(&file.data) {
            let (length, _) = self.recv_slice(buf).expect("Can't receive slice");
            Ok(length)
        } else if file.flags & syscall::O_NONBLOCK == syscall::O_NONBLOCK {
            Err(SyscallError::new(syscall::EAGAIN))
        } else {
            Err(SyscallError::new(syscall::EWOULDBLOCK)) // internally scheduled to re-read
        }
    }

    fn dup(
        socket_set: &mut SocketSet,
        file: &mut SchemeFile<Self>,
        path: &str,
        port_set: &mut Self::SchemeDataT,
    ) -> SyscallResult<DupResult<Self>> {
        let socket_handle = file.socket_handle();
        let file: SchemeFile<Self> = match path {
            "accept" => {
                // there's no accept() for UDP
                return Err(SyscallError::new(EOPNOTSUPP));
            }
            // TODO: SocketCall::Disconnect
            "disconnect" => {
                if let SchemeFile::Socket(ref udp_handle) = *file {
                    let data = &udp_handle.data;
                    SchemeFile::Socket(udp_handle.clone_with_data(UdpData {
                        local_endpoint: data.local_endpoint,
                        remote_endpoint: None,
                    }))
                } else {
                    SchemeFile::Socket(SocketFile::new_with_data(
                        socket_handle,
                        UdpData {
                            local_endpoint: None,
                            remote_endpoint: None,
                        },
                    ))
                }
            }
            _ => {
                let SchemeFile::Socket(ref mut udp_handle) = *file else {
                    // settings file
                    return Err(SyscallError::new(EOPNOTSUPP));
                };
                let endpoint = parse_endpoint(path);
                let (Some(addr), port) = (endpoint.addr, endpoint.port) else {
                    return Err(SyscallError::new(EINVAL));
                };
                if port == 0 {
                    return Err(SyscallError::new(EINVAL));
                }
                if udp_handle.data.local_endpoint.is_none() {
                    let local = IpListenEndpoint {
                        addr: None,
                        port: port_set.get_port().ok_or(SyscallError::new(EINVAL))?,
                    };
                    socket_set
                        .get_mut::<UdpSocket>(socket_handle)
                        .bind(local)
                        .expect("socket is unbound and port is non-zero");
                    udp_handle.data.local_endpoint = Some(local);
                }
                SchemeFile::Socket(udp_handle.clone_with_data(UdpData {
                    local_endpoint: udp_handle.data.local_endpoint,
                    remote_endpoint: Some(IpEndpoint { addr, port }),
                }))
            }
        };

        if let SchemeFile::Socket(ref socket_file) = file {
            if let Some(endpoint) = socket_file.data.local_endpoint {
                port_set.acquire_port(endpoint.port);
            }
        }

        Ok(Some((file, None)))
    }

    fn fpath(&self, file: &SocketFile<Self::DataT>, buf: &mut [u8]) -> SyscallResult<usize> {
        FpathWriter::with(buf, "udp", |w| {
            // (* remote *) <IP> "/" (* local *) <IP>
            let unspecified = "0.0.0.0:0";
            match file.data.remote_endpoint {
                Some(endpoint) => write!(w, "{endpoint}").unwrap(),
                None => w.push_str(unspecified),
            }
            w.push_str("/");
            match file.data.local_endpoint {
                Some(endpoint) if endpoint.is_specified() => write!(w, "{endpoint}").unwrap(),
                // [`ListenEndpoint`] displays an unspecified IP address as `*`. relibc requires it
                // to be in the dotted decimal notation.
                Some(endpoint) => write!(w, "0.0.0.0:{}", endpoint.port).unwrap(),
                None => w.push_str(unspecified),
            }
            Ok(())
        })
    }

    fn handle_recvmsg(
        &mut self,
        file: &mut SchemeFile<Self>,
        how: &mut [u8],
        flags: usize,
    ) -> SyscallResult<usize> {
        //there is a separate flags argument for MSG_DONTWAIT which is call specific not socket-wide like socket_file.flags
        let socket_file = match file {
            SchemeFile::Socket(ref mut sock_f) => sock_f,
            _ => return Err(SyscallError::new(syscall::EBADF)),
        };

        if !socket_file.read_enabled {
            Ok(0)
        } else if self.can_recv(&socket_file.data) {
            let usize_length = size_of::<usize>();
            let prepared_name_len = usize::from_le_bytes(
                how[0..usize_length]
                    .try_into()
                    .map_err(|_| SyscallError::new(syscall::EINVAL))?,
            );
            let prepared_whole_iov_size = usize::from_le_bytes(
                how[usize_length..2 * usize_length]
                    .try_into()
                    .map_err(|_| SyscallError::new(syscall::EINVAL))?,
            );
            let prepared_msg_controllen = usize::from_le_bytes(
                how[2 * usize_length..3 * usize_length]
                    .try_into()
                    .map_err(|_| SyscallError::new(syscall::EINVAL))?,
            );
            if 3 * usize_length
                + prepared_name_len
                + prepared_msg_controllen
                + prepared_whole_iov_size
                > how.len()
            {
                //expected returned buffer size is larger than provided -> return invalid
                return Err(SyscallError::new(syscall::EINVAL));
            }

            //the relibc deserialization functions expect NO GAPS between the name and payload slices
            //so the payload must be temporarily stored during recv_slice
            let mut payload_tmp = vec![0u8; prepared_whole_iov_size];
            let (length, address) = self
                .recv_slice(&mut payload_tmp)
                .expect("Can't recieve slice");

            //Address Handling
            let address_formatted = if prepared_name_len > 0 {
                format!(
                    "{}{}:{}",
                    Self::BASE_PATH,
                    address.endpoint.addr,
                    address.endpoint.port
                )
            } else {
                String::from("")
            };
            how[..usize_length].copy_from_slice(&address_formatted.len().to_le_bytes());
            let payload_len_index = address_formatted.len() + usize_length;
            how[usize_length..payload_len_index].copy_from_slice(address_formatted.as_bytes());

            //Payload Handling
            how[payload_len_index..payload_len_index + usize_length]
                .copy_from_slice(&length.to_le_bytes());
            how[payload_len_index + usize_length..payload_len_index + usize_length + length]
                .copy_from_slice(&payload_tmp[..length]);
            Ok(payload_len_index + usize_length + length)
        } else if socket_file.flags & syscall::O_NONBLOCK == syscall::O_NONBLOCK
            || flags & flag::MSG_DONTWAIT as usize != 0
        {
            Err(SyscallError::new(syscall::EAGAIN))
        } else {
            Err(SyscallError::new(syscall::EWOULDBLOCK)) // internally scheduled to re-read
        }
    }

    fn handle_get_peer_name(
        &self,
        file: &SocketFile<Self::DataT>,
        buf: &mut [u8],
    ) -> SyscallResult<usize> {
        let data = &file.data;
        if data.remote_endpoint.is_none() {
            return Err(SyscallError::new(syscall::ENOTCONN));
        }

        self.fpath(file, buf)
    }

    fn handle_shutdown(&mut self, file: &mut SchemeFile<Self>, how: usize) -> SyscallResult<usize> {
        let socket_file = match file {
            SchemeFile::Socket(ref mut file) => file,
            _ => return Err(SyscallError::new(syscall::EBADF)),
        };

        match how {
            0 => socket_file.read_enabled = false,  // SHUT_RD
            1 => socket_file.write_enabled = false, // SHUT_WR
            2 => {
                socket_file.read_enabled = false;
                socket_file.write_enabled = false;
            } // SHUT_RDWR
            _ => return Err(SyscallError::new(syscall::EINVAL)),
        }
        Ok(0)
    }

    fn get_sock_opt(
        &self,
        _file: &SchemeFile<Self>,
        name: usize,
        buf: &mut [u8],
    ) -> SyscallResult<usize> {
        match name {
            SO_RCVBUF => {
                let val = self.payload_recv_capacity() as i32;
                let bytes = val.to_ne_bytes();
                if buf.len() < bytes.len() {
                    return Err(SyscallError::new(syscall::EINVAL));
                }
                buf[..bytes.len()].copy_from_slice(&bytes);
                Ok(bytes.len())
            }
            SO_SNDBUF => {
                let val = self.payload_send_capacity() as i32;
                let bytes = val.to_ne_bytes();
                if buf.len() < bytes.len() {
                    return Err(SyscallError::new(syscall::EINVAL));
                }
                buf[..bytes.len()].copy_from_slice(&bytes);
                Ok(bytes.len())
            }
            _ => Err(SyscallError::new(syscall::ENOPROTOOPT)),
        }
    }

    fn validate_dup(path: &str) -> SyscallResult<()> {
        match path {
            "accept" => Err(SyscallError::new(syscall::EOPNOTSUPP)),
            _ => Ok(()),
        }
    }
}
