use std::str;

use libredox::flag;
use scheme_utils::FpathWriter;
use smoltcp::iface::SocketHandle;
use smoltcp::socket::tcp::{
    Socket as TcpSocket, SocketBuffer as TcpSocketBuffer, State as SmolTcpState,
};
use smoltcp::wire::{IpEndpoint, IpListenEndpoint};
use syscall::{
    self, Error as SyscallError, Result as SyscallResult, EACCES, EADDRINUSE, EINVAL, EISCONN,
    ENETUNREACH, ENOENT, EOPNOTSUPP,
};

use super::socket::{Context, DupResult, SchemeFile, SchemeSocket, SocketFile};
use super::{SchemeWrapper, SocketSet};
use crate::port_set::PortSet;
use crate::scheme::socket::{InAddr, IpUnspecifiedError};

const SO_SNDBUF: usize = 7;
const SO_RCVBUF: usize = 8;

pub type TcpScheme = SchemeWrapper<TcpSocket<'static>>;

enum TcpState {
    None {
        local_endpoint: Option<IpListenEndpoint>,
    },
    Listening {
        local_endpoint: IpListenEndpoint,
    },
    Connected {
        local_endpoint: IpListenEndpoint,
        remote_endpoint: IpEndpoint,
    },
}

pub struct TcpData {
    state: TcpState,
}

impl TcpData {
    fn local_endpoint(&self) -> Option<IpListenEndpoint> {
        match self.state {
            TcpState::None { local_endpoint } => local_endpoint,
            TcpState::Listening { local_endpoint } => Some(local_endpoint),
            TcpState::Connected { local_endpoint, .. } => Some(local_endpoint),
        }
    }

    fn remote_endpoint(&self) -> Option<IpEndpoint> {
        match self.state {
            TcpState::None { .. } | TcpState::Listening { .. } => None,
            TcpState::Connected {
                remote_endpoint, ..
            } => Some(remote_endpoint),
        }
    }
}

impl<'a> SchemeSocket for TcpSocket<'a> {
    type SchemeDataT = PortSet;
    type DataT = TcpData;
    type SettingT = ();
    type AddrT = InAddr;

    const BASE_PATH: &'static str = "/scheme/tcp/";

    fn new_scheme_data() -> Self::SchemeDataT {
        PortSet::new(49_152u16, 65_535u16).expect("Wrong TCP port numbers")
    }

    fn can_send(&self) -> bool {
        self.can_send()
    }

    fn can_recv(&mut self, data: &Self::DataT) -> bool {
        if let Some(endpoint) = *data {
            // A listening handle whose smoltcp socket fell back to Closed (a connection aborted before it
            // was accepted can leave it there) would refuse every new SYN: listen again.
            relisten_if_closed(self, endpoint);
        }
        if data.is_some() {
            // A listening handle: readable once a connection is waiting
            // to be accepted. (Reporting it readable all the time made
            // sshd spin poll/accept/EAGAIN with netstack at full CPU.)
            return self.is_active();
        }
        smoltcp::socket::tcp::Socket::can_recv(self)
    }

    fn close_graceful(&mut self) -> bool {
        match smoltcp::socket::tcp::Socket::state(self) {
            SmolTcpState::Closed | SmolTcpState::TimeWait => false,
            _ => {
                // send our FIN so the peer sees EOF instead of waiting forever
                smoltcp::socket::tcp::Socket::close(self);
                true
            }
        }
    }

    fn is_dead(&self) -> bool {
        matches!(
            smoltcp::socket::tcp::Socket::state(self),
            SmolTcpState::Closed | SmolTcpState::TimeWait
        )
    }

    fn may_recv(&self) -> bool {
        self.may_recv()
    }

    fn at_eof(&self, _data: &Self::DataT) -> bool {
        !self.may_recv() && !handshaking(self)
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
        debug!("TCP bind {addr}");

        let TcpState::None {
            ref mut local_endpoint,
        } = data.state
        else {
            warn!("bind on a connected/listening socket");
            return Err(SyscallError::new(EINVAL));
        };

        if local_endpoint.is_some() {
            warn!("bind on an already bound socket");
            return Err(SyscallError::new(EINVAL));
        }

        let mut addr: IpListenEndpoint = addr.into();

        if addr.port > 0 && addr.port < 1024 && uid != 0 {
            return Err(SyscallError::new(EACCES));
        }

        // TODO: claim port with ethernet ip address
        if addr.port == 0 {
            addr.port = port_set.get_port().ok_or(SyscallError::new(EINVAL))?;
        } else if !port_set.claim_port(addr.port) {
            return Err(SyscallError::new(EADDRINUSE));
        }

        *local_endpoint = Some(addr);
        Ok(())
    }

    fn connect(
        &mut self,
        file: &mut SocketFile<Self::DataT>,
        port_set: &mut Self::SchemeDataT,
        peer: Self::AddrT,
        context: &Context,
    ) -> SyscallResult<()> {
        debug!("TCP connect");
        let peer = InAddr::from(peer);
        let data = &mut file.data;

        let TcpState::None { local_endpoint } = data.state else {
            warn!("connect on an already connected or listening socket");
            return Err(SyscallError::new(EISCONN));
        };

        let remote_endpoint: IpEndpoint = peer
            .try_into()
            .map_err(|IpUnspecifiedError| SyscallError::new(EINVAL))?;
        if remote_endpoint.port == 0 {
            warn!("peer port is unspecified {remote_endpoint}");
            return Err(SyscallError::new(EINVAL));
        }

        let local_endpoint = match local_endpoint {
            Some(endpoint) if endpoint.is_specified() => endpoint,
            Some(endpoint) => {
                // local ip is 0.0.0.0, resolve it
                let route_table = context.route_table.borrow();
                let addr = route_table.lookup_src_addr(&remote_endpoint.addr);
                if addr.is_none() {
                    warn!("no route has been found for destination: {remote_endpoint}");
                    return Err(SyscallError::new(ENETUNREACH));
                }
                IpListenEndpoint {
                    addr,
                    port: endpoint.port,
                }
            }
            None => {
                // local ip is 0.0.0.0, resolve it
                let route_table = context.route_table.borrow();
                let addr = route_table.lookup_src_addr(&remote_endpoint.addr);
                if addr.is_none() {
                    warn!("no route has been found for destination: {remote_endpoint}");
                    return Err(SyscallError::new(ENETUNREACH));
                }
                IpListenEndpoint {
                    addr,
                    port: port_set.get_port().ok_or(SyscallError::new(EINVAL))?,
                }
            }
        };

        let mut iface = context.iface.borrow_mut();

        self.connect(iface.context(), remote_endpoint, local_endpoint)
            .expect("address and socket state should have been checked above");

        data.state = TcpState::Connected {
            local_endpoint,
            remote_endpoint,
        };
        Ok(())
    }

    fn listen(&mut self, file: &mut SocketFile<Self::DataT>) -> SyscallResult<()> {
        debug!("TCP listen");
        let data = &mut file.data;

        let TcpState::None { local_endpoint } = data.state else {
            warn!("listen on an already listening or connected socket");
            return Err(SyscallError::new(EOPNOTSUPP));
        };

        let Some(local_endpoint) = local_endpoint else {
            warn!("listen was called without bind");
            return Err(SyscallError::new(EINVAL));
        };

        self.listen(local_endpoint)
            .expect("address and socket state should have been checked above");
        data.state = TcpState::Listening { local_endpoint };
        Ok(())
    }

    fn events(&mut self, handle: &SocketFile<Self::DataT>) -> syscall::EventFlags {
        use syscall::EventFlags;
        let data = &handle.data;
        let mut events = EventFlags::empty();
        match data.state {
            TcpState::Connected { .. } => {
                events.set(
                    EventFlags::EVENT_READ,
                    self.can_recv(data) /* non-empty RX buffer and RX half of the full-duplex connection is open */
                        || (!self.may_recv() && !handshaking(self)), /* FIN is passed to the application as an EOF from read */
                );
                events.set(
                    EventFlags::EVENT_WRITE,
                    self.can_send(), /* non-full TX buffer and TX half of the full-duplex connection is open */
                );
            }
            TcpState::Listening { local_endpoint } => {
                // A listening handle whose smoltcp socket fell back to Closed (a connection aborted before it
                // was accepted can leave it there) would refuse every new SYN: listen again.
                relisten_if_closed(self, local_endpoint);
                events.set(
                    EventFlags::EVENT_READ,
                    self.is_active(), /* ESTABLISHED */
                );
            }
            TcpState::None { .. } => {}
        }
        events
    }

    fn new_socket(
        socket_set: &mut SocketSet,
        _uid: u32,
        path: &str,
        _ident_set: &mut Self::SchemeDataT,
    ) -> SyscallResult<(SocketHandle, Self::DataT)> {
        debug!("TCP open {path}");

        if !path.is_empty() {
            warn!("TCP open with a non-empty path {path}");
            return Err(SyscallError::new(ENOENT));
        }

        let rx_packets = vec![0; tcp_buf_size()];
        let tx_packets = vec![0; tcp_buf_size()];
        let rx_buffer = TcpSocketBuffer::new(rx_packets);
        let tx_buffer = TcpSocketBuffer::new(tx_packets);
        let socket = TcpSocket::new(rx_buffer, tx_buffer);

        let socket_handle = socket_set.add(socket);

        Ok((
            socket_handle,
            TcpData {
                state: TcpState::None {
                    local_endpoint: None,
                },
            },
        ))
    }

    fn close_file(
        &self,
        file: &SchemeFile<Self>,
        port_set: &mut Self::SchemeDataT,
    ) -> SyscallResult<()> {
        if let SchemeFile::Socket(SocketFile { data, .. }) = file {
            if let Some(endpoint) = data.local_endpoint() {
                // Socket was bound to some port
                port_set.release_port(endpoint.port);
            }
        }
        Ok(())
    }

    fn close_graceful(&mut self) -> bool {
        // FIN after any queued data; the socket stays until the handshake (and TIME-WAIT) is over.
        self.close();
        !matches!(self.state(), TcpState::Closed | TcpState::Listen | TcpState::SynSent)
    }

    fn is_closed(&self) -> bool {
        self.state() == TcpState::Closed
    }

    fn write_buf(
        &mut self,
        file: &mut SocketFile<Self::DataT>,
        buf: &[u8],
    ) -> SyscallResult<usize> {
        if !file.write_enabled {
            Err(SyscallError::new(syscall::EPIPE))
        } else if !self.is_active() {
            Err(SyscallError::new(syscall::ENOTCONN))
        } else if self.can_send() {
            Ok(self.send_slice(buf).expect("Can't send slice"))
        } else if file.flags & syscall::O_NONBLOCK == syscall::O_NONBLOCK {
            Err(SyscallError::new(syscall::EAGAIN))
        } else {
            Err(SyscallError::new(syscall::EWOULDBLOCK)) // internally scheduled to re-write
        }
    }

    fn read_buf(
        &mut self,
        file: &mut SocketFile<Self::DataT>,
        buf: &mut [u8],
    ) -> SyscallResult<usize> {
        if !file.read_enabled {
            Ok(0)
        } else if !self.is_active() {
            Err(SyscallError::new(syscall::ENOTCONN))
        } else if self.can_recv(&file.data) {
            let length = self.recv_slice(buf).expect("Can't receive slice");
            Ok(length)
        } else if !self.may_recv() && !handshaking(self) {
            Ok(0)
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

        let (is_active, remote_endpoint, conn_local) = {
            let socket = socket_set.get::<TcpSocket>(socket_handle);
            (
                socket.is_active(),
                socket.remote_endpoint(),
                socket.local_endpoint(),
            )
        };

        match path {
            "accept" => {
                if let SchemeFile::Socket(ref tcp_handle) = *file {
                    let data = &tcp_handle.data;
                    let TcpState::Listening { local_endpoint } = data.state else {
                        warn!("accept called on an active socket");
                        return Err(SyscallError::new(EINVAL));
                    };

                    {
                        let mut socket = socket_set.get_mut::<TcpSocket>(socket_handle);
                        relisten_if_closed(&mut *socket, local_endpoint);
                    }
                    if !is_active {
                        // Socket listening but no connection received
                        if tcp_handle.flags & syscall::O_NONBLOCK == syscall::O_NONBLOCK {
                            return Err(SyscallError::new(syscall::EAGAIN));
                        } else {
                            return Ok(None);
                        }
                    }

                    // TODO: Need to have an "incomplete connection queue" and a "completed
                    // connection queue". The incomplete connection queue would have an entry for
                    // each client in the SYN_RCVD state and the completed connection queue would
                    // have an entry for each client in the ESTABLISHED state. Then accept would pop
                    // from the front of "completed connection queue" and the `backlog` argument
                    // supplied to the listen function will be used to determine an appropriate size
                    // for these queues. Would possibly require modifications to smoltcp.

                    trace!("TCP creating new listening socket");

                    let connected_handle =
                        SchemeFile::Socket(tcp_handle.clone_with_data(TcpData {
                            state: TcpState::Connected {
                                local_endpoint:
                                    conn_local.expect("connection should be established").into(),
                                remote_endpoint:
                                    remote_endpoint.expect("connection should be established"),
                            },
                        }));

                    // Creating a socket to continue listening.
                    let rx_packets = vec![0; 0xffff];
                    let tx_packets = vec![0; 0xffff];
                    let rx_buffer = TcpSocketBuffer::new(rx_packets);
                    let tx_buffer = TcpSocketBuffer::new(tx_packets);
                    let listening_socket = TcpSocket::new(rx_buffer, tx_buffer);
                    let listening_socket_handle = socket_set.add(listening_socket);
                    {
                        let tcp_socket = socket_set.get_mut::<TcpSocket>(listening_socket_handle);
                        tcp_socket
                            .listen(local_endpoint)
                            .expect("address and socket state should have been checked by listen");
                    }
                    // We got a new connection to the socket so acquire the port.
                    port_set.acquire_port(local_endpoint.port);

                    return Ok(Some((
                        connected_handle,
                        Some((
                            listening_socket_handle,
                            TcpData {
                                state: TcpState::Listening { local_endpoint },
                            },
                        )),
                    )));
                } else {
                    return Err(SyscallError::new(syscall::EBADF));
                }
            }
            _ => {
                warn!("TCP dup unknown {path}");
                return Err(SyscallError::new(EINVAL));
            }
        };
    }

    fn fpath(&self, file: &SocketFile<Self::DataT>, buf: &mut [u8]) -> SyscallResult<usize> {
        FpathWriter::with(buf, "tcp", |w| {
            // (* remote *) <IP> "/" (* local *) <IP>
            let unspecified = "0.0.0.0:0";
            match file.data.remote_endpoint() {
                Some(endpoint) => write!(w, "{endpoint}").unwrap(),
                None => w.push_str(unspecified),
            }
            w.push_str("/");
            match file.data.local_endpoint() {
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
            let address = match self.remote_endpoint() {
                Some(endpoint) => format!("{}{}:{}", Self::BASE_PATH, endpoint.addr, endpoint.port),
                None => format!("{}0.0.0.0:0", Self::BASE_PATH),
            };

            how[..usize_length].copy_from_slice(&address.len().to_le_bytes());
            how[usize_length..address.len() + usize_length].copy_from_slice(address.as_bytes());
            let payload_length = self
                .recv_slice(
                    &mut how[address.len() + 2 * usize_length
                        ..address.len() + 2 * usize_length + prepared_whole_iov_size],
                )
                .unwrap();
            how[address.len() + usize_length..address.len() + 2 * usize_length]
                .copy_from_slice(&payload_length.to_le_bytes());

            Ok(address.len() + 2 * usize_length + prepared_whole_iov_size)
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
        self.fpath(file, buf)
    }

    fn handle_shutdown(&mut self, file: &mut SchemeFile<Self>, how: usize) -> SyscallResult<usize> {
        let socket_file = match file {
            SchemeFile::Socket(ref mut file) => file,
            _ => return Err(SyscallError::new(syscall::EBADF)),
        };

        match how {
            0 => socket_file.read_enabled = false, // SHUT_RD
            1 => {
                socket_file.write_enabled = false;
                self.close();
            } // SHUT_WR
            2 => {
                socket_file.read_enabled = false;
                socket_file.write_enabled = false;
                self.close();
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
                let val = self.recv_capacity() as i32;
                let bytes = val.to_ne_bytes();

                if buf.len() < bytes.len() {
                    return Err(SyscallError::new(syscall::EINVAL));
                }

                buf[0..bytes.len()].copy_from_slice(&bytes);
                Ok(bytes.len())
            }
            SO_SNDBUF => {
                let val = self.send_capacity() as i32;
                let bytes = val.to_ne_bytes();

                if buf.len() < bytes.len() {
                    return Err(SyscallError::new(syscall::EINVAL));
                }

                buf[0..bytes.len()].copy_from_slice(&bytes);
                Ok(bytes.len())
            }
            _ => Err(SyscallError::new(syscall::ENOPROTOOPT)),
        }
    }
}

/// A connection that is still in the three-way handshake (SYN-RECEIVED/SYN-SENT) has `may_recv() == false`
/// but is not at EOF: a read must wait for ESTABLISHED. accept() already hands out a SYN-RECEIVED socket
/// (`is_active()`), and a read that follows at once (fast CPU/NIC) used to see `!may_recv()` and return 0.
fn handshaking(socket: &TcpSocket) -> bool {
    matches!(
        socket.state(),
        SmolTcpState::SynReceived | SmolTcpState::SynSent
    )
}

/// Put a listener's socket back into LISTEN if it was closed under it (aborted connection).
fn relisten_if_closed(socket: &mut TcpSocket<'_>, endpoint: IpListenEndpoint) {
    if socket.state() == SmolTcpState::Closed {
        log::warn!("tcp: listener on {} was closed, listening again", endpoint);
        let _ = socket.listen(endpoint);
    }
}
