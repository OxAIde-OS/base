use std::cell::RefCell;
use std::collections::btree_map::Entry;
use std::collections::BTreeMap;
use std::io::{Read, Write};
use std::marker::PhantomData;
use std::ops::{Deref, DerefMut};
use std::rc::Rc;
use std::str;

use libredox::flag::CLOCK_MONOTONIC;
use libredox::protocol::SocketCall;
use redox_scheme::scheme::{register_scheme_inner, Op, SchemeSync};
use redox_scheme::{CallerCtx, OpenResult, Socket};
use scheme_utils::HandleMap;
use smoltcp::socket::AnySocket;
use smoltcp::wire::{IpAddress, Ipv4Address};
use syscall::data::TimeSpec;
use syscall::schemev2::NewFdFlags;
use syscall::{
    Error as SyscallError, EventFlags as SyscallEventFlags, Result as SyscallResult, EINVAL,
    EOPNOTSUPP,
};

use super::{Interface, SocketSet};
use crate::router::route_table::RouteTable;
use crate::scheme::smoltcp::iface::SocketHandle;
use crate::scheme::Router;
use crate::Smolnetd;

const SO_RCVBUF: usize = 8;
const SO_SNDBUF: usize = 7;

pub trait SockAddr: Sized {
    fn try_from_raw(bytes: &[u8]) -> Option<Self>;
}

#[derive(Debug, Copy, Clone)]
pub struct InAddr {
    addr: IpAddress,
    port: u16,
}

impl SockAddr for InAddr {
    fn try_from_raw(bytes: &[u8]) -> Option<Self> {
        if bytes.len() != size_of::<libc::sockaddr_in>() {
            return None;
        }

        let sa = unsafe { bytes.as_ptr().cast::<libc::sockaddr_in>().read_unaligned() };
        if sa.sin_family != libc::AF_INET as libc::sa_family_t {
            warn!("expected AF_INET found sin_family={}", sa.sin_family);
            return None;
        }

        Some(Self {
            addr: IpAddress::Ipv4(Ipv4Address::from_octets(sa.sin_addr.s_addr.to_ne_bytes())),
            port: u16::from_be(sa.sin_port),
        })
    }
}

impl std::fmt::Display for InAddr {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}:{}", self.addr, self.port)
    }
}

impl From<InAddr> for smoltcp::wire::IpListenEndpoint {
    fn from(value: InAddr) -> Self {
        Self {
            addr: if value.addr.is_unspecified() {
                None
            } else {
                Some(value.addr)
            },
            port: value.port,
        }
    }
}

#[derive(Debug)]
pub struct IpUnspecifiedError;

impl TryFrom<InAddr> for smoltcp::wire::IpEndpoint {
    type Error = IpUnspecifiedError;

    fn try_from(value: InAddr) -> Result<Self, Self::Error> {
        if value.addr.is_unspecified() {
            return Err(IpUnspecifiedError);
        }

        Ok(Self {
            addr: value.addr,
            port: value.port,
        })
    }
}

pub struct Context {
    pub iface: Interface,
    pub route_table: Rc<RefCell<RouteTable>>,
}

pub struct NullFile {
    pub flags: usize,
    pub uid: u32,
    pub gid: u32,
    pub read_enabled: bool,
    pub write_enabled: bool,
}

pub struct SocketFile<DataT> {
    // TODO: bitflags
    pub flags: usize,
    pub data: DataT,

    events: usize,
    socket_handle: SocketHandle,
    read_notified: bool,
    write_notified: bool,
    read_timeout: Option<TimeSpec>,
    write_timeout: Option<TimeSpec>,
    pub read_enabled: bool,
    pub write_enabled: bool,
}

impl<DataT> SocketFile<DataT> {
    pub fn clone_with_data(&self, data: DataT) -> SocketFile<DataT> {
        SocketFile {
            flags: self.flags,
            events: self.events,
            read_notified: false, // we still want to notify about this new socket
            write_notified: false,
            read_timeout: self.read_timeout,
            write_timeout: self.write_timeout,
            socket_handle: self.socket_handle,
            read_enabled: self.read_enabled,
            write_enabled: self.write_enabled,
            data,
        }
    }

    pub fn new_with_data(socket_handle: SocketHandle, data: DataT) -> SocketFile<DataT> {
        SocketFile {
            flags: 0,
            events: 0,
            read_notified: false,
            write_notified: false,
            read_timeout: None,
            write_timeout: None,
            read_enabled: true,
            write_enabled: true,
            socket_handle,
            data,
        }
    }
}

#[derive(Copy, Clone)]
enum Setting<SettingT: Copy> {
    HopLimit,
    ReadTimeout,
    WriteTimeout,
    #[allow(dead_code)]
    Other(SettingT),
}

pub struct SettingFile<SettingT: Copy> {
    fd: usize,
    socket_handle: SocketHandle,
    setting: Setting<SettingT>,
}

pub enum SchemeFile<SocketT>
where
    SocketT: SchemeSocket,
{
    Setting(SettingFile<SocketT::SettingT>),
    Socket(SocketFile<SocketT::DataT>),
}

impl<SocketT> SchemeFile<SocketT>
where
    SocketT: SchemeSocket,
{
    pub fn socket_handle(&self) -> SocketHandle {
        match *self {
            SchemeFile::Socket(SocketFile { socket_handle, .. })
            | SchemeFile::Setting(SettingFile { socket_handle, .. }) => socket_handle,
        }
    }

    pub fn events(&mut self, socket_set: &mut SocketSet) -> usize
    where
        SocketT: AnySocket<'static>,
    {
        use syscall::EventFlags;
        let mut revents = EventFlags::empty();
        if let SchemeFile::Socket(socket_file) = self {
            let socket = socket_set.get_mut::<SocketT>(socket_file.socket_handle);
            let events = EventFlags::from_bits_truncate(socket_file.events)
                .intersection(socket.events(&socket_file));

            if events.contains(EventFlags::EVENT_READ) {
                if !socket_file.read_notified {
                    socket_file.read_notified = true;
                    revents.insert(EventFlags::EVENT_READ);
                }
            } else {
                socket_file.read_notified = false;
            }

            if events.contains(EventFlags::EVENT_WRITE) {
                if !socket_file.write_notified {
                    socket_file.write_notified = true;
                    revents.insert(EventFlags::EVENT_WRITE);
                }
            } else {
                socket_file.write_notified = false;
            }
        }
        // TODO:
        revents.bits()
    }
}

// TODO: cleanup
pub type DupResult<T> = Option<(
    SchemeFile<T>,                                      /* new handle */
    Option<(SocketHandle, <T as SchemeSocket>::DataT)>, /* update with */
)>;

pub trait SchemeSocket
where
    Self: ::std::marker::Sized,
{
    type SchemeDataT;
    type DataT; // per-socket data
    type SettingT: Copy;
    type AddrT: SockAddr;

    const BASE_PATH: &'static str;

    fn new_scheme_data() -> Self::SchemeDataT;
    fn bind(
        &mut self,
        file: &mut SocketFile<Self::DataT>,
        data: &mut Self::SchemeDataT,
        uid: u32,
        addr: Self::AddrT,
    ) -> SyscallResult<()>;
    fn connect(
        &mut self,
        file: &mut SocketFile<Self::DataT>,
        data: &mut Self::SchemeDataT,
        peer: Self::AddrT,
        context: &Context,
    ) -> SyscallResult<()>;
    fn listen(&mut self, file: &mut SocketFile<Self::DataT>) -> SyscallResult<()>;
    fn events(&mut self, handle: &SocketFile<Self::DataT>) -> syscall::EventFlags;

    fn can_send(&self) -> bool;
    fn can_recv(&mut self, data: &Self::DataT) -> bool;
    fn may_recv(&self) -> bool;

    /// Whether the handle should be reported readable because nothing
    /// more can arrive (end of stream). Listening sockets never are: for
    /// them readable means a connection to accept (`can_recv`).
    /// Called when the last reference to the socket is closed. Return true if the socket
    /// must stay in the set (lingering) until `is_dead`, e.g. a TCP socket that has to
    /// transmit its FIN: removing it at once drops it silently and the peer never sees
    /// EOF (an aborted pre-auth ssh connection then leaves sshd-auth waiting forever, #18).
    fn close_graceful(&mut self) -> bool {
        false
    }

    /// A lingering socket can be removed once this is true.
    fn is_dead(&self) -> bool {
        true
    }

    fn at_eof(&self, _data: &Self::DataT) -> bool {
        !self.may_recv()
    }

    fn hop_limit(&self) -> u8;
    fn set_hop_limit(&mut self, hop_limit: u8);

    fn get_setting(
        file: &SocketFile<Self::DataT>,
        setting: Self::SettingT,
        buf: &mut [u8],
    ) -> SyscallResult<usize>;
    fn set_setting(
        file: &mut SocketFile<Self::DataT>,
        setting: Self::SettingT,
        buf: &[u8],
    ) -> SyscallResult<usize>;

    fn new_socket(
        socket_set: &mut SocketSet,
        uid: u32,
        path: &str,
        ident_set: &mut Self::SchemeDataT,
    ) -> SyscallResult<(SocketHandle, Self::DataT)>;

    fn close_file(
        &self,
        file: &SchemeFile<Self>,
        data: &mut Self::SchemeDataT,
    ) -> SyscallResult<()>;

    /// Last file closed: start a graceful close. Returns true if the socket must stay in the set
    /// (e.g. a TCP FIN still to be sent/acknowledged) until `is_closed` says it is done.
    fn close_graceful(&mut self) -> bool {
        false
    }

    /// For a socket kept after `close_graceful`: true once it can be removed.
    fn is_closed(&self) -> bool {
        true
    }

    fn write_buf(&mut self, file: &mut SocketFile<Self::DataT>, buf: &[u8])
        -> SyscallResult<usize>;

    fn read_buf(
        &mut self,
        file: &mut SocketFile<Self::DataT>,
        buf: &mut [u8],
    ) -> SyscallResult<usize>;

    fn fpath(&self, file: &SocketFile<Self::DataT>, buf: &mut [u8]) -> SyscallResult<usize>;

    fn dup(
        sockets: &mut SocketSet,
        file: &mut SchemeFile<Self>,
        path: &str,
        data: &mut Self::SchemeDataT,
    ) -> SyscallResult<DupResult<Self>>;

    // TODO: should return SyscallResult<Self::AddrT>
    fn handle_get_peer_name(
        &self,
        file: &SocketFile<Self::DataT>,
        buf: &mut [u8],
    ) -> SyscallResult<usize>;

    fn handle_shutdown(&mut self, file: &mut SchemeFile<Self>, how: usize) -> SyscallResult<usize>;

    fn handle_recvmsg(
        &mut self,
        file: &mut SchemeFile<Self>,
        payload: &mut [u8],
        flags: usize,
    ) -> SyscallResult<usize>;

    fn get_sock_opt(
        &self,
        _file: &SchemeFile<Self>,
        _name: usize,
        _buf: &mut [u8],
    ) -> SyscallResult<usize> {
        // Return Err for default implementation
        Err(SyscallError::new(syscall::ENOPROTOOPT))
    }

    #[expect(
        unused_variables,
        reason = "Only UDP needs to verify the path before duplicating in case of accept on a null socket"
    )]
    fn validate_dup(path: &str) -> SyscallResult<()> {
        Ok(())
    }
}

pub enum Handle<SocketT>
where
    SocketT: SchemeSocket,
{
    SchemeRoot,
    Null(NullFile),
    File(SchemeFile<SocketT>),
}

pub struct SocketScheme<SocketT>
where
    SocketT: SchemeSocket + AnySocket<'static>,
{
    pub handles: HandleMap<Handle<SocketT>>,
    ref_counts: BTreeMap<SocketHandle, usize>,
    /// Sockets whose last file was closed but that still have a close handshake to finish.
    lingering: Vec<SocketHandle>,
    context: Context,
    pub socket_set: Rc<RefCell<SocketSet>>,
    pub scheme_file: Socket,
    scheme_data: SocketT::SchemeDataT,
    /// Closed handles whose socket still has to finish its close handshake.
    lingering: Vec<(SocketHandle, std::time::Instant)>,
    _phantom_socket: PhantomData<SocketT>,
}

impl<SocketT> SocketScheme<SocketT>
where
    SocketT: SchemeSocket + AnySocket<'static>,
{
    /// Remove sockets whose close handshake has finished (old-tracker#22).
    pub fn reap_lingering(&mut self) {
        if self.lingering.is_empty() {
            return;
        }
        let mut socket_set = self.socket_set.borrow_mut();
        self.lingering.retain(|&h| {
            if socket_set.get::<SocketT>(h).is_closed() {
                socket_set.remove(h);
                false
            } else {
                true
            }
        });
    }

    pub fn new(
        name: &str,
        iface: Interface,
        route_table: Rc<RefCell<RouteTable>>,
        socket_set: Rc<RefCell<SocketSet>>,
        scheme_file: Socket,
    ) -> SyscallResult<SocketScheme<SocketT>> {
        let mut scheme = SocketScheme {
            handles: HandleMap::new(),
            ref_counts: BTreeMap::new(),
            lingering: Vec::new(),
            socket_set,
            scheme_data: SocketT::new_scheme_data(),
            lingering: Vec::new(),
            scheme_file,
            _phantom_socket: PhantomData,
            context: Context { iface, route_table },
        };
        let cap_id = scheme.scheme_root()?;
        register_scheme_inner(&scheme.scheme_file, name, cap_id)?;
        Ok(scheme)
    }

    /// Remove closed sockets that finished their close handshake (or took over 30 s).
    pub fn reap_lingering(&mut self) {
        if self.lingering.is_empty() {
            return;
        }
        let mut socket_set = self.socket_set.borrow_mut();
        self.lingering.retain(|&(handle, since)| {
            let socket = socket_set.get_mut::<SocketT>(handle);
            if socket.is_dead() || since.elapsed() > std::time::Duration::from_secs(30) {
                socket_set.remove(handle);
                false
            } else {
                true
            }
        });
    }

    pub fn handle_block(&mut self, op: &Op) -> SyscallResult<Option<TimeSpec>> {
        let fd = op.file_id().expect("op is not fd based request");
        let (read_timeout, write_timeout) = {
            let handle = self.handles.get(fd)?;

            if let Handle::File(SchemeFile::Socket(ref scheme_file)) = *handle {
                Ok((scheme_file.read_timeout, scheme_file.write_timeout))
            } else {
                Err(SyscallError::new(syscall::EBADF))
            }
        }?;

        let mut timeout = match op {
            Op::Read(_) => read_timeout,
            Op::Write(_) => write_timeout,
            _ => None,
        };

        if let Some(ref mut timeout) = timeout {
            let cur_time = libredox::call::clock_gettime(CLOCK_MONOTONIC)?;
            *timeout = add_time(
                timeout,
                &TimeSpec {
                    tv_sec: cur_time.tv_sec,
                    tv_nsec: cur_time.tv_nsec as i32,
                },
            )
        }

        Ok(timeout)
    }

    fn get_setting(
        &mut self,
        fd: usize,
        setting: Setting<SocketT::SettingT>,
        buf: &mut [u8],
    ) -> SyscallResult<usize> {
        let file = self.handles.get_mut(fd)?;

        let file = match *file {
            Handle::File(SchemeFile::Socket(ref mut file)) => file,
            _ => return Err(SyscallError::new(syscall::EBADF)),
        };

        match setting {
            Setting::Other(setting) => SocketT::get_setting(file, setting, buf),
            Setting::HopLimit => {
                if let Some(hop_limit) = buf.get_mut(0) {
                    let socket_set = self.socket_set.borrow();
                    let socket = socket_set.get::<SocketT>(file.socket_handle);
                    *hop_limit = socket.hop_limit();
                    Ok(1)
                } else {
                    Err(SyscallError::new(syscall::EIO))
                }
            }
            Setting::ReadTimeout | Setting::WriteTimeout => {
                let timespec = match (setting, file.read_timeout, file.write_timeout) {
                    (Setting::ReadTimeout, Some(read_timeout), _) => read_timeout,
                    (Setting::WriteTimeout, _, Some(write_timeout)) => write_timeout,
                    _ => {
                        return Ok(0);
                    }
                };

                if buf.len() < size_of::<TimeSpec>() {
                    Ok(0)
                } else {
                    let count = timespec.deref().read(buf).map_err(|err| {
                        SyscallError::new(err.raw_os_error().unwrap_or(syscall::EIO))
                    })?;
                    Ok(count)
                }
            }
        }
    }

    fn update_setting(
        &mut self,
        fd: usize,
        setting: Setting<SocketT::SettingT>,
        buf: &[u8],
    ) -> SyscallResult<usize> {
        let file = self.handles.get_mut(fd)?;
        let file = match *file {
            Handle::File(SchemeFile::Socket(ref mut file)) => file,
            _ => return Err(SyscallError::new(syscall::EBADF)),
        };
        match setting {
            Setting::ReadTimeout | Setting::WriteTimeout => {
                let (timeout, count) = {
                    if buf.len() < size_of::<TimeSpec>() {
                        (None, 0)
                    } else {
                        let mut timespec = TimeSpec::default();
                        let count = timespec.deref_mut().write(buf).map_err(|err| {
                            SyscallError::new(err.raw_os_error().unwrap_or(syscall::EIO))
                        })?;
                        if timespec.tv_nsec == 0 && timespec.tv_sec == 0 {
                            (None, 0) // disable timeout
                        } else {
                            (Some(timespec), count)
                        }
                    }
                };
                match setting {
                    Setting::ReadTimeout => {
                        file.read_timeout = timeout;
                    }
                    Setting::WriteTimeout => {
                        file.write_timeout = timeout;
                    }
                    _ => {}
                };
                Ok(count)
            }
            Setting::HopLimit => {
                if let Some(hop_limit) = buf.first() {
                    let mut socket_set = self.socket_set.borrow_mut();
                    let socket = socket_set.get_mut::<SocketT>(file.socket_handle);
                    socket.set_hop_limit(*hop_limit);
                    Ok(1)
                } else {
                    Err(SyscallError::new(syscall::EIO))
                }
            }
            Setting::Other(setting) => SocketT::set_setting(file, setting, buf),
        }
    }

    fn call_inner(
        &mut self,
        fd: usize,
        payload: &mut [u8],
        metadata: &[u64],
        ctx: &CallerCtx,
    ) -> SyscallResult<usize> {
        // metadata to Vec<u8>
        let Some(verb) =
            SocketCall::try_from_raw(*metadata.get(0).ok_or(SyscallError::new(EINVAL))? as usize)
        else {
            warn!("Invalid verb in metadata: {:?}", metadata);
            return Err(SyscallError::new(EINVAL));
        };
        let handle = self.handles.get_mut(fd)?;
        match verb {
            SocketCall::SetSockOpt => {
                // currently not used
                // self.handle_setsockopt(id, metadata[1] as i32, &payload)
                // TODO: SO_REUSEADDR from null socket
                Ok(0)
            }
            SocketCall::Bind => {
                let Handle::File(SchemeFile::Socket(ref mut socket_file)) = handle else {
                    return Err(SyscallError::new(EOPNOTSUPP));
                };

                let addr =
                    SocketT::AddrT::try_from_raw(payload).ok_or(SyscallError::new(EINVAL))?;

                let mut socket_set = self.socket_set.borrow_mut();
                let socket = socket_set.get_mut::<SocketT>(socket_file.socket_handle);
                SocketT::bind(socket, socket_file, &mut self.scheme_data, ctx.uid, addr)?;
                Ok(0)
            }
            SocketCall::Connect => {
                let Handle::File(SchemeFile::Socket(ref mut socket_file)) = handle else {
                    return Err(SyscallError::new(EOPNOTSUPP));
                };

                let peer =
                    SocketT::AddrT::try_from_raw(payload).ok_or(SyscallError::new(EINVAL))?;

                let mut socket_set = self.socket_set.borrow_mut();
                let socket = socket_set.get_mut::<SocketT>(socket_file.socket_handle);
                SocketT::connect(
                    socket,
                    socket_file,
                    &mut self.scheme_data,
                    peer,
                    &self.context,
                )?;

                Ok(0)
            }
            SocketCall::Listen => {
                let Handle::File(SchemeFile::Socket(ref mut socket_file)) = handle else {
                    return Err(SyscallError::new(EOPNOTSUPP));
                };

                let backlog = metadata.get(1).ok_or(SyscallError::new(EINVAL))?;
                warn!("listen backlog is unused: {backlog}");

                let mut socket_set = self.socket_set.borrow_mut();
                let socket = socket_set.get_mut::<SocketT>(socket_file.socket_handle);
                SocketT::listen(socket, socket_file)?;

                Ok(0)
            }
            SocketCall::GetSockOpt => {
                match handle {
                    Handle::File(ref mut file) => {
                        let mut socket_set = self.socket_set.borrow_mut();
                        let socket = socket_set.get_mut::<SocketT>(file.socket_handle());
                        SocketT::get_sock_opt(socket, file, metadata[1] as usize, payload)
                    }
                    Handle::Null(_) => {
                        // TODO
                        // The socket exists but hasn't been bound/connected yet.
                        // We return default values for buffer sizes to satisfy apps like iperf3.
                        // Figure out maybe a better way?
                        let name = *metadata.get(1).ok_or(SyscallError::new(EINVAL))? as usize;
                        if name == SO_RCVBUF || name == SO_SNDBUF {
                            let val: i32 = (Router::MTU * Smolnetd::SOCKET_BUFFER_SIZE) as i32;
                            let bytes = val.to_ne_bytes();

                            if payload.len() < bytes.len() {
                                return Err(SyscallError::new(syscall::EINVAL));
                            }
                            payload[..bytes.len()].copy_from_slice(&bytes);
                            Ok(bytes.len())
                        } else {
                            Err(SyscallError::new(syscall::EINVAL))
                        }
                    }
                    Handle::SchemeRoot => Err(SyscallError::new(syscall::EBADF)),
                }
            }
            // SocketCall::SendMsg => self.handle_sendmsg(id, payload, ctx),
            // SocketCall::Unbind => self.handle_unbind(id),
            // SocketCall::GetToken => self.handle_get_token(id, payload),
            SocketCall::GetPeerName => {
                let Handle::File(SchemeFile::Socket(ref mut socket_file)) = handle else {
                    return Err(SyscallError::new(EOPNOTSUPP));
                };
                let mut socket_set = self.socket_set.borrow_mut();
                let socket = socket_set.get_mut::<SocketT>(socket_file.socket_handle);

                SocketT::handle_get_peer_name(socket, socket_file, payload)
            }
            SocketCall::RecvMsg => {
                let flags = *metadata.get(1).ok_or(SyscallError::new(EINVAL))? as usize;

                match handle {
                    Handle::File(ref mut file) => {
                        let mut socket_set = self.socket_set.borrow_mut();
                        let socket = socket_set.get_mut::<SocketT>(file.socket_handle());

                        SocketT::handle_recvmsg(socket, file, payload, flags)
                    }
                    Handle::Null(_) => Err(SyscallError::new(syscall::EINVAL)),
                    Handle::SchemeRoot => Err(SyscallError::new(syscall::EBADF)),
                }
            }

            SocketCall::Shutdown => {
                let how = *metadata.get(1).ok_or(SyscallError::new(EINVAL))? as usize;

                match handle {
                    Handle::File(file) => {
                        let mut socket_set = self.socket_set.borrow_mut();
                        let socket = socket_set.get_mut::<SocketT>(file.socket_handle());

                        SocketT::handle_shutdown(socket, file, how)
                    }
                    Handle::Null(null_file) => {
                        match how {
                            0 => null_file.read_enabled = false,
                            1 => null_file.write_enabled = false,
                            2 => {
                                null_file.read_enabled = false;
                                null_file.write_enabled = false;
                            }
                            _ => return Err(SyscallError::new(EINVAL)),
                        }
                        Ok(0)
                    }
                    Handle::SchemeRoot => Err(SyscallError::new(syscall::EBADF)),
                }
            }
            _ => Err(SyscallError::new(EOPNOTSUPP)),
        }
    }

    fn open_inner(
        &mut self,
        path: &str,
        flags: usize,
        uid: u32,
        gid: u32,
        read_enabled: bool,
        write_enabled: bool,
    ) -> SyscallResult<OpenResult> {
        let (socket_handle, data) = SocketT::new_socket(
            &mut self.socket_set.borrow_mut(),
            uid,
            path,
            &mut self.scheme_data,
        )?;

        let file = SchemeFile::Socket(SocketFile {
            flags,
            events: 0,
            socket_handle,
            read_notified: false,
            write_notified: false,
            write_timeout: None,
            read_timeout: None,
            read_enabled,
            write_enabled,
            data,
        });

        self.ref_counts.insert(socket_handle, 1);
        let id = self.handles.insert(Handle::File(file));

        Ok(OpenResult::ThisScheme {
            number: id,
            flags: NewFdFlags::empty(),
        })
    }
}

impl<SocketT> SchemeSync for SocketScheme<SocketT>
where
    SocketT: SchemeSocket + AnySocket<'static>,
{
    fn scheme_root(&mut self) -> SyscallResult<usize> {
        Ok(self.handles.insert(Handle::SchemeRoot))
    }

    fn openat(
        &mut self,
        fd: usize,
        path: &str,
        flags: usize,
        _fcntl_flags: u32,
        ctx: &CallerCtx,
    ) -> SyscallResult<OpenResult> {
        match self.handles.get(fd)? {
            Handle::SchemeRoot => self.open_inner(path, flags, ctx.uid, ctx.gid, true, true),
            _ => Err(SyscallError::new(syscall::EACCES)),
        }
    }

    fn call(
        &mut self,
        id: usize,
        payload: &mut [u8],
        metadata: &[u64],
        ctx: &CallerCtx,
    ) -> SyscallResult<usize> {
        self.call_inner(id, payload, metadata, ctx)
    }

    fn on_close(&mut self, fd: usize) {
        let Some(handle) = self.handles.remove(fd) else {
            return;
        };

        // incorrect, and kernel can't send close until all references are gone
        /*self.wait_queue.retain(
            |&WaitHandle {
                 packet: SyscallPacket { a, .. },
                 ..
             }| a != fd,
        );*/

        match handle {
            Handle::SchemeRoot => (),
            Handle::Null(_) => (),
            Handle::File(scheme_file) => {
                let socket_handle = scheme_file.socket_handle();
                let mut socket_set = self.socket_set.borrow_mut();

                let socket = socket_set.get::<SocketT>(socket_handle);
                let _ = socket.close_file(&scheme_file, &mut self.scheme_data);

                let remove = match self.ref_counts.entry(socket_handle) {
                    Entry::Vacant(_) => {
                        warn!("Vacant: Closing a socket_handle with no ref id={fd}");
                        true
                    }
                    Entry::Occupied(mut e) => {
                        if *e.get() == 0 {
                            warn!("Occupied: Closing a socket_handle with no ref id={fd}");
                            e.remove();
                            true
                        } else {
                            *e.get_mut() -= 1;
                            if *e.get() == 0 {
                                e.remove();
                                true
                            } else {
                                false
                            }
                        }
                    }
                };

                if remove {
                    if socket_set.get_mut::<SocketT>(socket_handle).close_graceful() {
                        self.lingering.push((socket_handle, std::time::Instant::now()));
                    } else {
                        socket_set.remove(socket_handle);
                    }
                }
            }
        }
    }

    fn write(
        &mut self,
        fd: usize,
        buf: &[u8],
        _offset: u64,
        _fcntl_flags: u32,
        _ctx: &CallerCtx,
    ) -> SyscallResult<usize> {
        let (fd, setting) = {
            let file = self.handles.get_mut(fd)?;

            match *file {
                Handle::File(SchemeFile::Setting(ref setting_handle)) => {
                    (setting_handle.fd, setting_handle.setting)
                }
                Handle::File(SchemeFile::Socket(ref mut file)) => {
                    let mut socket_set = self.socket_set.borrow_mut();
                    let socket = socket_set.get_mut::<SocketT>(file.socket_handle);
                    let ret = SocketT::write_buf(socket, file, buf);
                    match ret {
                        Err(e) if e.errno == syscall::EWOULDBLOCK || e.errno == syscall::EAGAIN => {
                        }
                        _ => file.write_notified = false,
                    }
                    return ret;
                }
                _ => return Err(SyscallError::new(syscall::EBADF)),
            }
        };
        self.update_setting(fd, setting, buf)
    }

    fn read(
        &mut self,
        fd: usize,
        buf: &mut [u8],
        _offset: u64,
        _fcntl_flags: u32,
        _ctx: &CallerCtx,
    ) -> SyscallResult<usize> {
        let (fd, setting) = {
            let file = self.handles.get_mut(fd)?;
            match *file {
                Handle::File(SchemeFile::Setting(ref setting_handle)) => {
                    (setting_handle.fd, setting_handle.setting)
                }
                Handle::File(SchemeFile::Socket(ref mut file)) => {
                    let mut socket_set = self.socket_set.borrow_mut();
                    let socket = socket_set.get_mut::<SocketT>(file.socket_handle);

                    let ret = SocketT::read_buf(socket, file, buf);
                    match ret {
                        Err(e) if e.errno == syscall::EWOULDBLOCK || e.errno == syscall::EAGAIN => {
                        }
                        _ => file.read_notified = false,
                    }

                    return ret;
                }
                _ => return Err(SyscallError::new(syscall::EBADF)),
            }
        };
        self.get_setting(fd, setting, buf)
    }

    fn dup(&mut self, fd: usize, buf: &[u8], _ctx: &CallerCtx) -> SyscallResult<OpenResult> {
        let path = str::from_utf8(buf).map_err(|_| SyscallError::new(syscall::EINVAL))?;

        let new_file = {
            let handle = self.handles.get_mut(fd)?;

            let file = match *handle {
                Handle::SchemeRoot => return Err(SyscallError::new(syscall::EBADF)),
                Handle::Null(ref null) => {
                    let (flags, uid, gid, read_enabled, write_enabled) = (
                        null.flags,
                        null.uid,
                        null.gid,
                        null.read_enabled,
                        null.write_enabled,
                    );

                    let path =
                        str::from_utf8(buf).map_err(|_| SyscallError::new(syscall::EINVAL))?;

                    SocketT::validate_dup(path)?;

                    // dup from empty path to a new path
                    return self.open_inner(path, flags, uid, gid, read_enabled, write_enabled);
                }
                Handle::File(ref mut file) => file,
            };

            let socket_handle = file.socket_handle();

            let (new_handle, update_with) = match path {
                "hop_limit" => (
                    SchemeFile::Setting(SettingFile {
                        socket_handle,
                        fd,
                        setting: Setting::HopLimit,
                    }),
                    None,
                ),
                "read_timeout" => (
                    SchemeFile::Setting(SettingFile {
                        socket_handle,
                        fd,
                        setting: Setting::ReadTimeout,
                    }),
                    None,
                ),
                "write_timeout" => (
                    SchemeFile::Setting(SettingFile {
                        socket_handle,
                        fd,
                        setting: Setting::WriteTimeout,
                    }),
                    None,
                ),
                _ => match SocketT::dup(
                    &mut self.socket_set.borrow_mut(),
                    file,
                    path,
                    &mut self.scheme_data,
                )? {
                    Some(some) => some,
                    None => return Err(SyscallError::new(syscall::EWOULDBLOCK)),
                },
            };

            if let Some((socket_handle, data)) = update_with {
                if let SchemeFile::Socket(ref mut file) = *file {
                    // We replace the socket_handle pointed by file so update the ref_counts
                    // accordingly
                    self.ref_counts
                        .entry(file.socket_handle)
                        .and_modify(|e| *e = e.saturating_sub(1))
                        .or_insert(0);

                    // The listener file now points at the NEW listening socket: count the reference there. (It was
                    // counted on the accepted socket, which then kept a count of 2 for one file and was never
                    // freed: stale CLOSE-WAIT sockets matched later connections from a reused client port. ARM 8597a4fb)
                    *self.ref_counts.entry(socket_handle).or_insert(0) += 1;

                    file.socket_handle = socket_handle;
                    file.data = data;
                    // accept moved this file to a NEW listener: its readiness is edge-notified, and the flag
                    // still says "already notified" from the connection just accepted. If the next
                    // connection arrives before a notify pass saw this socket not ready, the wake-up is lost,
                    // sshd sleeps in select with a connection pending and no listener left (new SYNs get RST).
                    // Fewer polls (group a) make that window real; the old spurious polls hid it.
                    file.read_notified = false;
                    file.write_notified = false;
                }
            }
            *self
                .ref_counts
                .entry(new_handle.socket_handle())
                .or_insert(0) += 1;
            new_handle
        };

        let id = self.handles.insert(Handle::File(new_file));

        Ok(OpenResult::ThisScheme {
            number: id,
            flags: NewFdFlags::empty(),
        })
    }

    fn fevent(
        &mut self,
        fd: usize,
        events: SyscallEventFlags,
        _ctx: &CallerCtx,
    ) -> SyscallResult<SyscallEventFlags> {
        let file = self.handles.get_mut(fd)?;

        let file = match *file {
            Handle::File(ref mut f) => f,
            _ => return Err(SyscallError::new(syscall::EBADF)),
        };

        match *file {
            SchemeFile::Setting(_) => return Err(SyscallError::new(syscall::EBADF)),
            SchemeFile::Socket(ref mut file) => {
                file.events = events.bits();
                file.read_notified = false; // resend missed events
                file.write_notified = false;
            }
        }
        let mut socket_set = self.socket_set.borrow_mut();
        let revents = SyscallEventFlags::from_bits_truncate(file.events(&mut socket_set));
        Ok(revents)
    }

    fn fsync(&mut self, fd: usize, _ctx: &CallerCtx) -> SyscallResult<()> {
        {
            let _file = self.handles.get_mut(fd)?;
        }
        Ok(())
        // TODO Implement fsyncing
        // self.0.network_fsync()
    }

    fn fpath(&mut self, fd: usize, buf: &mut [u8], _ctx: &CallerCtx) -> SyscallResult<usize> {
        let file = self.handles.get_mut(fd)?;

        match file {
            Handle::File(SchemeFile::Socket(socket_file)) => {
                let socket_set = self.socket_set.borrow();
                let socket = socket_set.get::<SocketT>(socket_file.socket_handle);

                socket.fpath(socket_file, buf)
            }
            Handle::Null(_) => {
                let path = SocketT::BASE_PATH.as_bytes();
                buf[0..path.len()].copy_from_slice(path);

                Ok(path.len())
            }
            _ => Err(SyscallError::new(syscall::EBADF)),
        }
    }

    fn fcntl(
        &mut self,
        fd: usize,
        cmd: usize,
        arg: usize,
        _ctx: &CallerCtx,
    ) -> SyscallResult<usize> {
        let handle = self.handles.get_mut(fd)?;

        match *handle {
            Handle::File(SchemeFile::Socket(ref mut socket_file)) => match cmd {
                syscall::F_GETFL => Ok(socket_file.flags),
                syscall::F_SETFL => {
                    socket_file.flags = arg & !syscall::O_ACCMODE;
                    Ok(0)
                }
                _ => Err(SyscallError::new(syscall::EINVAL)),
            },
            Handle::Null(ref mut null) => match cmd {
                syscall::F_GETFL => Ok(null.flags),
                syscall::F_SETFL => {
                    null.flags = arg & !syscall::O_ACCMODE;
                    Ok(0)
                }
                _ => Err(SyscallError::new(syscall::EINVAL)),
            },
            _ => Err(SyscallError::new(syscall::EBADF)),
        }
    }
}

fn add_time(a: &TimeSpec, b: &TimeSpec) -> TimeSpec {
    let mut secs = a.tv_sec + b.tv_sec;
    let mut nsecs = a.tv_nsec + b.tv_nsec;

    secs += i64::from(nsecs) / 1_000_000_000;
    nsecs %= 1_000_000_000;

    TimeSpec {
        tv_sec: secs,
        tv_nsec: nsecs,
    }
}
