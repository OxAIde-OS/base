use std::marker::PhantomData;
use std::{cmp, io};

use libredox::flag::O_NONBLOCK;
use libredox::Fd;
use redox_scheme::{CallerCtx, Response, SignalBehavior, Socket};
use scheme_utils::{
    resource_scheme, FpathWriter, ReadinessBased, ResourceOpenResult, ResourceSync,
};
use syscall::schemev2::NewFdFlags;
use syscall::{
    Error, EventFlags, Result, Stat, EACCES, EAGAIN, EEXIST, EINVAL, EWOULDBLOCK, MODE_FILE,
};

// Opt-in ICMP latency trace, shared with netstack (see netstack/src/lat.rs).
#[path = "../../../../netstack/src/lat.rs"]
pub mod lat;
#[path = "../../../../netstack/src/prof.rs"]
pub mod prof;

pub trait NetworkAdapter {
    /// Link (carrier) state: Some(true) up, Some(false) down, None if the driver can't tell.
    fn link_up(&mut self) -> Option<bool> {
        None
    }

    /// The [MAC address](https://en.wikipedia.org/wiki/MAC_address) of this
    /// network adapter.
    fn mac_address(&mut self) -> [u8; 6];

    /// The amount of network packets that can be read without blocking.
    fn available_for_read(&mut self) -> usize;

    /// Attempt to read a network packet without blocking.
    ///
    /// Returns `Ok(None)` when there is no pending network packet.
    fn read_packet(&mut self, buf: &mut [u8]) -> Result<Option<usize>>;

    /// Write a single network packet.
    // FIXME support back pressure on writes by returning EWOULDBLOCK or not
    // returning from the write syscall until there is room.
    fn write_packet(&mut self, buf: &[u8]) -> Result<usize>;
}

pub struct NetworkScheme<T: NetworkAdapter> {
    scheme: NetworkSchemeImpl<T>,
    handler: ReadinessBased<Box<Socket>>,
}

fn post_fevent(socket: &Socket, id: usize, flags: usize) -> Result<()> {
    let fevent_response = Response::post_fevent(id, flags);
    match socket.write_response(fevent_response, SignalBehavior::Restart) {
        Ok(true) => Ok(()),                            // Write response success
        Ok(false) => Err(Error::new(syscall::EAGAIN)), // Write response failed, retry.
        Err(err) => Err(err),                          // Error writing response
    }
}

impl<T: NetworkAdapter> NetworkScheme<T> {
    pub fn new(
        adapter_fn: impl FnOnce() -> T,
        daemon: daemon::Daemon,
        scheme_name: String,
    ) -> Self {
        assert!(scheme_name.starts_with("network"));
        let socket = Socket::nonblock().expect("failed to create network scheme");
        let adapter = adapter_fn();
        let mut scheme = NetworkSchemeImpl::new(
            scheme_name.clone(),
            NetworkSchemeData::new(adapter),
            NetworkResource::SchemeRoot(SchemeRoot::<T>(PhantomData)),
        );

        let mut registered_name = None;
        let mut last_error = None;

        for name in std::iter::once(scheme_name.clone())
            .chain((2..=16).map(|n| format!("{scheme_name}-{n}")))
        {
            // A failed attempt consumed the root handle: its capability fd
            // was closed, and that close removes the handle. Each retry
            // registers a fresh root (reusing the old id gave EBADF).
            if scheme.scheme_root.is_none() {
                scheme.scheme_root = Some(scheme.handles.insert(NetworkResource::SchemeRoot(
                    SchemeRoot::<T>(PhantomData),
                )));
            }
            scheme.scheme_name = name.clone();
            match redox_scheme::scheme::register_sync_scheme(&socket, &name, &mut scheme) {
                Ok(()) => {
                    registered_name = Some(name);
                    break;
                }
                Err(err) if err.errno == EEXIST => {
                    last_error = Some(err);
                }
                Err(err) => {
                    panic!("failed to register network scheme: {err}");
                }
            }
        }

        let registered_name = match registered_name {
            Some(name) => name,
            None => {
                let err = last_error.expect("no error recorded");
                panic!("failed to register network scheme: {err}");
            }
        };

        if registered_name != scheme_name {
            eprintln!("driver-network: registered scheme {registered_name}");
        }

        daemon.ready();
        Self {
            scheme,
            handler: ReadinessBased::new(Box::new(socket), 16),
        }
    }

    pub fn event_handle(&self) -> &Fd {
        self.handler.socket().inner()
    }

    pub fn adapter(&self) -> &T {
        &self.scheme.scheme_data().adapter
    }

    pub fn adapter_mut(&mut self) -> &mut T {
        &mut self.scheme.scheme_data_mut().adapter
    }

    /// Process pending and new requests.
    ///
    /// This needs to be called each time there is a new event on the scheme
    /// file and each time a new network packet has been received by the
    /// driver.
    // FIXME maybe split into one method for events on the scheme fd and one
    // to call when an irq is received to indicate that blocked requests can
    // be processed.
    pub fn tick(&mut self) -> io::Result<()> {
        let _p = prof::span(prof::S::DrvTick);
        prof::ev(prof::E::DTickStart);
        let _x = ExitEv(prof::E::DTickEnd);
        self.handler
            .read_and_process_requests(&mut self.scheme)
            .expect("driver-network: failed to read from socket");
        self.handler
            .poll_all_requests(&mut self.scheme)
            .expect("driver-network: failed to poll requests");
        self.handler
            .write_responses()
            .expect("driver-network: failed to write to socket");

        // Notify readers about incoming events
        let available_for_read = self.scheme.scheme_data_mut().adapter.available_for_read();
        if available_for_read > 0 {
            // One event per "unread data" period: while the reader has not read since the last event, another
            // event would only make it do an empty read. A read clears `notified` (so frames that arrive after
            // it, or that did not fit in its buffer, post a new event); a notification older than RENOTIFY is
            // posted again in case the reader lost it.
            let data = self.scheme.scheme_data_mut();
            let due = match data.notified {
                None => true,
                Some(at) => at.elapsed() >= RENOTIFY,
            };
            if due {
                data.notified = Some(std::time::Instant::now());
                for &handle_id in self.scheme.handle_ids() {
                    post_fevent(
                        self.handler.socket(),
                        handle_id,
                        syscall::flag::EVENT_READ.bits(),
                    )?;
                }
            }
            return Ok(());
        }

        Ok(())
    }
}

resource_scheme! {
    NetworkSchemeImpl<T: NetworkAdapter>;
    type SchemeData = NetworkSchemeData<T>;

    enum NetworkResource {
        SchemeRoot(SchemeRoot<T>),
        Data(Data<T>),
        Batch(Batch<T>),
        Mac(Mac<T>),
        Link(Link<T>),
    }
}

/// A "readable" event older than this is posted again if the data is still unread.
const RENOTIFY: std::time::Duration = std::time::Duration::from_millis(50);

struct NetworkSchemeData<T: NetworkAdapter> {
    adapter: T,
    /// When the last "readable" event was posted and no read has happened since.
    notified: Option<std::time::Instant>,
}

impl<T: NetworkAdapter> NetworkSchemeData<T> {
    pub fn new(adapter: T) -> Self {
        Self { adapter, notified: None }
    }
}

struct SchemeRoot<T>(PhantomData<T>);

impl<T> std::fmt::Debug for SchemeRoot<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_tuple("SchemeRoot").finish()
    }
}

impl<T: NetworkAdapter> ResourceSync for SchemeRoot<T> {
    type SchemeData = NetworkSchemeData<T>;
    type ResourceEnum = NetworkResource<T>;

    fn openat<'a>(
        &mut self,
        _scheme_data: &mut Self::SchemeData,
        path: &str,
        _flags: usize,
        _fcntl_flags: u32,
        ctx: &CallerCtx,
    ) -> Result<ResourceOpenResult<Self::ResourceEnum>> {
        if ctx.uid != 0 {
            return Err(Error::new(EACCES));
        }

        let (data, flags) = match path {
            "" => (
                NetworkResource::Data(Data(PhantomData)),
                NewFdFlags::empty(),
            ),
            // Same frames as "", but a read returns every queued frame that fits ([u16 le length][frame]...) and a write
            // takes the same framing: one scheme round trip per batch instead of per frame.
            "batch" => (
                NetworkResource::Batch(Batch(PhantomData)),
                NewFdFlags::empty(),
            ),
            "mac" => (
                NetworkResource::Mac(Mac(PhantomData)),
                NewFdFlags::POSITIONED,
            ),
            "link" => (
                NetworkResource::Link(Link(PhantomData)),
                NewFdFlags::POSITIONED,
            ),
            _ => return Err(Error::new(EINVAL)),
        };

        Ok(ResourceOpenResult::ThisScheme { data, flags })
    }

    fn fpath(&mut self, _scheme_data: &mut Self::SchemeData, _w: &mut FpathWriter) -> Result<()> {
        Ok(())
    }
}

/// Records a trace event when dropped (end of a scope).
struct ExitEv(prof::E);
impl Drop for ExitEv {
    fn drop(&mut self) {
        prof::ev(self.0);
    }
}

struct Batch<T>(PhantomData<T>);

impl<T> std::fmt::Debug for Batch<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_tuple("Batch").finish()
    }
}

/// Largest frame carried in a batch (an Ethernet frame plus slack for VLAN/driver padding).
const BATCH_MAX_FRAME: usize = 2048;

impl<T: NetworkAdapter> ResourceSync for Batch<T> {
    type SchemeData = NetworkSchemeData<T>;
    type ResourceEnum = NetworkResource<T>;

    fn read(
        &mut self,
        scheme_data: &mut Self::SchemeData,
        buf: &mut [u8],
        _offset: u64,
        fcntl_flags: u32,
    ) -> Result<usize> {
        let _p = prof::span(prof::S::DrvRead);
        prof::ev(prof::E::DReadEnter);
        let _x = ExitEv(prof::E::DReadExit);
        scheme_data.notified = None;
        let mut pos = 0;
        while buf.len() - pos >= 2 + BATCH_MAX_FRAME {
            let (head, rest) = buf[pos..].split_at_mut(2);
            match scheme_data.adapter.read_packet(&mut rest[..BATCH_MAX_FRAME])? {
                Some(count) => {
                    lat::frame("d_rd", &rest[..count]);
                    prof::add(prof::S::XRxFrames, 1);
                    head.copy_from_slice(&(count as u16).to_le_bytes());
                    pos += 2 + count;
                }
                None => break,
            }
        }
        if pos > 0 {
            Ok(pos)
        } else if fcntl_flags & O_NONBLOCK as u32 != 0 {
            Err(Error::new(EAGAIN))
        } else {
            Err(Error::new(EWOULDBLOCK))
        }
    }

    fn write(
        &mut self,
        scheme_data: &mut Self::SchemeData,
        buf: &[u8],
        _offset: u64,
        _fcntl_flags: u32,
    ) -> Result<usize> {
        let _p = prof::span(prof::S::DrvWrite);
        prof::ev(prof::E::DWriteEnter);
        let _x = ExitEv(prof::E::DWriteExit);
        let mut pos = 0;
        while pos + 2 <= buf.len() {
            let len = u16::from_le_bytes([buf[pos], buf[pos + 1]]) as usize;
            let Some(frame) = buf.get(pos + 2..pos + 2 + len) else {
                return Err(Error::new(EINVAL));
            };
            lat::frame("d_wr", frame);
            prof::add(prof::S::XTxFrames, 1);
            scheme_data.adapter.write_packet(frame)?;
            lat::frame("d_sub", frame);
            pos += 2 + len;
        }
        Ok(buf.len())
    }

    fn fevent(
        &mut self,
        _scheme_data: &mut Self::SchemeData,
        _flags: EventFlags,
    ) -> Result<EventFlags> {
        Ok(EventFlags::empty())
    }

    fn fpath(&mut self, _scheme_data: &mut Self::SchemeData, _w: &mut FpathWriter) -> Result<()> {
        Ok(())
    }

    fn fstat(&mut self, _scheme_data: &mut Self::SchemeData, stat: &mut Stat) -> Result<()> {
        stat.st_mode = MODE_FILE | 0o700;
        Ok(())
    }
}

struct Data<T>(PhantomData<T>);

impl<T> std::fmt::Debug for Data<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_tuple("Data").finish()
    }
}

impl<T: NetworkAdapter> ResourceSync for Data<T> {
    type SchemeData = NetworkSchemeData<T>;
    type ResourceEnum = NetworkResource<T>;

    fn read(
        &mut self,
        scheme_data: &mut Self::SchemeData,
        buf: &mut [u8],
        _offset: u64,
        fcntl_flags: u32,
    ) -> Result<usize> {
        scheme_data.notified = None;
        match scheme_data.adapter.read_packet(buf)? {
            Some(count) => {
                lat::frame("d_rd", &buf[..count]);
                Ok(count)
            }
            None => {
                if fcntl_flags & O_NONBLOCK as u32 != 0 {
                    Err(Error::new(EAGAIN))
                } else {
                    Err(Error::new(EWOULDBLOCK))
                }
            }
        }
    }

    fn write(
        &mut self,
        scheme_data: &mut Self::SchemeData,
        buf: &[u8],
        _offset: u64,
        _fcntl_flags: u32,
    ) -> Result<usize> {
        lat::frame("d_wr", buf);
        let r = scheme_data.adapter.write_packet(buf);
        lat::frame("d_sub", buf);
        r
    }

    fn fevent(
        &mut self,
        _scheme_data: &mut Self::SchemeData,
        _flags: EventFlags,
    ) -> Result<EventFlags> {
        Ok(EventFlags::empty())
    }

    fn fpath(&mut self, _scheme_data: &mut Self::SchemeData, _w: &mut FpathWriter) -> Result<()> {
        Ok(())
    }

    fn fstat(&mut self, _scheme_data: &mut Self::SchemeData, stat: &mut Stat) -> Result<()> {
        stat.st_mode = MODE_FILE | 0o700;
        Ok(())
    }
}

struct Mac<T>(PhantomData<T>);

impl<T> std::fmt::Debug for Mac<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_tuple("Mac").finish()
    }
}

impl<T: NetworkAdapter> ResourceSync for Mac<T> {
    type SchemeData = NetworkSchemeData<T>;
    type ResourceEnum = NetworkResource<T>;

    fn read(
        &mut self,
        scheme_data: &mut Self::SchemeData,
        buf: &mut [u8],
        offset: u64,
        _fcntl_flags: u32,
    ) -> Result<usize> {
        let data = &scheme_data.adapter.mac_address()[offset as usize..];
        let i = cmp::min(buf.len(), data.len());
        buf[..i].copy_from_slice(&data[..i]);
        Ok(i)
    }

    fn write(
        &mut self,
        _scheme_data: &mut Self::SchemeData,
        _buf: &[u8],
        _offset: u64,
        _fcntl_flags: u32,
    ) -> Result<usize> {
        Err(Error::new(EINVAL))
    }

    fn fpath(&mut self, _scheme_data: &mut Self::SchemeData, w: &mut FpathWriter) -> Result<()> {
        w.push_str("mac");
        Ok(())
    }

    fn fstat(&mut self, _scheme_data: &mut Self::SchemeData, stat: &mut Stat) -> Result<()> {
        stat.st_mode = MODE_FILE | 0o400;
        stat.st_size = 6;
        Ok(())
    }
}

struct Link<T>(PhantomData<T>);

impl<T> std::fmt::Debug for Link<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_tuple("Link").finish()
    }
}

impl<T: NetworkAdapter> ResourceSync for Link<T> {
    type SchemeData = NetworkSchemeData<T>;
    type ResourceEnum = NetworkResource<T>;

    fn read(
        &mut self,
        scheme_data: &mut Self::SchemeData,
        buf: &mut [u8],
        offset: u64,
        _fcntl_flags: u32,
    ) -> Result<usize> {
        let text: &[u8] = match scheme_data.adapter.link_up() {
            Some(true) => b"up\n",
            Some(false) => b"down\n",
            None => b"unknown\n",
        };
        let data = text.get(offset as usize..).unwrap_or(&[]);
        let i = cmp::min(buf.len(), data.len());
        buf[..i].copy_from_slice(&data[..i]);
        Ok(i)
    }

    fn write(
        &mut self,
        _scheme_data: &mut Self::SchemeData,
        _buf: &[u8],
        _offset: u64,
        _fcntl_flags: u32,
    ) -> Result<usize> {
        Err(Error::new(EINVAL))
    }

    fn fpath(&mut self, _scheme_data: &mut Self::SchemeData, w: &mut FpathWriter) -> Result<()> {
        w.push_str("link");
        Ok(())
    }

    fn fstat(&mut self, scheme_data: &mut Self::SchemeData, stat: &mut Stat) -> Result<()> {
        stat.st_mode = MODE_FILE | 0o400;
        let text: &[u8] = match scheme_data.adapter.link_up() {
            Some(true) => b"up\n",
            Some(false) => b"down\n",
            None => b"unknown\n",
        };
        stat.st_size = text.len() as u64;
        Ok(())
    }
}
