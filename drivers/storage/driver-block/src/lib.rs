mod ring;

use std::cmp;
use std::collections::BTreeMap;
use std::convert::TryFrom;
use std::fmt::Write;
use std::future::{Future, IntoFuture};
use std::io::{self, Read, Seek, SeekFrom};
use std::pin::Pin;
use std::task::Poll;

use libredox::Fd;
use partitionlib::{LogicalBlockSize, PartitionTable};
use redox_scheme::scheme::{register_scheme_inner, SchemeAsync, SchemeState};
use redox_scheme::{CallerCtx, OpenResult, RequestKind, Response, SignalBehavior, Socket};
use scheme_utils::{FpathWriter, HandleMap};
use syscall::dirent::DirentBuf;
use syscall::schemev2::NewFdFlags;
use syscall::{
    Error, Result, Stat, EACCES, EAGAIN, EBADF, EINTR, EINVAL, EISDIR, ENOENT, ENOLCK, EOPNOTSUPP,
    EOVERFLOW, EROFS, EWOULDBLOCK, MODE_DIR, MODE_FILE, O_DIRECTORY, O_STAT,
};

pub use crate::ring::*;

/// Split the read operation into a series of block reads.
/// `read_fn` will be called with a block number to be read, and a buffer to be filled.
/// `read_fn` must return a full block of data.
/// Result will be the number of bytes read.
fn block_read(
    offset: u64,
    blksize: u32,
    buf: &mut [u8],
    mut read_fn: impl FnMut(u64, &mut [u8]) -> io::Result<()>,
) -> io::Result<usize> {
    // TODO: Yield sometimes, perhaps after a few blocks or something.

    if buf.is_empty() {
        return Ok(0);
    }
    let to_copy = usize::try_from(
        offset.saturating_add(u64::try_from(buf.len()).expect("buf.len() larger than u64"))
            - offset,
    )
    .expect("bytes to copy larger than usize");
    let mut curr_buf = &mut buf[..to_copy];
    let mut curr_offset = offset;
    let blk_size = usize::try_from(blksize).expect("blksize larger than usize");
    let mut total_read = 0;

    let mut block_bytes = [0u8; 4096];
    let block_bytes = &mut block_bytes[..blk_size];

    while !curr_buf.is_empty() {
        // TODO: Async/await? I mean, shouldn't AHCI be async?

        let blk_offset =
            usize::try_from(curr_offset % u64::from(blksize)).expect("usize smaller than blksize");
        let to_copy = cmp::min(curr_buf.len(), blk_size - blk_offset);
        assert!(blk_offset + to_copy <= blk_size);

        read_fn(curr_offset / u64::from(blksize), block_bytes)?;

        let src_buf = &block_bytes[blk_offset..];

        curr_buf[..to_copy].copy_from_slice(&src_buf[..to_copy]);
        curr_buf = &mut curr_buf[to_copy..];
        curr_offset += u64::try_from(to_copy).expect("bytes to copy larger than u64");
        total_read += to_copy;
    }
    Ok(total_read)
}

#[derive(Copy, Clone, PartialEq, Eq)]
#[repr(transparent)]
pub struct PhysAddr(usize);

impl PhysAddr {
    pub fn as_usize(&self) -> usize {
        self.0
    }
}

pub trait Disk {
    fn block_size(&self) -> u32;
    fn size(&self) -> u64;

    // These operate on a whole multiple of the block size
    // FIXME maybe only operate on a single block worth of data?
    async fn read(&mut self, block: u64, buffer: &mut [u8]) -> syscall::Result<usize>;
    async fn write(&mut self, block: u64, buffer: &[u8]) -> syscall::Result<usize>;

    #[allow(unused_variables)]
    async unsafe fn read_dma(
        &mut self,
        start_lba: u64,
        addr: PhysAddr,
        num_sectors: u32,
    ) -> syscall::Result<()> {
        Err(Error::new(EOPNOTSUPP))
    }

    #[allow(unused_variables)]
    async unsafe fn write_dma(
        &mut self,
        start_lba: u64,
        addr: PhysAddr,
        num_sectors: u32,
    ) -> syscall::Result<()> {
        Err(Error::new(EOPNOTSUPP))
    }
}

impl<T: Disk + ?Sized> Disk for Box<T> {
    fn block_size(&self) -> u32 {
        (**self).block_size()
    }

    fn size(&self) -> u64 {
        (**self).size()
    }

    async fn read(&mut self, block: u64, buffer: &mut [u8]) -> syscall::Result<usize> {
        (**self).read(block, buffer).await
    }

    async fn write(&mut self, block: u64, buffer: &[u8]) -> syscall::Result<usize> {
        (**self).write(block, buffer).await
    }
}

/// Write fence. `DISK_WRITE_ALLOW` unset: every write is allowed (unchanged behaviour).
/// Set (possibly empty): a comma-separated list of GPT partition GUIDs; only writes to those
/// partitions are allowed. A write to the whole disk, or to an MBR partition or any other GPT
/// partition, fails with EROFS. It is checked in every write path (`write`, `write_dma`, ring
/// and non-ring), so a client of the scheme cannot get around it.
/// Read the fence from the environment now (and log it), instead of at the first write.
pub fn log_write_fence() {
    let _ = write_allowed(None);
}

pub(crate) fn write_allowed(partition: Option<&partitionlib::Partition>) -> bool {
    use std::sync::OnceLock;
    static ALLOW: OnceLock<Option<Vec<String>>> = OnceLock::new();
    let allow = ALLOW.get_or_init(|| {
        let list = std::env::var("DISK_WRITE_ALLOW").ok()?;
        let guids: Vec<String> = list
            .split(',')
            .map(|g| g.trim().to_ascii_lowercase())
            .filter(|g| !g.is_empty())
            .collect();
        log::info!("write fence: DISK_WRITE_ALLOW lists {} partition(s)", guids.len());
        Some(guids)
    });
    fence_allows(allow.as_deref(), partition)
}

fn fence_allows(allow: Option<&[String]>, partition: Option<&partitionlib::Partition>) -> bool {
    match (allow, partition) {
        (None, _) => true,
        (Some(_), None) => false,
        (Some(list), Some(part)) => part
            .uuid
            .is_some_and(|u| list.iter().any(|g| *g == u.to_string())),
    }
}

#[cfg(test)]
mod fence_tests {
    use super::*;

    fn part(guid: Option<&str>) -> partitionlib::Partition {
        partitionlib::Partition {
            start_lba: 0,
            size: 1,
            flags: None,
            name: None,
            uuid: guid.map(|g| g.parse().unwrap()),
        }
    }

    const P6: &str = "9eb29ee4-3bd4-4c55-adef-066dbb81c6b6";
    const P1: &str = "11111111-2222-3333-4444-555555555555";

    #[test]
    fn unset_allows_everything() {
        assert!(fence_allows(None, None));
        assert!(fence_allows(None, Some(&part(None))));
        assert!(fence_allows(None, Some(&part(Some(P1)))));
    }

    #[test]
    fn empty_list_denies_everything() {
        let l: Vec<String> = vec![];
        assert!(!fence_allows(Some(&l), None));
        assert!(!fence_allows(Some(&l), Some(&part(Some(P6)))));
        assert!(!fence_allows(Some(&l), Some(&part(None))));
    }

    #[test]
    fn only_listed_partition_is_writable() {
        let l = vec![P6.to_string()];
        assert!(fence_allows(Some(&l), Some(&part(Some(P6)))));
        assert!(!fence_allows(Some(&l), Some(&part(Some(P1)))));
        assert!(!fence_allows(Some(&l), Some(&part(None))));
        assert!(!fence_allows(Some(&l), None));
    }

    #[test]
    fn alias_lookup_is_case_insensitive() {
        let pt = PartitionTable {
            partitions: vec![part(Some(P1)), part(Some(P6))],
            kind: partitionlib::PartitionTableKind::Gpt,
        };
        assert_eq!(partition_by_guid(&pt, &P6.to_ascii_uppercase()), Some(1));
        assert_eq!(partition_by_guid(&pt, "00000000-0000-0000-0000-000000000000"), None);
    }
}

/// Index of the GPT partition with this GUID (case-insensitive), for the `partuuid/<guid>` alias.
pub(crate) fn partition_by_guid(pt: &PartitionTable, guid: &str) -> Option<usize> {
    let guid = guid.trim().to_ascii_lowercase();
    pt.partitions
        .iter()
        .position(|p| p.uuid.is_some_and(|u| u.to_string() == guid))
}

pub struct DiskWrapper<T> {
    pub disk: T,
    pub pt: Option<PartitionTable>,
}

impl<T: Disk> DiskWrapper<T> {
    pub fn pt(disk: &mut T, executor: &impl ExecutorTrait) -> Option<PartitionTable> {
        let bs = match disk.block_size() {
            512 => LogicalBlockSize::Lb512,
            4096 => LogicalBlockSize::Lb4096,
            _ => return None,
        };
        struct Device<'a, D: Disk, E: ExecutorTrait> {
            disk: &'a mut D,
            executor: &'a E,
            offset: u64,
        }

        impl<'a, D: Disk, E: ExecutorTrait> Seek for Device<'a, D, E> {
            fn seek(&mut self, from: SeekFrom) -> io::Result<u64> {
                let size = i64::try_from(self.disk.size())
                    .or(Err(io::Error::other("Disk larger than 2^63 - 1 bytes")))?;

                self.offset = match from {
                    SeekFrom::Start(new_pos) => cmp::min(self.disk.size(), new_pos),
                    SeekFrom::Current(new_pos) => {
                        cmp::max(0, cmp::min(size, self.offset as i64 + new_pos)) as u64
                    }
                    SeekFrom::End(new_pos) => cmp::max(0, cmp::min(size + new_pos, size)) as u64,
                };

                Ok(self.offset)
            }
        }
        // TODO: Perhaps this impl should be used in the rest of the scheme.
        impl<'a, D: Disk, E: ExecutorTrait> Read for Device<'a, D, E> {
            fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
                let blksize = self.disk.block_size();
                let size_in_blocks = self.disk.size() / u64::from(blksize);

                let disk = &mut self.disk;

                let read_block = |block: u64, block_bytes: &mut [u8]| {
                    if block >= size_in_blocks {
                        return Err(io::Error::from_raw_os_error(syscall::EOVERFLOW));
                    }

                    let bytes = self.executor.block_on(disk.read(block, block_bytes))?;
                    assert_eq!(bytes, block_bytes.len());
                    Ok(())
                };
                let bytes_read = block_read(self.offset, blksize, buf, read_block)?;

                self.offset += bytes_read as u64;
                Ok(bytes_read)
            }
        }

        partitionlib::get_partitions(
            &mut Device {
                disk,
                offset: 0,
                executor,
            },
            bs,
        )
        .ok()
        .flatten()
    }

    pub fn new(mut disk: T, executor: &impl ExecutorTrait) -> Self {
        Self {
            pt: Self::pt(&mut disk, executor),
            disk,
        }
    }

    pub fn disk(&self) -> &T {
        &self.disk
    }

    pub fn disk_mut(&mut self) -> &mut T {
        &mut self.disk
    }

    pub fn block_size(&self) -> u32 {
        self.disk.block_size()
    }

    pub fn size(&self) -> u64 {
        self.disk.size()
    }

    pub async fn read(
        &mut self,
        part_num: Option<usize>,
        block: u64,
        buf: &mut [u8],
    ) -> syscall::Result<usize> {
        if !(buf.len() as u64).is_multiple_of(u64::from(self.disk.block_size())) {
            return Err(Error::new(EINVAL));
        }

        if let Some(part_num) = part_num {
            let part = self
                .pt
                .as_ref()
                .ok_or(syscall::Error::new(EBADF))?
                .partitions
                .get(part_num)
                .ok_or(syscall::Error::new(EBADF))?;

            if block >= part.size {
                return Err(syscall::Error::new(EOVERFLOW));
            }

            let abs_block = part.start_lba + block;

            self.disk.read(abs_block, buf).await
        } else {
            self.disk.read(block, buf).await
        }
    }

    pub async fn write(
        &mut self,
        part_num: Option<usize>,
        block: u64,
        buf: &[u8],
    ) -> syscall::Result<usize> {
        if !(buf.len() as u64).is_multiple_of(u64::from(self.disk.block_size())) {
            return Err(Error::new(EINVAL));
        }

        let fence_part = part_num.and_then(|n| self.pt.as_ref().and_then(|pt| pt.partitions.get(n)));
        if !write_allowed(fence_part) {
            return Err(Error::new(EROFS));
        }

        if let Some(part_num) = part_num {
            let part = self
                .pt
                .as_ref()
                .ok_or(syscall::Error::new(EBADF))?
                .partitions
                .get(part_num)
                .ok_or(syscall::Error::new(EBADF))?;

            if block >= part.size {
                return Err(syscall::Error::new(EOVERFLOW));
            }

            let abs_block = part.start_lba + block;

            self.disk.write(abs_block, buf).await
        } else {
            self.disk.write(block, buf).await
        }
    }
}

pub struct DiskScheme<T> {
    inner: DiskSchemeInner<T>,
    state: SchemeState,
    socket: Socket,
}

impl<T: Disk> DiskScheme<T> {
    pub fn new(
        daemon: Option<daemon::Daemon>,
        scheme_name: String,
        disks: BTreeMap<u32, T>,
        executor: &impl ExecutorTrait,
    ) -> Self {
        assert!(scheme_name.starts_with("disk"));
        let socket = Socket::nonblock().expect("failed to create disk scheme");

        let mut inner = DiskSchemeInner {
            scheme_name,
            disks: disks
                .into_iter()
                .map(|(k, disk)| (k, DiskWrapper::new(disk, executor)))
                .collect(),
            handles: HandleMap::new(),
        };

        // A previous instance for the same device (unplug and replug) can leave its scheme registered: the dead
        // scheme stays in the namespace while another process still holds a handle on it (a disk scanner or
        // mounter opened it). Retry for a moment, then fall back to a numbered name (disk.xxx.1, .2, ...) so
        // the replugged device still appears instead of the driver dying with EEXIST.
        let base_name = inner.scheme_name.clone();
        let mut attempts = 0;
        let mut suffix = 0;
        loop {
            // register_scheme_inner consumes the root capability (it is closed even when the registration fails),
            // so every attempt needs its own fresh root handle: reusing one left the numbered fallback's root
            // handle dead (EBADF on ls and open).
            let cap_id = inner.scheme_root().expect("failed to get this scheme root");
            match register_scheme_inner(&socket, &inner.scheme_name, cap_id) {
                Ok(_) => break,
                Err(err) if err.errno == syscall::EEXIST && attempts < 20 => {
                    attempts += 1;
                    std::thread::sleep(std::time::Duration::from_millis(100));
                }
                Err(err) if err.errno == syscall::EEXIST && suffix < 32 => {
                    suffix += 1;
                    inner.scheme_name = format!("{base_name}.{suffix}");
                }
                Err(err) => {
                    eprintln!("failed to register disk scheme root {}: {err}", inner.scheme_name);
                    std::process::exit(1);
                }
            }
        }
        if suffix > 0 {
            eprintln!("disk scheme {base_name} is still held by a previous instance, registered as {}", inner.scheme_name);
        }


        if let Some(daemon) = daemon {
            daemon.ready();
        }

        Self {
            inner,
            state: SchemeState::new(),
            socket,
        }
    }

    pub fn event_handle(&self) -> &Fd {
        self.socket.inner()
    }

    /// Process pending and new requests.
    ///
    /// This needs to be called each time there is a new event on the scheme.
    pub async fn tick(&mut self) -> io::Result<()> {
        // Handle new scheme requests
        loop {
            let request = match self.socket.next_request(SignalBehavior::Interrupt) {
                Ok(Some(request)) => request,
                Ok(None) => {
                    // Scheme likely got unmounted
                    // TODO: return this to caller instead
                    std::process::exit(0);
                }
                Err(error) if error.errno == EWOULDBLOCK || error.errno == EAGAIN => break,
                Err(err) if err.errno == EINTR => continue,
                Err(err) => return Err(err.into()),
            };

            let response = match request.kind() {
                RequestKind::Call(call_request) => {
                    // TODO: Spawn a separate task for each scheme call. This would however require the
                    // use of a smarter buffer pool (or direct IO, or a buffer per fd) in order to do
                    // parallel IO. It might also require async-aware locks so that a close() is
                    // correctly ordered wrt IO on the same fd.
                    call_request
                        .handle_async(&mut self.inner, &mut self.state)
                        .await
                }
                RequestKind::SendFd(request) => Response::err(EOPNOTSUPP, request),
                RequestKind::RecvFd(request) => Response::err(EOPNOTSUPP, request),
                RequestKind::Cancellation(_cancellation_request) => {
                    // FIXME implement cancellation
                    continue;
                }
                RequestKind::MsyncMsg | RequestKind::MunmapMsg | RequestKind::MmapMsg => {
                    unreachable!()
                }
                RequestKind::OnClose { id } => {
                    self.inner.on_close(id);
                    continue;
                }
                RequestKind::OnDetach { .. } => continue,
            };
            self.socket
                .write_response(response, SignalBehavior::Restart)?;
        }

        Ok(())
    }
}

#[derive(Debug)]
enum Handle {
    List(Vec<u8>),       // entries
    Disk(u32),           // disk num
    Partition(u32, u32), // disk num, part num
    SchemeRoot,
}

struct DiskSchemeInner<T> {
    scheme_name: String,
    disks: BTreeMap<u32, DiskWrapper<T>>,
    handles: HandleMap<Handle>,
}

pub trait EventSource {
    async fn next(self: Pin<&mut Self>);
}

impl<Hw: executor::Hardware + 'static> EventSource for executor::ExternalEventHandle<Hw> {
    async fn next(self: Pin<&mut Self>) {
        let _ = self.next().await;
    }
}

pub trait ExecutorTrait {
    fn block_on<'a, O: 'a>(&self, fut: impl IntoFuture<Output = O> + 'a) -> O;
}

impl<Hw: executor::Hardware + 'static> ExecutorTrait for std::rc::Rc<executor::LocalExecutor<Hw>> {
    fn block_on<'a, O: 'a>(&self, fut: impl IntoFuture<Output = O> + 'a) -> O {
        executor::LocalExecutor::block_on(self, fut.into_future())
    }
}

pub struct FuturesExecutor;

impl ExecutorTrait for FuturesExecutor {
    fn block_on<'a, O: 'a>(&self, fut: impl IntoFuture<Output = O> + 'a) -> O {
        futures::executor::block_on(fut.into_future())
    }
}

pub struct TrivialExecutor;
impl ExecutorTrait for TrivialExecutor {
    fn block_on<'a, O: 'a>(&self, fut: impl IntoFuture<Output = O> + 'a) -> O {
        let mut fut = std::pin::pin!(fut.into_future());
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        loop {
            match fut.as_mut().poll(&mut cx) {
                Poll::Ready(v) => return v,
                Poll::Pending => {
                    log::warn!("TrivialExecutor: future wasn't trivial");
                    continue;
                }
            }
        }
    }
}

impl<T: Disk> DiskSchemeInner<T> {
    // Checks if any conflicting handles already exist
    fn check_locks(&self, disk_i: u32, part_i_opt: Option<u32>) -> Result<()> {
        for (_, handle) in self.handles.iter() {
            match handle {
                Handle::Disk(i) => {
                    if disk_i == *i {
                        return Err(Error::new(ENOLCK));
                    }
                }
                Handle::Partition(i, p) => {
                    if disk_i == *i {
                        match part_i_opt {
                            Some(part_i) => {
                                if part_i == *p {
                                    return Err(Error::new(ENOLCK));
                                }
                            }
                            None => {
                                return Err(Error::new(ENOLCK));
                            }
                        }
                    }
                }
                _ => (),
            }
        }
        Ok(())
    }
}

impl<T: Disk> SchemeAsync for DiskSchemeInner<T> {
    fn scheme_root(&mut self) -> Result<usize> {
        Ok(self.handles.insert(Handle::SchemeRoot))
    }
    async fn openat(
        &mut self,
        dirfd: usize,
        path_str: &str,
        flags: usize,
        _fcntl_flags: u32,
        ctx: &CallerCtx,
    ) -> Result<OpenResult> {
        if !matches!(self.handles.get(dirfd)?, Handle::SchemeRoot) {
            return Err(Error::new(EACCES));
        }

        if ctx.uid != 0 {
            return Err(Error::new(EACCES));
        }
        let path_str = path_str.trim_matches('/');

        let handle = if path_str.is_empty() {
            if flags & O_DIRECTORY == O_DIRECTORY || flags & O_STAT == O_STAT {
                let mut list = String::new();

                for (nsid, disk) in self.disks.iter() {
                    writeln!(list, "{nsid}").unwrap();

                    if disk.pt.is_none() {
                        continue;
                    }
                    for part_num in 0..disk.pt.as_ref().unwrap().partitions.len() {
                        writeln!(list, "{nsid}p{part_num}").unwrap();
                    }
                }

                Handle::List(list.into_bytes())
            } else {
                return Err(Error::new(EISDIR));
            }
        } else if let Some(guid) = path_str.strip_prefix("partuuid/") {
            // Hidden alias (not in the listing): the GPT partition with this GUID.
            let found = self.disks.iter().find_map(|(nsid, disk)| {
                let n = partition_by_guid(disk.pt.as_ref()?, guid)?;
                Some((*nsid, n as u32))
            });
            let Some((nsid, part_num)) = found else {
                return Err(Error::new(ENOENT));
            };
            self.check_locks(nsid, Some(part_num))?;
            Handle::Partition(nsid, part_num)
        } else if let Some(p_pos) = path_str.chars().position(|c| c == 'p') {
            let nsid_str = &path_str[..p_pos];

            if p_pos + 1 >= path_str.len() {
                return Err(Error::new(ENOENT));
            }
            let part_num_str = &path_str[p_pos + 1..];

            let nsid = nsid_str.parse::<u32>().or(Err(Error::new(ENOENT)))?;
            let part_num = part_num_str.parse::<u32>().or(Err(Error::new(ENOENT)))?;

            if let Some(disk) = self.disks.get(&nsid) {
                if disk
                    .pt
                    .as_ref()
                    .ok_or(Error::new(ENOENT))?
                    .partitions
                    .get(part_num as usize)
                    .is_some()
                {
                    self.check_locks(nsid, Some(part_num))?;

                    Handle::Partition(nsid, part_num)
                } else {
                    return Err(Error::new(ENOENT));
                }
            } else {
                return Err(Error::new(ENOENT));
            }
        } else {
            let nsid = path_str.parse::<u32>().or(Err(Error::new(ENOENT)))?;

            if self.disks.contains_key(&nsid) {
                self.check_locks(nsid, None)?;
                Handle::Disk(nsid)
            } else {
                return Err(Error::new(ENOENT));
            }
        };
        let id = self.handles.insert(handle);
        Ok(OpenResult::ThisScheme {
            number: id,
            flags: NewFdFlags::POSITIONED,
        })
    }
    async fn getdents<'buf>(
        &mut self,
        _id: usize,
        _buf: DirentBuf<&'buf mut [u8]>,
        _opaque_offset: u64,
    ) -> Result<DirentBuf<&'buf mut [u8]>> {
        // TODO
        Err(Error::new(EOPNOTSUPP))
    }

    async fn fstat(&mut self, id: usize, stat: &mut Stat, _ctx: &CallerCtx) -> Result<()> {
        match *self.handles.get(id)? {
            Handle::List(ref data) => {
                stat.st_mode = MODE_DIR;
                stat.st_size = data.len() as u64;
                Ok(())
            }
            Handle::Disk(number) => {
                let disk = self.disks.get_mut(&number).ok_or(Error::new(EBADF))?;
                stat.st_mode = MODE_FILE;
                stat.st_blocks = disk.disk().size() / u64::from(disk.block_size());
                stat.st_blksize = disk.block_size();
                stat.st_size = disk.size();
                Ok(())
            }
            Handle::Partition(disk_num, part_num) => {
                let disk = self.disks.get_mut(&disk_num).ok_or(Error::new(EBADF))?;
                let part = disk
                    .pt
                    .as_ref()
                    .ok_or(Error::new(EBADF))?
                    .partitions
                    .get(part_num as usize)
                    .ok_or(Error::new(EBADF))?;
                stat.st_mode = MODE_FILE;
                stat.st_size = part.size * u64::from(disk.block_size());
                stat.st_blocks = part.size;
                stat.st_blksize = disk.block_size();
                Ok(())
            }
            Handle::SchemeRoot => Err(Error::new(EBADF)),
        }
    }

    async fn fpath(&mut self, id: usize, buf: &mut [u8], _ctx: &CallerCtx) -> Result<usize> {
        FpathWriter::with(buf, &self.scheme_name, |w| {
            match *self.handles.get(id)? {
                Handle::List(_) => (),
                Handle::Disk(number) => {
                    write!(w, "{number}").unwrap();
                }
                Handle::Partition(disk_num, part_num) => {
                    write!(w, "{disk_num}p{part_num}").unwrap();
                }
                Handle::SchemeRoot => return Err(Error::new(EBADF)),
            }
            Ok(())
        })
    }

    async fn read(
        &mut self,
        id: usize,
        buf: &mut [u8],
        offset: u64,
        _fcntl_flags: u32,
        _ctx: &CallerCtx,
    ) -> Result<usize> {
        match *self.handles.get_mut(id)? {
            Handle::List(ref handle) => {
                let src = usize::try_from(offset)
                    .ok()
                    .and_then(|o| handle.get(o..))
                    .unwrap_or(&[]);
                let count = core::cmp::min(src.len(), buf.len());
                buf[..count].copy_from_slice(&src[..count]);
                Ok(count)
            }
            Handle::Disk(number) => {
                let disk = self.disks.get_mut(&number).ok_or(Error::new(EBADF))?;
                let block = offset / u64::from(disk.block_size());
                disk.read(None, block, buf).await
            }
            Handle::Partition(disk_num, part_num) => {
                let disk = self.disks.get_mut(&disk_num).ok_or(Error::new(EBADF))?;
                let block = offset / u64::from(disk.block_size());
                disk.read(Some(part_num as usize), block, buf).await
            }
            Handle::SchemeRoot => Err(Error::new(EBADF)),
        }
    }

    async fn write(
        &mut self,
        id: usize,
        buf: &[u8],
        offset: u64,
        _fcntl_flags: u32,
        _ctx: &CallerCtx,
    ) -> Result<usize> {
        match *self.handles.get_mut(id)? {
            Handle::List(_) => Err(Error::new(EBADF)),
            Handle::Disk(number) => {
                let disk = self.disks.get_mut(&number).ok_or(Error::new(EBADF))?;
                let block = offset / u64::from(disk.block_size());
                disk.write(None, block, buf).await
            }
            Handle::Partition(disk_num, part_num) => {
                let disk = self.disks.get_mut(&disk_num).ok_or(Error::new(EBADF))?;
                let block = offset / u64::from(disk.block_size());
                disk.write(Some(part_num as usize), block, buf).await
            }
            Handle::SchemeRoot => Err(Error::new(EBADF)),
        }
    }

    async fn fsize(&mut self, id: usize, _ctx: &CallerCtx) -> Result<u64> {
        Ok(match *self.handles.get_mut(id)? {
            Handle::List(ref handle) => handle.len() as u64,
            Handle::Disk(number) => {
                let disk = self.disks.get_mut(&number).ok_or(Error::new(EBADF))?;
                disk.size()
            }
            Handle::Partition(disk_num, part_num) => {
                let disk = self.disks.get_mut(&disk_num).ok_or(Error::new(EBADF))?;
                let part = disk
                    .pt
                    .as_ref()
                    .ok_or(Error::new(EBADF))?
                    .partitions
                    .get(part_num as usize)
                    .ok_or(Error::new(EBADF))?;

                part.size * u64::from(disk.block_size())
            }
            Handle::SchemeRoot => return Err(Error::new(EBADF)),
        })
    }
}

impl<D: Disk> DiskSchemeInner<D> {
    pub fn on_close(&mut self, id: usize) {
        let _handle = self.handles.remove(id);
        println!("removing handle: id: {}, {:?}", id, _handle);
    }
}

/// Regression tests for the fence at the wrapper level (a first version had it in `read`).
#[cfg(test)]
pub(crate) mod fence_wrapper_tests {
    use super::*;
    use std::cell::RefCell;
    use std::rc::Rc;

    pub const P6: &str = "9eb29ee4-3bd4-4c55-adef-066dbb81c6b6";
    pub const P1: &str = "11111111-2222-3333-4444-555555555555";

    #[derive(Clone, Default)]
    pub struct Mock(pub Rc<RefCell<Vec<u64>>>); // blocks written

    impl Disk for Mock {
        fn block_size(&self) -> u32 {
            512
        }
        fn size(&self) -> u64 {
            1 << 20
        }
        async fn read(&mut self, _block: u64, buffer: &mut [u8]) -> syscall::Result<usize> {
            buffer.fill(0xaa);
            Ok(buffer.len())
        }
        async fn write(&mut self, block: u64, buffer: &[u8]) -> syscall::Result<usize> {
            self.0.borrow_mut().push(block);
            Ok(buffer.len())
        }
    }

    pub fn part(start: u64, guid: &str) -> partitionlib::Partition {
        partitionlib::Partition {
            start_lba: start,
            size: 100,
            flags: None,
            name: None,
            uuid: Some(guid.parse().unwrap()),
        }
    }

    #[test]
    fn wrapper_fences_writes_not_reads() {
        // DISK_WRITE_ALLOW is read once per process: set it before the first write.
        unsafe { std::env::set_var("DISK_WRITE_ALLOW", P6) };
        let ex = TrivialExecutor;
        let log = Mock::default();
        let mut w = DiskWrapper {
            disk: log.clone(),
            pt: Some(PartitionTable {
                partitions: vec![part(1000, P1), part(2000, P6)],
                kind: partitionlib::PartitionTableKind::Gpt,
            }),
        };
        let buf = [1u8; 512];
        let mut rb = [0u8; 512];
        // reads are never fenced
        assert!(ex.block_on(w.read(Some(0), 0, &mut rb)).is_ok());
        assert!(ex.block_on(w.read(None, 0, &mut rb)).is_ok());
        // p6 allowed, p1 and the whole disk are not, and nothing reaches the disk for them
        assert!(ex.block_on(w.write(Some(1), 3, &buf)).is_ok());
        assert_eq!(*log.0.borrow(), vec![2003]);
        assert_eq!(ex.block_on(w.write(Some(0), 3, &buf)).unwrap_err().errno, EROFS);
        assert_eq!(ex.block_on(w.write(None, 3, &buf)).unwrap_err().errno, EROFS);
        assert_eq!(*log.0.borrow(), vec![2003]);

        // the ring wrapper has its own copy of the logic
        crate::ring::fence_ring_check(&log);
    }
}
