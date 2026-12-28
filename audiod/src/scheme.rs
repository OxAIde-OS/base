use std::collections::VecDeque;
use std::str;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};

use audiod::{AudioChunk, HANDLE_BUFFER_SIZE, HW_BUFFER_SIZE};
use redox_scheme::scheme::SchemeSync;
use redox_scheme::{CallerCtx, OpenResult};
use scheme_utils::HandleMap;
use syscall::dirent;
use syscall::error::{Error, Result, EACCES, EBADF, EBUSY, EINVAL, ENOENT, EWOULDBLOCK};
use syscall::schemev2::NewFdFlags;

enum Handle {
    Audio { buffer: VecDeque<(i16, i16)> },
    // TODO: move volume to audiohw:?
    // TODO: Use SYS_CALL to handle this better?
    Volume,
    /// A reader of the mixed output (the Bluetooth daemon): while one is
    /// open, audio goes there instead of the hardware.
    Sink,
    SchemeRoot,
}

/// Mixed chunks waiting for the sink reader (about 46 ms).
pub const SINK_QUEUE_CHUNKS: usize = 4;

pub struct AudioSchemeInner {
    handles: HandleMap<Handle>,
    volume: i32,
    /// The open sink handle and its queue of mixed chunks.
    pub sink: Option<(usize, VecDeque<AudioChunk>)>,
}

impl AudioSchemeInner {
    pub fn new() -> Self {
        Self {
            handles: HandleMap::new(),
            volume: 50,
            sink: None,
        }
    }

    pub fn buffer(&mut self) -> AudioChunk {
        let mut mix_buffer = [(0i16, 0i16); HW_BUFFER_SIZE];

        // Multiply each sample by the cube of volume divided by 100
        // This mimics natural perception of loudness
        let volume_factor = ((self.volume as f32) / 100.0).powi(3);
        for (_id, handle) in self.handles.iter_mut() {
            if let Handle::Audio { ref mut buffer } = handle {
                let mut i = 0;
                while i < mix_buffer.len() {
                    if let Some(sample) = buffer.pop_front() {
                        let left = (f32::from(sample.0) * volume_factor) as i16;
                        let right = (f32::from(sample.1) * volume_factor) as i16;
                        mix_buffer[i].0 = mix_buffer[i].0.saturating_add(left);
                        mix_buffer[i].1 = mix_buffer[i].1.saturating_add(right);
                    } else {
                        break;
                    }
                    i += 1;
                }
            }
        }

        mix_buffer
    }

    pub fn has_samples(&self) -> bool {
        self.handles
            .iter()
            .any(|(_, h)| matches!(h, Handle::Audio { buffer } if !buffer.is_empty()))
    }
}

#[derive(Clone)]
pub struct AudioScheme {
    /// to store the buffer
    pub inner: Arc<Mutex<AudioSchemeInner>>,
    /// to wake up output thread
    pub cvar: Arc<Condvar>,
    /// to allow waking up main thread
    pub has_blocked_writers: Arc<AtomicBool>,
}

impl AudioScheme {
    pub fn new() -> Self {
        Self {
            inner: Arc::new(Mutex::new(AudioSchemeInner::new())),
            cvar: Arc::new(Condvar::new()),
            has_blocked_writers: Arc::new(AtomicBool::new(false)),
        }
    }
}

impl SchemeSync for AudioScheme {
    fn scheme_root(&mut self) -> Result<usize> {
        let mut inner = self.inner.lock().unwrap();
        Ok(inner.handles.insert(Handle::SchemeRoot))
    }
    fn openat(
        &mut self,
        dirfd: usize,
        path: &str,
        _flags: usize,
        _fcntl_flags: u32,
        _ctx: &CallerCtx,
    ) -> Result<OpenResult> {
        let mut inner = self.inner.lock().unwrap();

        if !matches!(inner.handles.get(dirfd)?, Handle::SchemeRoot) {
            return Err(Error::new(EACCES));
        }

        let (handle, flags) = match path.trim_matches('/') {
            "" => (
                Handle::Audio {
                    buffer: VecDeque::new(),
                },
                NewFdFlags::empty(),
            ),
            "volume" => (Handle::Volume, NewFdFlags::POSITIONED),
            "sink" => {
                if inner.sink.is_some() {
                    return Err(Error::new(EBUSY));
                }
                (Handle::Sink, NewFdFlags::empty())
            }
            _ => return Err(Error::new(ENOENT)),
        };

        let is_sink = matches!(handle, Handle::Sink);
        let id = inner.handles.insert(handle);
        if is_sink {
            inner.sink = Some((id, VecDeque::new()));
        }

        Ok(OpenResult::ThisScheme { number: id, flags })
    }

    fn read(
        &mut self,
        id: usize,
        buf: &mut [u8],
        off: u64,
        _flags: u32,
        _ctx: &CallerCtx,
    ) -> Result<usize> {
        let mut inner = self.inner.lock().unwrap();

        //TODO: check flags for readable
        match inner.handles.get_mut(id)? {
            Handle::Audio { buffer: _ } => {
                //TODO: audio input?
                Err(Error::new(EBADF))
            }
            Handle::Volume => {
                let Ok(off) = usize::try_from(off) else {
                    return Ok(0);
                };
                //TODO: should we allocate every time?
                let bytes = format!("{}", inner.volume).into_bytes();
                let src = bytes.get(off..).unwrap_or(&[]);
                let len = src.len().min(buf.len());
                buf[..len].copy_from_slice(&src[..len]);

                Ok(len)
            }
            Handle::Sink => {
                // Whole chunks only; EWOULDBLOCK (retried) until one is mixed.
                let Some((_, queue)) = inner.sink.as_mut() else {
                    return Err(Error::new(EBADF));
                };
                let chunk_bytes = std::mem::size_of::<AudioChunk>();
                if buf.len() < chunk_bytes {
                    return Err(Error::new(EINVAL));
                }
                let Some(chunk) = queue.pop_front() else {
                    return Err(Error::new(EWOULDBLOCK));
                };
                for (i, (l, r)) in chunk.iter().enumerate() {
                    buf[i * 4..i * 4 + 2].copy_from_slice(&l.to_le_bytes());
                    buf[i * 4 + 2..i * 4 + 4].copy_from_slice(&r.to_le_bytes());
                }
                Ok(chunk_bytes)
            }
            Handle::SchemeRoot => Err(Error::new(EBADF)),
        }
    }

    fn on_close(&mut self, id: usize) {
        let mut inner = self.inner.lock().unwrap();
        if inner.sink.as_ref().map(|s| s.0) == Some(id) {
            inner.sink = None;
        }
        inner.handles.remove(id);
    }

    fn write(
        &mut self,
        id: usize,
        buf: &[u8],
        offset: u64,
        _flags: u32,
        _ctx: &CallerCtx,
    ) -> Result<usize> {
        let mut inner = self.inner.lock().unwrap();

        //TODO: check flags for writable
        match inner.handles.get_mut(id)? {
            Handle::Audio { ref mut buffer } => {
                if buffer.len() >= HANDLE_BUFFER_SIZE {
                    self.has_blocked_writers.store(true, Ordering::Release);
                    Err(Error::new(EWOULDBLOCK))
                } else {
                    let mut i = 0;
                    while i + 4 <= buf.len() {
                        buffer.push_back((
                            i16::from(buf[i]) | (i16::from(buf[i + 1]) << 8),
                            i16::from(buf[i + 2]) | (i16::from(buf[i + 3]) << 8),
                        ));

                        i += 4;
                    }

                    if i > 0 {
                        self.cvar.notify_one();
                    }

                    Ok(i)
                }
            }
            Handle::Volume => {
                //TODO: support other offsets?
                if offset == 0 {
                    let value = str::from_utf8(buf)
                        .map_err(|_| Error::new(EINVAL))?
                        .trim()
                        .parse::<i32>()
                        .map_err(|_| Error::new(EINVAL))?;
                    if (0..=100).contains(&value) {
                        inner.volume = value;
                        Ok(buf.len())
                    } else {
                        Err(Error::new(EINVAL))
                    }
                } else {
                    // EOF
                    Ok(0)
                }
            }
            Handle::Sink => Err(Error::new(EBADF)),
            Handle::SchemeRoot => Err(Error::new(EBADF)),
        }
    }

    fn fstat(&mut self, id: usize, stat: &mut syscall::Stat, _ctx: &CallerCtx) -> Result<()> {
        let inner = self.inner.lock().unwrap();
        match inner.handles.get(id)? {
            Handle::Audio { .. } | Handle::SchemeRoot => {
                stat.st_mode = syscall::MODE_DIR | 0o666;
                stat.st_size = 0;
            }
            Handle::Volume => {
                stat.st_mode = syscall::MODE_FILE | 0o666;
                stat.st_size = format!("{}", inner.volume).len() as u64;
            }
            Handle::Sink => {
                stat.st_mode = syscall::MODE_FILE | 0o666;
                stat.st_size = 0;
            }
        }
        Ok(())
    }

    fn ftruncate(&mut self, id: usize, _len: u64, _ctx: &CallerCtx) -> Result<()> {
        let inner = self.inner.lock().unwrap();
        match inner.handles.get(id)? {
            Handle::Volume => Ok(()),
            _ => Err(Error::new(EBADF)),
        }
    }

    fn getdents<'buf>(
        &mut self,
        id: usize,
        mut buf: dirent::DirentBuf<&'buf mut [u8]>,
        opaque_offset: u64,
    ) -> Result<dirent::DirentBuf<&'buf mut [u8]>> {
        let inner = self.inner.lock().unwrap();
        if !matches!(
            inner.handles.get(id)?,
            Handle::SchemeRoot | Handle::Audio { buffer: _ }
        ) {
            return Err(Error::new(syscall::ENOTDIR));
        }

        const ENTRIES: &[(&str, dirent::DirentKind)] = &[("volume", dirent::DirentKind::Regular)];

        let Ok(offset) = usize::try_from(opaque_offset) else {
            return Ok(buf);
        };

        for (i, &(name, kind)) in ENTRIES.iter().enumerate().skip(offset) {
            match buf.entry(dirent::DirEntry {
                inode: (i + 1) as u64,
                next_opaque_id: (i + 1) as u64,
                kind,
                name,
            }) {
                Ok(()) => {}
                Err(_) if i > 0 => break,
                Err(err) => return Err(err),
            }
        }

        Ok(buf)
    }
}
