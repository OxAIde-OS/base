use std::collections::VecDeque;
use std::str;
use std::sync::{Arc, Mutex};

use audiod::{AudioChunk, HANDLE_BUFFER_SIZE, HW_BUFFER_SIZE};
use redox_scheme::scheme::SchemeSync;
use redox_scheme::{CallerCtx, OpenResult};
use scheme_utils::HandleMap;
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
            match handle {
                Handle::Audio { ref mut buffer } => {
                    let mut i = 0;
                    while i < mix_buffer.len() {
                        if let Some(sample) = buffer.pop_front() {
                            let left = (sample.0 as f32 * volume_factor) as i16;
                            let right = (sample.1 as f32 * volume_factor) as i16;
                            mix_buffer[i].0 = mix_buffer[i].0.saturating_add(left);
                            mix_buffer[i].1 = mix_buffer[i].1.saturating_add(right);
                        } else {
                            break;
                        }
                        i += 1;
                    }
                }
                _ => (),
            }
        }

        mix_buffer
    }
}

pub struct AudioScheme {
    pub inner: Arc<Mutex<AudioSchemeInner>>,
}

impl AudioScheme {
    pub fn new() -> Self {
        Self {
            inner: Arc::new(Mutex::new(AudioSchemeInner::new())),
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
                    Err(Error::new(EWOULDBLOCK))
                } else {
                    let mut i = 0;
                    while i + 4 <= buf.len() {
                        buffer.push_back((
                            (buf[i] as i16) | ((buf[i + 1] as i16) << 8),
                            (buf[i + 2] as i16) | ((buf[i + 3] as i16) << 8),
                        ));

                        i += 4;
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
                    if value >= 0 && value <= 100 {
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
}
