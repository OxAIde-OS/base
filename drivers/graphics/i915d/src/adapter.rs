//! driver-graphics adapter over the driver's own DRM device: Redox's display
//! scheme, VT switching and inputd stay as they are; modesetting and
//! buffers go through DRM ioctls on one master file.
//!
//! - CRTCs and connectors mirror DRM's (GETRESOURCES, GETCONNECTOR).
//! - Dumb buffers are DRM dumb buffers, mapped with lkpi_dev_mmap.
//! - set_crtc records the mode; set_plane programs the CRTC with SETCRTC
//!   when its mode or connectors change, with a page flip when only the fb
//!   changes (see `flip`), and otherwise reports damage with DIRTYFB (which
//!   is how i915 learns to flush CPU writes for scanout).

use std::collections::HashMap;
use std::mem::size_of;
use std::sync::Arc;

use driver_graphics::kms::connector::{KmsConnectorDriver, KmsConnectorStatus};
use driver_graphics::kms::crtc::{KmsCrtc, KmsCrtcDriver, KmsCrtcState};
use driver_graphics::kms::objects::{KmsObjectId, KmsObjects};
use driver_graphics::kms::plane::{KmsPlane, KmsPlaneDriver, KmsPlaneState};
use driver_graphics::{Buffer, Damage, DumbBufferConfig, Framebuffer, GraphicsAdapter};
use drm_sys::{
    drm_clip_rect, drm_mode_card_res, drm_mode_create_dumb, drm_mode_crtc, drm_mode_cursor2, drm_mode_destroy_dumb,
    drm_mode_fb_cmd, drm_mode_fb_dirty_cmd, drm_mode_get_connector, drm_mode_get_encoder,
    drm_mode_map_dumb, drm_mode_modeinfo,
};
use syscall::{Error, EIO};

use crate::drm::{nr, DrmFile, Errno};

fn err(e: Errno) -> Error {
    Error::new(if e < 0 { -e } else { EIO })
}

#[derive(Debug)]
pub struct Connector {
    drm_id: u32,
}

impl KmsConnectorDriver for Connector {
    type State = ();
}

#[derive(Debug)]
pub struct Crtc {
    drm_id: u32,
}

impl KmsCrtcDriver for Crtc {
    type State = ();
}

/// The primary plane of the CRTC with this DRM id.
#[derive(Debug)]
pub struct Plane {
    crtc_drm_id: u32,
    /// The CRTC's hardware cursor (64x64 ARGB), driven with MODE_CURSOR2:
    /// moving the pointer only moves the plane, the desktop is not redrawn.
    cursor: bool,
}

impl KmsPlaneDriver for Plane {
    type State = ();
}

/// A dumb buffer's CPU mapping, shared by the buffer and its framebuffers.
#[derive(Debug)]
pub struct Mapping {
    drm: Arc<DrmFile>,
    ptr: *mut u8,
    size: usize,
}

unsafe impl Send for Mapping {}
unsafe impl Sync for Mapping {}

impl Mapping {
    /// Write the CPU cache lines of [offset, offset + len) back to memory.
    ///
    /// i915 scans out of RAM without snooping the CPU caches and expects
    /// dumb buffers to be mapped write-combining; ours are write-back (Redox
    /// gives no uncached mapping of RAM), so clients' drawing sits in the
    /// cache and only reached the panel as lines got evicted.
    fn flush(&self, offset: usize, len: usize) {
        let end = (offset + len).min(self.size);
        let mut a = (self.ptr as usize + offset.min(end)) & !63;
        let stop = self.ptr as usize + end;
        while a < stop {
            unsafe { core::arch::x86_64::_mm_clflush(a as *const u8) };
            a += 64;
        }
        unsafe { core::arch::x86_64::_mm_mfence() };
    }
}

impl Drop for Mapping {
    fn drop(&mut self) {
        self.drm.munmap(self.ptr);
    }
}

/// The `DumbBuffer`s standing for each GEM handle of the KMS file. A dma-buf imported twice gets the same handle
/// both times (PRIME returns the existing one), so the handle is destroyed once, by the first of them to drop (as
/// before); the others skip it instead of failing with EINVAL. A generation tells a buffer of a handle number that
/// was destroyed and has been handed out again apart from the one that destroyed it.
#[derive(Debug, Default)]
pub struct HandleRefs(std::sync::Mutex<(u64, HashMap<u32, HandleRef>)>);

#[derive(Debug)]
struct HandleRef {
    gen: u64,
    live: u32,
    destroyed: bool,
}

impl HandleRefs {
    /// Register a buffer for `handle`; returns its generation.
    fn add(&self, handle: u32) -> u64 {
        let mut g = self.0.lock().unwrap();
        if let Some(r) = g.1.get_mut(&handle) {
            if !r.destroyed {
                r.live += 1;
                return r.gen;
            }
        }
        g.0 += 1;
        let gen = g.0;
        g.1.insert(handle, HandleRef { gen, live: 1, destroyed: false });
        gen
    }

    /// True when the caller must destroy the handle: this is the first buffer of its generation to drop.
    fn release(&self, handle: u32, gen: u64) -> bool {
        let mut g = self.0.lock().unwrap();
        let Some(r) = g.1.get_mut(&handle) else { return false };
        if r.gen != gen {
            return false;
        }
        let destroy = !r.destroyed;
        r.destroyed = true;
        r.live -= 1;
        if r.live == 0 {
            g.1.remove(&handle);
        }
        destroy
    }
}

#[derive(Debug)]
pub struct DumbBuffer {
    drm: Arc<DrmFile>,
    refs: Arc<HandleRefs>,
    gen: u64,
    handle: u32,
    width: u32,
    height: u32,
    pitch: u32,
    size: usize,
    map: Arc<Mapping>,
}

unsafe impl Send for DumbBuffer {}
unsafe impl Sync for DumbBuffer {}

impl Buffer for DumbBuffer {
    fn size(&self) -> usize {
        self.size
    }
}

impl Drop for DumbBuffer {
    fn drop(&mut self) {
        if !self.refs.release(self.handle, self.gen) {
            return;
        }
        let mut dd = drm_mode_destroy_dumb { handle: self.handle };
        if let Err(e) = self.drm.ioctl(nr::MODE_DESTROY_DUMB, &mut dd) {
            log::warn!("i915d: DESTROY_DUMB {}: {e}", self.handle);
        }
    }
}

#[derive(Debug)]
pub struct DrmFb {
    drm: Arc<DrmFile>,
    fb_id: u32,
    /// The buffer's GEM handle (a cursor image is set by handle).
    handle: u32,
    map: Arc<Mapping>,
    pitch: u32,
    /// What a client reported as changed (DIRTYFB) for the next flip to this fb (cleared by that flip):
    /// None = nothing reported, so assume all of it; Some(Some(d)) = the rows of `d` only.
    dirty: std::sync::Mutex<Option<Option<Damage>>>,
}

fn damage_union(a: Damage, b: Damage) -> Damage {
    if a.width == 0 || a.height == 0 {
        return b;
    }
    if b.width == 0 || b.height == 0 {
        return a;
    }
    let (x, y) = (a.x.min(b.x), a.y.min(b.y));
    let (x2, y2) = ((a.x + a.width).max(b.x + b.width), (a.y + a.height).max(b.y + b.height));
    Damage { x, y, width: x2 - x, height: y2 - y }
}

impl Framebuffer for DrmFb {}

impl Drop for DrmFb {
    fn drop(&mut self) {
        let mut id = self.fb_id;
        if let Err(e) = self.drm.ioctl(nr::MODE_RMFB, &mut id) {
            log::warn!("i915d: RMFB {}: {e}", self.fb_id);
        }
    }
}

/// What a CRTC was last programmed with.
#[derive(Debug, Default, Clone, PartialEq)]
struct CrtcHw {
    fb_id: u32,
    mode: Option<[u8; size_of::<drm_mode_modeinfo>()]>,
    connectors: Vec<u32>,
}

/// DRM_IOCTL_MODE_PAGE_FLIP argument (struct drm_mode_crtc_page_flip).
#[repr(C)]
#[derive(Default)]
struct PageFlip {
    crtc_id: u32,
    fb_id: u32,
    flags: u32,
    reserved: u32,
    user_data: u64,
}

const DRM_MODE_PAGE_FLIP_EVENT: u32 = 1;
const DRM_EVENT_FLIP_COMPLETE: u32 = 2;
/// LinuxKPI errno values (FreeBSD numbering).
const LK_EAGAIN: i32 = 35;
const LK_EBUSY: i32 = 16;
const LK_ENOMEM: i32 = 12;
/// A flip that has not completed after this long is given up on.
const FLIP_TIMEOUT: std::time::Duration = std::time::Duration::from_millis(250);
/// Flip statistics are logged every this many flips.
const FLIP_STATS_EVERY: u32 = 600;

/// Page flip accounting, for the per-frame cost on hardware.
#[derive(Debug, Default)]
struct FlipStats {
    n: u32,
    queue: std::time::Duration,
    wait: std::time::Duration,
    wait_max: std::time::Duration,
    /// Time spent flushing a new fb's mapping before a flip.
    flush: std::time::Duration,
}

#[derive(Debug)]
struct CrtcWant {
    mode: Option<drm_mode_modeinfo>,
    connectors: Vec<u32>,
}

#[derive(Debug)]
pub struct DrmAdapter {
    drm: Arc<DrmFile>,
    handle_refs: Arc<HandleRefs>,
    name: &'static [u8],
    desc: &'static [u8],
    unique: String,
    min_max: (u32, u32, u32, u32),
    /// Last real probe per connector: GETCONNECTOR with count_modes == 0 re-probes (DPCD/AUX reads, tens of ms
    /// each, spinning a CPU); clients poll it, so repeat probes within PROBE_MIN_INTERVAL reuse the cached state.
    last_probe: std::collections::HashMap<u32, std::time::Instant>,
    want: HashMap<u32, CrtcWant>,
    hw: HashMap<u32, CrtcHw>,
    /// CRTCs with a page flip queued whose completion event has not been read.
    pending: HashMap<u32, std::time::Instant>,
    /// Flip-complete events read from the shared DRM file, per CRTC (user_data), not yet claimed by that CRTC's waiter.
    flip_done: std::collections::HashSet<u32>,
    /// Page flips on; cleared by I915D_NO_PAGEFLIP or after a flip failed.
    page_flip: bool,
    stats: FlipStats,
    crtc_order: Vec<u32>,
    vblank_diag_done: bool,
    flips_total: u64,
    events_read: u64,
    flip_failures: u32,
    enomem_logs: u32,
}

fn mode_bytes(m: &drm_mode_modeinfo) -> [u8; size_of::<drm_mode_modeinfo>()] {
    unsafe { std::mem::transmute_copy(m) }
}

impl DrmAdapter {
    /// Open the device node as the display's master.
    pub fn new(node: &str, name: &'static [u8], desc: &'static [u8], unique: String) -> Result<Self, Errno> {
        let drm = Arc::new(DrmFile::open(node)?);
        // The first opener is master already; be explicit.
        let _ = drm.ioctl_none(nr::SET_MASTER);
        Ok(DrmAdapter {
            drm,
            handle_refs: Arc::default(),
            name,
            desc,
            unique,
            min_max: (0, 8192, 0, 8192),
            last_probe: Default::default(),
            want: HashMap::new(),
            hw: HashMap::new(),
            pending: HashMap::new(),
            flip_done: Default::default(),
            page_flip: std::env::var_os("I915D_NO_PAGEFLIP").is_none(),
            stats: FlipStats::default(),
            crtc_order: Vec::new(),
            vblank_diag_done: false,
            flips_total: 0,
            events_read: 0,
            flip_failures: 0,
            enomem_logs: 0,
        })
    }

    fn resources(&mut self) -> Result<(Vec<u32>, Vec<u32>), Errno> {
        let mut res: drm_mode_card_res = unsafe { std::mem::zeroed() };
        self.drm.ioctl(nr::MODE_GETRESOURCES, &mut res)?;
        let mut crtcs = vec![0u32; res.count_crtcs as usize];
        let mut conns = vec![0u32; res.count_connectors as usize];
        let mut encs = vec![0u32; res.count_encoders as usize];
        let mut fbs = vec![0u32; res.count_fbs as usize];
        res.crtc_id_ptr = crtcs.as_mut_ptr() as u64;
        res.connector_id_ptr = conns.as_mut_ptr() as u64;
        res.encoder_id_ptr = encs.as_mut_ptr() as u64;
        res.fb_id_ptr = fbs.as_mut_ptr() as u64;
        self.drm.ioctl(nr::MODE_GETRESOURCES, &mut res)?;
        crtcs.truncate(res.count_crtcs as usize);
        conns.truncate(res.count_connectors as usize);
        self.min_max = (res.min_width, res.max_width, res.min_height, res.max_height);
        Ok((crtcs, conns))
    }

    /// GETCONNECTOR, the libdrm way: count (which makes the driver probe), then fetch.
    fn connector(&self, id: u32) -> Result<(drm_mode_get_connector, Vec<drm_mode_modeinfo>, Vec<u32>), Errno> {
        loop {
            let mut gc: drm_mode_get_connector = unsafe { std::mem::zeroed() };
            gc.connector_id = id;
            self.drm.ioctl(nr::MODE_GETCONNECTOR, &mut gc)?;
            let mut modes = vec![unsafe { std::mem::zeroed::<drm_mode_modeinfo>() }; gc.count_modes as usize];
            let mut encs = vec![0u32; gc.count_encoders as usize];
            let (nmodes, nencs) = (gc.count_modes, gc.count_encoders);
            gc.modes_ptr = modes.as_mut_ptr() as u64;
            gc.encoders_ptr = encs.as_mut_ptr() as u64;
            gc.count_props = 0;
            self.drm.ioctl(nr::MODE_GETCONNECTOR, &mut gc)?;
            if gc.count_modes > nmodes || gc.count_encoders > nencs {
                continue; // changed in between: again
            }
            modes.truncate(gc.count_modes as usize);
            encs.truncate(gc.count_encoders as usize);
            return Ok((gc, modes, encs));
        }
    }

    fn encoder_crtcs(&self, enc: u32) -> u32 {
        let mut ge: drm_mode_get_encoder = unsafe { std::mem::zeroed() };
        ge.encoder_id = enc;
        self.drm.ioctl(nr::MODE_GETENCODER, &mut ge).map_or(0, |()| ge.possible_crtcs)
    }

    /// The hardware cursor: a new image (damage None) is flushed to RAM
    /// and set with its hotspot; otherwise only the position changes.
    fn set_cursor_plane(
        &mut self,
        crtc: u32,
        plane: &KmsPlane<Self>,
        state: KmsPlaneState<Self>,
        damage: Option<Damage>,
    ) -> syscall::Result<()> {
        const DRM_MODE_CURSOR_BO: u32 = 1;
        const DRM_MODE_CURSOR_MOVE: u32 = 2;
        let mut c: drm_mode_cursor2 = unsafe { std::mem::zeroed() };
        c.crtc_id = crtc;
        c.x = state.crtc_rect.x;
        c.y = state.crtc_rect.y;
        c.flags = DRM_MODE_CURSOR_MOVE;
        if damage.is_none() || state.fb.is_none() {
            c.flags |= DRM_MODE_CURSOR_BO;
            if let Some(fb) = state.fb.as_ref() {
                fb.driver_data.map.flush(0, fb.height as usize * fb.driver_data.pitch as usize);
                c.handle = fb.driver_data.handle;
                c.width = fb.width;
                c.height = fb.height;
                if let Some((hx, hy)) = state.hotspot {
                    c.hot_x = hx;
                    c.hot_y = hy;
                }
            }
        }
        if let Err(e) = self.drm.ioctl(nr::MODE_CURSOR2, &mut c) {
            log::warn!("i915d: CURSOR2 on CRTC {crtc}: {e}");
            return Err(err(e));
        }
        *plane.state.lock().unwrap() = state;
        Ok(())
    }

    /// Diagnostics for a missing vblank/flip event: the hardware frame
    /// counter, how many interrupts the driver got, and whether a vblank
    /// wait (which needs the vblank interrupt) completes.
    fn vblank_diag(&mut self, crtc: u32, tag: &str) {
        use std::sync::atomic::Ordering;
        let seq = |s: &Self| {
            // struct drm_crtc_get_sequence { u32 crtc_id, active; u64 sequence; s64 sequence_ns; }
            let mut g = [0u64; 3];
            g[0] = u64::from(crtc);
            s.drm.ioctl(0x3b, &mut g).map(|()| (g[0] >> 32, g[1])).map_err(|e| e)
        };
        let irqs0 = crate::pci::IRQ_FIRES.load(Ordering::Relaxed);
        let s0 = seq(self);
        let index = self.crtc_order.iter().position(|&c| c == crtc).unwrap_or(0) as u64;
        // union drm_wait_vblank: request { u32 type, sequence; unsigned long signal }, reply { u32 type, sequence; long tval_sec, tval_usec }
        let mut w = [0u64; 3];
        w[0] = 1 /* _DRM_VBLANK_RELATIVE */ | (index << 1) | (1u64 << 32);
        let t0 = std::time::Instant::now();
        let wr = self.drm.ioctl(0x3a, &mut w);
        let wt = t0.elapsed();
        let s1 = seq(self);
        // The same wait as an event (_DRM_VBLANK_EVENT): does a vblank event reach read()?
        let mut we = [0u64; 3];
        we[0] = 1 | (index << 1) | 0x0400_0000 | (1u64 << 32);
        we[1] = 0xD1A6;
        let wer = self.drm.ioctl(0x3a, &mut we);
        std::thread::sleep(std::time::Duration::from_millis(60));
        let mut ebuf = [0u8; 256];
        let er = self.drm.read(&mut ebuf);
        log::info!(
            "i915d: vblank diag [{tag}] WAIT_VBLANK|EVENT {wer:?}, read after 60 ms: {er:?} {:02x?}",
            &ebuf[..er.as_ref().map_or(0, |n| (*n).min(40))]
        );
        let irqs1 = crate::pci::IRQ_FIRES.load(Ordering::Relaxed);
        log::info!(
            "i915d: vblank diag [{tag}] CRTC {crtc} (index {index}): seq {s0:?} -> {s1:?} (active, sequence); WAIT_VBLANK {wr:?} in {wt:?} (reply seq {}); irqs {irqs0} -> {irqs1}",
            w[0] >> 32
        );
    }

    /// Read the DRM file's events; true once the flip pending on `crtc` has completed.
    fn read_flip_events(&mut self, crtc: u32) -> bool {
        self.drain_events();
        self.flip_done.remove(&crtc)
    }

    /// Read every queued event; a flip-complete event marks the CRTC named
    /// by its user_data (both outputs share this one file).
    fn drain_events(&mut self) {
        let mut buf = [0u8; 256];
        loop {
            match self.drm.read(&mut buf) {
                Ok(0) => break,
                Ok(n) => {
                    // struct drm_event { u32 type, length }, then (for
                    // vblank/flip events) u64 user_data, tv_sec, tv_usec,
                    // sequence, crtc_id.
                    let mut off = 0;
                    while off + 8 <= n {
                        let ty = u32::from_ne_bytes(buf[off..off + 4].try_into().unwrap());
                        let len = (u32::from_ne_bytes(buf[off + 4..off + 8].try_into().unwrap()) as usize).max(8);
                        let ud0 = if off + 16 <= n { u64::from_ne_bytes(buf[off + 8..off + 16].try_into().unwrap()) } else { 0 };
                        log::debug!("i915d: DRM event type {ty} len {len} user_data {ud0:#x}");
                        self.events_read += 1;
                        if ty == DRM_EVENT_FLIP_COMPLETE && off + 16 <= n {
                            let ud = u64::from_ne_bytes(buf[off + 8..off + 16].try_into().unwrap());
                            self.flip_done.insert(ud as u32);
                        }
                        off += len;
                    }
                }
                Err(e) if e == -LK_EAGAIN || e == -11 => break,
                Err(e) => {
                    log::warn!("i915d: reading DRM events: {e}");
                    break;
                }
            }
        }
    }

    /// Wait for the flip pending on `crtc` (bounded). False if it never
    /// completed, which turns page flips off.
    fn wait_flip(&mut self, crtc: u32) -> bool {
        let Some(since) = self.pending.get(&crtc).copied() else { return true };
        let t0 = std::time::Instant::now();
        loop {
            if self.read_flip_events(crtc) {
                break;
            }
            if since.elapsed() > FLIP_TIMEOUT {
                self.vblank_diag(crtc, "flip timeout");
                let late = self.read_flip_events(crtc);
                log::warn!("i915d: flip event after the diagnostics: {late}");
                log::warn!("i915d: page flip on CRTC {crtc} did not complete in {FLIP_TIMEOUT:?}; page flips off");
                self.page_flip = false;
                self.pending.remove(&crtc);
                return false;
            }
            std::thread::sleep(std::time::Duration::from_micros(250));
        }
        self.pending.remove(&crtc);
        let w = t0.elapsed();
        self.stats.wait += w;
        self.stats.wait_max = self.stats.wait_max.max(w);
        true
    }

    /// Queue a flip to `fb_id` (same mode and connectors); false if the
    /// caller has to SETCRTC instead.
    fn flip(&mut self, crtc: u32, fb_id: u32) -> bool {
        if !self.page_flip || !self.wait_flip(crtc) {
            return false;
        }
        // An event left over from a flip we gave up on must not count for this one.
        self.drain_events();
        self.flip_done.remove(&crtc);
        let t0 = std::time::Instant::now();
        let mut tries = 0;
        loop {
            let mut pf = PageFlip { crtc_id: crtc, fb_id, flags: DRM_MODE_PAGE_FLIP_EVENT, reserved: 0, user_data: u64::from(crtc) };
            match self.drm.ioctl(nr::MODE_PAGE_FLIP, &mut pf) {
                Ok(()) => break,
                Err(e) if e == -LK_EBUSY && tries == 0 => {
                    // A flip we did not see complete: wait for it, once.
                    tries += 1;
                    self.pending.insert(crtc, std::time::Instant::now());
                    if !self.wait_flip(crtc) {
                        return false;
                    }
                }
                Err(e) if e == -LK_ENOMEM && tries < 2 => {
                    // Seen on the SP3 after ~100 s of flips. Events we never read would use up the file's event
                    // space (the driver says ENOMEM then); read what is queued and try once more.
                    tries += 2;
                    let before = self.events_read;
                    self.drain_events();
                    if self.enomem_logs < 5 {
                        self.enomem_logs += 1;
                        log::warn!(
                            "i915d: PAGE_FLIP on CRTC {crtc}: ENOMEM after {} flips queued, {} events read ({} just now); retrying once",
                            self.flips_total,
                            self.events_read,
                            self.events_read - before
                        );
                    }
                    std::thread::sleep(std::time::Duration::from_millis(2));
                }
                Err(e) => {
                    // This frame goes through SETCRTC; flips stay on unless they keep failing.
                    self.flip_failures += 1;
                    if self.flip_failures <= 5 || self.flip_failures % 100 == 0 {
                        log::warn!("i915d: PAGE_FLIP on CRTC {crtc} failed ({e}), {} failures in a row; this frame uses SETCRTC", self.flip_failures);
                    }
                    if self.flip_failures >= 50 {
                        log::warn!("i915d: PAGE_FLIP keeps failing; page flips off");
                        self.page_flip = false;
                    }
                    return false;
                }
            }
        }
        self.flip_failures = 0;
        self.flips_total += 1;
        self.pending.insert(crtc, std::time::Instant::now());
        self.stats.queue += t0.elapsed();
        self.stats.n += 1;
        if self.stats.n >= FLIP_STATS_EVERY {
            let s = std::mem::take(&mut self.stats);
            log::info!(
                "i915d: {} page flips: queue {:?} avg, wait for the previous flip {:?} avg, {:?} max, fb flush {:?} avg",
                s.n,
                s.queue / s.n,
                s.wait / s.n,
                s.wait_max,
                s.flush / s.n
            );
        }
        true
    }

    fn program(&mut self, crtc: u32, fb_id: u32, want_mode: Option<drm_mode_modeinfo>, connectors: Vec<u32>) -> syscall::Result<()> {
        let mode = if fb_id == 0 { None } else { want_mode };
        let next = CrtcHw {
            fb_id: if mode.is_some() { fb_id } else { 0 },
            mode: mode.as_ref().map(mode_bytes),
            connectors: if mode.is_some() { connectors } else { Vec::new() },
        };
        if self.hw.get(&crtc) == Some(&next) {
            return Ok(());
        }
        if mode.is_none() && !self.hw.contains_key(&crtc) {
            // Never programmed by us: whatever the firmware set up (the boot
            // framebuffer vesad draws into) stays on screen until there is
            // something to replace it with, instead of going dark.
            return Ok(());
        }
        let is_flip = self.hw.get(&crtc).is_some_and(|h| h.mode == next.mode && h.connectors == next.connectors);
        if !is_flip {
            log::info!(
                "i915d: SETCRTC CRTC {crtc}: fb {}, mode {:?}, connectors {:?}",
                next.fb_id,
                mode.as_ref().map(|m| (m.hdisplay, m.vdisplay, m.vrefresh)),
                next.connectors
            );
        }
        if is_flip && next.fb_id != 0 && self.flip(crtc, next.fb_id) {
            log::debug!("i915d: CRTC {crtc}: page flip to fb {}", next.fb_id);
            self.hw.insert(crtc, next);
            return Ok(());
        }
        // A modeset must not race a queued flip.
        self.wait_flip(crtc);
        let mut sc: drm_mode_crtc = unsafe { std::mem::zeroed() };
        sc.crtc_id = crtc;
        if let Some(m) = mode {
            sc.fb_id = next.fb_id;
            sc.set_connectors_ptr = next.connectors.as_ptr() as u64;
            sc.count_connectors = next.connectors.len() as u32;
            sc.mode = m;
            sc.mode_valid = 1;
        }
        if let Err(e) = self.drm.ioctl(nr::MODE_SETCRTC, &mut sc) {
            log::warn!("i915d: SETCRTC on CRTC {crtc} failed: {e}");
            return Err(err(e));
        }
        // A page flip (same mode and connectors, another framebuffer) is the
        // per-frame case under GPU compositing: debug only.
        let flip = self.hw.get(&crtc).is_some_and(|h| h.mode == next.mode && h.connectors == next.connectors);
        if flip {
            log::debug!("i915d: CRTC {crtc}: flip to fb {}", next.fb_id);
            self.hw.insert(crtc, next);
            return Ok(());
        }
        if mode.is_some() && !self.vblank_diag_done {
            self.vblank_diag_done = true;
            self.vblank_diag(crtc, "first modeset");
        }
        match mode {
            Some(m) => log::info!(
                "i915d: CRTC {crtc}: fb {} on {:?}, {}x{}@{}",
                next.fb_id,
                next.connectors,
                m.hdisplay,
                m.vdisplay,
                m.vrefresh
            ),
            None => log::info!("i915d: CRTC {crtc} off"),
        }
        self.hw.insert(crtc, next);
        Ok(())
    }
}

impl GraphicsAdapter for DrmAdapter {
    type Connector = Connector;
    type Crtc = Crtc;
    type Plane = Plane;

    type Buffer = DumbBuffer;
    type Framebuffer = DrmFb;

    fn name(&self) -> &'static [u8] {
        self.name
    }

    fn desc(&self) -> &'static [u8] {
        self.desc
    }

    fn init(&mut self, objects: &mut KmsObjects<Self>) {
        let (crtcs, conns) = match self.resources() {
            Ok(r) => r,
            Err(e) => {
                log::error!("i915d: GETRESOURCES: {e}");
                return;
            }
        };
        self.crtc_order = crtcs.clone();
        let mut kms_crtcs = Vec::new();
        for &c in &crtcs {
            let (id, _primary) = objects.add_crtc(
                Crtc { drm_id: c },
                (),
                Plane { crtc_drm_id: c, cursor: false },
                (),
                Some((Plane { crtc_drm_id: c, cursor: true }, ())),
            );
            log::info!("i915d: KMS crtc {id:?} = DRM CRTC {c}");
            kms_crtcs.push(id);
        }
        for &c in &conns {
            let possible = match self.connector(c) {
                Ok((_, _, encs)) => encs.iter().fold(0, |m, &e| m | self.encoder_crtcs(e)),
                Err(e) => {
                    log::warn!("i915d: GETCONNECTOR {c}: {e}");
                    0
                }
            };
            let usable: Vec<KmsObjectId> = kms_crtcs
                .iter()
                .enumerate()
                .filter(|(i, _)| possible & (1 << i) != 0)
                .map(|(_, &id)| id)
                .collect();
            objects.add_connector(Connector { drm_id: c }, (), if usable.is_empty() { &kms_crtcs } else { &usable });
        }
        log::info!("i915d: {} CRTCs, {} connectors", crtcs.len(), conns.len());
    }

    fn get_unique(&self) -> String {
        self.unique.clone()
    }

    fn min_max_fb_size(&self) -> (u32, u32, u32, u32) {
        self.min_max
    }

    fn dumb_buffer_config(&self) -> Option<DumbBufferConfig> {
        // Clients compose off screen and copy finished rows in before DIRTYFB (as
        // Linux i915 asks): drawing straight into the scanout buffer let the panel
        // show half-composited frames (background through windows in strips).
        Some(DumbBufferConfig { preferred_depth: 24, prefer_shadow: true })
    }

    fn cursor_size(&self) -> Option<(u64, u64)> {
        Some((64, 64))
    }

    fn probe_connector(&mut self, objects: &mut KmsObjects<Self>, id: KmsObjectId) -> syscall::Result<()> {
        let drm_id = objects.get_connector(id)?.lock().unwrap().driver_data.drm_id;
        const PROBE_MIN_INTERVAL: std::time::Duration = std::time::Duration::from_secs(5);
        if let Some(t) = self.last_probe.get(&drm_id) {
            if t.elapsed() < PROBE_MIN_INTERVAL {
                return Ok(());
            }
        }
        self.last_probe.insert(drm_id, std::time::Instant::now());
        let t0 = std::time::Instant::now();
        let (gc, modes, _) = self.connector(drm_id).map_err(err)?;
        log::info!(
            "i915d: probe connector {drm_id}: status {}, {} modes, {:?}",
            gc.connection,
            modes.len(),
            t0.elapsed()
        );
        let mut c = objects.get_connector(id)?.lock().unwrap();
        c.connection = match gc.connection {
            1 => KmsConnectorStatus::Connected,
            2 => KmsConnectorStatus::Disconnected,
            _ => KmsConnectorStatus::Unknown,
        };
        c.connector_type = gc.connector_type;
        if gc.connector_type_id != 0 {
            c.connector_type_id = gc.connector_type_id;
        }
        c.mm_width = gc.mm_width;
        c.mm_height = gc.mm_height;
        c.modes = modes;
        Ok(())
    }

    fn create_dumb_buffer(&mut self, width: u32, height: u32) -> (Self::Buffer, u32) {
        let mut cd: drm_mode_create_dumb = unsafe { std::mem::zeroed() };
        cd.width = width;
        cd.height = height;
        cd.bpp = 32;
        self.drm.ioctl(nr::MODE_CREATE_DUMB, &mut cd).expect("i915d: CREATE_DUMB");
        let mut md: drm_mode_map_dumb = unsafe { std::mem::zeroed() };
        md.handle = cd.handle;
        self.drm.ioctl(nr::MODE_MAP_DUMB, &mut md).expect("i915d: MAP_DUMB");
        let map = self.drm.mmap(md.offset, cd.size as usize).expect("i915d: mapping a dumb buffer");
        let pitch = cd.pitch;
        log::debug!("i915d: dumb buffer {}: {width}x{height}, pitch {pitch}, {} bytes", cd.handle, cd.size);
        let gen = self.handle_refs.add(cd.handle);
        (
            DumbBuffer {
                drm: self.drm.clone(),
                refs: self.handle_refs.clone(),
                gen,
                handle: cd.handle,
                width,
                height,
                pitch,
                size: cd.size as usize,
                map: Arc::new(Mapping { drm: self.drm.clone(), ptr: map, size: cd.size as usize }),
            },
            pitch,
        )
    }

    fn map_dumb_buffer(&mut self, buffer: &Self::Buffer) -> *mut u8 {
        buffer.map.ptr
    }

    fn create_framebuffer(&mut self, buffer: &Self::Buffer) -> Self::Framebuffer {
        self.create_framebuffer_with(buffer, buffer.width, buffer.height, buffer.pitch)
    }

    /// A dma-buf from i915d's render node (gpu.i915), sent here by a
    /// display client: import it into the KMS file so it can be scanned out.
    fn import_buffer(&mut self, fd: usize) -> syscall::Result<Self::Buffer> {
        let fd = libredox::Fd::new(fd);
        let driver_fd = fd
            .call_rw(&mut [], syscall::CallFlags::empty(), &[crate::render::DMABUF_DRIVER_FD])
            .map_err(|e| Error::new(e.errno()))? as i32;
        let size = crate::drm::dmabuf_size(driver_fd).map_err(|e| Error::new((-e).max(1)))?;
        // struct drm_prime_handle { handle, flags, fd }
        let mut prime = [0u32; 3];
        prime[2] = driver_fd as u32;
        self.drm.ioctl(0x2e, &mut prime).map_err(|e| Error::new((-e).max(1)))?;
        let handle = prime[0];
        // Map the object's own pages write-back (I915_GEM_MMAP_OFFSET, WB),
        // not through MAP_DUMB: the flush before scanout (Mapping::flush,
        // clflush) must reach the lines the GPU wrote, which sit in the
        // shared LLC that the display engine does not snoop. Through the
        // dumb mapping it missed them and GPU-rendered frames showed black.
        // struct drm_i915_gem_mmap_offset { u32 handle, pad; u64 offset, flags, extensions; }
        let mut mo = [0u64; 4];
        mo[0] = u64::from(handle);
        mo[2] = 2; // I915_MMAP_OFFSET_WB
        self.drm.ioctl(0x64, &mut mo).map_err(|e| Error::new((-e).max(1)))?;
        let map = self.drm.mmap(mo[1], size).map_err(|e| Error::new((-e).max(1)))?;
        log::info!("i915d: imported a dma-buf for scanout: handle {handle}, {size} bytes");
        // Dropping `fd` closes the export; the handle keeps the object.
        let gen = self.handle_refs.add(handle);
        Ok(DumbBuffer {
            drm: self.drm.clone(),
            refs: self.handle_refs.clone(),
            gen,
            handle,
            width: 0,
            height: 0,
            pitch: 0,
            size,
            map: Arc::new(Mapping { drm: self.drm.clone(), ptr: map, size }),
        })
    }

    fn create_framebuffer_with(&mut self, buffer: &Self::Buffer, width: u32, height: u32, pitch: u32) -> Self::Framebuffer {
        self.try_create_framebuffer_with(buffer, width, height, pitch).expect("i915d: ADDFB")
    }

    fn try_create_framebuffer_with(&mut self, buffer: &Self::Buffer, width: u32, height: u32, pitch: u32) -> syscall::Result<Self::Framebuffer> {
        let mut fb = drm_mode_fb_cmd {
            fb_id: 0,
            width,
            height,
            pitch,
            bpp: 32,
            depth: 24,
            handle: buffer.handle,
        };
        if let Err(e) = self.drm.ioctl(nr::MODE_ADDFB, &mut fb) {
            log::warn!("i915d: ADDFB rejected for handle {} ({width}x{height}, pitch {pitch}): {e}", buffer.handle);
            return Err(err(e));
        }
        log::info!("i915d: fb {} = buffer handle {} ({width}x{height}, pitch {pitch})", fb.fb_id, buffer.handle);
        Ok(DrmFb { drm: self.drm.clone(), fb_id: fb.fb_id, handle: buffer.handle, map: buffer.map.clone(), pitch, dirty: std::sync::Mutex::new(None) })
    }

    fn set_crtc(
        &mut self,
        objects: &KmsObjects<Self>,
        crtc: &KmsCrtc<Self>,
        state: KmsCrtcState<Self>,
        connector_ids: &[KmsObjectId],
    ) -> syscall::Result<()> {
        let connectors = connector_ids
            .iter()
            .filter_map(|&id| objects.get_connector(id).ok())
            .map(|c| c.lock().unwrap().driver_data.drm_id)
            .collect();
        if self.hw.get(&crtc.driver_data.drm_id).is_none() {
            log::info!(
                "i915d: set_crtc CRTC {}: mode {:?} connectors {:?} (not programmed yet)",
                crtc.driver_data.drm_id,
                state.mode.as_ref().map(|m| (m.hdisplay, m.vdisplay)),
                connectors
            );
        }
        self.want.insert(crtc.driver_data.drm_id, CrtcWant { mode: state.mode, connectors });
        let fb_id = self.hw.get(&crtc.driver_data.drm_id).map_or(0, |hw| hw.fb_id);
        if state.mode.is_none() || fb_id != 0 {
            let want = &self.want[&crtc.driver_data.drm_id];
            let (mode, conns) = (want.mode, want.connectors.clone());
            self.program(crtc.driver_data.drm_id, fb_id, mode, conns)?;
        }
        *crtc.state.lock().unwrap() = state;
        Ok(())
    }

    fn note_damage(&mut self, fb: &Self::Framebuffer, damage: Damage) {
        // A report covers the next flip to this fb only (take()n there); several add up.
        let mut d = fb.dirty.lock().unwrap();
        *d = Some(Some(match *d {
            Some(Some(prev)) => damage_union(prev, damage),
            _ => damage,
        }));
    }

    fn set_plane(
        &mut self,
        _objects: &KmsObjects<Self>,
        plane: &KmsPlane<Self>,
        new_plane_state: KmsPlaneState<Self>,
        damage: Option<Damage>,
    ) -> syscall::Result<()> {
        let crtc = plane.driver_data.crtc_drm_id;
        if plane.driver_data.cursor {
            return self.set_cursor_plane(crtc, plane, new_plane_state, damage);
        }
        let fb = new_plane_state.fb.as_ref().map(|fb| (fb.driver_data.fb_id, fb.width, fb.height));
        let (mode, conns) = self.want.get(&crtc).map_or((None, Vec::new()), |w| (w.mode, w.connectors.clone()));
        let before = self.hw.get(&crtc).cloned();
        if let Some(f) = new_plane_state.fb.as_ref() {
            let (map, pitch) = (&f.driver_data.map, f.driver_data.pitch as usize);
            let same = before.as_ref().is_some_and(|b| b.fb_id == f.driver_data.fb_id);
            match damage {
                // Only the damaged rows of the framebuffer already on screen.
                Some(d) if same => {
                    let d = d.clip(f.width, f.height);
                    map.flush(d.y as usize * pitch, d.height as usize * pitch);
                }
                _ => {
                    // Another fb than the one on screen: only what the client reported
                    // as changed since it was last shown, or all of it.
                    let reported = std::mem::take(&mut *f.driver_data.dirty.lock().unwrap());
                    let t0 = std::time::Instant::now();
                    match reported {
                        Some(Some(d)) => {
                            let d = d.clip(f.width, f.height);
                            map.flush(d.y as usize * pitch, d.height as usize * pitch);
                        }
                        Some(None) | None => map.flush(0, f.height as usize * pitch),
                    }
                    self.stats.flush += t0.elapsed();
                }
            }
        }
        self.program(crtc, fb.map_or(0, |f| f.0), mode, conns)?;
        // Same fb still on screen: tell the driver what changed.
        if let (Some((fb_id, w, h)), Some(before)) = (fb, before) {
            if before.fb_id == fb_id {
                let d = damage.unwrap_or(Damage { x: 0, y: 0, width: w, height: h }).clip(w, h);
                if d.width > 0 && d.height > 0 {
                    let mut clip = drm_clip_rect {
                        x1: d.x as u16,
                        y1: d.y as u16,
                        x2: (d.x + d.width) as u16,
                        y2: (d.y + d.height) as u16,
                    };
                    let mut dirty = drm_mode_fb_dirty_cmd {
                        fb_id,
                        flags: 0,
                        color: 0,
                        num_clips: 1,
                        clips_ptr: (&mut clip as *mut drm_clip_rect) as u64,
                    };
                    if let Err(e) = self.drm.ioctl(nr::MODE_DIRTYFB, &mut dirty) {
                        // -ENOSYS: the driver has no dirty hook; nothing to do.
                        if e != -38 {
                            log::warn!("i915d: DIRTYFB: {e}");
                        }
                    }
                }
            }
        }
        *plane.state.lock().unwrap() = new_plane_state;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::HandleRefs;

    #[test]
    fn a_shared_handle_is_destroyed_once_by_the_first_drop() {
        let r = HandleRefs::default();
        let (a, b) = (r.add(5), r.add(5));
        assert_eq!(a, b);
        assert!(r.release(5, a));
        assert!(!r.release(5, b));
    }

    #[test]
    fn a_reused_number_is_not_destroyed_by_a_stale_twin() {
        let r = HandleRefs::default();
        let (a, b) = (r.add(5), r.add(5));
        assert!(r.release(5, a));
        // The kernel hands 5 out again while the twin of the old buffer is still around.
        let c = r.add(5);
        assert_ne!(a, c);
        assert!(!r.release(5, b));
        assert!(r.release(5, c));
    }

    #[test]
    fn handles_are_counted_separately() {
        let r = HandleRefs::default();
        let (a, b) = (r.add(5), r.add(6));
        assert!(r.release(6, b));
        assert!(r.release(5, a));
    }
}
