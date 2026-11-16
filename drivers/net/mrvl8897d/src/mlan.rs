//! Host side of NXP's MLAN (C, ../mlan) through the C glue in
//! ../shim/redox_moal.c. This file provides what the glue needs from the
//! driver: BAR2 register access and DMA memory.

use std::collections::BTreeMap;
use std::ffi::{c_char, c_int, c_void, CStr};
use std::sync::Mutex;
use std::time::{Duration, Instant};

use common::dma::Dma;

use crate::Bar;

/// DMA memory for MLAN, below 4 GiB (the 8897 does 32-bit DMA): every
/// buffer MLAN gives to the card is carved out of it. Grows in physically
/// contiguous chunks (large contiguous blocks are not available on Redox).
pub struct Arena {
    chunks: Vec<Chunk>,
}

struct Chunk {
    mem: Dma<[u8]>,
    /// offset -> length of free ranges
    free: BTreeMap<usize, usize>,
    /// offset -> length of live allocations
    used: BTreeMap<usize, usize>,
}

const ALIGN: usize = 64;
const CHUNK: usize = 256 * 1024;

impl Chunk {
    fn new(size: usize) -> Result<Chunk, String> {
        let mem = Dma::<[u8]>::zeroed_slice(size).map_err(|e| format!("DMA allocation of {size} bytes: {e}"))?;
        let mem = unsafe { mem.assume_init() };
        let phys = mem.physical();
        if phys + size > 0x1_0000_0000 {
            return Err(format!("DMA chunk at {phys:#x} is above 4 GiB"));
        }
        let mut free = BTreeMap::new();
        free.insert(0, size);
        Ok(Chunk {
            mem,
            free,
            used: BTreeMap::new(),
        })
    }

    fn base(&self) -> usize {
        self.mem.as_ptr() as usize
    }

    fn contains(&self, virt: usize) -> bool {
        virt >= self.base() && virt < self.base() + self.mem.len()
    }

    fn alloc(&mut self, len: usize) -> Option<(usize, u64)> {
        let (&off, &flen) = self.free.iter().find(|(_, &l)| l >= len)?;
        self.free.remove(&off);
        if flen > len {
            self.free.insert(off + len, flen - len);
        }
        self.used.insert(off, len);
        let virt = self.base() + off;
        unsafe { core::ptr::write_bytes(virt as *mut u8, 0, len) };
        Some((virt, (self.mem.physical() + off) as u64))
    }

    fn free(&mut self, virt: usize) {
        let off = virt - self.base();
        let Some(len) = self.used.remove(&off) else {
            return; // inside the chunk but not an allocation start
        };
        // Insert, merging with the free ranges right after and right before.
        let mut start = off;
        let mut total = len;
        if let Some(next_len) = self.free.remove(&(off + len)) {
            total += next_len;
        }
        if let Some((&poff, &plen)) = self.free.range(..off).next_back() {
            if poff + plen == off {
                self.free.remove(&poff);
                start = poff;
                total += plen;
            }
        }
        self.free.insert(start, total);
    }
}

impl Arena {
    pub fn new() -> Result<Arena, String> {
        Ok(Arena {
            chunks: vec![Chunk::new(CHUNK)?],
        })
    }

    pub fn phys_base(&self) -> usize {
        self.chunks[0].mem.physical()
    }

    fn alloc(&mut self, len: usize) -> Option<(usize, u64)> {
        let len = len.max(1).next_multiple_of(ALIGN);
        for c in &mut self.chunks {
            if let Some(r) = c.alloc(len) {
                return Some(r);
            }
        }
        match Chunk::new(len.max(CHUNK).next_multiple_of(4096)) {
            Ok(c) => {
                self.chunks.push(c);
                self.chunks.last_mut().unwrap().alloc(len)
            }
            Err(err) => {
                eprintln!("mrvl8897d: {err}");
                None
            }
        }
    }

    fn free(&mut self, virt: usize) -> bool {
        match self.chunks.iter_mut().find(|c| c.contains(virt)) {
            Some(c) => {
                c.free(virt);
                true
            }
            None => false,
        }
    }

    fn phys_of(&self, virt: usize) -> Option<u64> {
        let c = self.chunks.iter().find(|c| c.contains(virt))?;
        Some((c.mem.physical() + (virt - c.base())) as u64)
    }
}

pub struct Ctx {
    pub bar: Bar,
    pub arena: Mutex<Arena>,
    /// Ethernet frames received from MLAN, oldest first.
    pub rx: Mutex<std::collections::VecDeque<Vec<u8>>>,
}

#[no_mangle]
extern "C" fn rs_rx_frame(c: *mut c_void, data: *const u8, len: u32) {
    let frame = unsafe { core::slice::from_raw_parts(data, len as usize) }.to_vec();
    let mut q = ctx(c).rx.lock().unwrap();
    if q.len() < 256 {
        q.push_back(frame);
    }
}

fn ctx<'a>(p: *mut c_void) -> &'a Ctx {
    unsafe { &*(p as *const Ctx) }
}

#[no_mangle]
extern "C" fn rs_reg_read(c: *mut c_void, reg: u32) -> u32 {
    ctx(c).bar.read(reg as usize)
}

#[no_mangle]
extern "C" fn rs_reg_write(c: *mut c_void, reg: u32, val: u32) {
    ctx(c).bar.write(reg as usize, val)
}

#[no_mangle]
extern "C" fn rs_dma_alloc(c: *mut c_void, size: u32, phys: *mut u64) -> *mut c_void {
    match ctx(c).arena.lock().unwrap().alloc(size as usize) {
        Some((virt, pa)) => {
            if !phys.is_null() {
                unsafe { *phys = pa };
            }
            virt as *mut c_void
        }
        None => {
            eprintln!("mrvl8897d: DMA arena exhausted ({size} bytes requested)");
            core::ptr::null_mut()
        }
    }
}

#[no_mangle]
extern "C" fn rs_dma_free(c: *mut c_void, virt: *mut c_void) -> c_int {
    ctx(c).arena.lock().unwrap().free(virt as usize) as c_int
}

#[no_mangle]
extern "C" fn rs_dma_phys(c: *mut c_void, virt: *const c_void, phys: *mut u64) -> c_int {
    match ctx(c).arena.lock().unwrap().phys_of(virt as usize) {
        Some(pa) => {
            unsafe { *phys = pa };
            1
        }
        None => 0,
    }
}

#[no_mangle]
extern "C" fn rs_log(msg: *const c_char) {
    let s = unsafe { CStr::from_ptr(msg) }.to_string_lossy();
    println!("mlan: {s}");
}

extern "C" {
    fn redox_mlan_start(ctx: *mut c_void, fw: *const u8, fw_len: u32) -> c_int;
    fn redox_mlan_poll();
    fn redox_mlan_state() -> c_int;
    fn redox_mlan_link_state() -> c_int;
    fn redox_mlan_info(fw_release: *mut u32, mac: *mut u8);
    fn redox_mlan_scan() -> c_int;
    fn redox_mlan_connect(ssid: *const u8, ssid_len: u32, pmk: *const u8) -> c_int;
    fn redox_mlan_tx(frame: *const u8, len: u32) -> c_int;
    fn redox_mlan_disconnect();
    fn redox_mlan_txdiag();
    fn redox_mlan_shutdown();
}

/// Stop the firmware so the next start downloads it again.
pub fn shutdown() {
    unsafe { redox_mlan_shutdown() }
}

pub fn txdiag() {
    unsafe { redox_mlan_txdiag() }
}

/// Deauthenticate from the current BSS.
pub fn disconnect() {
    unsafe { redox_mlan_disconnect() }
}

/// Link state: 1 if connected/associated, 0 if disconnected.
pub fn link_state() -> c_int {
    unsafe { redox_mlan_link_state() }
}

/// Run MLAN's interrupt handling and main process once.
pub fn poll() {
    unsafe { redox_mlan_poll() }
}

/// Queue an Ethernet frame for transmission.
pub fn tx(frame: &[u8]) -> Result<(), i32> {
    match unsafe { redox_mlan_tx(frame.as_ptr(), frame.len() as u32) } {
        0 => {
            poll(); // let MLAN hand it to the card
            Ok(())
        }
        e => Err(e),
    }
}

/// Connect with the firmware supplicant (WPA2-PSK, precomputed PMK).
/// Returns 2 when keys are installed, 1 if only associated.
pub fn connect(ssid: &[u8], pmk: &[u8; 32]) -> Result<i32, String> {
    let r = unsafe { redox_mlan_connect(ssid.as_ptr(), ssid.len() as u32, pmk.as_ptr()) };
    if r > 0 {
        Ok(r)
    } else {
        Err(format!("connect failed ({r})"))
    }
}

/// Active scan of all channels; results are logged. Returns the BSS count.
pub fn scan() -> Result<usize, String> {
    match unsafe { redox_mlan_scan() } {
        n if n >= 0 => Ok(n as usize),
        _ => Err("scan failed".into()),
    }
}

/// Register with MLAN and run firmware init (GET_HW_SPEC and the rest of
/// MLAN's init command sequence) by polling. Returns firmware release and
/// MAC address.
pub fn init(ctx: &'static Ctx, fw: &[u8], timeout: Duration) -> Result<(u32, [u8; 6]), String> {
    let p = ctx as *const Ctx as *mut c_void;
    let st = unsafe { redox_mlan_start(p, fw.as_ptr(), fw.len() as u32) };
    // 0 = success, 1 = pending
    if st != 0 && st != 1 {
        return Err(format!("MLAN start failed: status {st:#x}"));
    }
    let until = Instant::now() + timeout;
    loop {
        unsafe { redox_mlan_poll() };
        match unsafe { redox_mlan_state() } {
            1 => break,
            -1 => return Err("MLAN firmware init failed".into()),
            _ => {}
        }
        if Instant::now() >= until {
            return Err("MLAN firmware init timed out".into());
        }
        std::thread::yield_now();
    }
    let mut rel = 0u32;
    let mut mac = [0u8; 6];
    unsafe { redox_mlan_info(&mut rel, mac.as_mut_ptr()) };
    Ok((rel, mac))
}
