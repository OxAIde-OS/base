//! `--gpu-test`: the first thing any GPU stack has to do. Through the
//! render node and the standard i915 uAPI, have the GPU write a dword into
//! a buffer and read it back:
//!
//!   GEM_CREATE (target, batch) -> write the batch through a WB mmap ->
//!   EXECBUFFER2 with one relocation -> GEM_WAIT -> read the target's mmap
//!
//! The batch is one MI_STORE_DWORD_IMM plus MI_BATCH_BUFFER_END, as in
//! IGT's store tests: soft-pinned on Gen8+ (full PPGTT; Gen12 after Tiger
//! Lake rejects relocations), a relocation on Haswell (aliasing PPGTT).

use std::mem::size_of;

use crate::drm::DrmFile;

const DRM_IOCTL_GEM_CLOSE: u32 = 0x09;
const I915_GEM_MMAP_OFFSET: u32 = 0x40 + 0x24;
const I915_MMAP_OFFSET_WB: u64 = 2;
const I915_GEM_CREATE: u32 = 0x40 + 0x1b;
const I915_GEM_EXECBUFFER2: u32 = 0x40 + 0x29;
const I915_GEM_WAIT: u32 = 0x40 + 0x2c;

const MI_STORE_DWORD_IMM_GEN4: u32 = (0x20 << 23) | 2;
const MI_BATCH_BUFFER_END: u32 = 0x0a << 23;
const I915_GEM_DOMAIN_INSTRUCTION: u32 = 0x10;
const I915_EXEC_RENDER: u64 = 1;
const EXEC_OBJECT_WRITE: u64 = 1 << 2;
const EXEC_OBJECT_SUPPORTS_48B_ADDRESS: u64 = 1 << 3;
const EXEC_OBJECT_PINNED: u64 = 1 << 4;
/// Soft-pinned GPU addresses (PPGTT) for Gen8+.
const TARGET_VA: u64 = 0x10_0000;
const BATCH_VA: u64 = 0x20_0000;
const VALUE: u32 = 0x00c0_ffee;

#[repr(C)]
#[derive(Default)]
struct GemCreate {
    size: u64,
    handle: u32,
    pad: u32,
}

#[repr(C)]
#[derive(Default)]
struct GemMmapOffset {
    handle: u32,
    pad: u32,
    offset: u64,
    flags: u64,
    extensions: u64,
}

#[repr(C)]
#[derive(Default)]
struct GemClose {
    handle: u32,
    pad: u32,
}

#[repr(C)]
#[derive(Default, Clone, Copy)]
struct ExecObject2 {
    handle: u32,
    relocation_count: u32,
    relocs_ptr: u64,
    alignment: u64,
    offset: u64,
    flags: u64,
    rsvd1: u64,
    rsvd2: u64,
}

#[repr(C)]
#[derive(Default)]
struct RelocationEntry {
    target_handle: u32,
    delta: u32,
    offset: u64,
    presumed_offset: u64,
    read_domains: u32,
    write_domain: u32,
}

#[repr(C)]
#[derive(Default)]
struct Execbuffer2 {
    buffers_ptr: u64,
    buffer_count: u32,
    batch_start_offset: u32,
    batch_len: u32,
    dr1: u32,
    dr4: u32,
    num_cliprects: u32,
    cliprects_ptr: u64,
    flags: u64,
    rsvd1: u64,
    rsvd2: u64,
}

#[repr(C)]
#[derive(Default)]
struct GemWait {
    bo_handle: u32,
    flags: u32,
    timeout_ns: i64,
}

const _: () = assert!(size_of::<ExecObject2>() == 56);
const _: () = assert!(size_of::<RelocationEntry>() == 32);
const _: () = assert!(size_of::<Execbuffer2>() == 64);

fn create(drm: &DrmFile, size: u64) -> Result<u32, String> {
    let mut c = GemCreate { size, ..Default::default() };
    drm.ioctl(I915_GEM_CREATE, &mut c).map_err(|e| format!("GEM_CREATE: {e}"))?;
    Ok(c.handle)
}

/// A write-back CPU mapping of a GEM object (PREAD/PWRITE are gone on
/// Gen12 after Tiger Lake; LLC parts are coherent with WB maps).
fn map(drm: &DrmFile, handle: u32, size: usize) -> Result<*mut u32, String> {
    let mut m = GemMmapOffset { handle, flags: I915_MMAP_OFFSET_WB, ..Default::default() };
    drm.ioctl(I915_GEM_MMAP_OFFSET, &mut m).map_err(|e| format!("GEM_MMAP_OFFSET: {e}"))?;
    drm.mmap(m.offset, size).map(|p| p.cast::<u32>()).map_err(|e| format!("mmap: {e}"))
}

fn close(drm: &DrmFile, handle: u32) {
    let mut c = GemClose { handle, pad: 0 };
    let _ = drm.ioctl(DRM_IOCTL_GEM_CLOSE, &mut c);
}

fn store_dword(drm: &DrmFile, gen8_plus: bool) -> Result<u32, String> {
    let target = create(drm, 4096)?;
    let batch_bo = create(drm, 4096)?;

    // Poison the target so a write of zero can't pass.
    let tmap = map(drm, target, 4096)?;
    unsafe {
        for i in 0..4 {
            tmap.add(i).write_volatile(0xdead_beef);
        }
    }

    // Gen8+: soft-pinned at addresses we choose, the 64-bit address in dwords
    // 1-2 (relocations are rejected on Gen12 after Tiger Lake). Gen4-7: the
    // kernel patches the address at dword 2 through a relocation.
    let batch: Vec<u32> = if gen8_plus {
        vec![
            MI_STORE_DWORD_IMM_GEN4,
            TARGET_VA as u32,
            (TARGET_VA >> 32) as u32,
            VALUE,
            MI_BATCH_BUFFER_END,
            0,
        ]
    } else {
        vec![MI_STORE_DWORD_IMM_GEN4, 0, 0, VALUE, MI_BATCH_BUFFER_END, 0]
    };
    let bmap = map(drm, batch_bo, 4096)?;
    unsafe {
        for (i, dw) in batch.iter().enumerate() {
            bmap.add(i).write_volatile(*dw);
        }
    }
    core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);

    let reloc = RelocationEntry {
        target_handle: target,
        delta: 0,
        offset: 8,
        presumed_offset: u64::MAX, // force the kernel to patch it
        read_domains: I915_GEM_DOMAIN_INSTRUCTION,
        write_domain: I915_GEM_DOMAIN_INSTRUCTION,
    };
    let objects = if gen8_plus {
        [
            ExecObject2 {
                handle: target,
                offset: TARGET_VA,
                flags: EXEC_OBJECT_PINNED | EXEC_OBJECT_SUPPORTS_48B_ADDRESS | EXEC_OBJECT_WRITE,
                ..Default::default()
            },
            ExecObject2 {
                handle: batch_bo,
                offset: BATCH_VA,
                flags: EXEC_OBJECT_PINNED | EXEC_OBJECT_SUPPORTS_48B_ADDRESS,
                ..Default::default()
            },
        ]
    } else {
        [
            ExecObject2 { handle: target, ..Default::default() },
            ExecObject2 {
                handle: batch_bo,
                relocation_count: 1,
                relocs_ptr: &reloc as *const _ as u64,
                ..Default::default()
            },
        ]
    };
    let mut eb = Execbuffer2 {
        buffers_ptr: objects.as_ptr() as u64,
        buffer_count: objects.len() as u32,
        batch_len: (batch.len() * 4) as u32,
        flags: I915_EXEC_RENDER,
        ..Default::default()
    };
    drm.ioctl(I915_GEM_EXECBUFFER2, &mut eb).map_err(|e| format!("EXECBUFFER2: {e}"))?;

    let mut wait = GemWait { bo_handle: target, flags: 0, timeout_ns: 2_000_000_000 };
    drm.ioctl(I915_GEM_WAIT, &mut wait).map_err(|e| format!("GEM_WAIT: {e}"))?;

    let got = unsafe { tmap.read_volatile() };
    drm.munmap(tmap.cast());
    drm.munmap(bmap.cast());
    close(drm, batch_bo);
    close(drm, target);
    Ok(got)
}

/// Run the test on the render node; `gen8_plus` picks the batch layout.
pub fn run(gen8_plus: bool) {
    let drm = match DrmFile::open("dri/renderD128") {
        Ok(f) => f,
        Err(e) => {
            log::error!("i915d: gpu-test: opening dri/renderD128: {e}");
            return;
        }
    };
    let t0 = std::time::Instant::now();
    match store_dword(&drm, gen8_plus) {
        Ok(v) if v == VALUE => log::info!(
            "i915d: gpu-test: PASS, the GPU wrote {v:#x} ({:?}, gen8+ {gen8_plus})",
            t0.elapsed()
        ),
        Ok(v) => log::error!("i915d: gpu-test: FAIL, read {v:#x}, expected {VALUE:#x}"),
        Err(e) => log::error!("i915d: gpu-test: FAIL, {e}"),
    }
}
