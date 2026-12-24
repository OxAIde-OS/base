// Nouveau (GV11B) render-node ioctl layouts, in the format of i915d's gpu_layouts.rs (see the
// drm-render crate design, base#26): `nr` is DRM_COMMAND_BASE (0x40) + the DRM_NOUVEAU_* number.
// Only the new uapi (VM_INIT/VM_BIND/EXEC) is listed for submission: GEM_PUSHBUF and the
// legacy channel objects are deliberately absent. The generic DRM core ioctls (GEM_CLOSE, GET_CAP,
// SYNCOBJ_*, PRIME) come from the shared crate's table. Sizes are checked against nouveau_drm.h
// by check-render-layouts.sh. No dependencies besides the layout types of the crate.
//
// Pointers with a count of 0 are left alone (VM_BIND with no wait/sig arrays).

use crate::layout::{Count, Layout, Ptr};

const fn p(at: usize, count: Count, elem: usize, nested: &'static [Ptr]) -> Ptr {
    Ptr { at, count, elem, nested }
}
const fn l(nr: u8, size: usize, ptrs: &'static [Ptr]) -> Layout {
    Layout { nr, size, ptrs }
}

/// sizeof(struct drm_nouveau_sync): flags, handle, timeline_value. No nested pointers.
const SYNC: usize = 16;
/// sizeof(struct drm_nouveau_vm_bind_op).
const VM_BIND_OP: usize = 40;
/// sizeof(struct drm_nouveau_exec_push).
const EXEC_PUSH: usize = 16;

pub const LAYOUTS: &[Layout] = &[
    l(0x40, 16, &[]),  // GETPARAM { param, pad, value }: both are immediates
    l(0x42, 88, &[]),  // CHANNEL_ALLOC (kernel-managed channel; no pointers)
    l(0x43, 4, &[]),   // CHANNEL_FREE
    l(0x50, 16, &[]),  // VM_INIT { kernel_managed_addr, kernel_managed_size }
    // VM_BIND { op_count@0, flags@4, wait_count@8, sig_count@12, wait_ptr@16, sig_ptr@24, op_ptr@32 }
    l(
        0x51,
        40,
        &[
            p(16, Count::U32At(8), SYNC, &[]),
            p(24, Count::U32At(12), SYNC, &[]),
            p(32, Count::U32At(0), VM_BIND_OP, &[]),
        ],
    ),
    // EXEC { channel@0, push_count@4, wait_count@8, sig_count@12, wait_ptr@16, sig_ptr@24, push_ptr@32 }
    l(
        0x52,
        40,
        &[
            p(16, Count::U32At(8), SYNC, &[]),
            p(24, Count::U32At(12), SYNC, &[]),
            p(32, Count::U32At(4), EXEC_PUSH, &[]),
        ],
    ),
    l(0x53, 48, &[]),  // GET_ZCULL_INFO
    l(0x80, 48, &[]),  // GEM_NEW { info (40), channel_hint, align }
    l(0x82, 8, &[]),   // GEM_CPU_PREP (blocks: needs a worker, see the comments file)
    l(0x83, 4, &[]),   // GEM_CPU_FINI
    l(0x84, 40, &[]),  // GEM_INFO (map_handle = the mmap offset)
];

pub fn layout(nr: u8, size: usize) -> Option<&'static Layout> {
    LAYOUTS.iter().find(|l| l.nr == nr && l.size == size)
}

/// Ioctls that need no per-client file.
pub fn is_device_query(nr: u8) -> bool {
    // VERSION and GET_CAP (generic), GETPARAM and GET_ZCULL_INFO (nouveau)
    matches!(nr, 0x00 | 0x0c | 0x40 | 0x53)
}

/// Fields that must be 0 (none for nouveau).
pub const MUST_BE_ZERO: &[(u8, usize, usize)] = &[];

/// Upper bounds the driver's `validate` enforces on the arrays above (elements per ioctl).
pub const MAX_VM_BIND_OPS: u32 = 1 << 16;
pub const MAX_EXEC_PUSHES: u32 = 1 << 10;
pub const MAX_SYNCS: u32 = 1 << 10;
