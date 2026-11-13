// The render-node wire format's ioctl layouts (v1). This exact file is used
// by i915d (drivers/graphics/i915d/src/gpu_layouts.rs) and relibc
// (src/header/sys_ioctl/redox/gpu_layouts.rs, gpu-render-ioctl.patch):
// change both together. No dependencies, so either side can include it.
//
// An ioctl is a Linux DRM command ('d'); its struct goes first in the
// payload, then every array it points to, recursively. Pointer fields carry
// payload offsets (0 = NULL). A pointer whose count is 0 is left untouched:
// some fields are a pointer or an immediate depending on a size field
// (context set/getparam's value).

#[derive(Clone, Copy)]
pub enum Count {
    Fixed(usize),
    U32At(usize),
    U64At(usize),
    /// An i915 extension chain (struct i915_user_extension: next_extension
    /// at 0, name at 8): each node's size and pointers depend on its name;
    /// `next_extension` continues the chain.
    Chain(&'static [Ext]),
}

pub struct Ptr {
    /// Offset of the pointer field in its struct.
    pub at: usize,
    pub count: Count,
    /// Element size (unused for chains).
    pub elem: usize,
    /// Pointer fields inside each element.
    pub nested: &'static [Ptr],
}

pub struct Ext {
    pub name: u32,
    pub size: usize,
    pub nested: &'static [Ptr],
}

pub struct Layout {
    pub nr: u8,
    pub size: usize,
    pub ptrs: &'static [Ptr],
}

const fn p(at: usize, count: Count, elem: usize, nested: &'static [Ptr]) -> Ptr {
    Ptr { at, count, elem, nested }
}
const fn l(nr: u8, size: usize, ptrs: &'static [Ptr]) -> Layout {
    Layout { nr, size, ptrs }
}

/// Upper bound on one array (or the whole payload).
pub const MAX_ARRAY: usize = 64 << 20;
/// Upper bound on an extension chain's length.
pub const MAX_CHAIN: usize = 16;

// drm_i915_gem_exec_object2 { handle, relocation_count, relocs_ptr, ... }
const EXEC_OBJECT2: &[Ptr] = &[p(8, Count::U32At(4), 32, &[])];

// drm_i915_gem_context_create_ext_setparam: i915_user_extension (32) +
// drm_i915_gem_context_param { ctx_id@32, size@36, param@40, value@48 }.
const CONTEXT_CREATE_EXTS: &[Ext] = &[Ext { name: 0, size: 56, nested: &[p(48, Count::U32At(36), 1, &[])] }];

// drm_i915_gem_create_ext extensions: MEMORY_REGIONS (0) { pad@32,
// num_regions@36, regions@40 -> u16 class/instance pairs }, PROTECTED_CONTENT
// (1), SET_PAT (2).
const GEM_CREATE_EXTS: &[Ext] = &[
    Ext { name: 0, size: 48, nested: &[p(40, Count::U32At(36), 4, &[])] },
    Ext { name: 1, size: 40, nested: &[] },
    Ext { name: 2, size: 40, nested: &[] },
];

// drm_i915_query_item { query_id, length@8, flags, data_ptr@16 }
const QUERY_ITEM: &[Ptr] = &[p(16, Count::U32At(8), 1, &[])];

pub const LAYOUTS: &[Layout] = &[
    // DRM core
    // VERSION: name/date/desc buffers with their lengths in front
    l(0x00, 64, &[p(24, Count::U64At(16), 1, &[]), p(40, Count::U64At(32), 1, &[]), p(56, Count::U64At(48), 1, &[])]),
    l(0x09, 8, &[]),  // GEM_CLOSE
    l(0x0c, 16, &[]), // GET_CAP
    l(0x0d, 16, &[]), // SET_CLIENT_CAP
    l(0xbf, 8, &[]),  // SYNCOBJ_CREATE
    l(0xc0, 8, &[]),  // SYNCOBJ_DESTROY
    l(0xc3, 40, &[p(0, Count::U32At(16), 4, &[])]), // SYNCOBJ_WAIT: handles
    l(0xc4, 16, &[p(0, Count::U32At(8), 4, &[])]),  // SYNCOBJ_RESET
    l(0xc5, 16, &[p(0, Count::U32At(8), 4, &[])]),  // SYNCOBJ_SIGNAL
    // i915
    l(0x46, 16, &[p(8, Count::Fixed(1), 4, &[])]), // GETPARAM: int *value
    l(0x57, 8, &[]),                                // GEM_BUSY
    l(0x5b, 16, &[]),                               // GEM_CREATE
    l(0x5f, 12, &[]),                               // GEM_SET_DOMAIN
    l(0x61, 16, &[]),                               // GEM_SET_TILING
    l(0x62, 16, &[]),                               // GEM_GET_TILING
    l(0x63, 16, &[]),                               // GEM_GET_APERTURE
    l(0x64, 16, &[]),                               // GEM_MMAP_GTT
    l(0x64, 32, &[]),                               // GEM_MMAP_OFFSET (extensions must be 0)
    l(0x66, 12, &[]),                               // GEM_MADVISE
    // EXECBUFFER2(_WR): objects (and their relocations); cliprects_ptr is
    // the fence array with I915_EXEC_FENCE_ARRAY (8-byte drm_i915_gem_exec_fence).
    l(0x69, 64, &[p(0, Count::U32At(8), 56, EXEC_OBJECT2), p(32, Count::U32At(28), 8, &[])]),
    l(0x6c, 16, &[]),                               // GEM_WAIT
    l(0x6d, 8, &[]),                                // GEM_CONTEXT_CREATE
    l(0x6d, 16, &[p(8, Count::Chain(CONTEXT_CREATE_EXTS), 0, &[])]), // GEM_CONTEXT_CREATE_EXT
    l(0x6e, 8, &[]),                                // GEM_CONTEXT_DESTROY
    l(0x6f, 8, &[]),                                // GEM_SET_CACHING
    l(0x71, 16, &[]),                               // REG_READ
    l(0x72, 24, &[]),                               // GET_RESET_STATS
    l(0x74, 24, &[p(16, Count::U32At(4), 1, &[])]), // GEM_CONTEXT_GETPARAM: value or pointer
    l(0x75, 24, &[p(16, Count::U32At(4), 1, &[])]), // GEM_CONTEXT_SETPARAM
    l(0x79, 16, &[p(8, Count::U32At(0), 24, QUERY_ITEM)]), // QUERY: items
    l(0x7a, 16, &[]),                               // GEM_VM_CREATE (extensions must be 0)
    l(0x7b, 16, &[]),                               // GEM_VM_DESTROY
    l(0x7c, 24, &[p(16, Count::Chain(GEM_CREATE_EXTS), 0, &[])]), // GEM_CREATE_EXT
];

pub fn layout(nr: u8, size: usize) -> Option<&'static Layout> {
    LAYOUTS.iter().find(|l| l.nr == nr && l.size == size)
}

/// Fields that must be 0 (extension chains not marshalled): (nr, size, offset).
pub const MUST_BE_ZERO: &[(u8, usize, usize)] = &[
    (0x64, 32, 24), // GEM_MMAP_OFFSET.extensions
    (0x7a, 16, 8),  // GEM_VM_CREATE.extensions
];

/// EXECBUFFER2 flags this format cannot carry: I915_EXEC_USE_EXTENSIONS
/// (cliprects_ptr would be an extension chain).
pub const EXECBUF_UNSUPPORTED_FLAGS: u64 = 1 << 21;
