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
    /// An array whose inner pointers depend on a sibling tag field (amdgpu's
    /// CS chunks): count is the u32 at `len_at`, the kind the u32 at `tag_at`
    /// (both in the struct holding the pointer). Unlisted kinds are refused.
    Tagged { len_at: usize, tag_at: usize, kinds: &'static [Kind] },
}

pub struct Kind {
    pub tag: u32,
    /// Bytes the array must have for `nested` to lie inside it.
    pub min: usize,
    /// Pointer fields of the array (offsets from its start).
    pub nested: &'static [Ptr],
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

pub const fn p(at: usize, count: Count, elem: usize, nested: &'static [Ptr]) -> Ptr {
    Ptr { at, count, elem, nested }
}
pub const fn l(nr: u8, size: usize, ptrs: &'static [Ptr]) -> Layout {
    Layout { nr, size, ptrs }
}

/// Upper bound on one array (or the whole payload).
pub const MAX_ARRAY: usize = 64 << 20;
/// Upper bound on an extension chain's length.
pub const MAX_CHAIN: usize = 16;
