//! Layouts of the DRM core ioctls every render node needs (VERSION, GEM_CLOSE,
//! GET_CAP, SET_CLIENT_CAP) and the whole syncobj family including the
//! timeline variants (Vulkan drivers such as NVK submit with a syncobj on
//! every queue operation). A driver's `RenderDriver::layout` can fall back to
//! [`generic_layout`] after its own table.
//!
//! Sizes are those of Linux 6.14's drm.h; older userspace sends the shorter
//! pre-deadline `WAIT`/`TIMELINE_WAIT` structs, which are listed too.
//!
//! Not listed: `SYNCOBJ_EVENTFD` (takes an eventfd of the *client's* fd table,
//! meaningless in the daemon) and the PRIME/syncobj handle<->fd ioctls, which
//! the relay serves through its dup path (they carry fds).

use crate::layout::{l, p, Count, Layout};

pub const LAYOUTS: &[Layout] = &[
    // DRM core
    // VERSION: name/date/desc buffers with their lengths in front
    l(0x00, 64, &[p(24, Count::U64At(16), 1, &[]), p(40, Count::U64At(32), 1, &[]), p(56, Count::U64At(48), 1, &[])]),
    l(0x09, 8, &[]),  // GEM_CLOSE
    l(0x0c, 16, &[]), // GET_CAP
    l(0x0d, 16, &[]), // SET_CLIENT_CAP
    // syncobj
    l(0xbf, 8, &[]), // SYNCOBJ_CREATE { handle, flags }
    l(0xc0, 8, &[]), // SYNCOBJ_DESTROY { handle, pad }
    // SYNCOBJ_WAIT { handles*, timeout_nsec, count_handles@16, flags, first_signaled, pad [, deadline_nsec] }
    l(0xc3, 32, &[p(0, Count::U32At(16), 4, &[])]),
    l(0xc3, 40, &[p(0, Count::U32At(16), 4, &[])]),
    l(0xc4, 16, &[p(0, Count::U32At(8), 4, &[])]), // SYNCOBJ_RESET { handles*, count_handles, pad }
    l(0xc5, 16, &[p(0, Count::U32At(8), 4, &[])]), // SYNCOBJ_SIGNAL
    // SYNCOBJ_TIMELINE_WAIT { handles*, points*, timeout_nsec, count_handles@24, flags, first_signaled, pad [, deadline_nsec] }
    l(0xca, 40, &[p(0, Count::U32At(24), 4, &[]), p(8, Count::U32At(24), 8, &[])]),
    l(0xca, 48, &[p(0, Count::U32At(24), 4, &[]), p(8, Count::U32At(24), 8, &[])]),
    // SYNCOBJ_QUERY / TIMELINE_SIGNAL { handles*, points*, count_handles@16, flags }
    l(0xcb, 24, &[p(0, Count::U32At(16), 4, &[]), p(8, Count::U32At(16), 8, &[])]),
    l(0xcc, 32, &[]), // SYNCOBJ_TRANSFER { src_handle, dst_handle, src_point, dst_point, flags, pad }
    l(0xcd, 24, &[p(0, Count::U32At(16), 4, &[]), p(8, Count::U32At(16), 8, &[])]),
];

/// The generic layout of ioctl `nr` with struct size `size`.
pub fn generic_layout(nr: u8, size: usize) -> Option<&'static Layout> {
    LAYOUTS.iter().find(|l| l.nr == nr && l.size == size)
}
