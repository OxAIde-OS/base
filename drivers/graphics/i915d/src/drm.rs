//! A DRM client inside the daemon: one open file on the driver's device
//! node (`lkpi_dev_*`), with Linux-encoded ioctls on `drm_sys` structs.

pub use drm_render::drm_file::{close_driver_fd, dmabuf_size, DrmFile, Errno, LkpiDevFile};

/// DRM ioctl numbers (the `nr` of `_IOWR('d', nr, T)`).
pub mod nr {
    pub const SET_MASTER: u32 = 0x1e;
    pub const MODE_GETRESOURCES: u32 = 0xa0;
    pub const MODE_SETCRTC: u32 = 0xa2;
    pub const MODE_PAGE_FLIP: u32 = 0xb0;
    pub const MODE_GETENCODER: u32 = 0xa6;
    pub const MODE_GETCONNECTOR: u32 = 0xa7;
    pub const MODE_ADDFB: u32 = 0xae;
    pub const MODE_RMFB: u32 = 0xaf;
    pub const MODE_DIRTYFB: u32 = 0xb1;
    pub const MODE_CREATE_DUMB: u32 = 0xb2;
    pub const MODE_MAP_DUMB: u32 = 0xb3;
    pub const MODE_DESTROY_DUMB: u32 = 0xb4;
    pub const MODE_CURSOR2: u32 = 0xbb;
}

