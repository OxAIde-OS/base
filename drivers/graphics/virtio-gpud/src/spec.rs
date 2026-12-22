//! <https://docs.oasis-open.org/virtio/virtio/v1.4/virtio-v1.4.html>

#![allow(dead_code)]

use std::cmp;

use virtio_core::utils::VolatileCell;

use crate::{ContextId, ResourceId};

pub const VIRTIO_GPU_F_VIRGL: u32 = 0;
pub const VIRTIO_GPU_F_EDID: u32 = 1;
pub const VIRTIO_GPU_F_RESOURCE_UUID: u32 = 2;
pub const VIRTIO_GPU_F_RESOURCE_BLOB: u32 = 3;
pub const VIRTIO_GPU_F_CONTEXT_INIT: u32 = 4;
pub const VIRTIO_GPU_F_BLOB_ALIGNMENT: u32 = 5;

pub const VIRTIO_GPU_EVENT_DISPLAY: u32 = 1 << 0;

#[repr(C)]
pub struct GpuConfig {
    /// Signals pending events to the driver.
    pub events_read: VolatileCell<u32>, // read-only
    /// Clears pending events in the device (write-to-clear).
    pub events_clear: VolatileCell<u32>, // write-only

    pub num_scanouts: VolatileCell<u32>,
    pub num_capsets: VolatileCell<u32>,
    // Requires VIRTIO_GPU_F_BLOB_ALIGNMENT
    // pub blob_alignment: VolatileCell<u32>,
}

impl GpuConfig {
    #[inline]
    pub fn num_scanouts(&self) -> u32 {
        self.num_scanouts.get()
    }
}

#[derive(Debug, Copy, Clone, PartialEq)]
#[repr(u32)]
pub enum CommandTy {
    Undefined = 0,

    // 2D commands
    GetDisplayInfo = 0x0100,
    ResourceCreate2d,
    ResourceUnref,
    SetScanout,
    ResourceFlush,
    TransferToHost2d,
    ResourceAttachBacking,
    ResourceDetachBacking,
    GetCapsetInfo,
    GetCapset,
    GetEdid,
    ResourceAssignUuid,
    ResourceCreateBlob,
    SetScanoutBlob,

    // 3D commands
    CtxCreate = 0x0200,
    CtxDestroy,
    CtxAttachResource,
    CtxDetachResource,
    ResourceCreate3d,
    TransferToHost3d,
    TransferFromHost3d,
    Submit3d,
    ResourceMapBlob,
    ResourceUnmapBlob,

    // cursor commands
    UpdateCursor = 0x0300,
    MoveCursor,

    // success responses
    RespOkNodata = 0x1100,
    RespOkDisplayInfo,
    RespOkCapsetInfo,
    RespOkCapset,
    RespOkEdid,
    RespOkResourceUuid,
    RespOkMapInfo,

    // error responses
    RespErrUnspec = 0x1200,
    RespErrOutOfMemory,
    RespErrInvalidScanoutId,
    RespErrInvalidResourceId,
    RespErrInvalidContextId,
    RespErrInvalidParameter,
}

static_assertions::const_assert_eq!(size_of::<CommandTy>(), 4);

pub const VIRTIO_GPU_FLAG_FENCE: u32 = 1 << 0;
pub const VIRTIO_GPU_FLAG_INFO_RING_IDX: u32 = 1 << 1;

#[derive(Debug)]
#[repr(C)]
pub struct ControlHeader {
    pub ty: CommandTy,
    pub flags: u32,
    pub fence_id: u64,
    pub ctx_id: ContextId,
    pub ring_index: u8,
    padding: [u8; 3],
}

impl ControlHeader {
    pub fn with_ty(ty: CommandTy) -> Self {
        Self {
            ty,
            ..Default::default()
        }
    }

    pub fn with_ty_and_context(ty: CommandTy, ctx_id: ContextId) -> Self {
        Self {
            ty,
            ctx_id,
            ..Default::default()
        }
    }
}

impl Default for ControlHeader {
    fn default() -> Self {
        Self {
            ty: CommandTy::Undefined,
            flags: 0,
            fence_id: 0,
            ctx_id: ContextId::NONE,
            ring_index: 0,
            padding: [0; 3],
        }
    }
}

pub const VIRTIO_GPU_MAX_SCANOUTS: usize = 16;

#[derive(Debug, Copy, Clone)]
#[repr(C)]
pub struct GpuRect {
    pub x: u32,
    pub y: u32,
    pub width: u32,
    pub height: u32,
}

impl GpuRect {
    pub fn new(x: u32, y: u32, width: u32, height: u32) -> Self {
        Self {
            x,
            y,
            width,
            height,
        }
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct DisplayInfo {
    pub rect: GpuRect,
    pub enabled: u32,
    pub flags: u32,
}

#[derive(Debug)]
#[repr(C)]
pub struct GetDisplayInfo {
    pub header: ControlHeader,
    pub display_info: [DisplayInfo; VIRTIO_GPU_MAX_SCANOUTS],
}

impl Default for GetDisplayInfo {
    fn default() -> Self {
        Self {
            header: ControlHeader::with_ty(CommandTy::GetDisplayInfo),
            display_info: unsafe { core::mem::zeroed() },
        }
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct GetEdid {
    pub header: ControlHeader,
    pub scanout: u32,
    pub padding: u32,
}

impl GetEdid {
    pub fn new(scanout_id: u32) -> Self {
        Self {
            header: ControlHeader::with_ty(CommandTy::GetEdid),
            scanout: scanout_id,
            padding: 0,
        }
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct GetEdidResp {
    pub header: ControlHeader,
    pub size: u32,
    pub padding: u32,
    pub edid: [u8; 1024],
}

impl GetEdidResp {
    pub fn new() -> Self {
        Self {
            header: ControlHeader::default(),
            size: 0,
            padding: 0,
            edid: [0; 1024],
        }
    }
}

#[derive(Debug, Copy, Clone)]
#[repr(u32)]
pub enum ResourceFormat {
    Unknown = 0,

    B8G8R8A8Unorm = 1,
    B8G8R8X8Unorm = 2,
    A8R8G8B8Unorm = 3,
    X8R8G8B8Unorm = 4,

    R8G8B8A8Unorm = 67,
    X8B8G8R8Unorm = 68,

    A8B8G8R8Unorm = 121,
    R8G8B8X8Unorm = 134,
}

#[derive(Debug)]
#[repr(C)]
pub struct ResourceCreate2d {
    pub header: ControlHeader,
    resource_id: ResourceId,
    format: ResourceFormat,
    width: u32,
    height: u32,
}

impl ResourceCreate2d {
    pub fn new(resource_id: ResourceId, format: ResourceFormat, width: u32, height: u32) -> Self {
        Self {
            header: ControlHeader::with_ty(CommandTy::ResourceCreate2d),
            resource_id,
            format,
            width,
            height,
        }
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct ResourceUnref {
    pub header: ControlHeader,
    pub resource_id: ResourceId,
    pub padding: u32,
}

impl ResourceUnref {
    pub fn new(resource_id: ResourceId) -> Self {
        Self {
            header: ControlHeader::with_ty(CommandTy::ResourceUnref),
            resource_id,
            padding: 0,
        }
    }
}

#[repr(C)]
#[derive(Debug)]
pub struct SetScanout {
    pub header: ControlHeader,
    pub rect: GpuRect,
    pub scanout_id: u32,
    pub resource_id: ResourceId,
}

impl SetScanout {
    pub fn new(scanout_id: u32, resource_id: ResourceId, rect: GpuRect) -> Self {
        Self {
            header: ControlHeader::with_ty(CommandTy::SetScanout),

            rect,
            scanout_id,
            resource_id,
        }
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct ResourceFlush {
    pub header: ControlHeader,
    pub rect: GpuRect,
    pub resource_id: ResourceId,
    pub padding: u32,
}

impl ResourceFlush {
    pub fn new(resource_id: ResourceId, rect: GpuRect) -> Self {
        Self {
            header: ControlHeader::with_ty(CommandTy::ResourceFlush),
            rect,
            resource_id,
            padding: 0,
        }
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct XferToHost2d {
    pub header: ControlHeader,
    pub rect: GpuRect,
    pub offset: u64,
    pub resource_id: ResourceId,
    pub padding: u32,
}

impl XferToHost2d {
    pub fn new(resource_id: ResourceId, rect: GpuRect, offset: u64) -> Self {
        Self {
            header: ControlHeader::with_ty(CommandTy::TransferToHost2d),
            rect,
            offset,
            resource_id,
            padding: 0,
        }
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct MemEntry {
    pub address: u64,
    pub length: u32,
    pub padding: u32,
}

#[derive(Debug)]
#[repr(C)]
pub struct AttachBacking {
    pub header: ControlHeader,
    pub resource_id: ResourceId,
    pub num_entries: u32,
}

impl AttachBacking {
    pub fn new(resource_id: ResourceId, num_entries: u32) -> Self {
        Self {
            header: ControlHeader::with_ty(CommandTy::ResourceAttachBacking),
            resource_id,
            num_entries,
        }
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct DetachBacking {
    pub header: ControlHeader,
    pub resource_id: ResourceId,
    pub padding: u32,
}

impl DetachBacking {
    pub fn new(resource_id: ResourceId) -> Self {
        Self {
            header: ControlHeader::with_ty(CommandTy::ResourceDetachBacking),
            resource_id,
            padding: 0,
        }
    }
}

#[repr(C)]
#[derive(Debug)]
pub struct GetCapsetInfo {
    pub header: ControlHeader,
    capset_index: u32,
    padding: u32,
}

impl GetCapsetInfo {
    pub fn new(capset_index: u32) -> Self {
        Self {
            header: ControlHeader::with_ty(CommandTy::GetCapsetInfo),
            capset_index,
            padding: 0,
        }
    }
}

pub const VIRTIO_GPU_CAPSET_VIRGL: u32 = 1;
pub const VIRTIO_GPU_CAPSET_VIRGL2: u32 = 2;
pub const VIRTIO_GPU_CAPSET_GFXSTREAM: u32 = 3;
pub const VIRTIO_GPU_CAPSET_VENUS: u32 = 4;
pub const VIRTIO_GPU_CAPSET_CROSS_DOMAIN: u32 = 5;

#[repr(C)]
#[derive(Debug)]
pub struct GetCapsetInfoResp {
    pub header: ControlHeader,
    pub capset_id: u32,
    pub capset_max_version: u32,
    pub capset_max_size: u32,
    padding: u32,
}

impl GetCapsetInfoResp {
    pub fn new() -> Self {
        Self {
            header: ControlHeader::default(),
            capset_id: 0,
            capset_max_version: 0,
            capset_max_size: 0,
            padding: 0,
        }
    }
}

#[repr(C)]
#[derive(Debug)]
pub struct GetCapset {
    pub header: ControlHeader,
    capset_id: u32,
    capset_version: u32,
}

impl GetCapset {
    pub fn new(capset_id: u32, capset_version: u32) -> Self {
        Self {
            header: ControlHeader::with_ty(CommandTy::GetCapset),
            capset_id,
            capset_version,
        }
    }
}

#[repr(C)]
#[derive(Debug)]
pub struct GetCapsetResp {
    pub header: ControlHeader,
    // capset_data: [u8]
}

impl GetCapsetResp {
    pub fn new() -> Self {
        Self {
            header: ControlHeader::default(),
        }
    }
}

#[repr(C)]
#[derive(Debug)]
pub struct ResourceAssignUuid {
    pub header: ControlHeader,
    resource_id: ResourceId,
    padding: u32,
}

impl ResourceAssignUuid {
    pub fn new(resource_id: ResourceId) -> Self {
        Self {
            header: ControlHeader::with_ty(CommandTy::ResourceAssignUuid),
            resource_id,
            padding: 0,
        }
    }
}

#[repr(C)]
#[derive(Debug)]
pub struct ResourceAssignUuidResp {
    pub header: ControlHeader,
    pub uuid: [u8; 16],
}

impl ResourceAssignUuidResp {
    pub fn new() -> Self {
        Self {
            header: ControlHeader::default(),
            uuid: [0; 16],
        }
    }
}

pub const VIRTIO_GPU_BLOB_MEM_GUEST: u32 = 0x0001;
pub const VIRTIO_GPU_BLOB_MEM_HOST3D: u32 = 0x0002;
pub const VIRTIO_GPU_BLOB_MEM_HOST3D_GUEST: u32 = 0x0003;

pub const VIRTIO_GPU_BLOB_FLAG_USE_MAPPABLE: u32 = 0x0001;
pub const VIRTIO_GPU_BLOB_FLAG_USE_SHAREABLE: u32 = 0x0002;
pub const VIRTIO_GPU_BLOB_FLAG_USE_CROSS_DEVICE: u32 = 0x0004;

#[derive(Debug)]
#[repr(C)]
pub struct ResourceCreateBlob {
    pub header: ControlHeader,
    resource_id: ResourceId,
    blob_mem: u32,
    blob_flags: u32,
    nr_entries: u32,
    blob_id: u64,
    size: u64,
}

impl ResourceCreateBlob {
    pub fn new(
        ctx_id: ContextId,
        resource_id: ResourceId,
        size: u64,
        mem: u32,
        flags: u32,
    ) -> Self {
        Self {
            header: ControlHeader::with_ty_and_context(CommandTy::ResourceCreateBlob, ctx_id),
            resource_id,
            blob_mem: mem,
            blob_flags: flags,
            nr_entries: 0,
            blob_id: 0,
            size,
        }
    }
}

#[repr(C)]
#[derive(Debug)]
pub struct SetScanoutBlob {
    pub header: ControlHeader,
    pub rect: GpuRect,
    pub scanout_id: u32,
    pub resource_id: ResourceId,
    pub width: u32,
    pub height: u32,
    pub format: ResourceFormat,
    pub padding: u32,
    pub strides: [u32; 4],
    pub offsets: [u32; 4],
}

impl SetScanoutBlob {
    #[expect(clippy::too_many_arguments, reason = "all required")]
    pub fn new(
        rect: GpuRect,
        scanout_id: u32,
        resource_id: ResourceId,
        width: u32,
        height: u32,
        format: ResourceFormat,
        strides: [u32; 4],
        offsets: [u32; 4],
    ) -> Self {
        Self {
            header: ControlHeader::with_ty(CommandTy::SetScanoutBlob),

            rect,
            scanout_id,
            resource_id,
            width,
            height,
            format,
            padding: 0,
            strides,
            offsets,
        }
    }
}

pub const VIRTIO_GPU_CONTEXT_INIT_CAPSET_ID_MASK: u32 = 0x000000ff;

#[derive(Debug)]
#[repr(C)]
pub struct CtxCreate {
    pub header: ControlHeader,
    nlen: u32,
    context_init: u32,
    debug_name: [u8; 64],
}

impl CtxCreate {
    pub fn new(ctx_id: ContextId, context_init: u32, debug_name: &[u8]) -> Self {
        let nlen = cmp::min(64, debug_name.len());
        let mut cmd = Self {
            header: ControlHeader::with_ty_and_context(CommandTy::CtxCreate, ctx_id),
            nlen: nlen as u32,
            context_init,
            debug_name: [0; 64],
        };
        cmd.debug_name[..nlen].copy_from_slice(&debug_name[..nlen]);
        cmd
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct CtxDestroy {
    pub header: ControlHeader,
}

impl CtxDestroy {
    pub fn new(ctx_id: ContextId) -> Self {
        Self {
            header: ControlHeader::with_ty_and_context(CommandTy::CtxDestroy, ctx_id),
        }
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct CtxAttachResource {
    pub header: ControlHeader,
    resource_id: ResourceId,
    padding: u32,
}

impl CtxAttachResource {
    pub fn new(ctx_id: ContextId, resource_id: ResourceId) -> Self {
        Self {
            header: ControlHeader::with_ty_and_context(CommandTy::CtxAttachResource, ctx_id),
            resource_id,
            padding: 0,
        }
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct CtxDetachResource {
    pub header: ControlHeader,
    resource_id: ResourceId,
    padding: u32,
}

impl CtxDetachResource {
    pub fn new(ctx_id: ContextId, resource_id: ResourceId) -> Self {
        Self {
            header: ControlHeader::with_ty_and_context(CommandTy::CtxDetachResource, ctx_id),
            resource_id,
            padding: 0,
        }
    }
}

pub const VIRTIO_GPU_RESOURCE_FLAG_Y_0_TOP: u32 = 1 << 0;

#[derive(Debug)]
#[repr(C)]
pub struct ResourceCreate3d {
    pub header: ControlHeader,
    resource_id: ResourceId,
    target: u32,
    format: u32,
    bind: u32,
    width: u32,
    height: u32,
    depth: u32,
    array_size: u32,
    last_level: u32,
    nr_samples: u32,
    flags: u32,
    padding: u32,
}

impl ResourceCreate3d {
    #[expect(clippy::too_many_arguments, reason = "all required")]
    pub fn new(
        resource_id: ResourceId,
        target: u32,
        format: u32,
        bind: u32,
        width: u32,
        height: u32,
        depth: u32,
        array_size: u32,
        last_level: u32,
        nr_samples: u32,
        flags: u32,
    ) -> Self {
        Self {
            header: ControlHeader::with_ty(CommandTy::ResourceCreate3d),
            resource_id,
            target,
            format,
            bind,
            width,
            height,
            depth,
            array_size,
            last_level,
            nr_samples,
            flags,
            padding: 0,
        }
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct GpuBox {
    pub x: u32,
    pub y: u32,
    pub z: u32,
    pub w: u32,
    pub h: u32,
    pub d: u32,
}

#[derive(Debug)]
#[repr(C)]
pub struct XferToHost3d {
    pub header: ControlHeader,
    box_: GpuBox,
    offset: u64,
    resource_id: ResourceId,
    level: u32,
    stride: u32,
    layer_stride: u32,
}

impl XferToHost3d {
    pub fn new(
        ctx_id: ContextId,
        box_: GpuBox,
        offset: u64,
        resource_id: ResourceId,
        level: u32,
        stride: u32,
        layer_stride: u32,
    ) -> Self {
        Self {
            header: ControlHeader::with_ty_and_context(CommandTy::TransferToHost3d, ctx_id),
            box_,
            offset,
            resource_id,
            level,
            stride,
            layer_stride,
        }
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct XferFromHost3d {
    pub header: ControlHeader,
    box_: GpuBox,
    offset: u64,
    resource_id: ResourceId,
    level: u32,
    stride: u32,
    layer_stride: u32,
}

impl XferFromHost3d {
    pub fn new(
        ctx_id: ContextId,
        box_: GpuBox,
        offset: u64,
        resource_id: ResourceId,
        level: u32,
        stride: u32,
        layer_stride: u32,
    ) -> Self {
        Self {
            header: ControlHeader::with_ty_and_context(CommandTy::TransferFromHost3d, ctx_id),
            box_,
            offset,
            resource_id,
            level,
            stride,
            layer_stride,
        }
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct Submit3d {
    pub header: ControlHeader,
    size: u32,
    padding: u32,
}

impl Submit3d {
    pub fn new(ctx_id: ContextId, size: u32) -> Self {
        Self {
            header: ControlHeader::with_ty_and_context(CommandTy::Submit3d, ctx_id),
            size,
            padding: 0,
        }
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct ResourceMapBlob {
    pub header: ControlHeader,
    resource_id: ResourceId,
    padding: u32,
    offset: u64,
}

impl ResourceMapBlob {
    pub fn new(resource_id: ResourceId, offset: u64) -> Self {
        Self {
            header: ControlHeader::with_ty(CommandTy::ResourceMapBlob),
            resource_id,
            padding: 0,
            offset,
        }
    }
}

pub const VIRTIO_GPU_MAP_CACHE_MASK: u32 = 0x0f;
pub const VIRTIO_GPU_MAP_CACHE_NONE: u32 = 0x00;
pub const VIRTIO_GPU_MAP_CACHE_CACHED: u32 = 0x01;
pub const VIRTIO_GPU_MAP_CACHE_UNCACHED: u32 = 0x02;
pub const VIRTIO_GPU_MAP_CACHE_WC: u32 = 0x03;

#[derive(Debug)]
#[repr(C)]
pub struct ResourceMapBlobResp {
    pub header: ControlHeader,
    map_info: u32,
    padding: u32,
}

impl ResourceMapBlobResp {
    pub fn new() -> Self {
        Self {
            header: ControlHeader::default(),
            map_info: 0,
            padding: 0,
        }
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct ResourceUnmapBlob {
    pub header: ControlHeader,
    resource_id: ResourceId,
    padding: u32,
}

impl ResourceUnmapBlob {
    pub fn new(resource_id: ResourceId) -> Self {
        Self {
            header: ControlHeader::with_ty(CommandTy::ResourceUnmapBlob),
            resource_id,
            padding: 0,
        }
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct CursorPos {
    pub scanout_id: u32,
    pub x: i32,
    pub y: i32,
    _padding: u32,
}

impl CursorPos {
    pub fn new(scanout_id: u32, x: i32, y: i32) -> Self {
        Self {
            scanout_id,
            x,
            y,
            _padding: 0,
        }
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct UpdateCursor {
    pub header: ControlHeader,
    pub pos: CursorPos,
    pub resource_id: ResourceId,
    pub hot_x: i32,
    pub hot_y: i32,
    _padding: u32,
}

impl UpdateCursor {
    pub fn update_cursor(
        scanout_id: u32,
        x: i32,
        y: i32,
        hot_x: i32,
        hot_y: i32,
        resource_id: ResourceId,
    ) -> Self {
        Self {
            header: ControlHeader::with_ty(CommandTy::UpdateCursor),
            pos: CursorPos::new(scanout_id, x, y),
            resource_id,
            hot_x,
            hot_y,
            _padding: 0,
        }
    }
}

#[derive(Debug)]
#[repr(C)]
pub struct MoveCursor {
    pub header: ControlHeader,
    pub pos: CursorPos,
    pub resource_id: ResourceId,
    pub hot_x: i32,
    pub hot_y: i32,
    _padding: u32,
}

impl MoveCursor {
    /// QEMU QUIRK: This should not have a `resource_id` argument, but
    /// unfortunately QEMU has a bug where it reads the `resource_id` field from
    /// the cursor command when calling `qemu_console_set_mouse`, rather than
    /// reading the stored `resource_id` from the last cursor update command.
    pub fn move_cursor(scanout_id: u32, x: i32, y: i32, resource_id: ResourceId) -> Self {
        Self {
            header: ControlHeader::with_ty(CommandTy::MoveCursor),
            pos: CursorPos::new(scanout_id, x, y),
            resource_id,
            hot_x: 0,
            hot_y: 0,
            _padding: 0,
        }
    }
}
