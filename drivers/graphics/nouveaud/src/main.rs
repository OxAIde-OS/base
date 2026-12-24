//! nouveaud: Linux's nouveau (nvkm + the DRM layer) on the LinuxKPI backend, for the Tegra194 GV11B GPU.
//!
//! The daemon powers the GPU up, brings the nouveau DRM device up with `drm_dev_register` on the platform
//! parent, and serves the render node `/scheme/gpu.nouveau/renderD128` (also linked as /dev/dri/renderD128)
//! through the shared drm-render relay. There is no display here (the Tegra display driver is a later stage).

use drm_render::layout::Layout;
use drm_render::{DrmFile, RenderDriver};
use syscall::error::{Error, Result, EINVAL};

#[path = "../../nouveau/render/nouveau_layouts.rs"]
mod nouveau_layouts;
// nouveau_layouts.rs says `crate::layout`.
use drm_render::layout;

extern "C" {
    fn nouveaud_init(power_cycle: libc::c_int) -> libc::c_int;
}

/// DRM_NOUVEAU_GEM_INFO (0x84 with DRM_COMMAND_BASE): struct drm_nouveau_gem_info.
#[repr(C)]
#[derive(Default)]
struct GemInfo {
    handle: u32,
    domain: u32,
    size: u64,
    offset: u64,
    map_handle: u64,
    tile_mode: u32,
    tile_flags: u32,
}
const DRM_NOUVEAU_GEM_INFO_NR: u32 = 0x84;

struct Nouveau;

impl RenderDriver for Nouveau {
    const SCHEME: &'static str = "gpu.nouveau";
    const DEV_NODE: &'static str = "dri/renderD128";
    const LOG: &'static str = "nouveaud";
    // GEM_CPU_PREP waits for the GPU; EXEC and VM_BIND with wait syncs can too.
    const BLOCKING_WORKERS: bool = true;

    fn layout(nr: u8, size: usize) -> Option<&'static Layout> {
        nouveau_layouts::layout(nr, size).or_else(|| drm_render::generic::generic_layout(nr, size))
    }

    fn validate(nr: u32, _size: usize, payload: &[u8]) -> Result<()> {
        let u32_at = |at: usize| drm_render::rd_u32(payload, at);
        match nr {
            0x51 if u32_at(0) > nouveau_layouts::MAX_VM_BIND_OPS || u32_at(8) > nouveau_layouts::MAX_SYNCS || u32_at(12) > nouveau_layouts::MAX_SYNCS => {
                Err(Error::new(EINVAL))
            }
            0x52 if u32_at(4) > nouveau_layouts::MAX_EXEC_PUSHES || u32_at(8) > nouveau_layouts::MAX_SYNCS || u32_at(12) > nouveau_layouts::MAX_SYNCS => {
                Err(Error::new(EINVAL))
            }
            _ => Ok(()),
        }
    }

    fn is_device_query(nr: u32) -> bool {
        nouveau_layouts::is_device_query(nr as u8)
    }

    fn dmabuf_mmap_offset(file: &DrmFile, handle: u32) -> std::result::Result<u64, i32> {
        let mut info = GemInfo { handle, ..Default::default() };
        file.ioctl(DRM_NOUVEAU_GEM_INFO_NR, &mut info)?;
        Ok(info.map_handle)
    }

    fn gem_create_size(nr: u32, payload: &[u8]) -> Option<u64> {
        // GEM_NEW { info.handle, domain, size@8, ... }: the size field of the embedded info.
        (nr == 0x80 && payload.len() >= 16).then(|| drm_render::rd_u64(payload, 8))
    }

    fn blocking(nr: u32, payload: &[u8]) -> bool {
        match nr {
            0x82 => true,                                                // GEM_CPU_PREP
            0x51 | 0x52 => payload.len() >= 12 && drm_render::rd_u32(payload, 8) != 0, // waits on syncs
            _ => false,
        }
    }
}

fn main() {
    common::setup_logging("graphics", "gpu", "nouveaud", common::output_level(), common::file_level());
    let power_cycle = !std::env::args().any(|a| a == "--nopg");
    let r = unsafe { nouveaud_init(power_cycle as libc::c_int) };
    if r != 0 {
        log::error!("nouveaud: GPU bring-up failed ({r}); nothing to serve");
        std::process::exit(1);
    }
    drm_render::spawn::<Nouveau>();
    loop {
        std::thread::sleep(std::time::Duration::from_secs(3600));
    }
}
