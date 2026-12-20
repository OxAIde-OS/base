//! `virtio-gpu` is a virtio based graphics adapter. It can operate in 2D mode and in 3D mode.
//!
//! XXX: 3D mode will offload rendering ops to the host gpu and therefore requires a GPU with 3D support
//! on the host machine.

// Notes for the future:
//
// `virtio-gpu` 2D acceleration is just blitting. 3D acceleration has 2 kinds:
//      - virgl - OpenGL
//      - venus - Vulkan
//
// The Venus driver requires support for the following from the `virtio-gpu` kernel driver:
//     - VIRTGPU_PARAM_3D_FEATURES
//     - VIRTGPU_PARAM_CAPSET_QUERY_FIX
//     - VIRTGPU_PARAM_RESOURCE_BLOB
//     - VIRTGPU_PARAM_HOST_VISIBLE
//     - VIRTGPU_PARAM_CROSS_DEVICE
//     - VIRTGPU_PARAM_CONTEXT_INIT
//
// cc https://docs.mesa3d.org/drivers/venus.html
// cc https://docs.mesa3d.org/drivers/virgl.html

use std::os::fd::AsRawFd;
use std::sync::atomic::{AtomicU32, Ordering};

use driver_graphics::GraphicsAdapter;
use event::{user_data, EventQueue};
use pcid_interface::PciFunctionHandle;
use spec::*;

mod scheme;
mod spec;

static RESOURCE_ALLOC: AtomicU32 = AtomicU32::new(1); // XXX: 0 is reserved for whatever that takes `resource_id`.

#[derive(PartialEq, Eq, Debug, Copy, Clone)]
#[repr(C)]
struct ResourceId(u32);

impl ResourceId {
    const NONE: ResourceId = ResourceId(0);

    fn alloc() -> Self {
        ResourceId(RESOURCE_ALLOC.fetch_add(1, Ordering::SeqCst))
    }
}

static CONTEXT_ALLOC: AtomicU32 = AtomicU32::new(1);

#[derive(PartialEq, Eq, Debug, Copy, Clone)]
#[repr(C)]
struct ContextId(u32);

impl ContextId {
    const NONE: ContextId = ContextId(0);

    #[expect(dead_code)]
    fn alloc() -> Self {
        ContextId(CONTEXT_ALLOC.fetch_add(1, Ordering::SeqCst))
    }
}

fn main() {
    pcid_interface::pci_daemon(daemon_runner);
}

fn daemon_runner(redox_daemon: daemon::Daemon, pcid_handle: PciFunctionHandle) -> ! {
    daemon(redox_daemon, pcid_handle).unwrap();
    unreachable!();
}

fn daemon(daemon: daemon::Daemon, mut pcid_handle: PciFunctionHandle) -> anyhow::Result<()> {
    common::setup_logging(
        "graphics",
        "pci",
        "virtio-gpud",
        common::output_level(),
        common::file_level(),
    );

    // Double check that we have the right device.
    //
    // 0x1050 - virtio-gpu
    let pci_config = pcid_handle.config();

    assert_eq!(pci_config.func.full_device_id.device_id, 0x1050);
    log::info!("virtio-gpu: initiating startup sequence :^)");

    let device = virtio_core::probe_device(&mut pcid_handle)?;
    let config = unsafe { &mut *(device.device_space as *mut GpuConfig) };

    // Negotiate features.
    let has_edid = device.transport.check_device_feature(VIRTIO_GPU_F_EDID);
    if has_edid {
        device.transport.ack_driver_feature(VIRTIO_GPU_F_EDID);
    }
    device.transport.finalize_features();

    // Queue for sending control commands.
    let control_queue = device.setup_queue()?;

    // Queue for sending cursor updates.
    let cursor_queue = device.setup_queue()?;

    let config_irq = device.alloc_irq();
    device.transport.setup_config_notify(&config_irq);

    device.transport.run_device();

    // Needs to be before GpuScheme::new to avoid a deadlock due to initnsmgr blocking on
    // /scheme/event as it is already blocked on opening /scheme/display.virtio-gpu.
    // FIXME change the initnsmgr to not block on openat for the target scheme.
    let event_queue: EventQueue<Source> =
        EventQueue::new().expect("virtio-gpud: failed to create event queue");

    let mut scheme = scheme::GpuScheme::new(
        format!("pci:{}", pcid_handle.config().func.addr),
        config,
        control_queue.clone(),
        cursor_queue.clone(),
        device.transport.clone(),
        has_edid,
    )?;
    daemon.ready();

    user_data! {
        enum Source {
            Scheme,
            Interrupt,
        }
    }

    event_queue
        .subscribe(
            scheme.event_handle().raw(),
            Source::Scheme,
            event::EventFlags::READ,
        )
        .unwrap();
    event_queue
        .subscribe(
            config_irq.irq_handle().as_raw_fd() as usize,
            Source::Interrupt,
            event::EventFlags::READ,
        )
        .unwrap();

    let all = [Source::Scheme, Source::Interrupt];
    for event in all
        .into_iter()
        .chain(event_queue.map(|e| e.expect("virtio-gpud: failed to get next event").user_data))
    {
        match event {
            Source::Scheme => {
                scheme
                    .tick()
                    .expect("virtio-gpud: failed to process scheme events");
                futures::executor::block_on(scheme.adapter().unref_all_delayed());
            }
            Source::Interrupt => loop {
                let before_gen = device.transport.config_generation();

                let events = scheme.adapter().config.events_read.get();

                if events & VIRTIO_GPU_EVENT_DISPLAY != 0 {
                    let (adapter, objects) = scheme.adapter_and_kms_objects_mut();
                    futures::executor::block_on(async { adapter.update_displays().await.unwrap() });
                    for connector_id in objects.connector_ids().to_vec() {
                        // FIXME remove this probe_connector in favor of client driver probing once
                        // all clients listen for hotplug events.
                        adapter.probe_connector(objects, connector_id).unwrap();
                    }
                    for connector_id in objects.connector_ids().to_vec() {
                        scheme.notify_connector_hotplug(connector_id);
                    }
                    scheme
                        .adapter_mut()
                        .config
                        .events_clear
                        .set(VIRTIO_GPU_EVENT_DISPLAY);
                }

                let after_gen = device.transport.config_generation();
                if before_gen == after_gen {
                    break;
                }
            },
        }
    }

    std::process::exit(0);
}
