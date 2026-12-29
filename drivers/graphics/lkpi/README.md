# lkpi: LinuxKPI on Redox (for drm-kmod i915)

Goal: run Linux's DRM core and i915 driver, as ported to FreeBSD by
drm-kmod, as a Redox userspace daemon. The plan has three layers:

```
drm-kmod drm + i915   (MIT; vendor/drm-kmod, plus patches/*.patch applied by apply-patches.sh)
drm-kmod dma-buf      (BSD-2 dma-fence/-array/-chain, MIT dma-resv)
FreeBSD LinuxKPI      (BSD-2; vendor/freebsd/sys/compat/linuxkpi, unmodified)
include/redox/*.h     (MIT, ours) FreeBSD-kernel compatibility layer:
                      types, atomic(9), malloc(9), locks, callout, taskqueue,
                      newbus, busdma, vm_page, ...
src/kern/             (MIT, ours) the kernel services behind those headers:
                      threads, sleepqueues, locks, callouts, taskqueues,
                      newbus, busdma, contiguous memory, device nodes
src/host/             (MIT, ours) the relibc half: pthreads, clocks, heap,
                      memory scheme (DMA memory, virt->phys)
src/test/             lkpi-test, incl. a KMS-only test DRM driver on a
                      fake PCI function
```

`src/kern/lkpi_dev.h` is the device-node API the DRM scheme uses: open
`dri/card0`, ioctl with Linux-encoded commands, read events, poll with a
wakeup hook.

## Licensing

- Our headers and backend: MIT.
- LinuxKPI: BSD-2. Some headers are dual GPL/BSD or GPL/MIT; we use them
  under the BSD/MIT terms.
- drm-kmod drm + i915: MIT. drm-kmod's `drivers/dma-buf`: `dma-fence*.c`
  and `dma-buf*.c` are BSD-2 rewrites (Beckhoff, Matt Macy), `dma-resv.c`
  is MIT; `sync_file.c` and `dma-fence-unwrap.c` are GPL-only and deleted.
- `fetch-vendor.sh` deletes every GPL-only file (`linuxkpi/gplv2`,
  tracing, selftests, `drm_writeback.c`, `drm_hdcp_helper.c`, ...) after
  each fetch, so none of them can reach an include path. Where something
  needs them, write an MIT stub. Policy: no GPL code unless it is a
  separately, dynamically loaded unit.

## Use

```
./fetch-vendor.sh            # pinned FreeBSD + drm-kmod commits into vendor/ (git-ignored)
./check.sh                   # compile everything in lists/*.txt; summary + out/status.txt
./check.sh drm-kmod/drivers/gpu/drm/drm_mm.c   # one file, first distinct errors
./build.sh                   # backend + vendor objects -> out/lkpi-test (stubs for what is missing)
./link.sh                    # group the remaining stubs by subsystem -> backend-symbols.txt
./autostub.sh FILE           # create wrapper headers for missing FreeBSD sys/vm/machine headers
```

The compile is freestanding: `-nostdinc`, plus our own `stdint.h` and
`limits.h`, because this GCC ships neither. relibc's userspace headers must
never meet kernel-style names such as the 3-argument `malloc`. The backend
is a separate set of translation units that include libc and do not
include the compat headers.

## Conventions

- `include/sys/*.h`, `vm/*.h`, `machine/*.h` are one-line wrappers around
  a topic header in `include/redox/`.
- Networking headers that LinuxKPI's `list.h` includes only for name
  hygiene are empty files.
- Pure-definition FreeBSD headers (`pcireg.h`, `ioccom.h`, `sbuf.h`,
  `queue.h`, `tree.h`, ...) come unmodified from vendor/ through
  `-idirafter`.
- Lock objects carry 64 bytes of opaque storage for a pthread object. The
  backend must check the size.
