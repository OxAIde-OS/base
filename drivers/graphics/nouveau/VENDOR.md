# nouveau (nvkm), vendored from Linux

| | |
|---|---|
| Upstream | Linux kernel, `drivers/gpu/drm/nouveau` |
| Canonical URL | https://git.kernel.org/pub/scm/linux/kernel/git/torvalds/linux.git (torvalds/linux) |
| Fetched from | https://github.com/torvalds/linux.git (same objects, mirror of the above) |
| Pinned commit | `8e6c3adc3a617e5bc13163945af4cbece30ee0f3` (master, 2026-12-23) |
| Why master | Support for GV11B (Tegra194 / Jetson Xavier NX) was merged on 2026-12-11 and is not in any release (v6.14 has none of it) |
| Licence | MIT (see below); the `MODULE_LICENSE("GPL and additional rights")` tag in `nouveau_drm.c` is not vendored |
| Fetch script | `./fetch.sh` rebuilds `src/` from the pinned commit; `./fetch.sh --check` verifies that `src/` is byte-identical to it |

## What is here

`src/nvkm/` and `src/include/` of `drivers/gpu/drm/nouveau`, with the upstream paths kept
(`src/nvkm/subdev/acr/gv11b.c` is `drivers/gpu/drm/nouveau/nvkm/subdev/acr/gv11b.c`). The nouveau
DRM/KMS glue (`nouveau_*.c`, `dispnv04`, `dispnv50`) is not vendored yet; it is added when the render
node is built, against the drm-kmod core.

Upstream files are unmodified. Local changes (the `nvidia,gv11b` platform entry, shims) live outside
`src/`.

## DRM layer (`src-drm/`)

`./fetch-drm.sh` builds `src-drm/` (the part of nouveau between nvkm and the DRM uapi that Mesa NVK needs
for a headless GV11B render node; plan in `handoff/task54-nouveau-uapi-plan-1224.md`). Two pins, "drift
option (a)": `nouveau_*.c/h` and the fence files come from **Linux v6.14** (`38fec10eb60d`), the level of
the drm-kmod core we compile against; `nvif/*.c`, `nouveau_nvif.c`, `gv100_fence.c` and the uapi header
`include/uapi/drm/nouveau_drm.h` come from the **nvkm master pin** (`8e6c3adc3a61`) so they match the vendored
nvkm and `include/nvif`. `DRM_COMMIT=8e6c3adc3a617e5bc13163945af4cbece30ee0f3 ./fetch-drm.sh` builds the
all-master set (option (b)); it does not compile against the 6.14 core (`ttm_bo_fini` and more).
`LICENSES-drm.tsv` lists the licences (0 GPL-only; `nouveau_ttm.c` `GPL-2.0 OR MIT`; 2 no-notice headers,
see `PROVENANCE.md`). Not vendored: display/KMS, HMM (`nouveau_svm`, `nouveau_dmem` sources), bios, acpi,
vga, hwmon, led, backlight, debugfs. `lkpi/check-nouveau-drm.sh` compiles it (41 files OK, 2 skipped: the
PCI/OF probe `nouveau_drm.c` and `nouveau_platform.c`, which the Tegra platform probe replaces).

## Removed from upstream

- `nvkm/subdev/gsp/rm/r535/` and `nvkm/subdev/gsp/rm/r570/`: the GSP-RM firmware protocol
  (Turing and later GPUs; GV11B has no GSP).
- `include/nvrm/`, everything except `nvtypes.h` (NVIDIA RM header dumps for GSP-RM, same reason).
- `nvkm/engine/sec/fuc/g98.fuc0s`: the only GPL-only file in the tree (G98 SEC microcode source, a
  2008 Tesla chip). `fetch.sh` also refuses to finish if any file with a GPL-only SPDX line remains.

## Licences

`LICENSES.tsv` lists every vendored file with the licence found in it:

| found in the file | files |
|---|---|
| `SPDX-License-Identifier: MIT` | 373 |
| MIT permission notice text (no SPDX line) | 651 |
| **no notice at all** | 42 |

All upstream notices are kept as they are. The 42 files without a notice are headers and a few
firmware-script stubs written by the nouveau maintainer; `PROVENANCE.md` records the per-file history
and why they are treated as MIT (the maintainer's own statement that the project is MIT and that
files without boilerplate "were simply missing the boiler plate"). No notice has been added to them.
`needed.txt` lists the 27 of them that the current aarch64 build includes.

## Not vendored, never committed

NVIDIA's GV11B firmware (`linux-firmware: nvidia/gv11b/*`, "License For Customer Use of NVIDIA
Software") stays local-only until the redistribution question is decided.

## Building

Nothing builds this directory by itself. `drivers/graphics/lkpi` (branch `i73-lkpi-aarch64`) has
`check-nouveau.sh`, which compiles `nvkm/` against lkpi and lists the missing-API shims.
