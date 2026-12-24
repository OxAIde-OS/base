#!/usr/bin/env bash
# Re-create src-drm/ (the nouveau DRM layer for a headless render node) from pinned Linux commits.
#
#   ./fetch-drm.sh          fetch the pinned commits and rebuild src-drm/
#   ./fetch-drm.sh --check  rebuild into a temp dir and diff against src-drm/ (no changes)
#
# Two pins (see VENDOR.md):
#   DRM_COMMIT   nouveau_*.c/h, *_fence.c: Linux v6.14, the level of the drm-kmod core we compile against
#                ("drift option (a)"). DRM_COMMIT=$NVKM_COMMIT gives the master set instead (option (b)).
#   nouveau_svm.h is NOT vendored (no licence notice, several authors); lkpi/include/redox/nouveau-drm/ has a stub.
#   NVKM_COMMIT  nvif/*.c and include/uapi/drm/nouveau_drm.h: the same master pin as fetch.sh, so that they
#                match the vendored nvkm and include/nvif headers.
set -euo pipefail
cd "$(dirname "$0")"
NVKM_COMMIT=8e6c3adc3a617e5bc13163945af4cbece30ee0f3   # master, 2026-12-23 (same as fetch.sh)
DRM_COMMIT=${DRM_COMMIT:-38fec10eb60d687e30c8c6b5420d86e8149f7557}   # tag v6.14
UP=drivers/gpu/drm/nouveau
OUT=src-drm
[ "${1:-}" = --check ] && OUT=$(mktemp -d)

# The headless GV11B render node does not need display, KMS, HMM (svm/dmem), bios, acpi, vga, hwmon,
# led, backlight, debugfs, 32-bit ioctl compat, or the pre-Kepler buffer-move/fence generations.
# The last line of DRM_FILES lists headers only (structs that nouveau_drv.h and the ioctl code include).
DRM_FILES="nouveau_drm.c nouveau_drv.h nouveau_ioctl.h nouveau_reg.h nouveau_abi16.c nouveau_abi16.h
 nouveau_gem.c nouveau_gem.h nouveau_bo.c nouveau_bo.h nouveau_boa0b5.c nouveau_bo90b5.c nouveau_bo85b5.c
 nouveau_ttm.c nouveau_ttm.h nouveau_mem.c nouveau_mem.h nouveau_vmm.c nouveau_vmm.h nouveau_sgdma.c
 nouveau_prime.c nouveau_uvmm.c nouveau_uvmm.h nouveau_exec.c nouveau_exec.h nouveau_sched.c nouveau_sched.h
 nouveau_chan.c nouveau_chan.h nouveau_dma.c nouveau_dma.h nouveau_fence.c nouveau_fence.h nouveau_nvif.c
 nouveau_platform.c nouveau_platform.h nvc0_fence.c nv84_fence.c nv50_fence.c nv10_fence.c nv10_fence.h
 nv04_fence.c nv17_fence.c
 nouveau_acpi.h nouveau_bios.h nouveau_connector.h nouveau_crtc.h nouveau_debugfs.h nouveau_display.h
 nouveau_dmem.h nouveau_encoder.h nouveau_hwmon.h nouveau_led.h nouveau_vga.h nv50_display.h"
# Taken from NVKM_COMMIT even when DRM_COMMIT is older: they call the nvif <-> nvkm interface, which changed
# between v6.14 and master (nvif_driver.suspend() got a "runtime" argument).
MASTER_FILES="nouveau_nvif.c gv100_fence.c nouveau_chan.c nouveau_chan.h nouveau_dma.c nouveau_dma.h nouveau_abi16.c nouveau_abi16.h nouveau_gem.c nouveau_gem.h nouveau_exec.c nouveau_exec.h nouveau_bo.c nouveau_bo.h nouveau_drv.h"
DISP_HEADERS="dispnv04/disp.h"   # pulled in by nouveau_encoder.h
NVIF_FILES="client device driver event fifo mem mmu object timer user userc361 vmm chan chan506f chan906f chanc36f"

work=$(mktemp -d); trap 'rm -rf "$work"' EXIT
fetch() {   # dir commit
    git init -q "$work/$1"
    git -C "$work/$1" remote add origin https://github.com/torvalds/linux.git
    git -C "$work/$1" sparse-checkout set --no-cone /$UP/ /include/uapi/drm/nouveau_drm.h
    git -C "$work/$1" fetch -q --depth 1 --filter=blob:none origin "$2"
    git -C "$work/$1" checkout -q FETCH_HEAD
    [ "$(git -C "$work/$1" rev-parse HEAD)" = "$2" ] || { echo "pinned commit mismatch ($2)" >&2; exit 1; }
}
fetch drm "$DRM_COMMIT"
[ "$NVKM_COMMIT" = "$DRM_COMMIT" ] && ln -s drm "$work/nvkm" || fetch nvkm "$NVKM_COMMIT"

rm -rf "$OUT"; mkdir -p "$OUT/nouveau" "$OUT/nvif" "$OUT/include/uapi/drm" "$OUT/nouveau/dispnv04"
for f in $DRM_FILES; do
    [ -f "$work/drm/$UP/$f" ] && cp "$work/drm/$UP/$f" "$OUT/nouveau/$f" || echo "not in $DRM_COMMIT: $f" >&2
done
for f in $DISP_HEADERS; do cp "$work/drm/$UP/$f" "$OUT/nouveau/$f"; done
for f in $MASTER_FILES; do cp "$work/nvkm/$UP/$f" "$OUT/nouveau/$f"; done
for f in $NVIF_FILES; do cp "$work/nvkm/$UP/nvif/$f.c" "$OUT/nvif/$f.c"; done
cp "$work/nvkm/include/uapi/drm/nouveau_drm.h" "$OUT/include/uapi/drm/"
# Any GPL-only file must never be vendored.
if grep -rlE 'SPDX-License-Identifier: *GPL-[0-9.]+(-only|-or-later)?[[:space:]]*(\*/)?$' "$OUT"; then
    echo "GPL-only file found, refusing" >&2; exit 1
fi
# Licence table, same format as LICENSES.tsv.
(cd "$OUT" && for f in $(find . -type f | sort | cut -c3-); do
    if l=$(grep -m1 -oE 'SPDX-License-Identifier: *[^*]*[^* ]' "$f"); then l=${l#SPDX-License-Identifier: }
    elif grep -q 'Permission is hereby granted, free of charge' "$f"; then l="MIT (notice text)"
    else l="NO NOTICE"; fi
    printf '%s\t%s\n' "$f" "$l"
done) > "$work/lic.tsv"
if [ "${1:-}" = --check ]; then
    diff -r "$OUT" src-drm && echo "src-drm/ matches the pinned commits"
    diff <(tail -n +2 LICENSES-drm.tsv) "$work/lic.tsv" && echo "LICENSES-drm.tsv is current"
    rm -rf "$OUT"
else
    { echo "# path	licence as found in the file (nouveau_* from $DRM_COMMIT; nvif/*.c, the uapi header and the nvif-facing files [$MASTER_FILES] from $NVKM_COMMIT)"; cat "$work/lic.tsv"; } > LICENSES-drm.tsv
fi
