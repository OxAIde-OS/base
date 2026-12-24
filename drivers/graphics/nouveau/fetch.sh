#!/usr/bin/env bash
# Re-create src/ from the pinned upstream Linux commit (see VENDOR.md).
#
#   ./fetch.sh          fetch the pinned commit and rebuild src/
#   ./fetch.sh --check  rebuild into a temp dir and diff against src/ (no changes)
#
# Upstream: https://git.kernel.org/pub/scm/linux/kernel/git/torvalds/linux.git
# (mirror used for the fetch: https://github.com/torvalds/linux.git, same objects).
set -euo pipefail
cd "$(dirname "$0")"
LINUX_COMMIT=8e6c3adc3a617e5bc13163945af4cbece30ee0f3   # master, 2026-12-23
UP=drivers/gpu/drm/nouveau
OUT=src
[ "${1:-}" = --check ] && OUT=$(mktemp -d)

work=$(mktemp -d); trap 'rm -rf "$work"' EXIT
git init -q "$work/linux"
git -C "$work/linux" remote add origin https://github.com/torvalds/linux.git
git -C "$work/linux" sparse-checkout set --no-cone /$UP/nvkm/ /$UP/include/
git -C "$work/linux" fetch -q --depth 1 --filter=blob:none origin "$LINUX_COMMIT"
git -C "$work/linux" checkout -q FETCH_HEAD
[ "$(git -C "$work/linux" rev-parse HEAD)" = "$LINUX_COMMIT" ] || { echo "pinned commit mismatch" >&2; exit 1; }

rm -rf "$OUT"; mkdir -p "$OUT"
cp -a "$work/linux/$UP/nvkm" "$work/linux/$UP/include" "$OUT/"

# Removed: GSP-RM firmware protocol trees (Turing and later, not GV11B), the NVIDIA
# RM header dumps except nvtypes.h, and the one GPL-only file (G98 SEC microcode source).
rm -rf "$OUT/nvkm/subdev/gsp/rm/r535" "$OUT/nvkm/subdev/gsp/rm/r570"
find "$OUT/include/nvrm" -type f ! -name nvtypes.h -delete
find "$OUT/include/nvrm" -type d -empty -delete
rm -f "$OUT/nvkm/engine/sec/fuc/g98.fuc0s"
# Any other GPL-only file must never be vendored.
if grep -rlE 'SPDX-License-Identifier: *GPL-[0-9.]+(-only|-or-later)?[[:space:]]*(\*/)?$' "$OUT"; then
    echo "GPL-only file found, refusing" >&2; exit 1
fi
if [ "${1:-}" = --check ]; then diff -r "$OUT" src && echo "src/ matches the pinned commit"; rm -rf "$OUT"; fi
