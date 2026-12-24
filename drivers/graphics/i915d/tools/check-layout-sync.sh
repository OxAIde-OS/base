#!/bin/bash
# The i915 layout table exists twice: here (src/gpu_layouts.rs, types come from
# drm-render) and in relibc (src/header/sys_ioctl/redox/gpu_layouts.rs, types
# inline). Their tables (from the first "// drm_i915" comment on) must be
# identical. Usage: check-layout-sync.sh [path-to-relibc-gpu_layouts.rs]
here=$(dirname "$0")/../src/gpu_layouts.rs
rl=${1:-$(dirname "$0")/../../../../../relibc/source/src/header/sys_ioctl/redox/gpu_layouts.rs}
tab() { awk '/^\/\/ drm_i915/ {p=1} p' "$1"; }
if diff <(tab "$here") <(tab "$rl") >/dev/null; then echo "layout tables in sync"; else echo "layout tables DIFFER"; diff <(tab "$here") <(tab "$rl") | head -20; exit 1; fi
