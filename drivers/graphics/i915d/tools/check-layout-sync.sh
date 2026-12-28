#!/bin/bash
# The render-node layout tables exist on both sides of the wire: in the daemons and in relibc's client
# (src/header/sys_ioctl/redox/). Their tables must be identical:
#   i915    : i915d/src/gpu_layouts.rs  (from the first "// drm_i915" comment on)  vs gpu_layouts.rs
#   generic : drm-render/src/generic.rs (from "pub const LAYOUTS" to "];")        vs gpu_layouts_generic.rs
#   nouveau : nouveau/render/nouveau_layouts.rs (from the "/// sizeof(struct drm_nouveau_sync)" line to the
#             closing "];"; only if that file exists in this tree)                 vs gpu_layouts_nouveau.rs
# Usage: check-layout-sync.sh [relibc sys_ioctl/redox directory]
d=$(cd "$(dirname "$0")/.." && pwd)
gfx=$d/..
rl=${1:-$gfx/../../../../relibc/source/src/header/sys_ioctl/redox}
seg() { awk -v s="$2" '$0 ~ s {p=1} p {print} p && /^\];/ {exit}' "$1"; }
i915() { awk '/^\/\/ drm_i915/ {p=1} p' "$1"; }
bad=0
cmp3() { # name daemon-extract relibc-extract
    if diff <(eval "$2") <(eval "$3") >/dev/null; then echo "$1: in sync"; else echo "$1: DIFFER"; diff <(eval "$2") <(eval "$3") | head -20; bad=1; fi
}
cmp3 i915 "i915 $d/src/gpu_layouts.rs" "i915 $rl/gpu_layouts.rs"
cmp3 generic "seg $gfx/drm-render/src/generic.rs '^pub const LAYOUTS'" "seg $rl/gpu_layouts_generic.rs '^pub const LAYOUTS'"
nv=$gfx/nouveau/render/nouveau_layouts.rs
if [ -f "$nv" ]; then
    cmp3 nouveau "seg $nv '^/// sizeof.struct drm_nouveau_sync'" "seg $rl/gpu_layouts_nouveau.rs '^/// sizeof.struct drm_nouveau_sync'"
else echo "nouveau: skipped ($nv not in this tree)"; fi
exit $bad
