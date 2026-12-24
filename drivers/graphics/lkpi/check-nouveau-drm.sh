#!/usr/bin/env bash
# Compile the vendored nouveau DRM layer (../nouveau/src-drm, see ../nouveau/fetch-drm.sh) against lkpi + drm-kmod.
#   ./check-nouveau-drm.sh            all files, summary in out-nvdrm/status.txt
#   ./check-nouveau-drm.sh FILE.c...  paths relative to ../nouveau/src-drm, with errors
set -uo pipefail
cd "$(dirname "$0")"
source ./flags.sh
N=../nouveau/src
D=../nouveau/src-drm
NF=(-I include/redox/nouveau-drm -I $D/nouveau -I $D -I $D/include -I $N -I $N/include -I $N/nvkm -I $N/include/nvkm -I $N/include/nvkm/core
    -DCONFIG_NOUVEAU_DEBUG=5 -DCONFIG_NOUVEAU_DEBUG_DEFAULT=3 -DCONFIG_NOUVEAU_PLATFORM_DRIVER -DCONFIG_ARCH_TEGRA
    -include redox/nouveau_compat.h -include linux/maple_tree.h -UKBUILD_MODNAME '-DKBUILD_MODNAME="nouveau"')
mkdir -p out-nvdrm
# The vendored tree is never edited; a file that needs a mechanical change is compiled from a patched copy.
# nouveau_ttm.c: drm_device.anon_inode is Linux-only in drm-kmod (#ifdef __linux__); the mapping is unused here.
src() {
    case $1 in
    */nouveau/nouveau_ttm.c)
        sed 's/dev->anon_inode->i_mapping/NULL/' "$1" > out-nvdrm/nouveau_ttm_patched.c
        echo out-nvdrm/nouveau_ttm_patched.c ;;
    *) echo "$1" ;;
    esac
}
if [ $# -gt 0 ]; then
    for f in "$@"; do echo "== $f"; $CC "${CFLAGS[@]}" "${NF[@]}" -c "$(src "$D/$f")" -o out-nvdrm/one.o 2>&1 | grep -E 'error|fatal' | awk '!s[$0]++' | head -${LINES_MAX:-25}; done
    exit 0
fi
: > out-nvdrm/status.txt
# nouveau_drm.c and nouveau_platform.c are the PCI/OF/module-parameter probe layer; they are replaced by the
# Tegra platform probe (src/tegra), so they are vendored for reference and skipped here.
SKIP="nouveau/nouveau_drm.c nouveau/nouveau_platform.c"
for f in $(cd $D && find nouveau nvif -name '*.c' | sort); do
    case " $SKIP " in *" $f "*) echo "SKIP $f" >> out-nvdrm/status.txt; continue ;; esac
    o=out-nvdrm/$(echo "$f" | tr / _).o
    if err=$($CC "${CFLAGS[@]}" "${NF[@]}" -c "$(src "$D/$f")" -o "$o" 2>&1); then echo "OK   $f" >> out-nvdrm/status.txt
    else echo "FAIL $f :: $(echo "$err" | grep -m1 -E 'error|fatal' | sed "s|.*/||")" >> out-nvdrm/status.txt; fi
done
echo "$(grep -c ^OK out-nvdrm/status.txt) compile, $(grep -c ^SKIP out-nvdrm/status.txt) skipped, $(grep -c ^FAIL out-nvdrm/status.txt) fail (details in out-nvdrm/status.txt)"
