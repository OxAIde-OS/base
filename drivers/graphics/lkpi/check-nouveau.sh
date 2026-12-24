#!/usr/bin/env bash
# Compile the vendored nouveau nvkm sources (../nouveau/src) against the Redox compat layer.
#   ./check-nouveau.sh            all nvkm/*.c, summary in out-nv/status.txt
#   ./check-nouveau.sh FILE.c...  paths relative to ../nouveau/src, with full errors
set -uo pipefail
cd "$(dirname "$0")"
source ./flags.sh
N=../nouveau/src   # vendored by ../nouveau/fetch.sh (see ../nouveau/VENDOR.md)
NF=(-I $N/nvkm/engine/device -I $N -I $N/include -I $N/nvkm -I $N/include/nvkm -I $N/include/nvkm/core -I $N/nvkm/subdev/gsp
    -DCONFIG_NOUVEAU_DEBUG=5 -DCONFIG_NOUVEAU_DEBUG_DEFAULT=3 -DCONFIG_NOUVEAU_PLATFORM_DRIVER -DCONFIG_ARCH_TEGRA
    -include redox/nouveau_compat.h
    -UKBUILD_MODNAME '-DKBUILD_MODNAME="nouveau"')
mkdir -p out-nv
# The vendored tree is never edited. Where a file needs a mechanical change, the build compiles a
# patched copy: tegra.c reads dev.pm_domain, which LinuxKPI's struct device does not have.
nvsrc() {
    case $1 in
    */nvkm/engine/device/tegra.c)
        sed 's/!tdev->pdev->dev.pm_domain/!lkpi_tegra_has_pm_domain(\&tdev->pdev->dev)/' "$1" > out-nv/tegra_patched.c
        echo out-nv/tegra_patched.c ;;
    */nvkm/core/subdev.c)
        if [ -n "${NVTRACE:-}" ]; then
            sed -e 's|^\tsubdev->debug = nvkm_dbgopt(device->dbgopt, subdev->name);|\tprintf("T: subdev %s\\n", subdev->name);\n&|' "$1" > out-nv/subdev_traced.c
            echo out-nv/subdev_traced.c
        else echo "$1"; fi ;;
    */nvkm/engine/device/base.c)
        if [ -n "${NVTRACE:-}" ]; then
            sed -e 's|^\tdevice->pri = ioremap(mmio_base, mmio_size);|\tprintf("T: ioremap %lx %lx\\n", (unsigned long)mmio_base, (unsigned long)mmio_size); &\n\tprintf("T: pri=%p\\n", device->pri);|' \
                -e 's|^\tnvdev_info(device, "NVIDIA %s (%08x)\\n",|\tprintf("T: chip %s\\n", device->chip->name);\n&|' \
                -e 's|^\tstrap = nvkm_rd32(device, 0x101000);|\tprintf("T: before strap\\n");\n&\n\tprintf("T: strap=%x\\n", strap);|' \
                -e 's|^\tmutex_init(&device->mutex);|\tprintf("T: before subdev ctors\\n");\n&|' \
                -e 's|^\tboot0 = nvkm_rd32(device, 0x000000);|\tprintf("T: before boot0\\n"); &\n\tprintf("T: boot0=%x\\n", boot0);|' "$1" > out-nv/base_traced.c
            echo out-nv/base_traced.c
        else echo "$1"; fi ;;
    *) echo "$1" ;;
    esac
}
if [ $# -gt 0 ]; then
    for f in "$@"; do echo "== $f"; $CC "${CFLAGS[@]}" "${NF[@]}" -c "$(nvsrc "$N/$f")" -o out-nv/one.o 2>&1 | grep -E 'error|fatal' | awk '!s[$0]++' | head -${LINES_MAX:-25}; done
    exit 0
fi
: > out-nv/status.txt
for f in $(cd $N && find nvkm -name '*.c' -not -path '*/subdev/gsp/*' -not -path '*/engine/*/rm/*' -not -name gk20a_devfreq.c -not -name pcie.c -not -path '*/subdev/therm/ic.c' | sort); do
    o=out-nv/$(echo "$f" | tr / _).o
    src=$N/$f; src=$(nvsrc "$src")
    if err=$($CC "${CFLAGS[@]}" "${NF[@]}" -c "$src" -o "$o" 2>&1); then echo "OK   $f" >> out-nv/status.txt
    else echo "FAIL $f :: $(echo "$err" | grep -m1 -E 'error|fatal' | sed "s|.*/||")" >> out-nv/status.txt; fi
done
echo "$(grep -c ^OK out-nv/status.txt) compile, $(grep -c ^FAIL out-nv/status.txt) fail (details in out-nv/status.txt)"
