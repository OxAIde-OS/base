#!/usr/bin/env bash
# Compile vendor/nouveau nvkm sources against the Redox compat layer (after ./fetch-nouveau.sh).
#   ./check-nouveau.sh            all nvkm/*.c, summary in out-nv/status.txt
#   ./check-nouveau.sh FILE.c...  paths relative to drivers/gpu/drm/nouveau, with full errors
set -uo pipefail
cd "$(dirname "$0")"
source ./flags.sh
N=vendor/nouveau/drivers/gpu/drm/nouveau
NF=(-I $N -I $N/include -I $N/nvkm -I $N/include/nvkm -I $N/include/nvkm/core -I $N/nvkm/subdev/gsp -I vendor/nouveau/include/uapi
    -DCONFIG_NOUVEAU_DEBUG=5 -DCONFIG_NOUVEAU_DEBUG_DEFAULT=3 -DCONFIG_NOUVEAU_PLATFORM_DRIVER -DCONFIG_ARCH_TEGRA
    -UKBUILD_MODNAME '-DKBUILD_MODNAME="nouveau"')
mkdir -p out-nv
if [ $# -gt 0 ]; then
    for f in "$@"; do echo "== $f"; $CC "${CFLAGS[@]}" "${NF[@]}" -c "$N/$f" -o out-nv/one.o 2>&1 | grep -E 'error|fatal' | awk '!s[$0]++' | head -${LINES_MAX:-25}; done
    exit 0
fi
: > out-nv/status.txt
for f in $(cd $N && find nvkm -name '*.c' -not -path '*/subdev/gsp/*' -not -path '*/engine/*/rm/*' | sort); do
    o=out-nv/$(echo "$f" | tr / _).o
    if err=$($CC "${CFLAGS[@]}" "${NF[@]}" -c "$N/$f" -o "$o" 2>&1); then echo "OK   $f" >> out-nv/status.txt
    else echo "FAIL $f :: $(echo "$err" | grep -m1 -E 'error|fatal' | sed "s|.*/||")" >> out-nv/status.txt; fi
done
echo "$(grep -c ^OK out-nv/status.txt) compile, $(grep -c ^FAIL out-nv/status.txt) fail (details in out-nv/status.txt)"
