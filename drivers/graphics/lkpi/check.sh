#!/usr/bin/env bash
# Compile drm-kmod / LinuxKPI sources against our Redox compat layer and
# report which ones build.
#
#   ./check.sh                 every file in lists/*.txt
#   ./check.sh FILE.c...       just these (paths relative to vendor/), with
#                              full compiler output
set -uo pipefail
cd "$(dirname "$0")"
here=$PWD
CC=${CC:-$(realpath ../../../../../../../prefix/x86_64-unknown-redox/sysroot/bin/x86_64-unknown-redox-gcc)}
L=vendor/freebsd/sys/compat/linuxkpi
K=vendor/drm-kmod
I915=$K/drivers/gpu/drm/i915

# Include order: our overrides and FreeBSD-kernel compat headers first, then
# LinuxKPI, then drm-kmod's own headers. No libc headers (freestanding).
CFLAGS=(
    -std=gnu11 -O2 -ffreestanding -fno-strict-aliasing -fno-common -fms-extensions
    -nostdinc -isystem "$($CC -print-file-name=include)"
    -D_KERNEL -D__FreeBSD__=16 -D__FreeBSD_version=1600031 -DLINUXKPI_VERSION=61400
    -D__redox_lkpi__
    -include "$L/common/include/linux/compiler_types.h"
    -include "$L/common/include/linux/kconfig.h"
    -I include
    -I "$K/linuxkpi/bsd/include"
    -I "$L/common/include"
    -I "$L/dummy/include"
    -idirafter vendor/freebsd/sys
    -idirafter vendor/freebsd/sys/contrib/ck/include
    -I "$K/include" -I "$K/include/drm" -I "$K/include/uapi"
    -I "$K/drivers/gpu" -I "$I915" -I "$I915/display"
    '-DKBUILD_MODNAME="i915kms"' -DLINUXKPI_PARAM_PREFIX=i915_ -DI915
    -Wno-unused -Wno-address-of-packed-member
    -Werror=implicit-function-declaration -Werror=implicit-int -Werror=int-conversion
    -Werror=incompatible-pointer-types
)
for c in $(cat lists/kconfig.txt 2>/dev/null); do CFLAGS+=("-DCONFIG_$c"); done

mkdir -p out
if [ $# -gt 0 ]; then
    for f in "$@"; do
        echo "== $f"
        $CC "${CFLAGS[@]}" -c "vendor/$f" -o out/one.o 2>&1 | grep -E 'error' | sed "s|$here/||; s|vendor/freebsd/sys/compat/linuxkpi/common/include/|LK/|; s|vendor/drm-kmod/|K/|" | awk '!seen[$0]++' | head -${LINES_MAX:-25}
    done
    exit 0
fi

ok=0; fail=0; : > out/status.txt
for list in lists/*.txt; do
    [ "$(basename "$list")" = kconfig.txt ] && continue
    while read -r f; do
        [ -z "$f" ] || [ "${f#\#}" != "$f" ] && continue
        o=out/$(echo "$f" | tr / _).o
        if err=$($CC "${CFLAGS[@]}" -c "vendor/$f" -o "$o" 2>&1); then
            ok=$((ok+1)); echo "OK   $f" >> out/status.txt
        else
            fail=$((fail+1))
            first=$(echo "$err" | grep -m1 'error' | sed "s|$here/||")
            echo "FAIL $f :: $first" >> out/status.txt
        fi
    done < "$list"
done
echo "$ok compile, $fail fail (details in out/status.txt)"
