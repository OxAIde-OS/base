# Shared compiler setup for check.sh, link.sh and build.sh (sourced; run
# from the lkpi directory). KCFLAGS: the freestanding "kernel side" (vendor
# code and src/kern). HCFLAGS: the host side (src/host), built against relibc.
<<<<<<< ours
CC=${CC:-$(realpath ../../../../../../../prefix/x86_64-unknown-redox/sysroot/bin/x86_64-unknown-redox-gcc)}
=======
# TARGET selects the architecture: x86_64-unknown-redox (default, i915d) or
# aarch64-unknown-redox (Jetson). REDOX_PREFIX points at redox/prefix when the
# lkpi directory is not at its usual place in the redox tree (a worktree).
TARGET=${TARGET:-x86_64-unknown-redox}
REDOX_PREFIX=${REDOX_PREFIX:-$(realpath ../../../../../../../prefix)}
CC=${CC:-$(realpath "$REDOX_PREFIX/$TARGET/sysroot/bin/$TARGET-gcc")}
case $TARGET in
    aarch64-*) PLTREL='R_AARCH64_CALL26|R_AARCH64_JUMP26' ;;
    *)         PLTREL='R_X86_64_PLT32' ;;
esac
>>>>>>> theirs
BIN=$(dirname "$CC")
L=vendor/freebsd/sys/compat/linuxkpi
K=vendor/drm-kmod
I915=$K/drivers/gpu/drm/i915

# Include order: our overrides and FreeBSD-kernel compat headers first, then
# LinuxKPI, then drm-kmod's own headers. No libc headers (freestanding).
KCFLAGS=(
    -std=gnu11 -O2 -fno-omit-frame-pointer -ffreestanding -fno-strict-aliasing -fno-common -fms-extensions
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
<<<<<<< ours
for c in $(cat lists/kconfig.txt 2>/dev/null); do KCFLAGS+=("-DCONFIG_$c"); done

CFLAGS=("${KCFLAGS[@]}")   # check.sh's historical name
HCFLAGS=(-std=gnu11 -O2 -fno-omit-frame-pointer -Wall -Wno-unused -Isrc/host)
=======
KCONFIG=lists/kconfig.txt
[ "${TARGET%%-*}" = aarch64 ] && KCONFIG=lists/kconfig-aarch64.txt
for c in $(cat "$KCONFIG" 2>/dev/null); do KCFLAGS+=("-DCONFIG_$c"); done

CFLAGS=("${KCFLAGS[@]}")   # check.sh's historical name
HCFLAGS=(-std=gnu11 -O2 -fno-omit-frame-pointer -Wall -Wno-unused -Isrc/host)

# Lists that do not apply to this TARGET (i915 is x86-only hardware).
skiplist() {
    case $TARGET:$(basename "$1") in
        aarch64-*:i915.txt|aarch64-*:kconfig.txt) return 0 ;;
    esac
    return 1
}
>>>>>>> theirs
