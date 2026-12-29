#!/usr/bin/env bash
# Fetch the pinned upstream sources into vendor/ (git-ignored).
#
#   vendor/freebsd   FreeBSD sys/compat/linuxkpi (BSD-2-Clause)
#   vendor/drm-kmod  FreeBSD's port of Linux DRM: drm core + i915 (MIT)
#
# GPL-only parts are deleted after the fetch so they can never end up on
# an include path or in the build (see README.md, "Licensing").
set -euo pipefail
cd "$(dirname "$0")"
FREEBSD_COMMIT=f7c24ef1e9a47b889eaaae8514c61e95d9738cf8   # 2026-11-09
DRMKMOD_COMMIT=bfc8005133730e46713eb3bccaf044a9127dc131   # 2026-11-08

fetch() { # dir url commit paths...
    local dir=$1 url=$2 commit=$3; shift 3
    if [ "$(git -C "$dir" rev-parse HEAD 2>/dev/null)" = "$commit" ]; then
        git -C "$dir" sparse-checkout set --no-cone "$@"
        return
    fi
    rm -rf "$dir"
    git init -q "$dir"
    git -C "$dir" remote add origin "$url"
    git -C "$dir" sparse-checkout set --no-cone "$@"
    git -C "$dir" fetch -q --depth 1 --filter=blob:none origin "$commit"
    git -C "$dir" checkout -q FETCH_HEAD
}

mkdir -p vendor
fetch vendor/freebsd https://github.com/freebsd/freebsd-src.git "$FREEBSD_COMMIT" \
    /sys/compat/linuxkpi/common/ /sys/compat/linuxkpi/dummy/ /sys/sys/queue.h /sys/sys/tree.h \
    /sys/dev/pci/pcireg.h /sys/sys/ioccom.h /sys/sys/sbuf.h /sys/sys/fbio.h /sys/sys/pciio.h \
    /sys/sys/_bitset.h /sys/sys/bitset.h /sys/sys/_cpuset.h /sys/sys/_task.h \
    /sys/sys/hash.h /sys/sys/poll.h /sys/contrib/dev/acpica/include/ \
    /sys/contrib/ck/include/ /sys/contrib/ck/src/ck_epoch.c /sys/kern/subr_sbuf.c
fetch vendor/drm-kmod https://github.com/freebsd/drm-kmod.git "$DRMKMOD_COMMIT" \
    /drivers/gpu/drm/ /drivers/dma-buf/ /include/ /dmabuf/ /linuxkpi/bsd/ /i915/Makefile /drm/Makefile /kconfig.mk \
    '!/drivers/gpu/drm/amd/' '!/drivers/gpu/drm/radeon/'

# Never use GPL-only code (it may only ever be a separately loaded unit).
rm -rf vendor/drm-kmod/linuxkpi/gplv2
# Follows the GPL-2.0+ Linux header despite its "Public domain" line; ours is in
# include/drm/intel/.
rm -f vendor/drm-kmod/include/drm/intel/i915_hdcp_interface.h
gpl=$(grep -rlE 'SPDX-License-Identifier:[[:space:]]*\(?GPL-[0-9.]+(\+|-only|-or-later)?( WITH Linux-syscall-note)?\)?[[:space:]]*(\*/)?[[:space:]]*$' vendor || true)
if [ -n "$gpl" ]; then
    echo "$gpl" | xargs rm -f
    echo "removed $(echo "$gpl" | wc -l) GPL-only files:"
    echo "$gpl" | sed 's/^/  /'
fi
echo "vendor ready"
