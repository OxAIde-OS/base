#!/usr/bin/env bash
# Apply patches/*.patch to vendor/drm-kmod (paths relative to it). The vendor tree is
# fetched at a pin and git-ignored, so each local patch is applied here, idempotently
# (git apply: no `patch` binary needed). build.sh, check.sh and fetch-vendor.sh call this.
set -euo pipefail
cd "$(dirname "$0")"
for p in patches/*.patch; do
    [ -e "$p" ] || continue
    abs=$PWD/$p
    if (cd vendor/drm-kmod && git apply --check "$abs") >/dev/null 2>&1; then
        (cd vendor/drm-kmod && git apply "$abs")
        echo "patched: $p"
        rm -f out/status.txt   # force build.sh/check.sh to recompile the vendor objects
    elif (cd vendor/drm-kmod && git apply --check -R "$abs") >/dev/null 2>&1; then
        :   # already applied
    else
        echo "apply-patches.sh: $p neither applies nor is applied (vendor pin moved?)" >&2
        exit 1
    fi
done
