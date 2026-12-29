#!/usr/bin/env bash
# Apply patches/*.patch to vendor/drm-kmod and patches/freebsd/*.patch to vendor/freebsd
# (paths relative to the tree). The vendor trees are fetched at a pin and git-ignored, so each local patch is applied here, idempotently
# (git apply: no `patch` binary needed). build.sh, check.sh and fetch-vendor.sh call this.
set -euo pipefail
cd "$(dirname "$0")"
apply() { # vendor tree, patch files (paths relative to the tree)
    local tree=$1 p abs
    shift
    for p in "$@"; do
        [ -e "$p" ] || continue
        abs=$PWD/$p
        if (cd "$tree" && git apply --check "$abs") >/dev/null 2>&1; then
            (cd "$tree" && git apply "$abs")
            echo "patched: $p"
            rm -f out*/status.txt   # force build.sh/check.sh to recompile the vendor objects
        elif (cd "$tree" && git apply --check -R "$abs") >/dev/null 2>&1; then
            :   # already applied
        else
            echo "apply-patches.sh: $p neither applies nor is applied (vendor pin moved?)" >&2
            exit 1
        fi
    done
}
apply vendor/drm-kmod patches/*.patch
apply vendor/freebsd patches/freebsd/*.patch
