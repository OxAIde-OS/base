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
source ./flags.sh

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
<<<<<<< ours
    [ "$(basename "$list")" = kconfig.txt ] && continue
=======
    { case "$(basename "$list")" in kconfig*.txt) true ;; *) skiplist "$list" ;; esac; } && continue
>>>>>>> theirs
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
