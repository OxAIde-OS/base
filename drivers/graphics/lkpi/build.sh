#!/usr/bin/env bash
# Build the LinuxKPI backend library and the lkpi-test program.
#
#   ./build.sh     -> out/liblkpi.a (linked by i915d) and out/lkpi-test
<<<<<<< ours
#                     (x86_64-unknown-redox; reruns check.sh when needed)
=======
#                     (TARGET, x86_64-unknown-redox by default; TARGET=aarch64-unknown-redox
#                     for the Jetson; reruns check.sh when needed)
>>>>>>> theirs
#
# 1. src/kern/*.c with the kernel-side flags, src/host/*.c against relibc,
#    src/test/*.c (lkpi-test only) like src/kern.
# 2. ld -r with every vendor object from check.sh.
# 3. Every symbol still undefined (and not in relibc or libgcc) gets a
#    generated stub in out/backend/stubs.c: functions panic with their
#    name when called, data symbols are zeroed 4 KiB blocks. The stubs list
#    is the backend's remaining work; link.sh groups it by subsystem.
set -euo pipefail
cd "$(dirname "$0")"
source ./flags.sh
mkdir -p out/backend
B=out/backend

# Vendor objects come from check.sh; redo them when a compat header changed
# (a struct layout or macro change must reach every object).
if [ ! -f out/status.txt ] || [ -n "$(find include flags.sh lists -newer out/status.txt -print -quit)" ]; then
    echo "headers changed: recompiling vendor code (check.sh)"
    ./check.sh > /dev/null
    if grep -q '^FAIL' out/status.txt; then
        grep '^FAIL' out/status.txt | head -5
        exit 1
    fi
fi

kobjs=()
for f in src/kern/*.c; do
    o=$B/$(basename "${f%.c}").o
    "$CC" "${KCFLAGS[@]}" -Isrc/host -Isrc/kern -c "$f" -o "$o"
    kobjs+=("$o")
done
tobjs=()
for f in src/test/*.c; do
    o=$B/test_$(basename "${f%.c}").o
    "$CC" "${KCFLAGS[@]}" -Isrc/host -Isrc/kern -c "$f" -o "$o"
    tobjs+=("$o")
done
hobjs=()
for f in src/host/*.c; do
    o=$B/host_$(basename "${f%.c}").o
    "$CC" "${HCFLAGS[@]}" -c "$f" -o "$o"
    hobjs+=("$o")
done

vobjs=()
for list in lists/*.txt; do
<<<<<<< ours
    [ "$(basename "$list")" = kconfig.txt ] && continue
=======
    { case "$(basename "$list")" in kconfig*.txt) true ;; *) skiplist "$list" ;; esac; } && continue
>>>>>>> theirs
    while read -r f; do
        [ -z "$f" ] || [ "${f#\#}" != "$f" ] && continue
        vobjs+=("out/$(echo "$f" | tr / _).o")
    done < "$list"
done

# Vendor functions src/kern replaces (overrides.txt) become weak, so ours win.
<<<<<<< ours
"$BIN/x86_64-unknown-redox-ld" -r -o $B/vendor.o "${vobjs[@]}"
grep -v '^#' overrides.txt | sed '/^$/d' > $B/overrides.syms
"$BIN/x86_64-unknown-redox-objcopy" --weaken-symbols=$B/overrides.syms $B/vendor.o $B/vendor-weak.o
"$BIN/x86_64-unknown-redox-ld" -r -o $B/kern.o $B/vendor-weak.o "${kobjs[@]}"

# What relibc and libgcc provide.
SYSROOT=$(realpath "$BIN/../x86_64-unknown-redox")
{
    for a in "$SYSROOT"/lib/libc.a "$SYSROOT"/lib/libpthread.a "$($CC -print-libgcc-file-name)"; do
        "$BIN/x86_64-unknown-redox-nm" -g --defined-only "$a" 2>/dev/null | awk 'NF==3 {print $3}'
=======
"$BIN/$TARGET-ld" -r -o $B/vendor.o "${vobjs[@]}"
grep -v '^#' overrides.txt | sed '/^$/d' > $B/overrides.syms
"$BIN/$TARGET-objcopy" --weaken-symbols=$B/overrides.syms $B/vendor.o $B/vendor-weak.o
"$BIN/$TARGET-ld" -r -o $B/kern.o $B/vendor-weak.o "${kobjs[@]}"

# What relibc and libgcc provide.
SYSROOT=$(realpath "$BIN/../$TARGET")
{
    for a in "$SYSROOT"/lib/libc.a "$SYSROOT"/lib/libpthread.a "$($CC -print-libgcc-file-name)"; do
        "$BIN/$TARGET-nm" -g --defined-only "$a" 2>/dev/null | awk 'NF==3 {print $3}'
>>>>>>> theirs
    done
} | sort -u > $B/provided.txt

# Kernel-side definitions that clash with libc (pause, log, mtx_init,
# timer_delete, ...) get a lkpi_k_ prefix inside kern.o only, so they
# neither collide with nor interpose on relibc.
<<<<<<< ours
"$BIN/x86_64-unknown-redox-nm" -g --defined-only $B/kern.o | awk 'NF==3 {print $3}' | sort -u > $B/kern-defined.txt
comm -12 $B/kern-defined.txt $B/provided.txt > $B/renamed.txt
awk '{print $1, "lkpi_k_" $1}' $B/renamed.txt > $B/rename-map.txt
"$BIN/x86_64-unknown-redox-objcopy" --redefine-syms=$B/rename-map.txt $B/kern.o $B/kern-renamed.o
"$BIN/x86_64-unknown-redox-ld" -r -o $B/lkpi.o $B/kern-renamed.o "${hobjs[@]}"

"$BIN/x86_64-unknown-redox-nm" -u $B/lkpi.o | awk '{print $2}' | sort -u > $B/undefined-all.txt
comm -23 $B/undefined-all.txt $B/provided.txt > $B/missing.txt
# Called through the PLT anywhere -> a function; otherwise data.
"$BIN/x86_64-unknown-redox-objdump" -r $B/lkpi.o | awk '$2 == "R_X86_64_PLT32" {sub(/[-+].*/, "", $3); print $3}' |
=======
"$BIN/$TARGET-nm" -g --defined-only $B/kern.o | awk 'NF==3 {print $3}' | sort -u > $B/kern-defined.txt
comm -12 $B/kern-defined.txt $B/provided.txt > $B/renamed.txt
awk '{print $1, "lkpi_k_" $1}' $B/renamed.txt > $B/rename-map.txt
"$BIN/$TARGET-objcopy" --redefine-syms=$B/rename-map.txt $B/kern.o $B/kern-renamed.o
"$BIN/$TARGET-ld" -r -o $B/lkpi.o $B/kern-renamed.o "${hobjs[@]}"

"$BIN/$TARGET-nm" -u $B/lkpi.o | awk '{print $2}' | sort -u > $B/undefined-all.txt
comm -23 $B/undefined-all.txt $B/provided.txt > $B/missing.txt
# Called through the PLT anywhere -> a function; otherwise data.
"$BIN/$TARGET-objdump" -r $B/lkpi.o | awk -v re="^($PLTREL)$" '$2 ~ re {sub(/[-+].*/, "", $3); print $3}' |
>>>>>>> theirs
    sort -u > $B/called.txt

python3 - $B/missing.txt $B/called.txt > $B/stubs.c <<'PY'
import sys
missing = open(sys.argv[1]).read().split()
called = set(open(sys.argv[2]).read().split())
print("/* Generated by build.sh: symbols the backend does not provide yet. */")
print("void lkpi_host_write(const char *, unsigned long);")
print("void lkpi_host_abort(void) __attribute__((noreturn));")
print("unsigned long strlen(const char *);")
print("static void __attribute__((noreturn)) unimpl(const char *n) {")
print('    lkpi_host_write("lkpi: unimplemented: ", 21); lkpi_host_write(n, strlen(n));')
print('    lkpi_host_write("\\n", 1); lkpi_host_abort(); }')
for s in missing:
    if s in called:
        print(f'void {s}(void) {{ unimpl("{s}"); }}')
    else:
        print(f'char {s}[4096] __attribute__((aligned(64)));')
PY
"$CC" -O1 -w -ffreestanding -fno-builtin -c $B/stubs.c -o $B/stubs.o
rm -f out/liblkpi.a
<<<<<<< ours
"$BIN/x86_64-unknown-redox-ar" rcs out/liblkpi.a $B/lkpi.o $B/stubs.o
# Test objects call kernel-side names too (mtx_init, pause, ...): same renames.
"$BIN/x86_64-unknown-redox-ld" -r -o $B/test.o "${tobjs[@]}"
"$BIN/x86_64-unknown-redox-objcopy" --redefine-syms=$B/rename-map.txt $B/test.o $B/test-renamed.o
=======
"$BIN/$TARGET-ar" rcs out/liblkpi.a $B/lkpi.o $B/stubs.o
# Test objects call kernel-side names too (mtx_init, pause, ...): same renames.
"$BIN/$TARGET-ld" -r -o $B/test.o "${tobjs[@]}"
"$BIN/$TARGET-objcopy" --redefine-syms=$B/rename-map.txt $B/test.o $B/test-renamed.o
>>>>>>> theirs
"$CC" -static -o out/lkpi-test $B/test-renamed.o out/liblkpi.a -lpthread
echo "renamed away from libc: $(tr '\n' ' ' < $B/renamed.txt)"
echo "out/lkpi-test: $(wc -l < $B/missing.txt) symbols stubbed ($(comm -12 $B/missing.txt $B/called.txt | wc -l) functions)"
# A function referenced only by address (fb_create = foo) looks like data
# here; calling its stub jumps into .bss. Name them so it shows.
echo "data stubs (must really be data): $(comm -23 $B/missing.txt $B/called.txt | grep -v '^_GLOBAL_OFFSET_TABLE_$' | tr '\n' ' ')"
