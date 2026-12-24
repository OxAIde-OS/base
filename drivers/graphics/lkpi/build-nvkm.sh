#!/usr/bin/env bash
# Build out/nvkm-probe: the vendored nouveau nvkm + the Tegra shim (src/tegra) on top of liblkpi.a.
#   ./build.sh && ./check-nouveau.sh && ./build-nvkm.sh
set -euo pipefail
cd "$(dirname "$0")"
source ./flags.sh
B=out/backend; NV=out/nvkm; mkdir -p $NV
N=../nouveau/src
NF=(-I $N -I $N/include -I $N/nvkm -I $N/include/nvkm -I $N/include/nvkm/core -I $N/nvkm/subdev/gsp
    -DCONFIG_NOUVEAU_DEBUG=5 -DCONFIG_NOUVEAU_DEBUG_DEFAULT=3 -DCONFIG_NOUVEAU_PLATFORM_DRIVER -DCONFIG_ARCH_TEGRA
    -include redox/nouveau_compat.h -UKBUILD_MODNAME '-DKBUILD_MODNAME="nouveau"')
[ -f out-nv/status.txt ] && [ -z "${NVTRACE:-}" ] || ./check-nouveau.sh
nobjs=()
for f in $(grep ^OK out-nv/status.txt | cut -c6-); do nobjs+=("out-nv/$(echo "$f" | tr / _).o"); done
"$BIN/$TARGET-ld" -r -o $NV/nvkm.o "${nobjs[@]}"
"$CC" "${KCFLAGS[@]}" "${NF[@]}" -Isrc/host -Isrc/kern -c src/tegra/tegra_shim.c -o $NV/shim.o
"$CC" "${KCFLAGS[@]}" "${NF[@]}" -Isrc/host -Isrc/kern -c src/tegra/nvkm_probe.c -o $NV/probe.o
"$CC" "${KCFLAGS[@]}" "${NF[@]}" -Isrc/host -Isrc/kern -c src/tegra/nvkm_chan_test.c -o $NV/chantest.o
"$CC" "${HCFLAGS[@]}" -c src/tegra/tegra_host.c -o $NV/tegra_host.o
"$BIN/$TARGET-ld" -r -o $NV/nv-all.o $NV/nvkm.o $NV/shim.o $NV/probe.o $NV/chantest.o
"$BIN/$TARGET-objcopy" --redefine-syms=$B/rename-map.txt $NV/nv-all.o $NV/nv-renamed.o
# Symbols still undefined after liblkpi.a and libc: stub them (functions abort with their name).
"$BIN/$TARGET-nm" -u $NV/nv-renamed.o | awk '{print $2}' | sort -u > $NV/undef.txt
"$BIN/$TARGET-nm" -g --defined-only $B/lkpi.o $B/stubs.o $NV/nv-renamed.o $NV/tegra_host.o | awk 'NF==3 {print $3}' | sort -u > $NV/have.txt
comm -23 $NV/undef.txt <(sort -u $NV/have.txt $B/provided.txt) > $NV/missing.txt
"$BIN/$TARGET-objdump" -r $NV/nv-renamed.o | awk -v re="^($PLTREL)$" '$2 ~ re {sub(/[-+].*/, "", $3); print $3}' | sort -u > $NV/called.txt
python3 - $NV/missing.txt $NV/called.txt > $NV/stubs.c <<'PY'
import sys
missing = open(sys.argv[1]).read().split()
called = set(open(sys.argv[2]).read().split())
print("void lkpi_host_write(const char *, unsigned long);")
print("void lkpi_host_abort(void) __attribute__((noreturn));")
print("unsigned long strlen(const char *);")
print("static void __attribute__((noreturn)) unimpl(const char *n) {")
print('    lkpi_host_write("nvkm: unimplemented: ", 21); lkpi_host_write(n, strlen(n));')
print('    lkpi_host_write("\\n", 1); lkpi_host_abort(); }')
for s in missing:
    print(f'void {s}(void) {{ unimpl("{s}"); }}' if s in called else f'char {s}[4096] __attribute__((aligned(64)));')
PY
"$CC" -O1 -w -ffreestanding -fno-builtin -c $NV/stubs.c -o $NV/stubs.o
"$CC" -static -o out/nvkm-probe $NV/nv-renamed.o $NV/stubs.o $NV/tegra_host.o out/liblkpi.a -lpthread
echo "out/nvkm-probe: $(wc -l < $NV/missing.txt) symbols stubbed ($(comm -12 $NV/missing.txt $NV/called.txt | wc -l) functions); list in $NV/missing.txt"
