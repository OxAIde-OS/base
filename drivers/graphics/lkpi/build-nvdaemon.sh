#!/usr/bin/env bash
# Build out/nvdaemon/libnouveau-lkpi.a: nvkm + Tegra shim + the nouveau DRM layer + src/tegra/nvdaemon.c (entry points for nouveaud).
#   ./build.sh && ./check-nouveau.sh && ./check-nouveau-drm.sh && ./build-nvkm.sh && ./build-nvdaemon.sh
# nouveaud (drivers/graphics/nouveaud) links this archive and out/liblkpi.a.
set -euo pipefail
cd "$(dirname "$0")"
source ./flags.sh
B=out/backend; NV=out/nvkm; D=out/nvdaemon; mkdir -p $D
N=../nouveau/src; DR=../nouveau/src-drm
[ -f $NV/nvkm.o ] || ./build-nvkm.sh >/dev/null
NF=(-I include/redox/nouveau-drm -I $DR/nouveau -I $DR -I $DR/include -I $N -I $N/include -I $N/nvkm -I $N/include/nvkm -I $N/include/nvkm/core -I $N/nvkm/subdev/gsp
    -DCONFIG_NOUVEAU_DEBUG=5 -DCONFIG_NOUVEAU_DEBUG_DEFAULT=3 -DCONFIG_NOUVEAU_PLATFORM_DRIVER -DCONFIG_ARCH_TEGRA
    -include redox/nouveau_compat.h -include linux/maple_tree.h -UKBUILD_MODNAME '-DKBUILD_MODNAME="nouveau"')
./check-nouveau-drm.sh >/dev/null
objs=()
for f in $(grep ^OK out-nvdrm/status.txt | cut -c6-); do objs+=("out-nvdrm/$(echo "$f" | tr / _).o"); done
objs=(${objs[@]/out-nvdrm\/src_tegra_nouveau_drm_tegra.c.o/out-nvdrm/nouveau_drm_tegra.o})
# The GEM/TTM helpers nouveau calls come from our own src/tegra/gem_ttm_helper.c (BSD-2-Clause); the vendored GPL helper is not built.
"$CC" -I $DR/include -I $DR/include/uapi -I vendor/drm-kmod/include/uapi/drm "${KCFLAGS[@]}" "${NF[@]}" -Isrc/host -Isrc/kern -c src/tegra/gem_ttm_helper.c -o $D/gem_ttm_helper.o
"$CC" -I $DR/include -I $DR/include/uapi -I vendor/drm-kmod/include/uapi/drm "${KCFLAGS[@]}" "${NF[@]}" -Isrc/host -Isrc/kern -c src/tegra/nvdaemon.c -o $D/test.o
extra=()
if [ -n "${NVFN:-}" ]; then
    # Debug: instrumented private copies of the TTM core override the ones in liblkpi.a (first definition wins).
    for t in ttm_pool ttm_tt ttm_bo ttm_resource ttm_device ttm_bo_util; do
        "$CC" "${KCFLAGS[@]}" -finstrument-functions -c vendor/drm-kmod/drivers/gpu/drm/ttm/$t.c -o $D/trace_$t.o
        extra+=($D/trace_$t.o)
    done
fi
"$BIN/$TARGET-ld" -r -o $D/nv-all.o $NV/nvkm.o $NV/shim.o "${objs[@]}" $D/gem_ttm_helper.o $D/test.o "${extra[@]}"
"$BIN/$TARGET-objcopy" --redefine-syms=$B/rename-map.txt $D/nv-all.o $D/nv-renamed.o
"$BIN/$TARGET-nm" -u $D/nv-renamed.o | awk '{print $2}' | sort -u > $D/undef.txt
"$BIN/$TARGET-nm" -g --defined-only $B/lkpi.o $B/stubs.o $D/nv-renamed.o $NV/tegra_host.o | awk 'NF==3 {print $3}' | sort -u > $D/have.txt
comm -23 $D/undef.txt <(sort -u $D/have.txt $B/provided.txt) > $D/missing.txt
"$BIN/$TARGET-objdump" -r $D/nv-renamed.o | awk -v re="^($PLTREL)$" '$2 ~ re {sub(/[-+].*/, "", $3); print $3}' | sort -u > $D/called.txt
python3 - $D/missing.txt $D/called.txt > $D/stubs.c <<'PY'
import sys
missing = open(sys.argv[1]).read().split()
called = set(open(sys.argv[2]).read().split())
print("void lkpi_host_write(const char *, unsigned long);")
print("void lkpi_host_abort(void) __attribute__((noreturn));")
print("unsigned long strlen(const char *);")
print("static void __attribute__((noreturn)) unimpl(const char *n) {")
print('    lkpi_host_write("nouveaud: unimplemented: ", 26); lkpi_host_write(n, strlen(n));')
print('    lkpi_host_write("\\n", 1); lkpi_host_abort(); }')
for s in missing:
    print(f'void {s}(void) {{ unimpl("{s}"); }}' if s in called else f'char {s}[4096] __attribute__((aligned(64)));')
PY
"$CC" -O1 -w -ffreestanding -fno-builtin -c $D/stubs.c -o $D/stubs.o
rm -f $D/libnouveau-lkpi.a
"$BIN/$TARGET-ar" rcs $D/libnouveau-lkpi.a $D/nv-renamed.o $D/stubs.o $NV/tegra_host.o
echo "$D/libnouveau-lkpi.a: $(wc -l < $D/missing.txt) symbols stubbed ($(comm -12 $D/missing.txt $D/called.txt | wc -l) functions); list in $D/missing.txt"
