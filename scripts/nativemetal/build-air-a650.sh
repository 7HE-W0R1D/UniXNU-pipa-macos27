#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Build NativeMetal's AIR -> NIR -> ir3 compiler (with the A650 target) on the macOS host
# and run the offline A650 suite. macOS port of cpp/air-to-nir/tools/run_a650_tests.py
# (that runner is Linux-only: g++, --start-group, ldd). No GPU is touched.
# Usage: build-air-a650.sh <NativeMetal checkout> <mesa src at 85fda3b> <mesa build> <fresh out dir>
set -eu
NM=$1; MS=$2; MB=$3; OUT=$4
AIR=$NM/cpp/air-to-nir
[ ! -e "$OUT" ] || [ -z "$(ls -A "$OUT")" ] || { echo "output dir must be empty"; exit 1; }
mkdir -p "$OUT/obj" "$OUT/artifacts" "$OUT/logs"
test "$(git -C "$MS" rev-parse HEAD)" = 85fda3b36405bcaea8bffc64aa4f2651dc90770d
CXX=${CXX:-clang++}
SAN=${SAN:--fsanitize=address,undefined}
FLAGS="-std=c++20 -O1 -g -Wall -Wextra $SAN -fno-omit-frame-pointer -DNM_AIR_HAS_MESA=1 -DNDEBUG \
 -DUTIL_ARCH_LITTLE_ENDIAN=1 -DUTIL_ARCH_BIG_ENDIAN=0 -DHAVE_PTHREAD=1 -DHAVE_TIMESPEC_GET=1 \
 -DHAVE_STRUCT_TIMESPEC=1 -I$AIR/include -I$AIR/src"
for d in include src src/compiler src/compiler/nir src/freedreno src/freedreno/common src/freedreno/ir3; do FLAGS="$FLAGS -isystem $MS/$d"; done
for d in src src/compiler src/compiler/nir src/freedreno/ir3 src/freedreno/isa; do FLAGS="$FLAGS -isystem $MB/$d"; done
LIBS=""
for l in src/freedreno/ir3/libfreedreno_ir3.a src/freedreno/isa/libir3encode.a src/freedreno/isa/libir3decode.a \
  src/freedreno/common/libfreedreno_common.a src/compiler/nir/libnir.a src/compiler/isaspec/libisaspec.a \
  src/compiler/libcompiler.a src/util/libmesa_util.a src/c11/impl/libmesa_util_c11.a \
  src/util/libmesa_util_simd.a src/util/blake3/libblake3.a; do LIBS="$LIBS $MB/$l"; done
# ld64 has no --start-group: list the archives twice to resolve cycles.
LIBS="$LIBS $LIBS -lpthread -lm -lz"
pids=""
for s in mtlb_parser bitcode_reader air_metadata air_to_nir ir3_pipeline air_to_nir_cabi air_cache; do
  $CXX $FLAGS -c "$AIR/src/$s.cpp" -o "$OUT/obj/$s.o" > "$OUT/logs/$s.log" 2>&1 &
  pids="$pids $!"
done
fail=0; for p in $pids; do wait $p || fail=1; done
[ $fail = 0 ] || { tail -n 30 "$OUT"/logs/*.log; exit 1; }
$CXX $FLAGS "$AIR/tests/test_a650_offline.cpp" "$OUT"/obj/*.o $LIBS -o "$OUT/test_a650_offline" > "$OUT/logs/link-test.log" 2>&1 || { tail -40 "$OUT/logs/link-test.log"; exit 1; }
$CXX $FLAGS "$AIR/tools/nm_air_precompile.cpp" "$OUT"/obj/*.o $LIBS -o "$OUT/nm_air_precompile" > "$OUT/logs/link-cli.log" 2>&1 || { tail -40 "$OUT/logs/link-cli.log"; exit 1; }
echo "built: $OUT/test_a650_offline $OUT/nm_air_precompile"
ASAN_OPTIONS=detect_leaks=0:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
  "$OUT/test_a650_offline" "$AIR/tests/a650_compute.bc" "$OUT/artifacts"
for pair in a650_compute:06050002 a650_half_fma:06050002 a650_subgroup:06050002 a650_fragment:06050002 a740_compute:43050a01; do
  stem=${pair%%:*}; chip=${pair##*:}
  "$MB/src/freedreno/isa/ir3-disasm" -c $chip "$OUT/artifacts/$stem.ir3.bin" > "$OUT/artifacts/$stem.independent-disasm.txt"
  if grep -qiE 'unknown|invalid|unrecognized' "$OUT/artifacts/$stem.independent-disasm.txt"; then echo "FAIL decode $stem"; exit 1; fi
  grep -qw end "$OUT/artifacts/$stem.independent-disasm.txt" || { echo "FAIL no end in $stem"; exit 1; }
done
echo "[PASS] A650/A740 binaries decoded by ir3-disasm with their own chip IDs"
