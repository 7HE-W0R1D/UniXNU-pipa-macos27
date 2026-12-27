#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Build NativeAdrenoMetalV2.bundle (UniXNU NativeMetal + patches/submodules/NativeMetal.patch) for arm64e macOS 27.3 on pipa.
# Host only: compiles and links, runs nothing it builds. Output is unsigned and still has PAC instructions;
# add-nmv2-to-addon.py strips PAC (pipa has no FEAT_PAuth), signs it and adds it to the GPU addon.
#
# Inputs (all outside git):
#   $NM/NativeMetal            NativeMetal at 0389d5f with NativeMetal.patch applied
#   $NM/mesa                   Mesa 85fda3b with Mesa.patch, and $NM/mesa-build-arm64e from build-mesa-arm64e.sh
#   $OBJCOPY                   llvm-objcopy or Rust's rust-objcopy
#   NM_KERNEL_CLEANS_IMPORTS=1: pipa's kernel (NativeAdrenoVm::publishMapped) cleans read-only host imports, userspace does not.
#   $CARGO (default ~/.cargo/bin/cargo) +1.98.0 with rust-src (UniXNU's bridge toolchain; std is rebuilt for arm64e)
# Follows: UniXNU/LLM-Docs en/native-metal/MACOS_METAL_BUNDLE_CONTRACT.md (layout, plist, PAC symbol remap),
#          NativeMetal tools/run_objc_tests.py (sources, defines, Mesa archive list),
#          device scripts/build-macos27-metal-addon.py (link flags, -Wl,-fixup_chains).
# Rust is built with -C target-feature=-rcpc2: the A77/A55 have no LRCPC2 (they stop with SIGILL).
#
#   NM=<work directory> OBJCOPY=<llvm-objcopy> sh scripts/nativemetal/build-nmv2-bundle.sh
set -eu
NM=${NM:?set NM to the work directory, see patches/submodules/README.md}
SRC=$NM/NativeMetal; MESA=$NM/mesa; MB=$NM/mesa-build-arm64e
OBJCOPY=${OBJCOPY:-$(command -v llvm-objcopy || true)}
OUT=${OUT:-$NM/out-nmv2}; OBJ=$OUT/obj; C=$OUT/tools; CXX=$C/clang++; CC=$C/clang
CARGO=${CARGO:-$HOME/.cargo/bin/cargo}
OBJDUMP=$(command -v llvm-objdump || xcrun --find llvm-objdump)
SDK=$(xcrun --sdk macosx --show-sdk-path)
for f in "$OBJCOPY" "$MB/src/compiler/nir/libnir.a"; do
  [ -e "$f" ] || { echo "missing $f" >&2; exit 1; }; done
[ ! -e "$OUT" ] || { echo "$OUT exists; set OUT to a new directory" >&2; exit 1; }
mkdir -p "$OBJ" "$C"
for t in clang clang++; do
  printf '#!/bin/sh\nexec xcrun %s -target arm64e-apple-macos27.0 -Wno-unknown-warning-option "$@"\n' "$t" > "$C/$t"
  chmod +x "$C/$t"
done
log() { echo "== $(date +%T) $*"; }

log "rust ffi (arm64e, release, -rcpc2)"
( cd "$SRC" && NM_KERNEL_CLEANS_IMPORTS=1 RUSTC_BOOTSTRAP=1 MACOSX_DEPLOYMENT_TARGET=27.0 RUSTFLAGS="-C target-feature=-rcpc2" \
  "$CARGO" +1.98.0 -Z build-std=std,panic_unwind build --offline --release \
  -p native-metal-v2-ffi --target arm64e-apple-darwin --target-dir "$NM/target-arm64e" )
FFI=$NM/target-arm64e/arm64e-apple-darwin/release/libnative_metal_v2_ffi.a
# Contract section 5: route the Rust runtime's C callback registrations through RustPacBoundary.c.
"$OBJCOPY" \
  --redefine-sym=_pthread_create=_nmb_pac_pthread_create \
  --redefine-sym=__tlv_atexit=_nmb_pac_tlv_atexit \
  --redefine-sym=_atexit=_nmb_pac_atexit \
  --redefine-sym=___cxa_atexit=_nmb_pac_cxa_atexit \
  --redefine-sym=__dyld_register_func_for_add_image=_nmb_pac_dyld_register_func_for_add_image \
  --redefine-sym=__Unwind_Backtrace=_nmb_pac_Unwind_Backtrace \
  --redefine-sym=_dlsym=_nmb_pac_dlsym \
  "$FFI" "$OBJ/libnative_metal_v2_ffi_pac.a"

COMMON="-O2 -g -DNDEBUG -fstack-protector-strong -Wall -Wno-unused-parameter"
PM4=$SRC/cpp/pm4-a740; AIR=$SRC/cpp/air-to-nir; OBJC=$SRC/objc/NativeAdrenoMetalV2
INC="-I$SRC/schema/include -I$PM4/include -I$PM4/third_party/mesa-registers/generated -I$OBJC -I$AIR/include"

log "pm4 emitter"
for s in ib_writer emitter sysmem_3d gmem_a740 ubwc_a740 descriptors_a740; do
  "$CXX" $COMMON -std=c++20 $INC -c "$PM4/src/$s.cpp" -o "$OBJ/pm4_$s.o"; done

log "air-to-nir compiler"
MFL="-DHAVE_FUNC_ATTRIBUTE_PACKED=1 -DNM_AIR_HAS_MESA=1 -DUTIL_ARCH_LITTLE_ENDIAN=1 -DUTIL_ARCH_BIG_ENDIAN=0"
MFL="$MFL -DHAVE_PTHREAD=1 -DHAVE_TIMESPEC_GET=1 -DHAVE_STRUCT_TIMESPEC=1 -I$AIR/include -I$AIR/src"
for d in include src src/compiler src/compiler/nir src/freedreno src/freedreno/common src/freedreno/ir3; do
  MFL="$MFL -isystem $MESA/$d"; done
for d in src src/compiler src/compiler/nir src/freedreno/ir3 src/freedreno/isa; do MFL="$MFL -isystem $MB/$d"; done
for s in mtlb_parser bitcode_reader air_metadata air_to_nir ir3_pipeline air_to_nir_cabi air_cache; do
  "$CXX" $COMMON -std=c++20 $MFL -c "$AIR/src/$s.cpp" -o "$OBJ/air_$s.o" &
done; wait
for s in mtlb_parser bitcode_reader air_metadata air_to_nir ir3_pipeline air_to_nir_cabi air_cache; do
  [ -s "$OBJ/air_$s.o" ] || { echo "air_$s failed" >&2; exit 1; }; done

log "objc++ frontend"
"$CXX" $COMMON -std=c++20 -fobjc-arc -Wno-deprecated-declarations $INC -x objective-c++ \
  -DNM_V2_PIPA ${NMV2_DEFS:-} -c "$OBJC/NativeAdrenoMetalV2.mm" -o "$OBJ/NativeAdrenoMetalV2.o"
"$CC" $COMMON -c "$OBJC/RustPacBoundary.c" -o "$OBJ/RustPacBoundary.o"
# pipa: WindowServer pacing hook (ca-free-wakeup=1) from UniXNU's old plugin, which V2 replaces.
"$CXX" $COMMON -std=c++20 -fobjc-arc $INC -x objective-c++ -c "$(dirname "$0")/pipa_ws_pacing.mm" -o "$OBJ/pipa_ws_pacing.o"
# pipa: GPU hand-off of WindowServer's frames (fb-gpu=1), UniXNU's GpuScanoutClient on the V2 device.
"$CXX" $COMMON -std=c++20 -fobjc-arc $INC -x objective-c++ -c "$(dirname "$0")/pipa_scanout.mm" -o "$OBJ/pipa_scanout.o"

log link
B=$OUT/NativeAdrenoMetalV2.bundle; mkdir -p "$B/Contents/MacOS" "$B/Contents/Resources"
EXE=$B/Contents/MacOS/NativeAdrenoMetalV2
MESA_LIBS=""
for a in src/freedreno/ir3/libfreedreno_ir3.a src/freedreno/isa/libir3encode.a src/freedreno/isa/libir3decode.a \
         src/freedreno/common/libfreedreno_common.a src/compiler/nir/libnir.a src/compiler/isaspec/libisaspec.a \
         src/compiler/libcompiler.a src/util/libmesa_util.a src/c11/impl/libmesa_util_c11.a \
         src/util/libmesa_util_simd.a src/util/blake3/libblake3.a; do MESA_LIBS="$MESA_LIBS $MB/$a"; done
"$CXX" -O2 -g -bundle "$OBJ"/*.o "$OBJ/libnative_metal_v2_ffi_pac.a" $MESA_LIBS -lz -lobjc \
  -Wl,-fixup_chains -Wl,-dead_strip -Wl,-U,_nmb_scanout_convert_air -Wl,-U,_native_bridge_metal_library_with_air \
  -Wl,-U,_NBWaitInFlight -Wl,-U,_NBTraceSwap "-Wl,-map,$OUT/NativeAdrenoMetalV2.map" \
  -framework Foundation -framework Metal -framework IOSurface -framework IOKit -framework OSLog \
  -F "$SDK/System/Library/PrivateFrameworks" -framework IOGPU -o "$EXE"
cp "$EXE" "$OUT/NativeAdrenoMetalV2.unstripped"
xcrun strip -x "$EXE"

python3 - "$B/Contents/Info.plist" <<'PY'
import plistlib, sys
plistlib.dump({
    "CFBundleDevelopmentRegion": "English",
    "CFBundleIdentifier": "org.blu-sharky.NativeAdrenoMetalV2",
    "CFBundleInfoDictionaryVersion": "6.0",
    "CFBundleName": "NativeAdrenoMetalV2",
    "CFBundleExecutable": "NativeAdrenoMetalV2",
    "CFBundlePackageType": "BNDL",
    "CFBundleSignature": "????",
    "CFBundleSupportedPlatforms": ["MacOSX"],
    "CFBundleVersion": "1",
    "CFBundleShortVersionString": "1",
    "DTPlatformName": "macosx",
    "DTPlatformVersion": "27.3",
    "NSPrincipalClass": "NativeAdrenoMetalDevice",
    "LSMinimumSystemVersion": "27.0",
}, open(sys.argv[1], "wb"), fmt=plistlib.FMT_XML)
PY

log check
python3 - "$EXE" <<'PY'
import struct, sys
magic, cpu, sub, ftype = struct.unpack_from("<IIII", open(sys.argv[1], "rb").read(16))
assert (magic, cpu, sub & 0xFFFFFF, ftype) == (0xFEEDFACF, 0x0100000C, 2, 8), (hex(magic), hex(cpu), hex(sub), ftype)
print("arm64e MH_BUNDLE ok")
PY
otool -L "$EXE" | tee "$OUT/otool-L.txt"
if grep -qi "vulkan\|metal2vulkan\|freedreno" "$OUT/otool-L.txt"; then echo "forbidden dylib linked" >&2; exit 1; fi
# Tablet CPUs (A77/A55) lack LRCPC2: refuse ldapur/stlur anywhere in the final binary.
"$OBJDUMP" -d --mattr=+rcpc-immo --no-show-raw-insn "$EXE" > "$OUT/disasm.txt"
[ "$(wc -l < "$OUT/disasm.txt")" -gt 100000 ] || { echo "disassembly is empty or short" >&2; exit 1; }
n=$(awk '$2 ~ /^(ldapur|stlur)/' "$OUT/disasm.txt" | wc -l); rm -f "$OUT/disasm.txt"
echo "LRCPC2 instructions: $n"; [ "$n" -eq 0 ] || { echo "LRCPC2 present" >&2; exit 1; }
shasum -a 256 "$EXE" | tee "$OUT/sha256.txt"
