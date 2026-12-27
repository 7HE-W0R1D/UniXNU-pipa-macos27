#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Cross-build the pinned Mesa NIR/ir3 static libraries for arm64e macOS 27 (the tablet's
# NativeAdrenoMetalV2 bundle links them). Host only: compiles, runs nothing it builds.
#
# UniXNU's own Mesa tree for Turnip does not fit: it carries 36 patches, two of which
# change ir3 (ir3_shader.h layout, fragment const budget). NativeMetal is written against plain
# 85fda3b (manifests/mesa_pin.json), so its headers and archives must come from the same tree. The only change is
# patches/submodules/Mesa.patch (pixel shader inputs without gaps), which NativeMetal.patch needs.
#
# Options = the host build used for cyjin-yl's A650 compiler (softpipe/OpenGL on so real NIR is built,
# not nir_stub.c; LLVM and Vulkan off) + the arm64e cross settings of UniXNU scripts/build-turnip-darwin.py
# (release, NDEBUG, no zstd/libunwind/valgrind/expat).
#
#   NM=<work directory> sh scripts/nativemetal/build-mesa-arm64e.sh
# NM holds mesa/ (at 85fda3b, Mesa.patch applied) and, if meson and mako are not installed, venv/ with both.
set -eu
NM=${NM:?set NM to the work directory, see patches/submodules/README.md}
SRC=$NM/mesa; OUT=$NM/mesa-build-arm64e
PIN=85fda3b36405bcaea8bffc64aa4f2651dc90770d
[ "$(git -C "$SRC" rev-parse HEAD)" = "$PIN" ] || { echo "mesa worktree is not at $PIN" >&2; exit 1; }
PATCH=$(cd "$(dirname "$0")/../../patches/submodules" && pwd)/Mesa.patch
[ "$(git -C "$SRC" diff --name-only HEAD)" = src/freedreno/ir3/ir3_compiler_nir.c ] && git -C "$SRC" apply --check -R "$PATCH" ||
  { echo "mesa must carry exactly patches/submodules/Mesa.patch" >&2; exit 1; }
export PATH=$NM/venv/bin:/usr/local/opt/bison/bin:/opt/homebrew/opt/bison/bin:$PATH
SDK=$(xcrun --sdk macosx --show-sdk-path)
find_tool() { xcrun --sdk macosx --find "$1"; }
CROSS=$NM/arm64e-macos27.cross
F="['-target', 'arm64e-apple-macos27.0', '-isysroot', '$SDK', '-fstack-protector-strong']"
cat > "$CROSS" <<EOF
[binaries]
c = '$(find_tool clang)'
cpp = '$(find_tool clang++)'
objc = '$(find_tool clang)'
ar = '$(find_tool ar)'
strip = '$(find_tool strip)'
pkg-config = '/usr/bin/false'
[host_machine]
system = 'darwin'
cpu_family = 'aarch64'
cpu = 'arm64'
endian = 'little'
[properties]
needs_exe_wrapper = true
[built-in options]
c_args = $F
cpp_args = $F
objc_args = $F
c_link_args = $F
cpp_link_args = $F
objc_link_args = $F
EOF
if [ ! -f "$OUT/build.ninja" ]; then
  CC= CXX= CFLAGS= CXXFLAGS= CPPFLAGS= LDFLAGS= meson setup "$OUT" "$SRC" --cross-file "$CROSS" \
    -Dbuildtype=release -Db_ndebug=true -Dwrap_mode=nofallback \
    -Dgallium-drivers=softpipe '-Dvulkan-drivers=[]' '-Dplatforms=[]' -Dtools=freedreno \
    -Dglx=disabled -Degl=disabled -Dgbm=disabled -Dgles1=disabled -Dgles2=disabled -Dopengl=true \
    -Dllvm=disabled -Dzstd=disabled -Dshader-cache=disabled -Dxmlconfig=disabled -Dexpat=disabled \
    -Dlibunwind=disabled -Dvalgrind=disabled -Dlmsensors=disabled -Dbuild-tests=false '-Dvideo-codecs=[]'
fi
# The archives NativeMetal's tools/run_objc_tests.py links (MESA_LIBS).
ninja -C "$OUT" \
  src/freedreno/ir3/libfreedreno_ir3.a src/freedreno/isa/libir3encode.a src/freedreno/isa/libir3decode.a \
  src/freedreno/common/libfreedreno_common.a src/compiler/nir/libnir.a src/compiler/isaspec/libisaspec.a \
  src/compiler/libcompiler.a src/util/libmesa_util.a src/c11/impl/libmesa_util_c11.a \
  src/util/libmesa_util_simd.a src/util/blake3/libblake3.a
ar t "$OUT/src/compiler/nir/libnir.a" | grep -q '^nir\.c\.o$' || { echo "libnir.a is the stub" >&2; exit 1; }
for a in $(cd "$OUT" && find src -name '*.a'); do echo "$(lipo -archs "$OUT/$a") $a"; done
