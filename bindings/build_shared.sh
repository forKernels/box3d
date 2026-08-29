#!/usr/bin/env bash
# Build box3d as a shared library in both Windows ABIs and stage them for the
# wheel.
#
# Both are needed. An MSVC-only build breaks gfortran-linked consumers on
# _fltused; a GNU-only build breaks MSVC consumers on ___chkstk_ms. They are
# kept in separate directories and selected at load time (BOX3D_ABI), with
# msvc as the default.
#
# Both are linked to be SELF-CONTAINED: the MSVC build uses the static CRT
# (set in the top-level CMakeLists), and the GNU build passes -static-libgcc,
# without which the DLL imports libgcc_s_seh-1.dll and will not load on a
# machine that has no MSYS2 installation -- which is every machine a wheel
# lands on.
set -euo pipefail
cd "$(dirname "$0")/.."

COMMON="-DBUILD_SHARED_LIBS=ON -DBOX3D_SAMPLES=OFF -DBOX3D_UNIT_TESTS=OFF -DBOX3D_BENCHMARKS=OFF"
OUT=bindings/python/box3d/_bin
mkdir -p "$OUT/msvc" "$OUT/gnu"

echo "=== MSVC ==="
cmake -S . -B build/shared-msvc -G "Visual Studio 17 2022" -A x64 $COMMON
cmake --build build/shared-msvc --config Release
cp build/shared-msvc/bin/Release/box3d.dll "$OUT/msvc/box3d.dll"

echo "=== GNU (UCRT64) ==="
export PATH="/c/msys64/ucrt64/bin:/c/msys64/usr/bin:$PATH"
cmake -S . -B build/shared-gnu -G "MinGW Makefiles" $COMMON \
      -DCMAKE_BUILD_TYPE=Release -DCMAKE_SHARED_LINKER_FLAGS="-static-libgcc"
cmake --build build/shared-gnu
cp build/shared-gnu/bin/libbox3d.dll "$OUT/gnu/box3d.dll"

# The MIT notice ships with the binary. This is a licence obligation, not a
# nicety -- see bindings/python/tests/test_box3d_licence.py.
cp LICENSE "$OUT/BOX3D-LICENSE.txt"

echo "=== staged ==="
ls -la "$OUT/msvc" "$OUT/gnu"
