#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="$SCRIPT_DIR/build"

echo "=== Building pifpv (single-process fpv + daemon) ==="

: "${CC:?请设置 CC 环境变量}"
: "${CXX:?请设置 CXX 环境变量}"
: "${AR:?请设置 AR 环境变量}"
: "${RANLIB:?请设置 RANLIB 环境变量}"
: "${STRIP:?请设置 STRIP 环境变量}"
: "${SYSROOT_DIR:?请设置 SYSROOT_DIR 环境变量}"

CMAKE_BIN="${CMAKE_BIN:-cmake}"
export PKG_CONFIG_SYSROOT_DIR="${PKG_CONFIG_SYSROOT_DIR:-$SYSROOT_DIR}"
export PKG_CONFIG_LIBDIR="${PKG_CONFIG_LIBDIR:-$SYSROOT_DIR/usr/lib/pkgconfig:$SYSROOT_DIR/usr/share/pkgconfig}"

echo "[INFO] 配置 CMake ..."
"$CMAKE_BIN" -S "$SCRIPT_DIR" -B "$BUILD_DIR" \
    -DCMAKE_SYSTEM_NAME=Linux \
    -DCMAKE_SYSTEM_PROCESSOR=aarch64 \
    -DCMAKE_SYSROOT="$SYSROOT_DIR" \
    -DCMAKE_C_COMPILER="$CC" \
    -DCMAKE_CXX_COMPILER="$CXX" \
    -DCMAKE_AR="$AR" \
    -DCMAKE_RANLIB="$RANLIB" \
    -DCMAKE_STRIP="$STRIP"

echo "[INFO] 编译 fpv / daemon ..."
"${MAKE:-make}" -C "$BUILD_DIR" -j"$(nproc)"

echo "[INFO] 剥离符号 ..."
"$STRIP" "$BUILD_DIR/fpv" "$BUILD_DIR/daemon"

echo "=== 构建完成 ==="
ls -lh "$BUILD_DIR/fpv" "$BUILD_DIR/daemon"
