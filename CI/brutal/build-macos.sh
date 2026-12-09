#!/usr/bin/env bash
# Build the Brutal Morrowind macOS package (Apple Silicon).
#   build-macos.sh [WORK_DIR] [OUTPUT_DIR]
# Needs the dependencies from CI/before_install.macos.sh: the arm64 vcpkg bundle
# in /tmp/openmw-deps and Homebrew qt@6. The package is a .dmg with
# BrutalMorrowind.app; the importer and its Python runtime are inside the app.
set -euo pipefail
SRC="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
WORK="${1:-$SRC/build-macos}"
OUT="${2:-$SRC/dist}"
mkdir -p "$WORK" "$OUT"
WORK="$(cd -- "$WORK" && pwd)"
OUT="$(cd -- "$OUT" && pwd)"
JOBS="${JOBS:-$(sysctl -n hw.logicalcpu)}"
DEPS=/tmp/openmw-deps
TRIPLET=arm64-osx-dynamic
QT_PREFIXES=()
if command -v qmake >/dev/null 2>&1; then
    QT_PATH="$(qmake -v | sed -En -e 's/Using Qt version [.0-9]+ in //p')"
    [[ -n "$QT_PATH" ]] && QT_PREFIXES+=("$QT_PATH")
fi
if command -v brew >/dev/null 2>&1; then
    BREW_PREFIX="$(brew --prefix 2>/dev/null || true)"
    [[ -n "$BREW_PREFIX" && -d "$BREW_PREFIX" ]] && QT_PREFIXES+=("$BREW_PREFIX")
    for pkg in qtbase qtsvg qttools qt; do
        prefix="$(brew --prefix "$pkg" 2>/dev/null || true)"
        [[ -n "$prefix" && -d "$prefix" ]] && QT_PREFIXES+=("$prefix")
    done
fi
QT_PREFIX_PATH="$(IFS=';'; echo "${QT_PREFIXES[*]-}")"

# Importer runtime: standalone CPython with numpy and Pillow.
PYTHON_RUNTIME="${BRUTAL_PYTHON_RUNTIME:-$WORK/python-runtime}"
if [[ -z "${BRUTAL_PYTHON_RUNTIME:-}" ]] || ! "$PYTHON_RUNTIME/bin/python3" -c 'import numpy, PIL' >/dev/null 2>&1; then
    python3 "$SRC/tools/dm-import/package_python.py" "$PYTHON_RUNTIME" --platform darwin-aarch64 --cache "$WORK/cache"
fi

# Resources, the importer and the app bundle are staged afresh, so files removed
# from the source do not linger in a reused build directory.
rm -rf "$WORK/build/resources" "$WORK/build/tools/dm-import/stage" "$WORK/build/BrutalMorrowind.app" \
    "$WORK/build/_CPack_Packages"
launcher=()
[[ -n "${CCACHE_DIR:-}" ]] && launcher=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
cmake -S "$SRC" -B "$WORK/build" -G Ninja -DCMAKE_BUILD_TYPE=Release ${launcher[@]+"${launcher[@]}"} \
    -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++ -DCMAKE_OSX_DEPLOYMENT_TARGET=14.8 \
    -DCMAKE_TOOLCHAIN_FILE="$DEPS/scripts/buildsystems/vcpkg.cmake" \
    -DVCPKG_HOST_TRIPLET="$TRIPLET" -DVCPKG_TARGET_TRIPLET="$TRIPLET" \
    -DCMAKE_PREFIX_PATH="$DEPS/installed/$TRIPLET;$QT_PREFIX_PATH" \
    -DQT_ADDITIONAL_PACKAGES_PREFIX_PATH="$QT_PREFIX_PATH" \
    -DQT_ADDITIONAL_HOST_PACKAGES_PREFIX_PATH="$QT_PREFIX_PATH" \
    -Dcollada_dom_DIR="$DEPS/installed/$TRIPLET/share/collada-dom" \
    -DOPENMW_OSX_DEPLOYMENT=ON -DOPENMW_USE_SYSTEM_YAML_CPP=OFF \
    -DBUILD_OPENMW=ON -DBUILD_LAUNCHER=ON -DBUILD_WIZARD=ON -DBUILD_MWINIIMPORTER=ON -DBUILD_NAVMESHTOOL=ON \
    -DBUILD_OPENCS=OFF -DBUILD_ESSIMPORTER=OFF -DBUILD_BSATOOL=OFF -DBUILD_ESMTOOL=OFF -DBUILD_NIFTEST=OFF \
    -DBUILD_BULLETOBJECTTOOL=OFF -DBUILD_COMPONENTS_TESTS=OFF -DBUILD_OPENMW_TESTS=OFF -DBUILD_DOCS=OFF \
    -DBRUTAL_PYTHON_RUNTIME="$PYTHON_RUNTIME"
cmake --build "$WORK/build" --parallel "$JOBS"
# Only SourceIO's Python readers are used by the importer. As in the Linux
# package, omit its unused Blender native extensions and their unrelated ABI.
# io_scene_mw's Intel-only optional Blender accelerators cannot be loaded by
# the bundled arm64 interpreter; the Python readers/writers work without them.
for importer in "$WORK/build/tools/dm-import/stage" \
    "$WORK/build/BrutalMorrowind.app/Contents/Resources/dm-import"; do
    rm -rf "$importer/third_party/SourceIO/library/utils/pylib" \
        "$importer/third_party/io_scene_mw/lib/es3/utils/macos/x86_64"
done
(cd "$WORK/build" && cpack -D CPACK_DMG_FORMAT=ULFO -B "$OUT")
rm -rf "$OUT/_CPack_Packages"
