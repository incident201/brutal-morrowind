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
QT_PATH="$(qmake -v | sed -En -e 's/Using Qt version [.0-9]+ in //p')"

# Importer runtime: standalone CPython with numpy and Pillow.
python3 "$SRC/tools/dm-import/package_python.py" "$WORK/python-runtime" --platform darwin-aarch64 --cache "$WORK/cache"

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
    -DCMAKE_PREFIX_PATH="$DEPS/installed/$TRIPLET;$QT_PATH" \
    -Dcollada_dom_DIR="$DEPS/installed/$TRIPLET/share/collada-dom" \
    -DOPENMW_OSX_DEPLOYMENT=ON -DOPENMW_USE_SYSTEM_YAML_CPP=OFF \
    -DBUILD_OPENMW=ON -DBUILD_LAUNCHER=ON -DBUILD_WIZARD=ON -DBUILD_MWINIIMPORTER=ON -DBUILD_NAVMESHTOOL=ON \
    -DBUILD_OPENCS=OFF -DBUILD_ESSIMPORTER=OFF -DBUILD_BSATOOL=OFF -DBUILD_ESMTOOL=OFF -DBUILD_NIFTEST=OFF \
    -DBUILD_BULLETOBJECTTOOL=OFF -DBUILD_COMPONENTS_TESTS=OFF -DBUILD_OPENMW_TESTS=OFF -DBUILD_DOCS=OFF \
    -DBRUTAL_PYTHON_RUNTIME="$WORK/python-runtime"
cmake --build "$WORK/build" --parallel "$JOBS"
(cd "$WORK/build" && cpack -B "$OUT")
rm -rf "$OUT/_CPack_Packages"
