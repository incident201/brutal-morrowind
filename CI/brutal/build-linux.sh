#!/usr/bin/env bash
# Build the Brutal Morrowind Linux package inside the CI/brutal/linux.Containerfile image.
#   build-linux.sh [WORK_DIR] [OUTPUT_DIR]
# The package is a folder with the programs (<name>.x86_64 plus a shell wrapper
# <name>), lib/ with the bundled
# libraries and OSG plugins, plugins/ with the Qt plugins, resources/ and the
# local openmw.cfg.
set -euo pipefail
SRC="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
WORK="$(realpath -m "${1:-$SRC/build-linux}")"
OUT="$(realpath -m "${2:-$SRC/dist}")"
JOBS="${JOBS:-$(nproc)}"
DEPS=/opt/deps
mkdir -p "$WORK" "$OUT"

# Importer runtime: standalone CPython with numpy and Pillow.
PYTHON_RUNTIME="${BRUTAL_PYTHON_RUNTIME:-$WORK/python-runtime}"
if [[ -z "${BRUTAL_PYTHON_RUNTIME:-}" ]] || ! "$PYTHON_RUNTIME/bin/python3" -c 'import numpy, PIL' >/dev/null 2>&1; then
    python3 "$SRC/tools/dm-import/package_python.py" "$PYTHON_RUNTIME" --cache "$WORK/cache"
fi

# Resources and the importer are staged afresh, so files removed from the source
# do not linger in a reused build directory.
rm -rf "$WORK/build/resources" "$WORK/build/tools/dm-import/stage" "$WORK/build/dm-import"
# Compiler cache, when the caller provides one (CCACHE_DIR).
launcher=()
[[ -n "${CCACHE_DIR:-}" ]] && launcher=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
cmake -S "$SRC" -B "$WORK/build" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$DEPS" "${launcher[@]}" \
    -DBUILD_OPENMW=ON -DBUILD_LAUNCHER=ON -DBUILD_WIZARD=ON -DBUILD_MWINIIMPORTER=ON -DBUILD_NAVMESHTOOL=ON \
    -DBUILD_OPENCS=OFF -DBUILD_ESSIMPORTER=OFF -DBUILD_BSATOOL=OFF -DBUILD_ESMTOOL=OFF -DBUILD_NIFTEST=OFF \
    -DBUILD_BULLETOBJECTTOOL=OFF -DBUILD_COMPONENTS_TESTS=OFF -DBUILD_OPENMW_TESTS=OFF -DBUILD_DOCS=OFF \
    -DOPENMW_USE_SYSTEM_OSG=ON -DOPENMW_USE_SYSTEM_BULLET=ON -DOPENMW_USE_SYSTEM_MYGUI=ON \
    -DBRUTAL_PYTHON_RUNTIME="$PYTHON_RUNTIME"
cmake --build "$WORK/build" --parallel "$JOBS"

expected_revision="${BRUTAL_EXPECTED_REVISION:-$(git -C "$SRC" rev-parse HEAD)}"
actual_revision="$(sed -n '2p' "$WORK/build/resources/version")"
if [[ -z "$actual_revision" || "$actual_revision" != "$expected_revision" ]]; then
    echo "Build revision '$actual_revision' does not match expected '$expected_revision'" >&2
    exit 1
fi

bash "$SRC/CI/brutal/package-linux.sh" "$WORK" "$OUT"
