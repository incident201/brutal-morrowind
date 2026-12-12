#!/usr/bin/env bash
#   check_package.osx.sh [DMG]
# Mounts the package and checks that it holds the app and an Applications link,
# and that the app carries the importer with its Python runtime.

set -euo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

DMG="${1:-$(ls ./*.dmg | head -n 1)}"
MOUNT="$(mktemp -d)"
hdiutil attach "$DMG" -mountpoint "$MOUNT" -nobrowse -readonly > /dev/null
trap 'hdiutil detach "$MOUNT" > /dev/null || true' EXIT

EXPECTED_PACKAGE_FILES=('AUTHORS.md' 'Applications' 'BrutalMorrowind.app' 'CHANGELOG.md' 'JoltPhysics-LICENSE.txt' 'LICENSE' 'README.md')
PACKAGE_FILES=$(ls "$MOUNT" | LC_ALL=C sort)

if ! DIFF=$(diff <(printf "%s\n" "${EXPECTED_PACKAGE_FILES[@]}") <(printf "%s\n" "${PACKAGE_FILES[@]}")); then
  echo "The package should only contain an Applications symlink, the app and its documents, see the following diff for details." >&2
  echo "$DIFF" >&2
  exit 1
fi

APP="$MOUNT/BrutalMorrowind.app"
for file in MacOS/brutalmorrowind MacOS/brutalmorrowind-launcher MacOS/brutalmorrowind-wizard \
    MacOS/brutalmorrowind-import Resources/dm-import/dm_import.py Resources/dm-import/python/bin/python3; do
  if [[ ! -f "$APP/Contents/$file" ]]; then
    echo "Missing Contents/$file" >&2
    exit 1
  fi
done

codesign --verify --deep --strict "$APP"
python3 "$HERE/brutal/check-macos-package.py" "$APP" --minimum-macos 15.0
"$APP/Contents/MacOS/brutalmorrowind-import" --recipe
PYTHONPATH="$APP/Contents/Resources/dm-import/third_party" \
    "$APP/Contents/Resources/dm-import/python/bin/python3" -c \
    'from SourceIO.library.models.mdl.structs.header import MdlHeaderV44; from SourceIO.library.models.vvd import Vvd; from SourceIO.library.utils import MemoryBuffer; import numpy; from PIL import Image; print("Bundled importer readers ready")'
