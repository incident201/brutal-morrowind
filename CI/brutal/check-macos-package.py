#!/usr/bin/env python3
"""Check a bundled Apple Silicon app, including its Python extensions.

Uses Apple's otool on macOS, or llvm-otool for offline artifact inspection.
Only arm64 load commands determine compatibility; Intel Macs are unsupported.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import plistlib
import re
import shutil
import subprocess
import sys

MACHO_MAGIC = {
    bytes.fromhex(value) for value in (
        'cffaedfe', 'cefaedfe', 'feedfacf', 'feedface',
        'cafebabe', 'bebafeca', 'cafebabf', 'bfbafeca',
    )
}
VERSION_KEYS = ('CFBundleVersion', 'CFBundleShortVersionString')


def version(value):
    return tuple((list(map(int, value.split('.'))) + [0, 0, 0])[:3])


def inspect(path, app, otool):
    result = subprocess.run([otool, '-arch', 'arm64', '-l', str(path)],
                            capture_output=True, text=True, check=True)
    minimums, dependencies = [], []
    for command in re.split(r'Load command \d+', result.stdout):
        key = None
        if 'cmd LC_BUILD_VERSION' in command:
            key = 'minos'
        elif 'cmd LC_VERSION_MIN_MACOSX' in command:
            key = 'version'
        if key:
            match = re.search(r'\b' + key + r'\s+(\d+\.\d+(?:\.\d+)?)', command)
            if match:
                minimums.append(match.group(1))
        # LC_ID_DYLIB is an identity, not a loaded dependency. Wheel libraries
        # can retain build-time identities while their real loads are relative.
        if re.search(r'cmd LC_(?:LOAD|LOAD_WEAK|REEXPORT|LOAD_UPWARD|LAZY_LOAD)_DYLIB\b', command):
            match = re.search(r'\n\s+name (.+?) \(offset', command)
            if match:
                dependencies.append(match.group(1))
    return {'file': str(path.relative_to(app)), 'minimum_macos': minimums,
            'dependencies': dependencies}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('app', type=Path)
    parser.add_argument('--minimum-macos', default='15.0')
    parser.add_argument('--expected-revision', default=os.environ.get('BRUTAL_EXPECTED_REVISION'))
    parser.add_argument('--report', type=Path)
    args = parser.parse_args()
    app = args.app.resolve()
    otool = shutil.which('otool') or shutil.which('llvm-otool')
    if not otool:
        parser.error('otool or llvm-otool is required')
    paths, machos = [], []
    for path in sorted(app.rglob('*')):
        if not path.is_file():
            continue
        paths.append(str(path.relative_to(app)))
        if not path.is_symlink():
            with path.open('rb') as stream:
                if stream.read(4) in MACHO_MAGIC:
                    machos.append(path)
    with ThreadPoolExecutor(max_workers=8) as pool:
        entries = list(pool.map(lambda path: inspect(path, app, otool), machos))
    failures = []
    for entry in entries:
        if not entry['minimum_macos']:
            failures.append({'missing_arm64_macos_load_commands': entry['file']})
        for minimum in entry['minimum_macos']:
            if version(minimum) > version(args.minimum_macos):
                failures.append({'file': entry['file'], 'minimum_macos': minimum,
                                 'supported': args.minimum_macos})
        for dependency in entry['dependencies']:
            if dependency.startswith(('/System/Library/', '/usr/lib/')):
                continue
            if dependency.startswith('@rpath/'):
                suffix = dependency[len('@rpath/'):]
                if not any(path.endswith(suffix) for path in paths):
                    failures.append({'file': entry['file'], 'missing': dependency})
            elif dependency.startswith(('@loader_path/', '@executable_path/')):
                prefix, suffix = dependency.split('/', 1)
                parent = (app / entry['file']).parent
                bases = [parent] if prefix == '@loader_path' else [app / 'Contents/MacOS', parent]
                if not any((base / suffix).exists() for base in bases):
                    failures.append({'file': entry['file'], 'missing': dependency})
            else:
                failures.append({'file': entry['file'], 'external_dependency': dependency})
    plist = plistlib.loads((app / 'Contents/Info.plist').read_bytes())
    revision = (app / 'Contents/Resources/resources/version').read_text().splitlines()
    if len(revision) < 2 or not re.fullmatch(r'[0-9a-f]{40}', revision[1]):
        failures.append({'invalid_revision': revision})
    elif args.expected_revision and revision[1] != args.expected_revision:
        failures.append({'revision_mismatch': revision[1], 'expected': args.expected_revision})
    if any(not re.fullmatch(r'\d+\.\d+(?:\.\d+)?', plist.get(key, '')) for key in VERSION_KEYS):
        failures.append({'invalid_numeric_bundle_version': True})
    declared = plist.get('LSMinimumSystemVersion')
    if declared and version(declared) > version(args.minimum_macos):
        failures.append({'bundle_minimum_macos': declared, 'supported': args.minimum_macos})
    minimums = [value for entry in entries for value in entry['minimum_macos']]
    maximum = max(minimums, key=version) if minimums else None
    if not machos:
        failures.append({'missing_macho_files': True})
    report = {'app': str(app), 'mach_o_files': len(entries), 'maximum_minimum_macos': maximum,
              'supported_macos': args.minimum_macos, 'revision': revision,
              'bundle_version': {key: plist.get(key) for key in (*VERSION_KEYS, 'LSMinimumSystemVersion')},
              'errors': failures, 'entries': entries}
    if args.report:
        args.report.write_text(json.dumps(report, indent=2) + '\n')
    print(f'Checked {len(entries)} arm64 Mach-O files; maximum minimum macOS {maximum}; '
          f'supported {args.minimum_macos}')
    for failure in failures:
        print('FAIL:', json.dumps(failure), file=sys.stderr)
    return bool(failures)


if __name__ == '__main__':
    sys.exit(main())
