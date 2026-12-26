#!/usr/bin/env python3
"""Exercise real Lua callbacks and slot publication in disposable Linux profiles."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
GLOBAL = """
local world = require('openmw.world')
local types = require('openmw.types')
local core = require('openmw.core')
local mode = '@MODE@'
local loaded, started, sent, elapsed = nil, false, false, 0
return {engineHandlers = {
    onSave = function()
        if mode == 'error' then error('intentional save recovery test') end
        return {token=711}
    end,
    onLoad = function(data) loaded = data and data.token end,
    onUpdate = function(dt)
        local player = world.players[1]
        local inv = types.Actor.inventory(player)
        local vars = world.mwscript.getGlobalVariables()
        if not started then
            started = true
            if mode == 'create' then
                vars.abelmawiaCounter = 17
                world.createObject('iron arrow', 3):moveInto(inv)
            end
        end
        elapsed = elapsed + dt
        if elapsed > 1 and not sent then
            sent = true
            assert(vars.abelmawiaCounter == 17 and vars.CharGenState == -1, 'lost global')
            assert(inv:countOf('iron arrow') == 3, 'inventory changed')
            if mode ~= 'create' and mode ~= 'read-error' then assert(loaded == 711, 'lost Lua state') end
            if mode == 'read-error' then assert(not loaded, 'failure injection did not run') end
            print('SAVE_RECOVERY_OK', mode)
            if mode:sub(1,4) == 'read' then core.quit()
            else types.Player.sendMenuEvent(player, 'RecoverySave', {create=mode == 'create'}) end
        end
        if elapsed > 2 then core.quit() end
    end
}}
"""
MENU = """
local menu = require('openmw.menu')
return {eventHandlers={RecoverySave=function(data)
    if data.create then menu.saveGame('prior')
    else menu.saveGame('updated', 'prior.omwsave') end
end}}
"""


def verify(package):
    meta = json.loads((package / 'brutal-build.json').read_text())
    commit = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
    assert meta['commit'] == commit == (package / 'resources/version').read_text().splitlines()[1]
    assert hashlib.sha256((package / 'brutalmorrowind.x86_64').read_bytes()).hexdigest() == meta['engine_sha256']
    scripts = 'scripts/brutal_morrowind'
    for source, target in [('files/data-brutal/' + scripts, 'vfs-mw/' + scripts), ('files/shaders', 'shaders')]:
        subprocess.run(['diff', '-qr', '--exclude=CMakeLists.txt', ROOT / source,
                        package / 'resources' / target], check=True)
    assert (ROOT / 'files/data-brutal/brutal-morrowind.omwscripts').read_text().strip() in (
        package / 'resources/vfs-mw/builtin.omwscripts').read_text()
    imported = Path(meta['import_dir']).resolve()
    ready = json.loads((imported / 'dm-import-ready.json').read_text())
    assert ready['recipe'] == meta['recipe']
    assert f"sRecipe = {ready['recipe']};" in (ROOT / 'components/misc/darkmessiahdata.hpp').read_text()
    assert ready['files'] + 1 == sum(p.is_file() for p in imported.rglob('*'))
    return imported, str(ready['recipe'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('package', 'data', 'profile', 'output'):
        parser.add_argument('--' + key, required=True, type=lambda s: Path(s).resolve())
    args = parser.parse_args()
    imported, recipe = verify(args.package)
    args.output.mkdir(parents=True, exist_ok=False)
    env = dict(os.environ, SDL_VIDEODRIVER='offscreen', SDL_AUDIODRIVER='dummy', ALSOFT_DRIVERS='null',
               __NV_PRIME_RENDER_OFFLOAD='1', __GLX_VENDOR_LIBRARY_NAME='nvidia',
               __EGL_VENDOR_LIBRARY_FILENAMES='/usr/share/glvnd/egl_vendor.d/10_nvidia.json',
               XDG_CACHE_HOME=str(args.output / 'cache'))

    def run(name, mode, source=None, backup=None, stop=None):
        target = args.output / name
        config, user, mod = target / 'config', target / 'user', target / 'fixture'
        slots = user / 'saves/player'
        if source is not None:
            slots.mkdir(parents=True)
        (user / 'dm-assets').mkdir(parents=True)
        (user / 'dm-assets' / recipe).symlink_to(imported, target_is_directory=True)
        (mod / 'scripts').mkdir(parents=True)
        (mod / 'recovery.omwscripts').write_text('GLOBAL: scripts/probe.lua\nMENU: scripts/slot.lua\n')
        (mod / 'scripts/probe.lua').write_text(GLOBAL.replace('@MODE@', mode))
        (mod / 'scripts/slot.lua').write_text(MENU)
        config.mkdir()
        for filename in ['settings.cfg', 'shaders.yaml', 'global_storage.bin', 'player_storage.bin']:
            if (args.profile / filename).is_file():
                shutil.copyfile(args.profile / filename, config / filename)
        lines = [f'resources={args.package}/resources', f'data="{args.data}"',
                 f'data="{args.package}/resources/vfs-mw"', f'data="{mod}"', 'encoding=win1252']
        for game in ['Morrowind', 'Tribunal', 'Bloodmoon']:
            lines.extend([f'fallback-archive={game}.bsa', f'content={game}.esm'])
        lines.append('content=recovery.omwscripts')
        lines.extend(s for s in (args.profile / 'openmw.cfg').read_text().splitlines() if s.startswith('fallback='))
        (config / 'openmw.cfg').write_text('\n'.join(lines) + '\n')
        prior = slots / 'prior.omwsave'
        copy = slots / '.recovery/prior.omwsave'
        cmd = [args.package / 'brutalmorrowind', '--replace', 'config', '--config', config, '--user-data', user,
               '--no-sound', '--no-grab', '--skip-menu']
        if source is None:
            cmd.extend(['--start', 'Vivec, Arena Pit'])
        else:
            prior.write_bytes(source)
            cmd.extend(['--load-savegame', prior])
        if backup is not None:
            copy.parent.mkdir()
            copy.write_bytes(backup)
        log = config / 'openmw.log'
        with (target / 'stdout.log').open('wb') as stdout:
            with subprocess.Popen(cmd, cwd=args.package, env=env, stdout=stdout, stderr=subprocess.STDOUT) as proc:
                try:
                    deadline = time.monotonic() + 35
                    while proc.poll() is None:
                        if stop and log.exists() and stop in log.read_text(errors='replace'):
                            break
                        if time.monotonic() > deadline:
                            raise TimeoutError(log)
                        time.sleep(.1)
                finally:
                    if proc.poll() is None:
                        proc.terminate()
                        try:
                            proc.wait(timeout=3)
                        except subprocess.TimeoutExpired:
                            proc.kill()
        text = log.read_text(errors='replace')
        assert 'OpenGL Renderer: NVIDIA' in text and 'Using Dark Messiah data from ' in text, log
        if stop:
            assert stop in text and 'SAVE_RECOVERY_OK' not in text, log
            assert prior.read_bytes() == source
            if backup is not None:
                assert copy.read_bytes() == backup
        else:
            assert proc.returncode == 0 and 'SAVE_RECOVERY_OK' in text, log
            assert ('onSave failed' in text) == (mode == 'error'), log
        print(name, 'passed', flush=True)
        return slots

    clean = (run('create', 'create') / 'prior.omwsave').read_bytes()
    assert b'BEND' in clean
    normal = run('overwrite', 'save', clean)
    assert (normal / '.recovery/prior.omwsave').read_bytes() == clean
    run('read-normal', 'read', (normal / 'prior.omwsave').read_bytes())
    for name in ['error', 'optional']:
        damaged = bytearray(clean)
        if name == 'optional':
            damaged[damaged.index(b'BWB4')] ^= 1
        slots = run(name, name, damaged)
        assert (slots / 'prior.omwsave').read_bytes() == damaged
        expected_protected = 'prior.omwsave' if name == 'optional' else 'updated.omwsave'
        assert (slots / '.recovery/protected' / expected_protected).is_file()
        run('read-' + name, 'read-' + name, (slots / 'updated.omwsave').read_bytes())
    bad = bytearray(clean)
    bad[bad.index(b'abelmawiaCounter')] ^= 1
    run('core', 'read', bad, stop='Save checksum mismatch in GLOB')
    run('offer', 'read', bad, clean, 'Offering verified backup from ')
    run('both-bad', 'read', bad, bad, 'Backup failed verification')
    # Walk real outer boundaries. A screenshot or script can contain the same four letters.
    records = []
    pos = 0
    while pos < len(clean):
        tag, size = struct.unpack_from('<4sI', clean, pos)
        records.append((tag, pos, pos + size + 16))
        pos = records[-1][2]
    assert records[-1][0] == b'BEND'
    truncated = clean[:records[-1][1]]
    run('truncated', 'read', truncated, stop='Missing or damaged save completion record')
    # A legacy header count is only an estimate. A missing global with matching
    # content supplies independent evidence of loss even with a complete tail.
    legacy = bytearray(truncated)
    assert legacy[16:20] == b'FORM'
    struct.pack_into('<I', legacy, 24, 42)
    start, end = next((a, b) for tag, a, b in records if tag == b'GLOB' and b'abelmawiaCounter' in clean[a:b])
    del legacy[start:end]
    run('missing-global', 'read', legacy, stop='Missing global variable')


if __name__ == '__main__':
    main()
