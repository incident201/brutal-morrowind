#!/usr/bin/env python3
"""Retarget Dark Messiah's adrenaline combat finishers from the user's own game files:
1. One-handed sword/dagger impale + kick-off (brutal_impale_sword) into brutal_fp and brutal_fp_shield.
2. Dual-dagger throat/chest throw (brutal_dagger_throw) into brutal_fp_dagger.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from calibrate_arm_frames import corrections, load_calibration
from import_backstab import apply_grip_mount
from import_dagger_anatomy import DaggerAnatomy
from import_ground_finisher import dagger_pose, sword_pose
from import_native_sword_visual import NativeSword
from import_viewmodel import Viewmodel

SWORD_GROUP = 'brutal_impale_sword'
DAGGER_GROUP = 'brutal_dagger_throw'
SWORD_PHASES = (('in', 'start', 'entry stop'), ('idle', 'hold start', 'kick hit'), ('out', 'return start', 'stop'))
# @attack_kick_medium hits at 0.375s; starting the leg kick 0.375s before `kick hit` aligns boot contact with blade release.
KICK_HIT_LEAD = 0.375


def build_sword_impale(vm, folder, model, kind, process_pose):
    """Build brutal_impale_sword combining anm_Impal_sword_{noshield,shield}_{in,idle,out}."""
    ready, ready_fade = vm.stance_pose()
    start_pose = ready
    roll_state = {}
    offset, segments, marks = 0., [], []
    hold_end = 0.
    for phase, start_key, stop_key in SWORD_PHASES:
        clip = f'anm_Impal_sword_{kind}_{phase}'
        natural = vm.duration(model, clip)
        if phase == 'out':
            head = vm.duration('player_head_mvt', '@layer_sword_impal')
            # Match total duration to @layer_sword_impal while settling smoothly back to ready guard.
            settle = (ready, max(ready_fade, head - (offset + natural)))
        else:
            settle = None
        times, poses, _ = vm.segment(model, clip, duration=natural, roll_state=roll_state,
                                     start_pose=start_pose, return_to=settle, runtime_entry=phase == 'in')
        if phase == 'in':
            # Enter smoothly from the charged thrust hold (weapononehand: thrust hold).
            vm.pending[-1]['runtime_fade_in'] = max(.14, vm.pending[-1]['runtime_fade_in'])
            align = vm.sequence_event_time(model, clip, 2170, 0.033)
            impale = vm.sequence_event_time(model, clip, 2102, 0.200)
            marks.append((offset + align, 'align'))
            marks.append((offset + impale, 'impale'))
        start_pose = poses[-1]
        segments.append((offset, times, [process_pose(p) for p in poses]))
        marks.append((offset, start_key))
        offset += float(times[-1])
        if phase == 'idle':
            hold_end = offset
            kick_start = max(0.35, hold_end - KICK_HIT_LEAD)
            marks.append((kick_start, 'kick start'))
        marks.append((offset, stop_key))

    marks.sort(key=lambda item: item[0])
    Viewmodel.write(vm, folder, SWORD_GROUP, segments, marks)
    # Replace per-phase camera segments with the single unified @layer_sword_impal track.
    head_natural = vm.duration('player_head_mvt', '@layer_sword_impal')
    cam_seg = folder / 'camera-segments' / f'{SWORD_GROUP}.json'
    cam_seg.write_text(json.dumps([
        dict(start='start', stop='stop', model='player_head_mvt',
             clip='@layer_sword_impal', natural=head_natural, duration=offset)
    ], indent=1) + '\n')
    return vm.groups[folder.name][SWORD_GROUP]


def build_dagger_throw(vm, folder, process_pose):
    """Build brutal_dagger_throw from first_animations_daggers:anm_throw_Daggers_out_adrenaline."""
    model = 'first_animations_daggers'
    clip = 'anm_throw_Daggers_out_adrenaline'
    ready, ready_fade = vm.stance_pose()
    roll_state = {}
    natural = vm.duration(model, clip)
    settle = (ready, max(ready_fade, 0.20))
    times, poses, _ = vm.segment(model, clip, duration=natural, roll_state=roll_state,
                                 start_pose=ready, return_to=settle, runtime_entry=True)
    # Seamless transition from dual-dagger charged thrust hold into the dagger flip + throw.
    vm.pending[-1]['runtime_fade_in'] = max(.16, vm.pending[-1]['runtime_fade_in'])
    throw_at = vm.sequence_event_time(model, clip, 2132, 0.233)
    # Frame 16 (0.533s) is the lowest off-screen dip of the right hand (Z=-20.9 in) where the
    # fresh dagger is drawn cleanly out of view before rising back into ready stance.
    redraw_at = min(natural - 0.15, 0.533)
    total = float(times[-1])
    marks = [
        (0., 'start'),
        (throw_at, 'throw'),
        (redraw_at, 'show mainhand'),
        (total, 'stop'),
    ]
    Viewmodel.write(vm, folder, DAGGER_GROUP, [(0., times, [process_pose(p) for p in poses])], marks)
    head_natural = vm.duration('player_head_mvt', '@layer_throw_Daggers_out')
    cam_seg = folder / 'camera-segments' / f'{DAGGER_GROUP}.json'
    cam_seg.write_text(json.dumps([
        dict(start='start', stop='stop', model='player_head_mvt',
             clip='@layer_throw_Daggers_out', natural=min(head_natural, total), duration=total)
    ], indent=1) + '\n')
    return vm.groups[folder.name][DAGGER_GROUP]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('vpk-root', 'work-dir', 'skeleton', 'grip-animation', 'camera-contract', 'arms', 'calibration'):
        parser.add_argument('--' + name, required=True, type=Path)
    args = parser.parse_args()
    shared = (args.vpk_root, args.work_dir, args.skeleton, args.grip_animation)
    camera = dict(camera_contract=args.camera_contract, native_eye_height=True)
    animations = args.arms / 'Animations'
    declaration = json.loads((args.arms / 'viewmodel-import.json').read_text())
    shield = declaration['shield_geometry_profile']
    sword_grip = json.loads((args.calibration / 'sword-grip.json').read_text())
    _, arm = load_calibration(args.calibration / 'arm-frame.json', args.skeleton)
    dagger_profiles = json.loads((args.calibration / 'dagger-grip.json').read_text())
    report = {}

    sword = NativeSword(*shared, **camera, grip_profile=sword_grip, shield_normal=declaration['shield_normal'])
    sword.shield_offset, sword.shield_scale = np.asarray(shield['offset_item_axes']), shield['scale']
    for suffix, folder in (('noshield', 'brutal_fp'), ('shield', 'brutal_fp_shield')):
        sword.shield = suffix == 'shield'
        model = 'first_animations_shield' if sword.shield else 'first_animations_sword'
        report[folder] = build_sword_impale(sword, animations / folder, model, suffix,
                                            lambda pose: sword_pose(sword, pose))

    dagger = DaggerAnatomy(*shared, **camera)
    dagger.grip_path = args.grip_animation
    dagger.configure('dagger')
    dagger_folder = dagger.config['folder']
    report[dagger_folder] = build_dagger_throw(dagger, animations / dagger_folder,
                                               dagger_pose(dagger, corrections(arm)))
    dagger.annotate_items(args.arms, {'dagger': {'groups': dagger.groups}})
    apply_grip_mount(animations / dagger_folder / (DAGGER_GROUP + '.kf'),
                     dagger.groups[dagger_folder][DAGGER_GROUP], dagger_profiles)

    (args.arms / 'adrenaline-finishers-import.json').write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    main()
