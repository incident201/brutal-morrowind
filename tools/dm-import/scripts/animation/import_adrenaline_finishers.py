#!/usr/bin/env python3
"""Retarget Dark Messiah's adrenaline combat finishers from the user's own game files:
1. One-handed sword/dagger impale + kick-off (brutal_impale_sword) into brutal_fp and brutal_fp_shield.
2. Dual-dagger throw stance + throat/chest throw (brutal_dagger_throw_{in,idle,cancel} and brutal_dagger_throw)
   with Dark Messiah's blade-point flip item primitives (@right_aim_throw / @right_throw_aim) into brutal_fp_dagger.
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

from calibrate_arm_frames import corrections, load_calibration
from import_backstab import apply_grip_mount
from import_dagger_anatomy import DaggerAnatomy
from import_ground_finisher import dagger_pose, sword_pose
from import_native_sword_visual import NativeSword
from import_viewmodel import Viewmodel
from import_weapon_families import ITEM_ANIMATIONS
from retarget_kf import matrix_quat

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'third_party/io_scene_mw/lib'))
from es3 import nif

SWORD_GROUP = 'brutal_impale_sword'
DAGGER_GROUP = 'brutal_dagger_throw'
DAGGER_THROW_IN = 'brutal_dagger_throw_in'
DAGGER_THROW_IDLE = 'brutal_dagger_throw_idle'
DAGGER_THROW_CANCEL = 'brutal_dagger_throw_cancel'
DAGGER_GROUPS = (DAGGER_THROW_IN, DAGGER_THROW_IDLE, DAGGER_THROW_CANCEL, DAGGER_GROUP)
SWORD_PHASES = (('in', 'start', 'entry stop'), ('idle', 'hold start', 'kick hit'), ('out', 'return start', 'stop'))
# @sword_stick_out lifts the left leg at frame 48 (1.600 s into idle) and kicks off at frame 65
# (2.167 s = `kick hit`), giving a 17-frame (0.567 s) lift-and-plant lead before release.
KICK_HIT_LEAD = 17.0 / 30.0
# Reference Morrowind blade-tip grip shift for a standard dagger (19 MW units ~= 16 Hammer units in DM daggers.mdl).
# Runtime DaggerItemController scales this reference shift proportionally to each equipped dagger's actual tip length.
DAGGER_THROW_REF_SHIFT = 19.0
DAGGER_THROW_DM_SHIFT = 16.0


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


def build_dagger_throw_set(vm, folder, process_pose):
    """Build brutal_dagger_throw_{in,idle,cancel} and brutal_dagger_throw from first_animations_daggers."""
    model = 'first_animations_daggers'
    ready, ready_fade = vm.stance_pose()

    # 1. Enter throw stance (anm_throw_Daggers_in): raises right hand and tosses dagger to point grip (event 2130).
    roll_in = {}
    dur_in = vm.duration(model, 'anm_throw_Daggers_in')
    t_in, p_in, _ = vm.segment(model, 'anm_throw_Daggers_in', duration=dur_in, roll_state=roll_in,
                               start_pose=ready, return_to=None, runtime_entry=True)
    vm.pending[-1]['runtime_fade_in'] = max(.16, vm.pending[-1]['runtime_fade_in'])
    raised = p_in[-1]
    flip_in_at = vm.sequence_event_time(model, 'anm_throw_Daggers_in', 2130, 0.033)
    Viewmodel.write(vm, folder, DAGGER_THROW_IN,
                    [(0., t_in, [process_pose(p) for p in p_in])],
                    [(0., 'start'), (float(t_in[-1]), 'stop')])

    # 2. Looping throw stance hold (anm_throw_Daggers_idle): holds right dagger by the point.
    roll_idle = dict(roll_in)
    dur_idle = vm.duration(model, 'anm_throw_Daggers_idle')
    t_idle, p_idle, _ = vm.segment(model, 'anm_throw_Daggers_idle', duration=dur_idle, roll_state=roll_idle,
                                   start_pose=raised, return_to=None, runtime_entry=False)
    Viewmodel.write(vm, folder, DAGGER_THROW_IDLE,
                    [(0., t_idle, [process_pose(p) for p in p_idle])],
                    [(0., 'start'), (0., 'loop start'), (float(t_idle[-1]), 'loop stop'), (float(t_idle[-1]), 'stop')])

    # 3. Cancel throw stance (anm_throw_Daggers_cancel): slides dagger back to handle (event 2131).
    roll_cancel = dict(roll_in)
    dur_cancel = vm.duration(model, 'anm_throw_Daggers_cancel')
    t_cancel, p_cancel, _ = vm.segment(model, 'anm_throw_Daggers_cancel', duration=dur_cancel, roll_state=roll_cancel,
                                       start_pose=raised, return_to=(ready, ready_fade), runtime_entry=False)
    flip_out_at = vm.sequence_event_time(model, 'anm_throw_Daggers_cancel', 2131, 0.033)
    Viewmodel.write(vm, folder, DAGGER_THROW_CANCEL,
                    [(0., t_cancel, [process_pose(p) for p in p_cancel])],
                    [(0., 'start'), (float(t_cancel[-1]), 'stop')])

    # 4. Execute throw from throw stance (anm_throw_Daggers_out_adrenaline): throws from blade-point grip,
    #    hides right dagger at release (event 2132), and draws fresh dagger off-screen at show mainhand.
    roll_out = dict(roll_in)
    clip_out = 'anm_throw_Daggers_out_adrenaline'
    natural_out = vm.duration(model, clip_out)
    settle = (ready, max(ready_fade, 0.20))
    t_out, p_out, _ = vm.segment(model, clip_out, duration=natural_out, roll_state=roll_out,
                                 start_pose=raised, return_to=settle, runtime_entry=False)
    throw_at = vm.sequence_event_time(model, clip_out, 2132, 0.233)
    # Frame 16 (0.533s) is the lowest off-screen dip of the right hand (Z=-20.9 in) where the
    # fresh dagger is drawn cleanly out of view before rising back into ready stance.
    redraw_at = min(natural_out - 0.15, 0.533)
    total_out = float(t_out[-1])
    marks_out = [
        (0., 'start'),
        (throw_at, 'throw'),
        (redraw_at, 'show mainhand'),
        (total_out, 'stop'),
    ]
    Viewmodel.write(vm, folder, DAGGER_GROUP, [(0., t_out, [process_pose(p) for p in p_out])], marks_out)
    head_natural = vm.duration('player_head_mvt', '@layer_throw_Daggers_out')
    cam_seg = folder / 'camera-segments' / f'{DAGGER_GROUP}.json'
    cam_seg.write_text(json.dumps([
        dict(start='start', stop='stop', model='player_head_mvt',
             clip='@layer_throw_Daggers_out', natural=min(head_natural, total_out), duration=total_out)
    ], indent=1) + '\n')

    item_commands = {
        DAGGER_THROW_IN: [(flip_in_at, 'dagger item right throw_in')],
        DAGGER_THROW_IDLE: [(0., 'dagger item right throw_hold')],
        DAGGER_THROW_CANCEL: [(flip_out_at, 'dagger item right throw_out')],
        DAGGER_GROUP: [(0., 'dagger item right throw_hold'), (redraw_at, 'dagger item right reset')],
    }
    return {g: vm.groups[folder.name][g] for g in DAGGER_GROUPS}, item_commands


def append_throw_item_primitives(vm, path, group, info, profiles, commands):
    """Append Dark Messiah's @right_aim_throw and @right_throw_aim primitives to Weapon Bone."""
    item_model = ITEM_ANIMATIONS['dagger']
    bone_name = vm.dm_bones(item_model)[0].name
    reference = vm.item_matrix('@right_down_to_up', 1e3)
    hilt_point = np.asarray(profiles['R']['hilt_point'], float)
    shift_scale = DAGGER_THROW_REF_SHIFT / DAGGER_THROW_DM_SHIFT

    scene = nif.NiStream()
    scene.load(path)
    names = [e.string_data for e in scene.root.extra_datas if isinstance(e, nif.NiStringExtraData)]
    controllers = list(scene.root.controllers)
    extra = next(e for e in scene.root.extra_datas if isinstance(e, nif.NiTextKeyExtraData))
    marks = [(float(t), str(k)) for t, k in extra.keys]

    controller = controllers[names.index('Weapon Bone')]
    rot_rows = [row.copy() for row in controller.data.rotations.keys]
    trans_rows = [row.copy() for row in controller.data.translations.keys]
    cursor = max(float(controller.stop_time), max(float(r[0]) for r in rot_rows)) + 0.1

    throw_primitives = []
    for key_name, clip in (('throw_in', '@right_aim_throw'), ('throw_out', '@right_throw_aim')):
        length = vm.duration(item_model, clip)
        clocks = np.linspace(0., length, max(2, int(np.ceil(length * 240)) + 1))
        for clock in clocks:
            mat = vm.dm_world(item_model, clip, float(clock))[bone_name]
            state_rot = mat[:3, :3] @ reference.T
            rotation = vm.to_weapon @ state_rot @ vm.to_weapon.T
            p_mw = vm.to_weapon @ mat[:3, 3]
            translation = p_mw * shift_scale - rotation @ hilt_point
            rot_rows.append(np.r_[cursor + clock, matrix_quat(rotation)])
            trans_rows.append(np.r_[cursor + clock, translation])
        label = f'{group}: dagger primitive right {key_name}'
        marks.extend([(cursor, label + ' start'), (cursor + length, label + ' stop')])
        throw_primitives.append(dict(side='R', kind=key_name, start=cursor, stop=cursor + length,
                                     source_clip=clip, reference_shift=DAGGER_THROW_REF_SHIFT))
        cursor += length + 0.1

    for at, action in commands:
        marks.append((float(at), f'{group}: {action}'))

    rot_arr = np.asarray(rot_rows, np.float32)
    for i in range(1, len(rot_arr)):
        if rot_arr[i - 1, 1:] @ rot_arr[i, 1:] < 0:
            rot_arr[i, 1:] *= -1
    controller.data.rotations.keys = rot_arr
    controller.data.translations.keys = np.asarray(trans_rows, np.float32)
    controller.stop_time = cursor
    extra.keys = np.asarray(sorted(marks, key=lambda row: row[0]), dtype='<f,O')
    scene.save(path)
    info['dagger_throw_primitives'] = throw_primitives
    info['dagger_throw_commands'] = [dict(time=float(at), action=action) for at, action in commands]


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
    dagger_groups, item_commands = build_dagger_throw_set(
        dagger, animations / dagger_folder, dagger_pose(dagger, corrections(arm)))
    report[dagger_folder] = dagger_groups
    dagger.annotate_items(args.arms, {'dagger': {'groups': dagger.groups}})
    for group in DAGGER_GROUPS:
        kf_path = animations / dagger_folder / (group + '.kf')
        info = dagger.groups[dagger_folder][group]
        apply_grip_mount(kf_path, info, dagger_profiles)
        append_throw_item_primitives(dagger, kf_path, group, info, dagger_profiles, item_commands[group])

    (args.arms / 'adrenaline-finishers-import.json').write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    main()
