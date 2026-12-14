#!/usr/bin/env python3
"""Retarget Dark Messiah's unarmed first-person idle, sprint and locomotion clips.

Uses the anatomical bare-hand solver (`ObjectGrabImporter`) so both hands keep
Dark Messiah's open/relaxed finger poses instead of clenched sword grips:
- `idle` / `idlesneak` from `player_animations/@idle_leftfoot` (Dark Messiah's
  actual local-player unarmed idle with open relaxed hands beside the thighs,
  retargeted using `player_basic`'s bind frame, native arm scale `vm.scale`
  anchored to `base_eye` so hands stay at hip/pelvis height instead of being
  stretched by `body_scale`, and a gentle shoulder-pitch relaxation so forearms
  hang naturally beside the hips/thighs instead of jutting forward past the
  knees when looking down)
- `brutal_sprint` from `first_animations_basic/@Megasprint`
- `walk*`, `run*`, `sneak*` by transferring eye-relative wrist deltas from
  `player_animations/a_Walk*` and `a_Run*` onto the calibrated `@idle_leftfoot`
  base pose via exact two-bone arm IK.
- `jump` by transferring eye-relative wrist deltas from `player_animations/@jump_idle`
  and `@jump_out_idle` onto the same open-hand `@idle_leftfoot` base pose while
  preserving the phase markers shared with the visible body's `jump.kf`.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from import_object_grab import ObjectGrabImporter
from import_viewmodel import BASIS, FPS, Viewmodel, to4
from retarget_anatomical_arm import calibrate_arm_frames
from retarget_kf import matrix_quat, norm, quat_matrix


FIRST_MODEL = 'first_animations_basic'
BODY_MODEL = 'player_animations'
BODY_IDLE_CLIP = '@idle_leftfoot'
BODY_REF_CLIP = '@idle_leftfoot'
# Gentle backward shoulder pitch (degrees, rotating +X forward toward -Z down in
# DM model space) so unarmed forearms rest beside the thighs instead of jutting
# far forward past the knees when looking down.
UNARMED_IDLE_RELAX_DEG = 10.0

# (output_group, player_animations_clip, max_gain)
LOCOMOTION_SPECS = (
    ('walkforward', 'a_WalkN', 0.55),
    ('walkback', 'a_WalkS', 0.55),
    ('walkleft', 'a_WalkW', 0.55),
    ('walkright', 'a_WalkE', 0.55),
    ('runforward', 'a_RunN', 0.65),
    ('runback', 'a_RunS', 0.65),
    ('runleft', 'a_RunW', 0.65),
    ('runright', 'a_RunE', 0.65),
    ('sneakforward', 'a_WalkN', 0.35),
    ('sneakback', 'a_WalkS', 0.35),
    ('sneakleft', 'a_WalkW', 0.35),
    ('sneakright', 'a_WalkE', 0.35),
)


def unit(v):
    n = norm(v)
    return v / n if n > 1e-12 else np.array([1., 0., 0.])


def swing(a, b):
    """Minimal rotation matrix mapping unit vector a to unit vector b."""
    a, b = unit(a), unit(b)
    c = float(np.clip(np.dot(a, b), -1., 1.))
    v = np.cross(a, b)
    s = norm(v)
    if s < 1e-8:
        if c > 0.:
            return np.eye(3)
        axis = unit(np.cross(a, np.array([1., 0., 0.]) if abs(a[0]) < 0.9 else np.array([0., 1., 0.])))
        return -np.eye(3) + 2. * np.outer(axis, axis)
    k = np.array([[0., -v[2], v[1]], [v[2], 0., -v[0]], [-v[1], v[0], 0.]])
    return np.eye(3) + k + (k @ k) * ((1. - c) / (s * s))


def mix_rot(a, b, w):
    """Slerp between 3x3 rotation matrices a and b."""
    qa = np.asarray(matrix_quat(a), float)
    qb = np.asarray(matrix_quat(b), float)
    if np.dot(qa, qb) < 0.:
        qb = -qb
    dot = float(np.clip(np.dot(qa, qb), -1., 1.))
    if dot > 0.999999:
        q = (1. - w) * qa + w * qb
        q /= norm(q)
    else:
        theta = np.arccos(dot)
        q = (np.sin((1. - w) * theta) * qa + np.sin(w * theta) * qb) / np.sin(theta)
    return quat_matrix(q[[1, 2, 3, 0]])


def with_relaxed_fingers(dm_world, ref_dm):
    """Replace DM finger bones with relaxed symmetric open-hand pose from player_animations/@idle_middle."""
    out = dict(dm_world)
    for side in ('L', 'R'):
        hand_name = f'SK_{side}_Hand'
        if hand_name not in out or hand_name not in ref_dm:
            continue
        xf = out[hand_name] @ np.linalg.inv(ref_dm[hand_name])
        for name, mat in ref_dm.items():
            low = name.lower()
            if ('finger' in low or 'thumb' in low) and (
                f'_{side.lower()}_' in low or (side == 'R' and low.startswith('sk_finger_'))
            ):
                out[name] = xf @ mat
    return out


def body_arm_calibration(vm):
    """Calibrate anatomical arm frames from player_basic's bind skeleton."""
    bones = vm.dm_bones('player_basic')
    source_rest = {}
    for bone in bones:
        local = to4(quat_matrix(bone.quat), np.asarray(bone.position, float))
        source_rest[bone.name] = (
            source_rest[bones[bone.parent_id].name] @ local if bone.parent_id >= 0 else local
        )
    return calibrate_arm_frames(
        source_rest, vm.fk({}), {name: vm.local(name) for name in vm.nodes}
    )


def arm_subtrees(vm, model):
    """Collect the shoulder-rooted bone subtrees for left and right arms."""
    bones = vm.dm_bones(model)
    children = {}
    for bone in bones:
        if bone.parent_id >= 0:
            children.setdefault(bones[bone.parent_id].name, []).append(bone.name)
    subtrees = {}
    for side in ('L', 'R'):
        root = f'SK_{side}_Shoulder'
        stack = [root]
        names = set()
        while stack:
            cur = stack.pop()
            if cur in names:
                continue
            names.add(cur)
            stack.extend(children.get(cur, ()))
        subtrees[side] = (root, names)
    return subtrees


def relax_arm_pitch_dm(dm, subtrees, relax_deg):
    """Rotate each arm subtree rigidly backward around its DM shoulder pivot."""
    if abs(relax_deg) < 1e-6:
        return dm
    rad = np.radians(relax_deg)
    c, s = float(np.cos(rad)), float(np.sin(rad))
    # DM model space: +X forward, +Y left, +Z up. Rotating around +Y by +rad
    # moves +X (forward) toward -Z (down), pulling the forearm back beside the thigh.
    R = np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]], float)
    out = dict(dm)
    for root, names in subtrees.values():
        if root not in out:
            continue
        pivot = out[root][:3, 3].copy()
        for name in names:
            if name not in out:
                continue
            mat = out[name].copy()
            mat[:3, :3] = R @ mat[:3, :3]
            mat[:3, 3] = pivot + R @ (mat[:3, 3] - pivot)
            out[name] = mat
    return out


def sample_body_loop(vm, clip, body_cal):
    """Sample one complete looping clip from player_animations in arm-scaled body space.

    Uses Morrowind's native arm scale (`vm.scale` rather than `vm.body_scale`)
    anchored to `base_eye` so `to_mw(pt + shift) == base_eye + vm.scale * BASIS @
    (pt - source_base_eye)`. This keeps the hands at hip/pelvis height and the
    shoulders aligned with the torso instead of over-stretching the eye-to-hand
    vector by `body_scale / arm_scale` (+15.1%) and dragging shoulders downward.
    A gentle rigid shoulder relaxation (`UNARMED_IDLE_RELAX_DEG`) keeps forearms
    hanging naturally beside the thighs rather than sticking forward past the knees.
    """
    natural = vm.duration(BODY_MODEL, clip)
    frames = max(2, round(natural * FPS) + 1)
    times = np.linspace(0., natural, frames)
    roll_state = {}
    poses = []
    subtrees = arm_subtrees(vm, BODY_MODEL)
    saved_cal = vm.reference_arm_calibration
    vm.reference_arm_calibration = body_cal
    try:
        # Cancel `(body_scale - vm.scale) * reference_camera` inside `to_mw()`
        # so the arm anchor maps exactly to `base_eye + vm.scale * BASIS @ (pt - source_base_eye)`.
        shift = -vm.source_base_eye + (1. - vm.body_scale / vm.scale) * vm.reference_camera
        for t in times:
            dm_raw = relax_arm_pitch_dm(vm.dm_world(BODY_MODEL, clip, float(t)), subtrees, UNARMED_IDLE_RELAX_DEG)
            dm = {}
            for name, mat in dm_raw.items():
                shifted = mat.copy()
                shifted[:3, 3] += shift
                dm[name] = shifted
            poses.append(vm.pose_from_dm(dm, roll_state))
    finally:
        vm.reference_arm_calibration = saved_cal
    poses[-1] = {n: (R.copy(), t.copy()) for n, (R, t) in poses[0].items()}
    fade = vm.sequence_fade(BODY_MODEL, clip)
    if fade <= 0.:
        fade = 0.2
    return times, poses, natural, fade


def sample_first_loop(vm, clip, relaxed_ref=None):
    """Sample one complete looping clip from first_animations_basic onto bare arms."""
    natural = vm.duration(FIRST_MODEL, clip)
    frames = max(2, round(natural * FPS) + 1)
    times = np.linspace(0., natural, frames)
    roll_state = {}
    poses = []
    for t in times:
        dm = vm.dm_world(FIRST_MODEL, clip, float(t))
        if relaxed_ref is not None:
            dm = with_relaxed_fingers(dm, relaxed_ref)
        poses.append(vm.pose_from_dm(dm, roll_state))
    fade = vm.sequence_fade(FIRST_MODEL, clip)
    if fade <= 0.:
        fade = 0.2
    return times, poses, natural, fade


def smooth(u):
    u = float(np.clip(u, 0., 1.))
    return u * u * (3. - 2. * u)


def solve_arm_ik(base_pose, base_world, lengths, goals, deltas):
    """Apply exact two-bone arm IK onto base_pose while preserving finger poses."""
    pose = {n: (R.copy(), t.copy()) for n, (R, t) in base_pose.items()}
    for side in ('L', 'R'):
        cn = f'Bip01 {side} Clavicle'
        un = f'Bip01 {side} UpperArm'
        fn = f'Bip01 {side} Forearm'
        hn = f'Bip01 {side} Hand'
        l1, l2 = lengths[side]
        shoulder = base_world[un][:3, 3]
        target_rot, target_pos = goals[side]
        delta = target_pos - shoulder
        dist = float(norm(delta))
        bounded = float(np.clip(dist, abs(l1 - l2) + 1e-5, l1 + l2 - 1e-5))
        axis = unit(delta)
        target_pos = shoulder + axis * bounded

        pole = deltas[side] @ (base_world[fn][:3, 3] - shoulder)
        pole_perp = pole - axis * np.dot(pole, axis)
        if norm(pole_perp) < 1e-6:
            pole_perp = base_world[fn][:3, 3] - shoulder
            pole_perp = pole_perp - axis * np.dot(pole_perp, axis)
        pole_dir = unit(pole_perp)
        along = (l1 * l1 - l2 * l2 + bounded * bounded) / (2. * bounded)
        elbow = shoulder + axis * along + pole_dir * np.sqrt(max(0., l1 * l1 - along * along))

        upper = swing(base_world[fn][:3, 3] - shoulder, elbow - shoulder) @ base_world[un][:3, :3]
        fore = swing(base_world[hn][:3, 3] - base_world[fn][:3, 3], target_pos - elbow) @ base_world[fn][:3, :3]

        pose[un] = (base_world[cn][:3, :3].T @ upper, pose[un][1])
        pose[fn] = (upper.T @ fore, pose[fn][1])
        pose[hn] = (fore.T @ target_rot, pose[hn][1])
    return pose


def build_body_delta_loop(vm, base_pose, base_world, ref_dm, clip, max_gain):
    """Transfer centered eye-relative arm swing from player_animations onto base_pose via 2-bone IK."""
    natural = vm.duration(BODY_MODEL, clip)
    frames = max(2, round(natural * FPS) + 1)
    times = np.linspace(0., natural, frames)
    raw_samples = [vm.dm_world(BODY_MODEL, clip, float(t)) for t in times]

    # Segment lengths on the calibrated native arm rig.
    lengths = {}
    for side in ('L', 'R'):
        f_name = f'Bip01 {side} Forearm'
        h_name = f'Bip01 {side} Hand'
        l1 = float(norm(base_pose[f_name][1]))
        l2 = float(norm(base_pose[h_name][1]))
        lengths[side] = (l1, l2)

    # Center each side's eye-relative wrist path around its own cycle mean so
    # body-rig torso lean does not push the hands up into the first-person view.
    mean_rel = {}
    for side in ('L', 'R'):
        dm_bone = f'SK_{side}_Wrist'
        rels = np.array([raw[dm_bone][:3, 3] - raw['SK_Camera_Eyes'][:3, 3] for raw in raw_samples])
        mean_rel[side] = rels.mean(axis=0)

    def wrist_goals(raw, gain):
        eye = raw['SK_Camera_Eyes'][:3, 3]
        rot_gain = 0.45 * gain
        goals, deltas = {}, {}
        for side in ('L', 'R'):
            dm_bone = f'SK_{side}_Wrist'
            mw_hand = f'Bip01 {side} Hand'
            dp_dm = (raw[dm_bone][:3, 3] - eye) - mean_rel[side]
            dR_dm = raw[dm_bone][:3, :3] @ ref_dm[dm_bone][:3, :3].T
            dR = mix_rot(np.eye(3), BASIS @ dR_dm @ BASIS.T, rot_gain)
            pos = base_world[mw_hand][:3, 3] + gain * vm.scale * (BASIS @ dp_dm)
            rot = dR @ base_world[mw_hand][:3, :3]
            goals[side] = (rot, pos)
            deltas[side] = dR
        return goals, deltas

    def feasible(gain):
        for raw in raw_samples:
            goals, _ = wrist_goals(raw, gain)
            for side in ('L', 'R'):
                l1, l2 = lengths[side]
                shoulder = base_world[f'Bip01 {side} UpperArm'][:3, 3]
                d = float(norm(goals[side][1] - shoulder))
                if d < abs(l1 - l2) + 0.05 or d > l1 + l2 - 0.25:
                    return False
        return True

    gain = next((float(g) for g in np.linspace(max_gain, 0., 201) if feasible(float(g))), 0.)

    poses = []
    for raw in raw_samples:
        goals, deltas = wrist_goals(raw, gain)
        poses.append(solve_arm_ik(base_pose, base_world, lengths, goals, deltas))

    # Guarantee an exact periodic wrap at loop stop.
    poses[-1] = {n: (R.copy(), t.copy()) for n, (R, t) in poses[0].items()}
    return times, poses, natural, 0.2, gain


def build_unarmed_jump(vm, base_pose, base_world, ref_dm, max_gain=0.55):
    """Transfer DM unarmed jump/land wrist motion onto the relaxed open-hand idle pose."""
    air_clip = '@jump_idle'
    out_clip = '@jump_out_idle'
    air_period = vm.duration(BODY_MODEL, air_clip)
    landing = vm.duration(BODY_MODEL, out_clip)
    bridge = 0.2
    tail_dur = 0.2
    loop_start = bridge
    loop_stop = loop_start + air_period
    stop = loop_stop + landing + tail_dur
    ticks = np.unique(np.concatenate([
        np.linspace(0., loop_start, max(2, round(bridge * FPS) + 1)),
        np.linspace(loop_start, loop_stop, max(2, round(air_period * FPS) + 1)),
        np.linspace(loop_stop, loop_stop + landing, max(2, round(landing * FPS) + 1)),
        np.linspace(loop_stop + landing, stop, 7),
    ]))

    lengths = {}
    for side in ('L', 'R'):
        l1 = float(norm(base_pose[f'Bip01 {side} Forearm'][1]))
        l2 = float(norm(base_pose[f'Bip01 {side} Hand'][1]))
        lengths[side] = (l1, l2)

    ref_eye = ref_dm['SK_Camera_Eyes'][:3, 3]
    air0 = vm.dm_world(BODY_MODEL, air_clip, 0.)

    def sample_raw(t):
        if t < loop_start:
            w = smooth(t / bridge)
            out = {}
            for name in ref_dm.keys() & air0.keys():
                mat = np.eye(4)
                mat[:3, :3] = mix_rot(ref_dm[name][:3, :3], air0[name][:3, :3], w)
                mat[:3, 3] = (1. - w) * ref_dm[name][:3, 3] + w * air0[name][:3, 3]
                out[name] = mat
            return out
        if t < loop_stop:
            return vm.dm_world(BODY_MODEL, air_clip, t - loop_start)
        return vm.dm_world(BODY_MODEL, out_clip, min(t - loop_stop, landing))

    raw_samples = [sample_raw(float(t)) for t in ticks]

    def wrist_goals(raw, gain):
        eye = raw['SK_Camera_Eyes'][:3, 3]
        rot_gain = 0.45 * gain
        goals, deltas = {}, {}
        for side in ('L', 'R'):
            dm_bone = f'SK_{side}_Wrist'
            mw_hand = f'Bip01 {side} Hand'
            dp_dm = (raw[dm_bone][:3, 3] - eye) - (ref_dm[dm_bone][:3, 3] - ref_eye)
            dR_dm = raw[dm_bone][:3, :3] @ ref_dm[dm_bone][:3, :3].T
            dR = mix_rot(np.eye(3), BASIS @ dR_dm @ BASIS.T, rot_gain)
            pos = base_world[mw_hand][:3, 3] + gain * vm.scale * (BASIS @ dp_dm)
            rot = dR @ base_world[mw_hand][:3, :3]
            goals[side] = (rot, pos)
            deltas[side] = dR
        return goals, deltas

    def feasible(gain):
        for raw in raw_samples:
            goals, _ = wrist_goals(raw, gain)
            for side in ('L', 'R'):
                l1, l2 = lengths[side]
                shoulder = base_world[f'Bip01 {side} UpperArm'][:3, 3]
                d = float(norm(goals[side][1] - shoulder))
                if d < abs(l1 - l2) + 0.05 or d > l1 + l2 - 0.25:
                    return False
        return True

    gain = next((float(g) for g in np.linspace(max_gain, 0., 201) if feasible(float(g))), 0.)

    poses = []
    for t, raw in zip(ticks, raw_samples):
        goals, deltas = wrist_goals(raw, gain)
        tail = smooth((float(t) - (loop_stop + landing)) / tail_dur) if float(t) > loop_stop + landing else 0.
        if tail > 0.:
            for side in ('L', 'R'):
                mw_hand = f'Bip01 {side} Hand'
                rot = mix_rot(goals[side][0], base_world[mw_hand][:3, :3], tail)
                pos = (1. - tail) * goals[side][1] + tail * base_world[mw_hand][:3, 3]
                goals[side] = (rot, pos)
                deltas[side] = mix_rot(deltas[side], np.eye(3), tail)
        poses.append(solve_arm_ik(base_pose, base_world, lengths, goals, deltas))

    ia = int(np.argmin(np.abs(ticks - loop_start)))
    ib = int(np.argmin(np.abs(ticks - loop_stop)))
    poses[0] = {n: (R.copy(), t.copy()) for n, (R, t) in base_pose.items()}
    poses[ib] = {n: (R.copy(), t.copy()) for n, (R, t) in poses[ia].items()}
    poses[-1] = {n: (R.copy(), t.copy()) for n, (R, t) in base_pose.items()}
    marks = [
        (0., 'start'),
        (float(loop_start), 'loop start'),
        (float(loop_stop), 'loop stop'),
        (float(stop), 'stop'),
    ]
    return ticks, poses, marks, float(stop), gain


def emit_jump(vm, folder, times, poses, marks, duration, gain):
    vm.pending = [dict(
        model=BODY_MODEL,
        clip='@jump_idle',
        natural=float(duration),
        loop=False,
        fade_in=0.,
        runtime_fade_in=0.,
        loop_period=float(marks[2][0] - marks[1][0]),
        loop_lead_in=float(marks[1][0]),
        body_camera=None,
        head_camera=None,
        return_fade=0.,
    )]
    Viewmodel.write(vm, folder, 'jump', [(0., times, poses)], marks)
    (folder / 'jump.yaml').write_text(
        "blending_rules:\n"
        + "".join(
            "  - from: '*'\n"
            f"    to: 'jump:{key}'\n"
            "    easing: linear\n"
            "    duration: 0.2\n"
            "    clock: simulation\n"
            for key in ('start', 'loop stop')
        )
        + "  - from: ''\n"
        "    to: 'jump'\n"
        "    easing: linear\n"
        "    duration: 0\n"
    )
    return dict(
        model=BODY_MODEL,
        clips=['@jump_idle', '@jump_out_idle'],
        duration=float(duration),
        frames=len(times),
        marks=[[float(t), label] for t, label in marks],
        gain=float(gain),
    )


def emit_loop(vm, folder, group, model, clip, times, poses, natural, fade, gain=1.0):
    vm.pending = [dict(
        model=model,
        clip=clip,
        natural=float(natural),
        loop=True,
        fade_in=0.,
        runtime_fade_in=0.,
        loop_period=float(natural),
        loop_lead_in=0.,
        body_camera=None,
        head_camera=None,
        return_fade=0.,
    )]
    marks = [
        (0., 'start'),
        (0., 'loop start'),
        (float(natural), 'loop stop'),
        (float(natural), 'stop'),
    ]
    Viewmodel.write(vm, folder, group, [(0., times, poses)], marks)
    Viewmodel.write_gait_blend_rules(folder, group, fade)
    return dict(
        model=model,
        clip=clip,
        duration=float(natural),
        frames=len(times),
        fade_in=float(fade),
        gain=float(gain),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('vpk-root', 'work-dir', 'skeleton', 'grip-animation', 'camera-contract', 'arms'):
        parser.add_argument('--' + name, required=True, type=Path)
    args = parser.parse_args()

    vm = ObjectGrabImporter(
        args.vpk_root, args.work_dir, args.skeleton, args.grip_animation,
        camera_contract=args.camera_contract, native_eye_height=True,
    )

    folder = args.arms / 'Animations/brutal_fp'
    manifest_path = args.arms / 'weapon-families-import.json'
    manifest = json.loads(manifest_path.read_text())

    groups = {}

    body_cal = body_arm_calibration(vm)
    ref_dm = vm.dm_world(BODY_MODEL, BODY_REF_CLIP, 0.)

    idle_times, idle_poses, idle_dur, idle_fade = sample_body_loop(vm, BODY_IDLE_CLIP, body_cal)
    groups['idle'] = emit_loop(vm, folder, 'idle', BODY_MODEL, BODY_IDLE_CLIP,
                               idle_times, idle_poses, idle_dur, idle_fade)
    groups['idlesneak'] = emit_loop(vm, folder, 'idlesneak', BODY_MODEL, BODY_IDLE_CLIP,
                                    idle_times, idle_poses, idle_dur, idle_fade)

    sprint_times, sprint_poses, sprint_dur, sprint_fade = sample_first_loop(vm, '@Megasprint', relaxed_ref=ref_dm)
    groups['brutal_sprint'] = emit_loop(vm, folder, 'brutal_sprint', FIRST_MODEL, '@Megasprint',
                                        sprint_times, sprint_poses, sprint_dur, sprint_fade)

    base_pose = idle_poses[0]
    base_world = vm.fk(base_pose)

    cache = {}
    for group, clip, max_gain in LOCOMOTION_SPECS:
        key = (clip, max_gain)
        if key not in cache:
            cache[key] = build_body_delta_loop(vm, base_pose, base_world, ref_dm, clip, max_gain)
        times, poses, dur, fade, gain = cache[key]
        groups[group] = emit_loop(vm, folder, group, BODY_MODEL, clip, times, poses, dur, fade, gain=gain)

    jump_times, jump_poses, jump_marks, jump_dur, jump_gain = build_unarmed_jump(vm, base_pose, base_world, ref_dm)
    groups['jump'] = emit_jump(vm, folder, jump_times, jump_poses, jump_marks, jump_dur, jump_gain)

    outputs = {}
    for group in groups:
        for suffix in ('.kf', '.yaml'):
            path = folder / (group + suffix)
            rel = path.relative_to(args.arms).as_posix()
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            manifest['outputs'][rel] = digest
            outputs[rel] = digest

    manifest_path.write_text(json.dumps(manifest, indent=1) + '\n')
    (args.arms / 'unarmed-import.json').write_text(json.dumps({
        'converter': 'import_unarmed.py',
        'derived_from_game_files': True,
        'groups': groups,
        'outputs': outputs,
    }, indent=2) + '\n')


if __name__ == '__main__':
    main()
