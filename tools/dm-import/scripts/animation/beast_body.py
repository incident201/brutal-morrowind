"""Bake first-person player locomotion on Morrowind's digitigrade skeleton.

Only timings and marker names come from the DM player clips. All joints,
including both toe chains and the tail, come from xbase_animkna.
"""
import argparse
from pathlib import Path

import numpy as np

from import_npc_paired import Clip, Skeleton, pack, plant_root
from npc_paired_rig import Z, beast_legs, leg, matrix, mv, quats, rotate, rotations, solve_leg, tr

PELVIS = 'Bip01 Pelvis'


def groups():
    # Match the native foot plants to the controller clock. Keep the
    # opposite lead on backward clips: the controller already flips the
    # phase by half a cycle when switching between forward and backward.
    yield 'idlesneak', 'idlesneak', 0., 0
    for stance in ('middle', 'leftfoot', 'rightfoot', 'middle_to_leftfoot'):
        yield 'brutal_idle_' + stance, 'idle', 0., 0
    for side in ('left', 'right'):
        yield 'brutal_turn' + side, 'turn' + side, 0., 0
    for gait, front, left, right in (('walk', .06, -.12, .38), ('run', -.06, .56, .12),
                                     ('sneak', 0., -.12, .45)):
        yield gait + 'left', gait + 'left', left, 0
        yield gait + 'right', gait + 'right', right, 0
        for side, yaw in (('', 0), ('left', 45), ('right', -45)):
            yield gait + 'forward' + side, gait + 'forward', front, yaw
            yield gait + 'back' + side, gait + 'back', -front, -yaw
            if gait == 'run':
                yield 'brutal_sprint' + ('forward' + side if side else ''), 'runforward', front, yaw


def native_pose(rig, source, group, cycle, shift):
    marks = source.markers(group)
    start, end = marks['start'], marks['stop']
    if not group.startswith('turn'):
        start, end = marks.get('loop start', start), marks.get('loop stop', end)
    phase = (cycle + shift) % 1. if shift else cycle
    pose = source.read(rig.nodes, start + phase * (end - start))
    # No root accumulation or residual height on the next jump/kick.
    pose['Bip01'][:, :2, 3] = 0.
    pose = plant_root(rig, pose, len(cycle))
    pose = {name: track for name, track in pose.items()
            if name in ('Bip01', PELVIS) or ' Spine' in name or ' Tail' in name
            or name.endswith((' Thigh', ' Calf', ' Foot', ' Toe0'))}
    # The native sneak loop can last three seconds. Resampling that at
    # the player's one-second clock concentrates toe-off into two frames.
    # Filter local rotations cyclically *before* fitting the support foot.
    if group.startswith(('sneak', 'walk')):
        for channel in pose.values():
            q = quats(channel[:-1, :3, :3])
            for _ in range(8 if group.startswith('sneak') else 3):
                q = .25 * (np.roll(q, 1, axis=0) + 2. * q + np.roll(q, -1, axis=0))
            channel[:-1, :3, :3] = rotations(q)
            channel[-1] = channel[0]
    return pose


def place_feet(rig, pose, group, stance, cycle):
    native = rig.world(pose)
    # Retain the lowered crouch. Leave room for the hock to fold under
    # the hip on the swing leg, especially on a reverse diagonal.
    drop = 14. if 'sneak' in group else 0.
    pose[PELVIS][:, :3, 3] -= mv(tr(native['Bip01'][:, :3, :3]), drop * Z)
    # The source slides the thigh socket during lateral steps. The solver
    # restores its bind translation, so aim from that same socket. Using
    # the animated one instead sinks the far paw into the floor.
    spine = native['Bip01 Spine']
    for side in 'LR':
        thigh, _, foot, toe = leg(side)
        ankle = native[foot][:, :3, 3].copy()
        if group == 'idle':
            # Fix the actual support points while the stock idle breathes.
            ankle[:, :2] = ankle[0, :2]
            lead = 1 if side == 'L' else -1
            if stance == 'brutal_idle_middle_to_leftfoot':
                step = np.clip(2 * cycle - (side == 'R'), 0., 1.)
                ankle[:, 1] += lead * 12. * step**2 * (3. - 2. * step)
                ankle[:, 2] += 4. * np.sin(np.pi * step)**2
            elif stance != 'brutal_idle_middle':
                ankle[:, 1] += lead * (12. if stance.endswith('leftfoot') else -12.)
        # The toe pivot itself can be above ground while the ends of
        # the long Argonian claws pass through it. Project the underside
        # of the paw along its own axes, including toe-off and banking.
        x, _, z, height = native[toe][:, 2].T
        clearance = height + np.minimum(0., 16. * x) - 5. * np.abs(z)
        ankle[:, 2] += np.maximum(0., .2 - clearance)
        hip = spine[:, :3, 3] + mv(spine[:, :3, :3], rig.nodes[thigh].translation) - drop * Z
        solve_leg(rig, pose, side, hip, ankle, native[thigh][:, :3, 2], native[foot][:, :3, :3])


def diagonal(rig, pose, yaw):
    # Both thighs and the tail descend from Spine. Turn the whole native
    # gait about the vertical, distributing the counter-turn up the back.
    # This leaves every leg joint and the spacing of the paws intact.
    world = rig.world(pose)
    for node, degrees in ((PELVIS, yaw), ('Bip01 Spine1', -yaw / 2), ('Bip01 Spine2', -yaw / 2)):
        parent = world[rig.parents[node]][:, :3, :3]
        pose[node][:, :3, :3] = tr(parent) @ rotate(Z, degrees) @ world[node][:, :3, :3]


def bake(meshes, output):
    rig = Skeleton(meshes / 'xbase_animkna.nif')
    stock = Clip(meshes / 'xbase_animkna.kf')
    for base, source, shift, yaw in groups():
        moving = base.startswith(('walk', 'run', 'sneak', 'brutal_sprint'))
        for suffix in (('', '1h') if moving else ('',)):
            name = base + suffix
            marks = Clip(output / 'brutal_firstperson' / (name + '.kf')).markers(name)
            end = marks['stop']
            t = np.linspace(0., end, round(end * 60) + 1)
            cycle = t / end
            pose = native_pose(rig, stock, source, cycle, shift)
            place_feet(rig, pose, source, base, cycle)
            if yaw:
                diagonal(rig, pose, yaw)
            if 'loop stop' in marks:
                for channel in pose.values():
                    channel[-1] = channel[0]
            pack(rig, output / 'brutal_beast_body', name, [(0., t, pose)],
                 [(time, key) for key, time in marks.items()], blend=.14)
    # Retarget the left-leg sword-impale kick to the digitigrade skeleton so beast-race
    # players keep their planted right paw on the floor and kick cleanly with the left leg.
    impale_kick = output / 'brutal_firstperson' / 'brutal_impale_kick.kf'
    if impale_kick.is_file():
        human = Skeleton(meshes / 'xbase_anim.nif')
        clip = Clip(impale_kick)
        marks = clip.markers('brutal_impale_kick')
        end = marks['stop']
        t = np.linspace(0., end, round(end * 30) + 1)
        src_pose = {k: v for k, v in clip.read(human.nodes, t).items() if k != 'Bip01'}
        pose = beast_legs(src_pose, human, rig)
        for name in rig.nodes:
            if 'Tail' in name and name not in pose:
                node = rig.nodes[name]
                pose[name] = np.repeat(matrix(node.rotation, node.translation)[None], len(t), axis=0)
        pack(rig, output / 'brutal_beast_body', 'brutal_impale_kick', [(0., t, pose)],
             [(time, key) for key, time in marks.items()], blend=.14)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--meshes', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    bake(args.meshes, args.output / 'Animations')
