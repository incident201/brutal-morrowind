#!/usr/bin/env python3
"""Bake two-handed NPC attacks, locomotion and reactions into the local import.

Run after import_npc.py. All DM motion and Morrowind skeleton/hand data come
from that import or from the game's native KFs. Blender is not required.
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

import npc_shoves
from npc_paired_motion import READY, TEMPO, attack, carry, draw, evade, footwork, guard, recoil, sample, stroke
from npc_paired_rig import X, Z, beast_legs, dot, fit, ground_boots, matrix, mix, quats, rotate, rotations, step_pose, tr

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'third_party/io_scene_mw/lib'))
from es3 import nif  # noqa: E402
from add_footstep_keys import PHASES  # noqa: E402

FAMILIES = {
    'claymore': ('weapontwohand', '2c'),
    'axe': ('blunttwohand', '2b'),
    'hammer': ('blunttwohand', '2b'),
    'spear': ('weapontwowide', '2w'),
    'staff': ('weapontwowide', '2w'),
}
FPS = 36
CHEST = 'Bip01 Spine2'
NECK = 'Bip01 Neck'
HEAD = 'Bip01 Head'
PELVIS = 'Bip01 Pelvis'
LOWER = (' Thigh', ' Calf', ' Foot', ' Toe', ' Tail')
BLEND = .16


def interpolate(rows, times, size):
    return np.stack([np.interp(times, rows[:, 0], column) for column in rows[:, 1:size+1].T], axis=1)


class Clip:
    def __init__(self, path):
        kf = nif.NiStream()
        kf.load(path)
        root = kf.root
        labels = [(s.strip().lower(), float(t)) for t, label in root.extra_data.keys
                  for s in str(label).splitlines() if s.strip()]
        self.keys = dict(labels)
        self.steps = [(t, key) for key, t in labels if key in ('soundgen: left', 'soundgen: right')]
        names = [e.string_data for e in root.extra_datas if isinstance(e, nif.NiStringExtraData)]
        self.channels = {name: (ctrl.data.rotations.keys, ctrl.data.translations.keys)
                         for name, ctrl in zip(names, root.controllers, strict=True) if ctrl.data is not None}
        # Native gait channels can alternate between equivalent q and -q.
        for q, _ in self.channels.values():
            if len(q) > 1:
                sign = np.sum(q[1:, 1:]*q[:-1, 1:], axis=1)
                q[1:, 1:] *= np.cumprod(np.where(sign < 0., -1., 1.))[:, None]

    def markers(self, group):
        return {key[len(group)+2:]: value for key, value in self.keys.items() if key.startswith(group+': ')}

    def read(self, nodes, times):
        pose = {}
        for name, (q, p) in self.channels.items():
            if name not in nodes:
                continue
            r = rotations(interpolate(q, times, 4)) if len(q) else nodes[name].rotation
            x = interpolate(p, times, 3) if len(p) else nodes[name].translation
            pose[name] = matrix(r, x)
        return pose


class Skeleton:
    def __init__(self, path):
        skel = nif.NiStream()
        skel.load(path)
        self.nodes = {n.name: n for n in skel.objects_of_type(nif.NiNode)}
        self.parents = {c.name: n.name for n in self.nodes.values()
                        for c in n.children if isinstance(c, nif.NiNode)}

    def world(self, local):
        result = {}

        def visit(name):
            if name not in result:
                node = self.nodes[name]
                m = local.get(name)
                if m is None:
                    m = matrix(node.rotation, node.translation)
                result[name] = visit(self.parents[name]) @ m if name in self.parents else m
            return result[name]

        for name in local:
            visit(name)
        return result


def plant_root(skeleton, pose, count):
    """Keep the locomotion controller at bind height, including at a cut.

    The engine extracts XY from Bip01 and retains the other components
    after a controller stops. Native beast steps vary in Z by 16 units.
    Transfer bob and tilt to the pelvis so a strike or guard cannot inherit
    the height of whichever step happened to play last.
    """
    if PELVIS not in pose:
        return pose
    node = skeleton.nodes['Bip01']
    fixed = np.repeat(matrix(node.rotation, node.translation)[None], count, axis=0)
    if 'Bip01' not in pose:
        return {**pose, 'Bip01': fixed}
    original = pose['Bip01']
    fixed[:, :2, 3] = original[:, :2, 3]
    pelvis = np.linalg.inv(fixed) @ original @ pose[PELVIS]
    return {**pose, 'Bip01': fixed, PELVIS: pelvis}


def beast_strides(rig, clip, suffix):
    """Match native gait cycles by blending the whole chain down to each claw.

    The beast skeleton folds the hock under the body. Aligning the footstep
    sounds alone can drive a claw into the floor between two valid poses.
    Find a circular phase shift for each pair, preserving or mirroring the
    outgoing phase. Only the resulting entry markers are needed at runtime.
    """
    count = 32
    phases = np.arange(count)/count
    chain = ['Bip01', PELVIS, 'Bip01 Spine'] + [
        f'Bip01 {side} {bone}' for side in 'LR' for bone in ('Thigh', 'Calf', 'Foot', 'Toe0')]
    cycles = {}
    for mode in ('walk', 'run'):
        for direction in ('forward', 'back', 'left', 'right'):
            group = mode+direction
            keys = clip.markers(group+suffix)
            begin, end = keys['loop start'], keys['loop stop']
            pose = plant_root(rig, clip.read(rig.nodes, begin+(end-begin)*phases), count)
            cycles[group] = {k: (quats(pose[k][:, :3, :3]), pose[k][:, :3, 3]) for k in chain}

    # Compute the central part of the blend once for every pair of poses.
    # While the outgoing pose is held, the destination advances at the
    # character's movement rate. Sample slow and fast cycles per second.
    blend = np.linspace(.22, .82, 6)
    i, j, f = np.meshgrid(np.arange(count), np.arange(count), blend, indexing='ij')
    a, b = i.ravel(), j.ravel()
    weight = (.5-.5*np.cos(np.pi*f.ravel()))[:, None]
    outgoing = np.arange(count)[None, :, None, None]
    offsets = np.arange(count)[:, None, None, None]
    entries = np.concatenate((offsets+outgoing, offsets-outgoing))
    result = {}
    for dest, new in cycles.items():
        speeds = np.linspace(1.2, 3.3, 6) if dest.startswith('run') else np.linspace(.4, 1.8, 6)
        advance = np.rint(count*(1/60+BLEND*blend[:, None])*speeds).astype(int)
        incoming = (entries+advance) % count
        result[dest] = []
        for source, old in cycles.items():
            if source == dest:
                continue
            local = {}
            angle = np.zeros((count, count))
            for name, (q, x) in old.items():
                p, y = new[name]
                angle += 1.-np.abs(q @ p.T)
                v, w = q[a], p[b]
                w[dot(v, w) < 0] *= -1
                local[name] = matrix(rotations(v+(w-v)*weight), x[a]+(y[b]-x[a])*weight)
            world = rig.world(local)
            height = np.minimum(*(world[f'Bip01 {side} Toe0'][:, 2, 3] for side in 'LR')).reshape(i.shape)
            z = height[outgoing, incoming, np.arange(len(blend))[:, None]]
            # Penalize both peak and sustained penetration. Prefer nearby
            # joint angles when two phases have comparable clearance.
            depth = np.maximum(0., -z-.5)
            axes = (1, 2, 3)
            score = depth.max(axis=axes) + 6*np.sqrt(np.mean(depth**2, axis=axes))
            score += 1.8*np.mean(angle[outgoing, incoming], axis=axes)
            index = np.argmin(score)
            result[dest].append((phases[index % count], ('match ' if index < count else 'mirror ')+source))
    return result


def pack(skeleton, out, group, parts, events, blend=BLEND, attacks=False):
    """One KF per engine group. Never interpolate from a hit back to the windup."""
    out.mkdir(exist_ok=True, parents=True)
    parts = [(at, t, plant_root(skeleton, pose, len(t))) for at, t, pose in parts]
    if 'Bip01 L Toe0' not in skeleton.nodes:
        parts = [(at, t, ground_boots(skeleton, pose)) for at, t, pose in parts]
    time = np.concatenate([at+t for at, t, _ in parts])
    if not np.all(np.diff(time) > 0):
        raise ValueError(f'Overlapping {group} phases')
    keys = [(float(t), group+': '+label if not label.startswith('soundgen:') else label)
            for t, label in events]
    keys.sort(key=lambda e: e[0])
    stream = nif.NiStream()
    root = stream.root = nif.NiSequenceStreamHelper(extra_data=nif.NiTextKeyExtraData(
        keys=np.array(keys, dtype='<f,O')))
    for name in parts[0][2]:
        local = np.concatenate([pose[name] for _, _, pose in parts])
        if not np.isfinite(local).all():
            raise ValueError(f'Non-finite {group} {name}')
        position = local[:, :3, 3]
        if np.max(np.abs(position-position[0])) < .0001:
            position[:] = position[0]
            position = position[:1]
        rotation = local[:, :3, :3]
        if np.max(np.abs(rotation-rotation[0])) < .00001:
            rotation = rotation[:1]
        data = nif.NiKeyframeData(
            rotations=nif.NiRotData(keys=np.column_stack((time[:len(rotation)], quats(rotation))).astype('f')),
            translations=nif.NiPosData(keys=np.column_stack((time[:len(position)], position)).astype('f')))
        root.extra_datas.append(nif.NiStringExtraData(string_data=name))
        root.controllers.append(nif.NiKeyframeController(
            data=data, start_time=0., stop_time=float(time[-1]), flags=12))
    path = out/(group+'.kf')
    stream.save(path)

    def rule(start, stop, duration):
        return (f"  - from: '{start}'\n    to: '{stop}'\n    easing: sineInOut\n"
                f"    duration: {duration:g}\n")

    yaml = 'blending_rules:\n'+rule('*', '*', blend)
    if attacks:
        # OpenMW can briefly resume idle when disabling the preceding
        # segment. Match on the destination key, including that case.
        # All three segments are continuous and already share a pose.
        yaml += rule('*', group+':* max attack', 0.)
        yaml += rule('*', group+':* follow start', 0.)
    yaml += rule('', '*', 0.)
    path.with_suffix('.yaml').write_text(yaml)


def times(end):
    return np.linspace(0., end, max(3, round(end*FPS)+1))


class Defence:
    """Reference contacts, sampled once from the native paired guard."""

    def __init__(self, rig, path):
        self.local = Clip(path).read(rig.nodes, np.zeros(1))
        self.world = {n: m[0] for n, m in rig.world(self.local).items() if n in self.local}


class Baker:
    def __init__(self, meshes, data):
        self.rig = Skeleton(meshes/'xbase_anim.nif')
        self._clips = {}
        self.native = self.clip(meshes/'xbase_anim.kf')
        self.beast = self.clip(meshes/'xbase_animkna.kf')
        self.beast_rig = Skeleton(meshes/'xbase_animkna.nif')
        self.source = data/'Animations/brutal_npc'
        self.hurt = data/'Animations/brutal_npc_wounded'
        self.out = data/'Animations/brutal_paired'
        self.guards = {wide: Defence(self.rig, self.source/f'brutal_weapon_guard_{suffix}.kf')
                       for wide, suffix in [(False, '2c'), (True, '2w')]}
        self.idle = self.clip(self.source/'idle1h.kf').read(self.rig.nodes, np.zeros(1))
        self.wounded_idle = self.clip(self.hurt/'idle1h.kf').read(self.rig.nodes, np.zeros(1))
        self.neutral = self.rig.world(self.idle)
        self.strides = {}
        self.results = {}

    def clip(self, path):
        cached = self._clips.get(path)
        if cached is None:
            cached = Clip(path)
            self._clips[path] = cached
        return cached

    def arms(self, source, t, clock, beats, free=None, loop=False, weight=.80, base_pose=None,
             lock_grip=None):
        pose = source.read(self.rig.nodes, clock) if base_pose is None else base_pose
        action = sample(t, beats)
        guide = self.guards[self.wide]
        # Keep the original weight transfer through the pelvis. Bring the
        # ribcage round before the sword, and keep the eyes on the opponent.
        present = {**self.idle, **pose}
        world = self.rig.world(present)
        turn, lean = action[:, 6:8].T
        for name, amount in [('Bip01 Spine1', .52), (CHEST, .90), (NECK, 1.), (HEAD, .26)]:
            parent = self.rig.parents[name]
            delta = rotate(Z, (21. if name != HEAD else -4.)-turn*amount) @ rotate(X, -lean*amount)
            target = delta @ self.neutral[name][0, :3, :3]
            r = mix(world[name][:, :3, :3], target, weight)
            par = world[parent]
            pos = par[:, :3, 3] + (par[:, :3, :3] @ self.rig.nodes[name].translation)
            world[name] = matrix(r, pos)
            pose[name] = matrix(tr(par[:, :3, :3]) @ r, self.rig.nodes[name].translation)

        if free is None:
            free = np.zeros(len(t))
        solved, bend = fit(action, world[CHEST][:, :3, 3], world[NECK], world[HEAD][:, :3, 3],
                           guide.world, self.rig.nodes, free, self.wide, lock_grip)
        self.results[self.group] = max(round(bend, 2), self.results.get(self.group, 0.))
        world.update(solved)
        for name, m in solved.items():
            pose[name] = np.linalg.inv(world[self.rig.parents[name]]) @ m
            if name != 'Weapon Bone':
                # All limbs inherit the original unscaled bind length.
                pose[name][:, :3, 3] = self.rig.nodes[name].translation
        for name, m in guide.local.items():
            if ' Finger' in name:
                pose[name] = np.repeat(m, len(t), axis=0)
                if name.startswith('Bip01 L ') and np.any(free):
                    pose[name][:, :3, :3] = mix(pose[name][:, :3, :3], self.rig.nodes[name].rotation,
                                                np.clip(free*2, 0., 1.)*.85)
        if loop:
            for name, m in pose.items():
                if name != 'Bip01':
                    m[-1] = m[0]
        return pose

    def gait(self, folder, group, wound):
        self.group = group
        name = group[:-2]+'1h'
        clip = self.clip((self.hurt if wound else self.source)/(name+'.kf'))
        marks = clip.markers(name)
        end = marks['stop']
        t = times(end)
        poses = self.arms(clip, t, t, carry(self.family, group, end, wound), loop=True, weight=.59)
        events = [(v, k) for k, v in marks.items()]
        # add_footstep_keys runs later and only covers the original 1H
        # groups. Use exactly its phase for each matching human source.
        human_steps = []
        if not name.startswith('idle'):
            phases = PHASES['hurtwalk' if wound else 'walk1h' if name.startswith('walk') else 'run']
            human_steps = [(phase*end, 'soundgen: '+foot) for phase, foot in zip(phases, ('left', 'right'))]
        pack(self.rig, folder/'human', group, [(0., t, poses)], events+human_steps)
        if name.startswith('idle'):
            # Both races enter attacks left-foot forward. The native wide
            # beast idle leads with the opposite leg, unlike the steps.
            beast = beast_legs(poses, self.rig, self.beast_rig)
            self.tail(beast, t, loop=True)
            pack(self.beast_rig, folder/'beast', group, [(0., t, beast)], events)
        else:
            self.lower_loop(folder, group, t, poses, events, True)

    def tail(self, poses, t, loop=False):
        keys = self.beast.markers('idle2c')
        native = self.beast.read(self.beast_rig.nodes, np.linspace(keys['start'], keys['stop'], len(t)))
        for bone, track in native.items():
            if ' Tail' in bone:
                poses[bone] = track
                if loop:
                    track[-1] = track[0]

    def lower_loop(self, folder, group, t, poses, events, beast):
        # The thighs on these skeletons branch from Spine, not Pelvis.
        # Rebase Spine1 on the new lower body so turning hips cannot steer
        # the spear off the opponent or turn the shoulders through the neck.
        skel, clip = (self.beast_rig, self.beast) if beast else (self.rig, self.native)
        keys = clip.markers(group[:-2]+('2w' if self.wide else '2c'))
        start, stop = keys['loop start'], keys['loop stop']
        native = clip.read(skel.nodes, np.linspace(start, stop, len(t)))
        lower = poses.copy()
        for bone, track in native.items():
            if bone in (PELVIS, 'Bip01 Spine') or any(part in bone for part in LOWER):
                lower[bone] = track
                track[-1] = track[0]
        # Keep the native beast stride independent of the human boot
        # measurements, including in the shorter side steps.
        # The engine scales playback from actual XY travel and actor speed.
        lower['Bip01'] = native['Bip01'].copy()
        if group.startswith('turn'):
            lower['Bip01'][:, :2, 3] = skel.nodes['Bip01'].translation[:2]
        par = skel.world(lower)['Bip01 Spine'][:, :3, :3]
        chest = self.rig.world(poses)['Bip01 Spine1'][:, :3, :3]
        lower['Bip01 Spine1'] = matrix(tr(par) @ chest, skel.nodes['Bip01 Spine1'].translation)
        # On native left/right loops the second contact is at loop stop.
        # The engine plays a half-open interval. Wrap to its first frame.
        steps = sorted({(t[-1]*((at-start) % (stop-start))/(stop-start), label)
                        for at, label in clip.steps if start <= at <= stop})
        if beast and group.startswith(('walk', 'run')):
            if self.wide not in self.strides:
                self.strides[self.wide] = beast_strides(skel, clip, '2w' if self.wide else '2c')
            for phase, label in self.strides[self.wide][group[:-2]]:
                steps.append((phase*t[-1], label+group[-2:]))
        pack(skel, folder/('beast' if beast else 'human'), group, [(0., t, lower)], events+steps)

    def turn(self, folder, group, wounded):
        self.group = group
        source = self.clip((self.hurt if wounded else self.source)/'idle1h.kf')
        end = .80
        t = times(end)
        poses = self.arms(source, t, t, carry(self.family, group, end, wounded), loop=True, weight=.66)
        events = [(0., 'start'), (0., 'loop start'), (end, 'loop stop'), (end, 'stop')]
        for beast in (False, True):
            self.lower_loop(folder, group, t, poses, events, beast)

    def full(self, folder, group, parts, events, blend=BLEND, attacks=False):
        pack(self.rig, folder/'human', group, parts, events, blend, attacks)
        beast = []
        for offset, t, pose in parts:
            lower = beast_legs(pose, self.rig, self.beast_rig)
            self.tail(lower, t)
            beast.append((offset, t, lower))
        pack(self.beast_rig, folder/'beast', group, beast, events, blend, attacks)

    def plant(self, t, beats, idle, kind, wind, hit, end, wounded=False, reverse=False):
        motion = footwork(t, self.family, kind, wind, hit, end, wounded, reverse)
        if self.wide or kind is None:
            return step_pose(self.rig, idle, sample(t, beats)[:, 6], motion)
        # Lead the hands with the hips as the foot lands. Keep the
        # original stance at each end, including the wounded idle.
        lead = np.interp(t, [0., wind*.65, wind, hit, end], [0., 0., .08, .045, 0.])
        turn, lean = sample(t+lead, beats)[:, 6:8].T
        return step_pose(self.rig, idle, turn, motion, .45*(lean-lean[0]))

    def weapon(self, folder, group, wounded):
        self.group = group
        source = self.clip((self.hurt if wounded else self.source)/'weapononehand.kf')
        keys = source.markers('weapononehand')
        parts, events = [], [(0., 'start'), (0., 'brutal continuous release'), (0., 'brutal paired')]
        offset = 0.
        for phase in ('equip', 'unequip'):
            reverse = phase == 'unequip'
            end = .87 if reverse else .98
            t = times(end)
            clock = np.linspace(keys[phase+' start'], keys[phase+' stop'], len(t))
            free = np.clip((.78-(1.-t/end if reverse else t/end))/.38, 0., 1.)
            free = free*free*(3-2*free)
            pose = self.arms(source, t, clock, draw(self.family, end, reverse), free=free)
            parts.append((offset, t, pose))
            for u, k in [(0., 'start'), (.61 if reverse else .40, 'detach' if reverse else 'attach'), (1., 'stop')]:
                events.append((offset+end*u, phase+' '+k))
            offset += end+.05

        # Keep the canonical ranges in place. Both sides share the same
        # timing and damage type, with their own windup and follow-through.
        kinds = ('chop', 'slash', 'thrust')
        variants = [(kind, False) for kind in kinds]
        if self.family in ('claymore', 'axe', 'hammer'):
            variants.extend([('chop', True), ('slash', True)])
        for kind, reverse in variants:
            key = kind+'right' if reverse else kind
            wind, swing, recovery = TEMPO[self.family][kinds.index(kind)]
            if wounded:
                wind *= 1.32
                recovery *= 1.38
            hit = wind+swing
            end = hit+recovery
            t = times(end)
            beats = stroke(self.family, kind, wind, hit, end, reverse, wounded)
            base = self.plant(t, beats, self.wounded_idle if wounded else self.idle,
                              kind, wind, hit, end, wounded, reverse)
            poses = self.arms(source, t, t, beats, base_pose=base)
            parts.append((offset, t, poses))
            for at, label in ((0., 'start'), (wind*.42, 'min attack'), (wind, 'max attack'),
                              (wind, 'min hit'), (hit, 'hit')):
                events.append((offset+at, key+' '+label))
            for strength in ('small', 'medium', 'large'):
                events += [(offset+hit+.001, key+' '+strength+' follow start'),
                           (offset+end, key+' '+strength+' follow stop')]
            offset += end+.05
        events.append((offset-.05, 'stop'))
        self.full(folder, group, parts, events, .15, True)

    def special(self, folder, move):
        group = self.group = 'brutal_npc_'+move
        # The donor supplies the footwork. Preserve the existing action
        # clock for the engine's horizontal travel curves and Jolt landing.
        donor = {'weapon_check': 'bash', 'weapon_counter': 'block_attack',
                 'retreat_thrust': 'dodge_back_small', 'kick_swing': 'kick'}.get(move, move)
        name = 'brutal_npc_'+donor
        source = self.clip(self.source/(name+'.kf'))
        original = source.markers(name)
        if move == 'weapon_check':
            marks = dict(start=0., hit=.39, stop=1.05)
        elif move == 'weapon_counter':
            marks = dict(start=0., swing=.31, hit=.55, stop=1.36)
        elif move == 'retreat_thrust':
            marks = dict(start=0., swing=.33, hit=.52, stop=1.09)
        elif move == 'kick_swing':
            marks = dict(start=0., kick=original['hit'], swing=1.065, hit=1.34, stop=2.16)
        else:
            marks = original
        end = marks['stop']
        t = times(end)
        if move in ('weapon_check', 'weapon_counter'):
            clock = np.interp(t, [0., marks['hit'], end], [0., original['hit'], original['stop']])
        elif move == 'kick_swing':
            clock = np.minimum(t, original['stop'])
        else:
            clock = t*(original['stop']/end)
        if move.startswith('dodge_'):
            beats, kind = evade(self.family, move, end), None
        else:
            beats, kind = attack(self.family, move, marks)
        base = source.read(self.rig.nodes, clock)
        if move in ('weapon_counter', 'weapon_check', 'attack_right'):
            hit = marks['hit']
            reverse = move == 'attack_right' or (not self.wide and move == 'weapon_counter')
            base = self.plant(t, beats, self.idle, kind, hit*.55, hit, end, reverse=reverse)
        if move == 'kick_swing':
            # Plant the kicking foot before transferring weight to the axe.
            finish = self.clip(self.source/'brutal_npc_attack_right.kf')
            keys = finish.markers('brutal_npc_attack_right')
            clock = np.interp(t, [.71, marks['hit'], end], [0., keys['hit'], keys['stop']])
            follow = finish.read(self.rig.nodes, clock)
            weight = np.clip((t-.71)/.37, 0., 1.)
            weight = weight*weight*(3.-2.*weight)
            for name in (PELVIS, 'Bip01 Spine'):
                m, n = base[name], follow[name]
                m[:, :3, 3] += (n[:, :3, 3]-m[:, :3, 3])*weight[:, None]
                m[:, :3, :3] = mix(m[:, :3, :3], n[:, :3, :3], weight)
            for name, m in base.items():
                if any(part in name for part in LOWER) and name in follow:
                    m[:, :3, :3] = mix(m[:, :3, :3], follow[name][:, :3, :3], weight)
        free = None
        if move in ('kick', 'kick_swing'):
            # A brief one-handed balance during the kick. Close the free
            # hand again before loading the head for the follow-up.
            free = np.interp(t, [.07, .36, .51, .91], [0., 1., 1., 0.])
            free = free*free*(3.-2.*free)
        weight = .80
        if move == 'shoulder_bash':
            # Keep the whole lunge through the plant and impact. Fit both
            # hands to it, blending the weapon stance back in on recovery.
            weight = np.interp(t, [0., .35, .63, end], [.80, 0., 0., .80])
        poses = self.arms(source, t, clock, beats, free=free, base_pose=base, weight=weight)
        events = [(v, k) for k, v in marks.items()]+[(0., 'brutal paired')]
        if free is not None:
            events += [(.15, 'release support'), (.86, 'grip support')]
        if kind:
            events.append((0., 'brutal strike '+kind))
        self.full(folder, group, [(0., t, poses)], events, .115)

    def reaction(self, folder, group):
        self.group = group
        source = self.clip(self.source/(group+'.kf'))
        marks = source.markers(group)
        end = marks['stop']
        t = times(end)
        # The donor's first hit reaction jumps from idle into recoil in
        # one sample. Ease that impulse over the first three frames.
        clock = t if group != 'brutal_hit' else np.interp(t, [0., .09, .2, end], [0., .033, .2, end])
        poses = self.arms(source, t, clock, recoil(self.family, group, end), weight=.36)
        self.full(folder, group, [(0., t, poses)], [(v, k) for k, v in marks.items()], .09)

    def guard(self, folder):
        group = self.group = 'brutal_weapon_guard_'+('2w' if self.wide else '2c')
        brace_frame, loop_frame = 6, 17
        raised, settle = brace_frame/FPS, loop_frame/FPS
        end = settle+2.
        t = times(end)
        source = self.clip(self.source/'idle1h.kf')
        beats = guard(self.family, raised, settle, end)
        pose = self.arms(source, t, np.zeros_like(t), beats, lock_grip=brace_frame)
        # Spine carries the thighs on both Morrowind rigs. Leave it, the
        # pelvis, tail and feet entirely with the active locomotion layer.
        upper = {n: m for n, m in pose.items() if n in self.guards[self.wide].local and n != 'Bip01 Spine'}
        for m in upper.values():
            m[-1] = m[loop_frame]
        events = [(0., 'start'), (raised, 'brutal guard hold'), (settle, 'loop start'),
                  (end, 'loop stop'), (end, 'stop')]
        for rig, anatomy in ((self.rig, 'human'), (self.beast_rig, 'beast')):
            pack(rig, folder/anatomy, group, [(0., t, upper)], events, .115)

    def shoves(self):
        for name, shoulder, armed in [('shove', False, False), ('shove_armed', False, True),
                                      ('shoulder_bash', True, True)]:
            group = 'brutal_npc_'+name
            hit, end = (.44, 1.30) if shoulder else (.36, 1.05)
            t = times(end)
            pose = npc_shoves.arms(self, npc_shoves.body(self, t, shoulder), t, shoulder, armed)
            events = [(0., 'start'), (hit, 'hit'), (end, 'stop')]
            pack(self.rig, self.source, group, [(0., t, pose)], events, .105)
            lower = beast_legs(pose, self.rig, self.beast_rig)
            self.tail(lower, t)
            pack(self.beast_rig, self.source.parent/'brutal_npc_beast', group, [(0., t, lower)], events, .105)

    def actions(self, folder):
        for move in ('kick', 'shoulder_bash', 'attack_right', 'attack_forward', 'attack_long',
                     'dodgestrike_left', 'dodgestrike_right', 'dodge_back_small',
                     'dodge_back_medium', 'dodge_left', 'dodge_right', 'weapon_check', 'weapon_counter'):
            self.special(folder, move)
        if self.family != 'spear':
            self.special(folder, 'attack_jump')
        if self.family in ('claymore', 'spear', 'staff'):
            self.special(folder, 'attack_fast')
        if self.family == 'spear':
            self.special(folder, 'retreat_thrust')
        if self.family == 'axe':
            self.special(folder, 'kick_swing')
        for group in ('hit1', 'hit2', 'hit3', 'hit4', 'hit5', 'brutal_hit', 'brutal_parrybroken'):
            self.reaction(folder, group)
        for path in sorted(self.source.glob('brutal_push_*.kf')):
            self.reaction(folder, path.stem)

    def beast_recovery(self):
        # The weapon may already have left the hand when the actor falls,
        # loses a guard, is impaled/backstabbed, or picks it up. Bind these once
        # on the beast rig independently of the current weapon slot so Bip01
        # stays at bind height and digitigrade paws clear the floor.
        folder = self.source.parent/'brutal_npc_beast'
        for name in ('brutal_standup_front', 'brutal_standup_back', 'brutal_npc_disarmed',
                     'brutal_npc_pickup', 'brutal_npc_pickup_table', 'brutal_npc_grab',
                     'brutal_die_impaled', 'brutal_die_daggers_front', 'brutal_die_daggers_back',
                     'brutal_backstabbed'):
            clip = self.clip(self.source/(name+'.kf'))
            keys = clip.markers(name)
            t = times(keys['stop'])
            pose = beast_legs(clip.read(self.rig.nodes, t), self.rig, self.beast_rig,
                              rising=name.startswith('brutal_standup') or name in ('brutal_die_impaled', 'brutal_die_daggers_back'))
            self.tail(pose, t)
            pack(self.beast_rig, folder, name, [(0., t, pose)], [(v, k) for k, v in keys.items()], .2)

    def bake(self, family):
        self.family = family
        self.wide = family in ('spear', 'staff')
        self.results = {}
        group, suffix = FAMILIES[family]
        for wounded in (False, True):
            folder = self.out/family
            if wounded:
                folder = folder/'wounded'
            for mode in ('idle', 'walk', 'run'):
                if wounded and mode == 'run':
                    continue
                for direction in (('',) if mode == 'idle' else ('forward', 'back', 'left', 'right')):
                    self.gait(folder, mode+direction+suffix, wounded)
            for direction in ('left', 'right'):
                self.turn(folder, 'turn'+direction+suffix, wounded)
            self.weapon(folder, group, wounded)
        self.guard(self.out/family)
        self.actions(self.out/family)
        print(f'{family}: {len(self.results)} groups, max wrist deflection {max(self.results.values())} deg',
              flush=True)
        return self.results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--meshes', type=Path, required=True)
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--family', choices=list(FAMILIES))
    parser.add_argument('--base-only', action='store_true', help='Emit only shoves and beast recovery')
    parser.add_argument('--family-only', action='store_true', help='Skip shoves/beast recovery (already emitted)')
    parser.add_argument('--report-out', type=Path, help='Write wrist_angles JSON to this path')
    args = parser.parse_args()
    baker = Baker(args.meshes, args.data)
    if args.base_only:
        baker.shoves()
        baker.beast_recovery()
        return
    if not args.family_only:
        baker.shoves()
        baker.beast_recovery()
    results = {family: baker.bake(family) for family in ([args.family] if args.family else FAMILIES)}
    report_path = args.report_out or (args.data/'paired-npc-import.json')
    report_path.write_text(json.dumps({'wrist_angles': results}, indent=2)+'\n')


if __name__ == '__main__':
    main()
