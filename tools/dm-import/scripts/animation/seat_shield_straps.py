#!/usr/bin/env python3
"""Seat the left fist and forearm onto the Morrowind shield straps across brutal_fp_shield
while preserving the exact 0.4.4 world-space shield framing in every animation.
"""

import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'third_party' / 'io_scene_mw' / 'lib'))
from es3 import nif


# Canonical strap targets in Shield Bone local space after 0.4.4 first-person shield alignment
# (with the leather grip bar arched out to z=-3.85 into the curled fist hollow and the forearm
# passing cleanly along z=-2.35 underneath the arched forearm strap).
HAND_STRAP_TARGET = np.array([0.25, -4.48, -3.85], float)
FOREARM_STRAP_TARGET = np.array([-15.78, -3.23, -2.35], float)


def unit(v):
    n = float(np.linalg.norm(v))
    if n < 1e-8:
        raise ValueError(f'Degenerate vector: {v}')
    return v / n


def q_to_R(q_wxyz):
    w, x, y, z = unit(np.asarray(q_wxyz, float))
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], float)


def R_to_q(r):
    k = np.array([
        [r[0, 0] - r[1, 1] - r[2, 2], r[1, 0] + r[0, 1], r[2, 0] + r[0, 2], r[2, 1] - r[1, 2]],
        [r[1, 0] + r[0, 1], r[1, 1] - r[0, 0] - r[2, 2], r[2, 1] + r[1, 2], r[0, 2] - r[2, 0]],
        [r[2, 0] + r[0, 2], r[2, 1] + r[1, 2], r[2, 2] - r[0, 0] - r[1, 1], r[1, 0] - r[0, 1]],
        [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1], np.trace(r)],
    ], float) / 3.0
    _, vecs = np.linalg.eigh(k)
    q_xyzw = vecs[:, -1]
    q = np.array([q_xyzw[3], q_xyzw[0], q_xyzw[1], q_xyzw[2]], float)
    return q if q[0] >= 0.0 else -q


def axis_angle_R(axis, angle):
    a = unit(axis)
    c, s = math.cos(angle), math.sin(angle)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]], float)
    return np.eye(3) + s * K + (1.0 - c) * (K @ K)


def swing_R(u, v):
    u, v = unit(u), unit(v)
    c = float(np.clip(u @ v, -1.0, 1.0))
    if c > 1.0 - 1e-8:
        return np.eye(3)
    if c < -1.0 + 1e-8:
        ortho = np.array([1.0, 0.0, 0.0]) if abs(u[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
        return axis_angle_R(np.cross(u, ortho), math.pi)
    return axis_angle_R(np.cross(u, v), math.acos(c))


def left_twist_angle(R, axis):
    a = unit(axis)
    R_twist = R @ swing_R(a, R.T @ a)
    c = float(np.clip(0.5 * (np.trace(R_twist) - 1.0), -1.0, 1.0))
    skew = np.array([
        R_twist[2, 1] - R_twist[1, 2],
        R_twist[0, 2] - R_twist[2, 0],
        R_twist[1, 0] - R_twist[0, 1],
    ]) * 0.5
    return math.atan2(float(skew @ a), c)


def frame_from(axis, normal):
    x = unit(axis)
    z = unit(normal - x * float(normal @ x))
    return np.column_stack((x, np.cross(z, x), z))


def solve_two_bone(root, target, pole, l1, l2):
    d = target - root
    dist = float(np.linalg.norm(d))
    lo = abs(l1 - l2) + 1e-3
    hi = l1 + l2 - 1e-3
    if dist < 1e-6:
        d = np.array([1.0, 0.0, 0.0])
        dist = lo
    dir_t = d / dist
    dist = float(np.clip(dist, lo, hi))
    cos_a = float(np.clip((l1 * l1 + dist * dist - l2 * l2) / (2.0 * l1 * dist), -1.0, 1.0))
    sin_a = math.sqrt(max(0.0, 1.0 - cos_a * cos_a))
    p = pole - root
    bend = p - dir_t * float(p @ dir_t)
    if np.linalg.norm(bend) < 1e-5:
        bend = np.cross(dir_t, np.array([0.0, 0.0, 1.0]))
        if np.linalg.norm(bend) < 1e-5:
            bend = np.cross(dir_t, np.array([1.0, 0.0, 0.0]))
    bend = unit(bend)
    elbow = root + dir_t * (l1 * cos_a) + bend * (l1 * sin_a)
    return root, elbow


def sample_rot(ctrl, t):
    keys = ctrl.data.rotations.keys
    if not len(keys):
        return None
    times = keys[:, 0]
    if t <= times[0]:
        return q_to_R(keys[0, 1:])
    if t >= times[-1]:
        return q_to_R(keys[-1, 1:])
    i = int(np.searchsorted(times, t, side='right')) - 1
    u = float((t - times[i]) / max(1e-8, times[i + 1] - times[i]))
    q0, q1 = unit(keys[i, 1:]), unit(keys[i + 1, 1:])
    if float(q0 @ q1) < 0.0:
        q1 = -q1
    dot = float(np.clip(q0 @ q1, -1.0, 1.0))
    if dot > 0.9995:
        return q_to_R(unit((1.0 - u) * q0 + u * q1))
    th = math.acos(dot)
    return q_to_R((math.sin((1.0 - u) * th) * q0 + math.sin(u * th) * q1) / math.sin(th))


def sample_pos(ctrl, t):
    keys = ctrl.data.translations.keys
    if not len(keys):
        return None
    times = keys[:, 0]
    if t <= times[0]:
        return keys[0, 1:].copy()
    if t >= times[-1]:
        return keys[-1, 1:].copy()
    i = int(np.searchsorted(times, t, side='right')) - 1
    u = float((t - times[i]) / max(1e-8, times[i + 1] - times[i]))
    return (1.0 - u) * keys[i, 1:] + u * keys[i + 1, 1:]


class LeftArmShieldSeater:
    def __init__(self, skeleton_path, idle_kf_path):
        st = nif.NiStream()
        st.load(skeleton_path)
        self.nodes = {n.name: n for n in st.objects_of_type(nif.NiNode) if n.name}
        self.parents = {
            c.name: name
            for name, n in self.nodes.items()
            for c in getattr(n, 'children', ())
            if getattr(c, 'name', None) in self.nodes
        }
        self.rest_local = {n: np.array(node.matrix, float) for n, node in self.nodes.items()}
        self.rest_world = self._fk(self.rest_local)

        # Left arm two-bone IK parameters
        upper_t = self.rest_local['Bip01 L Forearm'][:3, 3]
        fore_t = self.rest_local['Bip01 L Hand'][:3, 3]
        s, e, h = (self.rest_world[k] for k in ('Bip01 L UpperArm', 'Bip01 L Forearm', 'Bip01 L Hand'))
        normal = unit(np.cross(e[:3, 3] - s[:3, 3], h[:3, 3] - e[:3, 3]))
        self.upper_len = float(np.linalg.norm(upper_t))
        self.fore_len = float(np.linalg.norm(fore_t))
        self.upper_basis = frame_from(upper_t, s[:3, :3].T @ normal)
        self.fore_basis = frame_from(fore_t, e[:3, :3].T @ normal)
        self.fore_axis = unit(fore_t)
        self.neutral_hand = self.rest_world['Bip01 L Forearm'][:3, :3].T @ self.rest_world['Bip01 L Hand'][:3, :3]

        # Measure left fist hollow and hand axes in Bip01 L Hand local space from idle1h.kf
        idle_loc = {n: m.copy() for n, m in self.rest_local.items()}
        kf = nif.NiStream()
        kf.load(idle_kf_path)
        names = [e.string_data for e in kf.root.extra_datas if isinstance(e, nif.NiStringExtraData)]
        for name, ctrl in zip(names, list(kf.root.controllers)):
            if name in idle_loc:
                if len(ctrl.data.rotations.keys):
                    idle_loc[name][:3, :3] = q_to_R(ctrl.data.rotations.keys[0, 1:])
                if len(ctrl.data.translations.keys):
                    idle_loc[name][:3, 3] = ctrl.data.translations.keys[0, 1:]
        idle_w = self._fk(idle_loc)
        lh_inv = np.linalg.inv(idle_w['Bip01 L Hand'])

        def in_lh(name):
            return (lh_inv @ np.r_[idle_w[name][:3, 3], 1.0])[:3]

        knuckles = np.mean([in_lh(f'Bip01 L Finger{i}') for i in (1, 2, 3)], axis=0)
        tips = np.mean([in_lh(f'Bip01 L Finger{i}2') for i in (1, 2, 3)], axis=0)
        hollow_lh = 0.5 * (knuckles + tips)
        fore_dir_lh = unit(-in_lh('Bip01 L Forearm'))
        finger_row_lh = unit(in_lh('Bip01 L Finger3') - in_lh('Bip01 L Finger1'))

        # Build canonical L_Hand basis:
        # eX = elbow->wrist, eY = index->pinky (along hand strap), eZ = into shield plate
        eX = fore_dir_lh
        eY = unit(finger_row_lh - eX * float(eX @ finger_row_lh))
        eZ = np.cross(eX, eY)
        B_lh = np.column_stack((eX, eY, eZ))

        # Target arm axis in Shield Bone space: keep forearm parallel to shield backplate (z=-2.35)
        # running from forearm strap (-15.78, -3.23) toward hand strap (+0.25, -4.48).
        sX = unit(np.array([
            HAND_STRAP_TARGET[0] - FOREARM_STRAP_TARGET[0],
            HAND_STRAP_TARGET[1] - FOREARM_STRAP_TARGET[1],
            0.0,
        ]))
        sZ = np.array([0.0, 0.0, 1.0])
        sY = np.cross(sZ, sX)
        B_sh = np.column_stack((sX, sY, sZ))

        R_lh_in_sh = B_sh @ B_lh.T
        t_lh_in_sh = HAND_STRAP_TARGET - R_lh_in_sh @ hollow_lh
        self.M_lh_in_sh = np.eye(4)
        self.M_lh_in_sh[:3, :3] = R_lh_in_sh
        self.M_lh_in_sh[:3, 3] = t_lh_in_sh
        self.M_sh_in_lh = np.linalg.inv(self.M_lh_in_sh)
        self.q_sh_in_lh = R_to_q(self.M_sh_in_lh[:3, :3])
        self.t_sh_in_lh = self.M_sh_in_lh[:3, 3].copy()

    def _fk(self, local):
        world = {}
        def get(name):
            if name not in world:
                world[name] = (get(self.parents[name]) if name in self.parents else np.eye(4)) @ local[name]
            return world[name]
        for n in local:
            get(n)
        return world

    def seat_kf(self, kf_path):
        stream = nif.NiStream()
        stream.load(kf_path)
        names = [e.string_data for e in stream.root.extra_datas if isinstance(e, nif.NiStringExtraData)]
        ctrls = dict(zip(names, list(stream.root.controllers)))
        if 'Shield Bone' not in ctrls or 'Bip01 L Hand' not in ctrls:
            return False

        # Collect the canonical keyframe time grid from Bip01 L UpperArm / Forearm / Hand / Shield Bone
        arm_bones = ('Bip01 L UpperArm', 'Bip01 L Forearm', 'Bip01 L Hand', 'Shield Bone')
        time_sets = [ctrls[b].data.rotations.keys[:, 0] for b in arm_bones if b in ctrls and len(ctrls[b].data.rotations.keys)]
        if not time_sets:
            return False
        times = max(time_sets, key=len).copy()

        upper_q, fore_q, hand_q = [], [], []
        prev_q = {'upper': None, 'fore': None, 'hand': None}

        for t in times:
            loc = {n: m.copy() for n, m in self.rest_local.items()}
            for name, ctrl in ctrls.items():
                if name not in loc:
                    continue
                r = sample_rot(ctrl, t)
                if r is not None:
                    loc[name][:3, :3] = r
                p = sample_pos(ctrl, t)
                if p is not None:
                    loc[name][:3, 3] = p
            w = self._fk(loc)

            # Preserve exact 0.4.4 world-space Shield Bone transform!
            sh_w = w['Shield Bone']
            target_lh_w = sh_w @ self.M_lh_in_sh
            shoulder_w = w['Bip01 L UpperArm'][:3, 3]
            pole_w = w['Bip01 L Forearm'][:3, 3]
            clav_R = w['Bip01 L Clavicle'][:3, :3]

            s, e = solve_two_bone(shoulder_w, target_lh_w[:3, 3], pole_w, self.upper_len, self.fore_len)
            normal = unit(np.cross(e - s, target_lh_w[:3, 3] - e))
            R_upper = frame_from(e - s, normal) @ self.upper_basis.T
            R_fore = frame_from(target_lh_w[:3, 3] - e, normal) @ self.fore_basis.T
            R_hand = target_lh_w[:3, :3]

            # Share forearm pronation/supination smoothly (75%) to keep wrist relaxed
            R_delta = (R_fore @ self.neutral_hand).T @ R_hand
            R_fore = R_fore @ axis_angle_R(self.fore_axis, 0.75 * left_twist_angle(R_delta, self.fore_axis))

            q_u = R_to_q(clav_R.T @ R_upper)
            q_f = R_to_q(R_upper.T @ R_fore)
            q_h = R_to_q(R_fore.T @ R_hand)
            for key, q in (('upper', q_u), ('fore', q_f), ('hand', q_h)):
                if prev_q[key] is not None and float(prev_q[key] @ q) < 0.0:
                    q[:] = -q
                prev_q[key] = q.copy()
            upper_q.append(np.r_[t, q_u])
            fore_q.append(np.r_[t, q_f])
            hand_q.append(np.r_[t, q_h])

        for bone, rows in (('Bip01 L UpperArm', upper_q), ('Bip01 L Forearm', fore_q), ('Bip01 L Hand', hand_q)):
            ctrl = ctrls[bone]
            ctrl.data.rotations.keys = np.asarray(rows, dtype=np.float32)

        # Update Shield Bone to the exact rigid strap mount in Bip01 L Hand local space
        sh_ctrl = ctrls['Shield Bone']
        if len(sh_ctrl.data.rotations.keys):
            sh_times = sh_ctrl.data.rotations.keys[:, 0]
            sh_ctrl.data.rotations.keys = np.column_stack((sh_times, np.tile(self.q_sh_in_lh, (len(sh_times), 1)))).astype(np.float32)
        if len(sh_ctrl.data.translations.keys):
            sh_times = sh_ctrl.data.translations.keys[:, 0]
            sh_ctrl.data.translations.keys = np.column_stack((sh_times, np.tile(self.t_sh_in_lh, (len(sh_times), 1)))).astype(np.float32)

        stream.save(kf_path)
        return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--arms', type=Path, required=True)
    args = parser.parse_args()

    skeleton = args.arms / 'meshes' / 'brutal_fp' / 'xbase_anim.1st.nif'
    shield_dir = args.arms / 'Animations' / 'brutal_fp_shield'
    idle_kf = shield_dir / 'idle1h.kf'
    seater = LeftArmShieldSeater(skeleton, idle_kf)

    manifest_path = args.arms / 'weapon-families-import.json'
    manifest = json.loads(manifest_path.read_text()) if manifest_path.is_file() else None

    updated = 0
    for path in sorted(shield_dir.glob('*.kf')):
        if seater.seat_kf(path):
            updated += 1
            if manifest is not None:
                rel = path.relative_to(args.arms).as_posix()
                if rel in manifest.get('outputs', {}):
                    manifest['outputs'][rel] = hashlib.sha256(path.read_bytes()).hexdigest()

    if manifest is not None:
        manifest_path.write_text(json.dumps(manifest, indent=2, sort_keys=True) + '\n')

    print(
        f'Seated left hand/forearm onto shield straps across {updated} clips '
        f'(preserving 0.4.4 shield framing; Shield Bone t={np.round(seater.t_sh_in_lh, 3).tolist()})'
    )


if __name__ == '__main__':
    main()
