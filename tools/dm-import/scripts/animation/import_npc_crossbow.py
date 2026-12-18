"""Crossbow handling on the guard's locomotion, using the local two-hand rig."""
import numpy as np

from import_viewmodel import frame
from import_bow import add_sound_keys
from import_npc_bow import plant_feet
from retarget_kf import matrix_quat


# The weapon's own controller follows these keys via mapToOriginalGroupTime.
# Leave a distinct interval between firing and starting the follow section:
# a cancelled release must never cock the weapon or play a second sound.
MARKS = [
    (0., 'start'), (0., 'equip start'), (.12, 'equip attach'), (.46, 'equip stop'),
    (.50, 'shoot start'), (.50, 'brutal continuous release'), (.68, 'shoot min attack'),
    (1.04, 'shoot max attack'), (1.04, 'shoot min hit'), (1.15, 'shoot release'),
    (1.16, 'shoot follow start'), (1.39, 'shoot empty stop'),
    (2.38, 'shoot follow attach'), (2.78, 'shoot follow stop'),
    (2.82, 'unequip start'), (3.08, 'unequip detach'), (3.28, 'unequip stop'), (3.28, 'stop'),
]


def write_crossbow(rig, out, animation, sample_quaternion):
    stream = rig.nif.NiStream()
    stream.load(animation)
    native = {line.split(': ', 1)[1]: float(t) for t, text in stream.root.extra_data.keys
              for line in str(text).lower().splitlines() if line.startswith('crossbow: ')}
    names = [e.string_data for e in stream.root.extra_datas if isinstance(e, rig.nif.NiStringExtraData)]
    rotations = {name: ctrl.data.rotations.keys for name, ctrl in zip(names, stream.root.controllers)
                 if name in rig.nodes and len(ctrl.data.rotations.keys)}
    chest = 'Bip01 Spine1'
    lower = {'Bip01', 'Bip01 Pelvis', 'Bip01 Spine'}
    upper = {n for n in rotations if n not in lower and not n.endswith(('Thigh', 'Calf', 'Foot'))}

    def sample(t):
        pose = {}
        for name, keys in rotations.items():
            f = np.interp(t, keys[:, 0], np.arange(len(keys)))
            pose[name] = sample_quaternion(keys[:, 1:5], f)
        return pose

    limbs = []
    for side in 'LR':
        clav, arm, fore, hand = ('Bip01 '+side+' '+n for n in ('Clavicle', 'UpperArm', 'Forearm', 'Hand'))
        lengths = [np.linalg.norm(rig.nodes[n].translation) for n in (fore, hand)]
        limbs.append((clav, arm, fore, hand, *lengths))

    def fit_shoulders(pose, head_rotation):
        # The segmented chest cannot follow the original raised shoulders.
        # Pin their sockets and solve to both original wrists. If one arm
        # reaches its limit while spanning the string, shift both targets
        # together so the hands keep their grip without stretching.
        ref = rig.target_world(pose)
        for bone in ('Bip01 Spine2', 'Bip01 Neck', 'Bip01 L Clavicle', 'Bip01 R Clavicle'):
            pose[bone] = matrix_quat(rig.nodes[bone].rotation)
        body = rig.target_world(pose)
        pose['Bip01 Head'] = matrix_quat(body['Bip01 Neck'][:3, :3].T @ head_rotation)
        shift = np.zeros(3)
        for _ in range(4):
            for _, arm, fore, hand, a, b in limbs:
                delta = ref[hand][:3, 3] + shift - body[arm][:3, 3]
                reach = np.linalg.norm(delta)
                if reach > a+b-.18:
                    shift -= delta*((reach-a-b+.18)/reach)
        for clav, arm, fore, hand, a, b in limbs:
            start = body[arm][:3, 3]
            target = ref[hand][:3, 3] + shift
            axis = target-start
            d = np.linalg.norm(axis)
            if d > a+b or d < abs(a-b):
                raise ValueError(f'Unreachable crossbow grip for {hand}')
            axis /= d
            along = (a*a-b*b+d*d)/(2.*d)
            old_arm = ref[fore][:3, 3]-ref[arm][:3, 3]
            old_fore = ref[hand][:3, 3]-ref[fore][:3, 3]
            normal = np.cross(old_arm, old_fore)
            pole = np.cross(axis, normal)
            if np.linalg.norm(pole) < 1.e-6:
                raise ValueError(f'Undefined crossbow elbow plane for {fore}')
            elbow = start + along*axis + pole/np.linalg.norm(pole)*np.sqrt(max(0., a*a-along*along))
            # Carry the original forearm twist through the two-bone solve.
            upper = frame(elbow-start, normal) @ frame(old_arm, normal).T @ ref[arm][:3, :3]
            lower = frame(target-elbow, normal) @ frame(old_fore, normal).T @ ref[fore][:3, :3]
            pose[arm] = matrix_quat(body[clav][:3, :3].T @ upper)
            pose[fore] = matrix_quat(upper.T @ lower)
            pose[hand] = matrix_quat(lower.T @ ref[hand][:3, :3])

    def mount(pose, source, pitch, moving=False):
        # Both sockets belong to the neck on this skeleton. Move the entire
        # shoulder girdle together and retain the authored wrist, stock and
        # finger transforms. The thighs branch below Spine1.
        parent = rig.parents[chest]
        base = rig.target_world(pose)
        ref = rig.target_world(source)
        axis = base[parent][:3, :3]
        c, s = np.cos(pitch), np.sin(pitch)
        tilt = np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])
        body = ref[chest][:3, :3]
        if moving:
            body = base[chest][:3, :3] @ neutral.T @ body
        pose.update((n, source[n]) for n in upper)
        pose[chest] = matrix_quat(axis.T @ tilt @ body)
        fit_shoulders(pose, ref['Bip01 Head'][:3, :3])

    ready = sample(native['shoot start'])
    low = np.deg2rad(-15.)
    times, idle = rig.segment(rig.clip('guard', '@combatidle'), loop=True)
    plant_feet(rig, 'guard', idle)
    neutral = rig.target_world(idle[0])[chest][:3, :3]
    base = idle[0].copy()

    def write(group, times, poses, direction=None, hit=None, search=False):
        for t, pose in zip(times, poses):
            mount(pose, ready, low, moving=True)
            if search:
                a = .45*np.sin(2.*np.pi*t/times[-1])
                c, s = np.cos(a), np.sin(a)
                yaw = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
                body = rig.target_world(pose)
                head = 'Bip01 Head'
                pose[head] = matrix_quat(body[rig.parents[head]][:3, :3].T @ yaw @ body[head][:3, :3])
        keys = [(0., 'start'), (times[-1], 'stop')]
        if direction or group == 'idlecrossbow':
            keys[1:1] = [(0., 'loop start'), (times[-1], 'loop stop')]
        if hit is not None:
            keys.insert(1, (hit, 'hit'))
        velocity = rig.stride_velocity(group, times, poses, direction) if direction else None
        rig.write(out, group, [(0., times, poses)], keys, velocity, blend_duration=.12)

    write('idlecrossbow', times, idle)
    for direction, compass, axis in [('left', 'W', (-1, 0, 0)), ('right', 'E', (1, 0, 0)),
                                     ('forward', 'N', (0, 1, 0)), ('back', 'S', (0, -1, 0))]:
        for gait, source in [('walk', 'Combatwalk'), ('run', 'Run')]:
            write(gait + direction + 'crossbow',
                  *rig.segment(rig.clip('guard', 'a_' + source + compass), loop=True), direction=axis)
        if direction in ('left', 'right'):
            write('brutal_crossbow_dodge_' + direction, *rig.segment(rig.clip('guard', '@Dodge_' + direction)))
    times, poses = rig.segment(rig.clip('guard', '@combatidle'), loop=True)
    plant_feet(rig, 'guard', poses)
    write('brutal_crossbow_search', times, poses, search=True)
    times, poses = rig.segment(rig.clip('guard', '@bow_kick'))
    impact, = (float(e.cycle)*times[-1] for e in rig.sequences['@bow_kick'][0].events if e.event == 2102)
    write('brutal_npc_crossbow_kick', times, poses, hit=impact)

    # Lengthen the lift and let the sight settle before the trigger breaks.
    # Sample continuously through the original recoil (release to follow
    # start), then lower the stock, span the string and seat the next bolt.
    phases = [(t, native[key]) for t, key in MARKS if key in native and key not in
              ('shoot min attack', 'shoot min hit', 'shoot follow start')]
    phases.append((1.41, native['shoot follow start']))
    timeline, frames = zip(*sorted(phases))
    times = np.unique(np.round(np.r_[np.arange(0., 3.28, 1./60.), [t for t, _ in MARKS]], 6))
    attack = []
    for t in times:
        pose = base.copy()
        source = sample(np.interp(t, timeline, frames))
        pitch = np.interp(t, [0., .12, .46, .50, .90, 1.15, 1.41, 2.38, 2.78, 3.08, 3.28],
                          [0., 0., low, low, .008, .008, 0., 0., low, 0., 0.])
        mount(pose, source, pitch)
        attack.append(pose)
    # Check the bolt rail at the actual release sample. Native crossbows
    # carry the bolt along a tilted local axis in the weapon bone.
    release = next(t for t, label in MARKS if label == 'shoot release')
    mount_at_release = rig.target_world(attack[np.searchsorted(times, release)])
    rail = mount_at_release['Weapon Bone'][:3, :3] @ np.array([.34, .94, -.01])
    if rail[1] < .999 or np.linalg.norm(rail[[0, 2]]) > .015:
        raise ValueError('Crossbow is off axis at release')
    rig.segment_records.append(dict(clip='crossbow with native two-hand grip', duration=float(times[-1])))
    rig.write(out, 'crossbow', [(0., times, attack)], MARKS, blend_duration=.08)
    add_sound_keys(rig, out/'crossbow.kf', [(1.161, 'CrossbowShoot'), (1.41, 'CrossbowPull')])
