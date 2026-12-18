"""Third-person guard and orc archery. Input and output stay in the local game import."""
from typing import Callable, NamedTuple

import numpy as np

from import_bow import add_sound_keys
from import_viewmodel import frame
from import_object_grab import smoothstep
from retarget_kf import matrix_quat, quat_matrix


class DrawConstraints(NamedTuple):
    shoulders: Callable
    wrist: Callable
    elbow: Callable
    weight: Callable


def plant_feet(rig, model, poses):
    """Solve both legs on the target skeleton, with the same stance across stationary clips."""
    bind = rig.target_world({})
    pelvis = 'Bip01 Pelvis'
    up = rig.rest[rig.parents[pelvis]].T[:, 2]
    # The orc crouches into the draw. Keep the weight shift, but constrain
    # its amplitude and stance width to the shorter Morrowind legs.
    stance = [(-12., 15., 14.), (16., -12., -50.)] if model == 'guard' else [
        (-13., 17., 12.), (17., -13., -42.)]
    legs = []
    for side, (x, y, angle) in zip('LR', stance):
        thigh, calf, foot = (f'Bip01 {side} {name}' for name in ('Thigh', 'Calf', 'Foot'))
        lengths = [np.linalg.norm(rig.nodes[b].translation) for b in (calf, foot)]
        # +X points down the shin, +Y towards the toes on the native rig.
        a = np.radians(angle)
        flat = frame(np.array([0., 0., -1.]), np.array([-np.sin(a), np.cos(a), 0.]))
        legs.append((thigh, calf, foot, *lengths, np.array([x, y, bind[foot][2, 3]]), flat))

    for pose in poses:
        body = rig.target_world(pose)
        source_z = np.dot(pose['_pelvis_translation'] - rig.nodes[pelvis].translation, up)
        dz = np.clip(source_z, -9., -2.) if model == 'guard' else np.clip(.24 * source_z - 3., -8., -4.5)
        for thigh, _, _, upper, lower, goal, _ in legs:
            dx, dy, height = body[thigh][:3, 3] - goal
            dz = min(dz, np.sqrt((upper + lower - .55)**2 - dx*dx - dy*dy) - height)
        pose['_pelvis_translation'] = rig.nodes[pelvis].translation + up * dz
        for thigh, calf, foot, upper, lower, goal, flat in legs:
            reach = goal - body[thigh][:3, 3] - [0., 0., dz]
            distance = np.linalg.norm(reach)
            along = (upper**2 - lower**2 + distance**2) / (2. * distance)
            # Bend in the direction of the toes to prevent a knee flip.
            plane = frame(reach, flat[:, 1])
            knee = plane[:, 0] * along + plane[:, 1] * np.sqrt(max(0., upper**2 - along**2))
            femur = frame(knee, flat[:, 1])
            shin = frame(reach - knee, flat[:, 1])
            pose[thigh] = matrix_quat(body[rig.parents[thigh]][:3, :3].T @ femur)
            pose[calf] = matrix_quat(femur.T @ shin)
            pose[foot] = matrix_quat(shin.T @ flat)

        actual = rig.target_world({**pose, '_translations': {pelvis: pose['_pelvis_translation']}})
        for _, _, foot, _, _, goal, flat in legs:
            if not (np.allclose(actual[foot][:3, 3], goal, atol=.03)
                    and np.allclose(actual[foot][:3, :3], flat, atol=.001)):
                raise ValueError(f'{model} bow stance lost support at {foot}')


def write_style(rig, out, sample_quaternion, model, sequence, full_frame):
    out.mkdir(parents=True, exist_ok=True)

    def segment(name, loop=False):
        times, poses = rig.segment(rig.clip(model, name), loop=loop)
        if name in ('@bow_idle', '@bow_search'):
            plant_feet(rig, model, poses)
        return times, poses

    def write_loop(group, times, poses, speed=None):
        keys = [(0., 'start'), (0., 'loop start'), (times[-1], 'loop stop'), (times[-1], 'stop')]
        rig.write(out, group, [(0., times, poses)], keys, speed, blend_duration=.14)

    idle_time, idle = segment('@bow_idle', True)
    write_loop('idlebow', idle_time, idle)
    times, search = segment('@bow_search')
    rig.write(out, 'brutal_bow_search', [(0., times, search)], [(0., 'start'), (times[-1], 'stop')])

    # The guard's attack layer excludes the root and legs. The engine
    # already gives locomotion priority over those tracks. Keep the same
    # local bow posture on the upper body between shots and while dodging.
    weights = rig.sequences['anm_bow_attack' if model == 'guard' else 'anm_Bow_Attack'][1]
    def ready(poses):
        for j, pose in enumerate(poses):
            rest = idle[round(j * (len(idle) - 1) / (len(poses) - 1))]
            for bone, source in rig.mapping.items():
                if weights.get(source, 0.) > 0 and bone in rest:
                    pose[bone] = rest[bone]
    walk = 'Combatwalk' if model == 'guard' else 'combatWalk'
    for direction, compass, axis in [('left', 'W', (-1, 0, 0)), ('right', 'E', (1, 0, 0)),
                                     ('forward', 'N', (0, 1, 0)), ('back', 'S', (0, -1, 0))]:
        for gait, source in [('walk', walk), ('run', 'Run')]:
            group = gait + direction + 'bow'
            times, poses = segment('a_' + source + compass, True)
            ready(poses)
            write_loop(group, times, poses, rig.stride_velocity(group, times, poses, axis))
        if direction in ('left', 'right'):
            times, poses = segment('@Dodge_' + direction)
            ready(poses)
            rig.write(out, 'brutal_bow_dodge_' + direction, [(0., times, poses)],
                      [(0., 'start'), (times[-1], 'stop')], blend_duration=.1)

    # Grab/drop are ground interactions in Source. Only use the upright
    # ends for inventory changes, never the reach down to the floor.
    equip, raise_bow = segment('@grab_bow')
    lower = next(k for k, t in enumerate(equip) if t >= .52)
    equip, raise_bow = equip[lower:] - equip[lower], raise_bow[lower:]
    plant_feet(rig, model, raise_bow)
    drop, lower_bow = segment('@drop_bow')
    n = np.searchsorted(drop, .42)
    plant_feet(rig, model, lower_bow[:n+1])

    # Fit the handle *inside* the curled fingers. The Source Arrows_Aim
    # attachment is above the grip and is not the centre of the palm.
    grip = np.array([5.75, 2.1, .05])
    rotation = frame(np.array([.94, -.28, .18]), np.array([.15, -.18, -.97]))
    rest = grip + rotation @ np.array([0., 4.3, -1.65])
    # The mesh fitter translates the actual handle centre to this point.
    translation = grip - rotation @ np.array([.5, 3.6, -.1])
    right = rig.hand_map['R'].T
    arrow = rig.attachments['RightHand_Arrows'][1]
    nock = right @ (rig.arm_scale['R'] * arrow[:3, 3])
    if model == 'guard':
        with (out / 'arrow-mount.txt').open('w') as stream:
            for name, vec in [('nock', nock), ('rest', rest), ('hold', right @ arrow[:3, 0]),
                              ('grip', np.r_[rotation.T.flatten(), translation])]:
                print(name, *(f'{v:.7f}' for v in vec), file=stream)

    # Use the same finger pose and the same two first joints as the runtime.
    curled = {k: sample_quaternion(np.array([matrix_quat(rig.nodes[k].rotation), q]), .7)
              for k, q in rig.grip.items() if k.startswith('Bip01 R')}
    bind = rig.target_world(curled)
    fingers = (bind['Bip01 R Finger11'] + bind['Bip01 R Finger21']) / 2
    hook = (np.linalg.inv(bind['Bip01 R Hand']) @ fingers)[:3, 3]

    clip = rig.clip(model, '@bow_attack')
    offsets = {e.event: float(e.cycle * rig.duration(clip)) for e in sequence.events}
    take, draw, loose = (offsets[k] for k in (2112, 2113, 2114))
    full = full_frame / clip[2].fps
    if not 0 < take < draw < full < loose < rig.duration(clip):
        raise ValueError(f'Unexpected {model} bow event order')

    # Use the original shoulder/elbow planes, then solve both arms to
    # a shared line of aim. A separate wrist offset per arm leaves the
    # shaft pointing down and away from the face on a narrower skeleton.
    def weight(t):
        u = min((t-draw)/(full-draw), 1. + (loose-t)/.22)
        return smoothstep(np.clip(u * 1.35, 0., 1.))

    chest = 'Bip01 Spine1'
    sockets = {side: bind[f'Bip01 {side} UpperArm'][:3, 3] - bind[chest][:3, 3]
               for side in ('L', 'R')}

    def shoulders(t, pose, world):
        # Morrowind mounts the rigid chest on Spine1, but both
        # clavicles on the neck. Distribute the turn so the archer
        # looks down the shaft without dragging the shoulders along.
        torso = world[chest][:3, :3] @ bind[chest][:3, :3].T
        w = weight(t)
        parent = world[chest][:3, :3]
        for bone in ('Bip01 Spine2', 'Bip01 Neck'):
            neutral = matrix_quat(rig.nodes[bone].rotation)
            pose[bone] = sample_quaternion(np.array([pose[bone], neutral]), .75 * w)
            parent = parent @ quat_matrix(pose[bone][[1, 2, 3, 0]])
        pose['Bip01 Head'] = matrix_quat(parent.T @ world['Bip01 Head'][:3, :3])

        # Constrain the upper arm to the torso's socket. The shoulder
        # stays down at full draw. Rotate the clavicle without scaling.
        posed = rig.target_world(pose)
        blend = smoothstep(np.clip(min(t, rig.duration(clip) - t) / .20, 0., 1.))
        for side, socket_at_rest in sockets.items():
            clav = f'Bip01 {side} Clavicle'
            offset = socket_at_rest.copy()
            if side == 'L':
                offset[2] -= w * 1.4
            socket = posed[chest][:3, 3] + torso @ offset
            direction = socket - posed[clav][:3, 3]
            fitted = frame(direction, posed[clav][:3, 1])
            local = matrix_quat(parent.T @ fitted)
            pose[clav] = sample_quaternion(np.array([pose[clav], local]), blend)

    def aim(side, t, world, target, hand):
        w = weight(t)
        anchor = world['Bip01 Head'][:3, 3] + [7., 5., .6]
        if side == 'R':
            goal = anchor - hand @ hook
        else:
            up = np.array([-.12, 0., 1.])
            aligned = frame(np.array([0., 1., 0.]), up) @ rotation.T
            q = sample_quaternion(np.array([matrix_quat(hand), matrix_quat(aligned)]), w)
            hand = quat_matrix(q[[1, 2, 3, 0]])
            goal = anchor - hand @ rest
            # Give the bow arm a small, outward bend at full draw.
            # Preserve the measured limb lengths and avoid locking IK.
            shoulder = world['Bip01 L UpperArm'][:3, 3]
            reach = sum(np.linalg.norm(rig.nodes['Bip01 L '+bone].translation)
                        for bone in ('Forearm', 'Hand')) - .16
            dx, _, dz = goal - shoulder
            goal[1] = shoulder[1] + np.sqrt(max(0., reach**2 - dx**2 - dz**2))
        return target * (1.-w) + goal * w, hand

    def elbow(side, t, axis, bend):
        # Keep the pulling elbow near shoulder level. Project onto
        # the plane normal to the reach so neither arm bone stretches.
        # Pull back along the arrow instead of folding the forearm
        # over the upper arm in front of the chest.
        line = np.array([.15, -1., .07 if model == 'guard' else -.16])
        if side == 'L':
            line = np.array([-1., 0., -.4])
        pole = line - axis * np.dot(axis, line)
        amount = weight(t) * .79
        return bend * (1.-amount) + pole * (np.linalg.norm(bend) * amount)

    try:
        rig.archer_aim = DrawConstraints(shoulders, aim, elbow, weight)
        times, attack = rig.segment(clip)
        plant_feet(rig, model, attack)
    finally:
        rig.archer_aim = None
    # Reject a rig where the hand and rest did not converge. This is
    # independent of per-mesh handle fitting performed by the engine.
    # Straight arrows alone do not catch a detached shoulder. Check
    # both sleeves in chest space throughout the draw and release.
    for t, sample in zip(times, attack):
        if draw <= t <= loose:
            body = rig.target_world(sample)
            torso = body[chest][:3, :3] @ bind[chest][:3, :3].T
            for side, socket in sockets.items():
                arm = body[f'Bip01 {side} UpperArm'][:3, 3]
                error = np.linalg.norm(arm - body[chest][:3, 3] - torso @ socket)
                if not np.isfinite(error) or error > 2.:
                    raise ValueError(f'{model} {side} bow shoulder drift at {t:.3f}s: {error:.3f}')
    index = int(np.argmin(np.abs(times - full)))
    pose = rig.target_world({**attack[index], **curled})
    pinch = (pose['Bip01 R Finger11'][:3, 3] + pose['Bip01 R Finger21'][:3, 3]) / 2
    support = (pose['Bip01 L Hand'] @ np.r_[rest, 1.])[:3]
    axis = support - pinch
    if not np.all(np.isfinite(axis)) or axis[1] < 30. or np.linalg.norm(axis[[0, 2]]) > .5:
        raise ValueError(f'{model} bow alignment failed: {axis}')
    start = equip[-1] + .01
    end = start + times[-1]
    marks = [(0., 'start'), (0., 'equip start'), (.06, 'equip attach'), (equip[-1], 'equip stop'),
             (start, 'shoot start'), (start + take, 'shoot attach'), (start + draw, 'shoot min attack'),
             (start + full, 'shoot max attack'), (start + loose - .06, 'shoot min hit'),
             (start + loose, 'shoot release'), (start + loose, 'shoot follow start'), (end, 'shoot follow stop'),
             (end + .01, 'unequip start'), (end + .33, 'unequip detach'),
             (end + .01 + drop[n], 'unequip stop'), (end + .01 + drop[n], 'stop')]
    rig.write(out, 'bowandarrow', [(0., equip, raise_bow), (start, times, attack),
                                     (end + .01, drop[:n+1], lower_bow[:n+1])], marks, blend_duration=.09)
    add_sound_keys(rig, out / 'bowandarrow.kf',
                   [(start + take, 'Brutal Bow Take Arrow'), (start + draw, 'Brutal Bow Draw'),
                    (start + loose, 'BowShoot'), (start + loose, 'Brutal Bow Release')])


def write_archer(rig, out, sample_quaternion):
    write_style(rig, out, sample_quaternion, 'guard', rig.sequences['@bow_attack'][0], 42)
    from SourceIO.library.models.mdl.structs.sequence import StudioSequence
    buf, header, bones, animations = rig.models['orc']
    buf.seek(header.local_sequence_offset)
    sequences = {}
    for _ in range(header.local_sequence_count):
        seq = StudioSequence.from_buffer(buf, header.version)
        saved = buf.tell()
        buf.seek(seq._entry_offset + seq.weight_offset)
        weights = dict(zip((b.name for b in bones), buf.read_fmt(str(len(bones))+'f')))
        buf.seek(saved)
        for index in seq.anim_desc_indices:
            sequences[animations[index].name] = seq, weights

    reference, height, scale, guard = rig.reference, rig.reference_height, rig.height_scale, rig.sequences
    try:
        neutral = rig.clip('orc', '@idle_0')
        rig.reference = rig.globals(neutral, 0.)
        rig.reference_height = rig.root_height(neutral, 0.)
        rig.height_scale = scale * height / rig.reference_height
        rig.sequences = sequences
        write_style(rig, out.with_name('brutal_npc_bow_orc'), sample_quaternion, 'orc', sequences['@bow_attack'][0], 40)
    finally:
        rig.reference, rig.reference_height, rig.height_scale, rig.sequences = reference, height, scale, guard
