"""Original overarm throw on the guard's lower body and shield arm."""
import numpy as np

from import_npc_bow import plant_feet
from import_viewmodel import frame
from retarget_kf import matrix_quat


# Seconds, torso turn, upper arm and forearm directions in actor space.
# The elbow leads the wrist. The hand passes outside the temple, then
# follows through across the chest before collecting the next projectile.
READY = (0, .45, .16, -.88, -.13, .93, .35)
LOW = (0, .40, -.20, -.90, .10, .45, -.88)
KEYS = np.array([
    (0., *LOW), (.36, *READY), (.40, *READY),
    (.58, -10, .76, .12, -.62, -.20, .58, .80),
    (.82, -24, .81, -.56, .10, -.25, -.53, .82),
    (.89, -12, .95, .18, .24, -.25, -.61, .75),
    (.95,  10, .53, .81, .26, -.30, .42, .85),
    (1.01, 24, .13, .97, .21, -.36, .96, .03),
    (1.09, 29, -.16, .94, -.30, -.56, .68, -.49),
    (1.24, 16, .13, .44, -.87, -.40, .71, -.56),
    (1.40,  0, *LOW[1:]), (1.64, *READY), (1.68, *READY),
    (2.04, *LOW),
])


def motion(t):
    # Cubic Hermite with zero velocity at the ends and the held windup.
    k = np.clip(np.searchsorted(KEYS[:, 0], t), 1, len(KEYS)-1)
    start, end = KEYS[k-1:k+1]
    duration = end[0]-start[0]
    u = (t-start[0])/duration

    def tangent(j):
        if j in (0, 1, 2, 4, 10, 11, 12, 13):
            return 0.
        return (KEYS[j+1, 1:]-KEYS[j-1, 1:]) * duration / (KEYS[j+1, 0]-KEYS[j-1, 0])

    w = u*u*(3.-2.*u)
    return (1.-w)*start[1:] + w*end[1:] + u*(1.-u)*((1.-u)*tangent(k-1)-u*tangent(k))


def write_thrower(rig, out):
    # Keep both native clavicles on the chest and preserve limb lengths.
    # Rotate the torso over the planted legs and counter-turn the head.
    upper, fore, hand = ('Bip01 R '+name for name in ('UpperArm', 'Forearm', 'Hand'))
    chest = 'Bip01 Spine1'
    reference = frame(np.array([1., 0., 0.]), rig.hinge['R'])
    palm = np.array([-1., 0., 0.])
    # At release the mount faces forward. The renderer seats each mesh
    # at its own contact point and accounts for reversed tip directions.
    mount = frame(np.array([0., 0., -1.]), np.array([1., 0., 0.]))

    def arm(pose, key, snap=0., pronation=25.):
        angle = np.deg2rad(key[0])
        c, s = np.cos(angle), np.sin(angle)
        yaw = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
        world = rig.target_world(pose)
        pose[chest] = matrix_quat(world[rig.parents[chest]][:3, :3].T @ yaw @ world[chest][:3, :3])
        pose['Bip01 Head'] = matrix_quat((yaw @ world[rig.parents['Bip01 Head']][:3, :3]).T
                                        @ world['Bip01 Head'][:3, :3])
        # Do not translate either arm socket when raising the elbow.
        for side in 'LR':
            clav = 'Bip01 '+side+' Clavicle'
            pose[clav] = matrix_quat(rig.nodes[clav].rotation)
        body = rig.target_world(pose)
        a, b = np.array(key[1:4]), np.array(key[4:])
        normal = np.cross(a, b)
        if np.linalg.norm(normal) < .07:
            raise ValueError('Throwing elbow is locked')
        humerus = frame(a, normal) @ reference.T
        elbow = frame(b, normal) @ reference.T
        wrist = frame((1.-snap)*b + snap*np.array([0., 1., 0.]), palm)
        # Turn the palm down through the release. The plane of a held
        # throwing star then matches its horizontal plane in flight.
        c, s = np.cos(np.deg2rad(pronation)), np.sin(np.deg2rad(pronation))
        wrist = wrist @ np.array([[1., 0., 0.], [0., c, s], [0., -s, c]])
        # Distribute pronation between the forearm and wrist.
        local = elbow.T @ wrist
        twist = np.arctan2(local[2, 1]-local[1, 2], local[1, 1]+local[2, 2])
        # The palm crosses the atan2 branch cut during windup and release.
        roll = .68*(twist % (2.*np.pi))
        c, s = np.cos(roll), np.sin(roll)
        elbow = elbow @ np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])
        pose[upper] = matrix_quat(body[rig.parents[upper]][:3, :3].T @ humerus)
        pose[fore] = matrix_quat(humerus.T @ elbow)
        pose[hand] = matrix_quat(elbow.T @ wrist)
        pose['Weapon Bone'] = matrix_quat(mount)

    def write_loop(group, times, poses, speed=None):
        keys = [(0., 'start'), (0., 'loop start'), (times[-1], 'loop stop'), (times[-1], 'stop')]
        rig.write(out, group, [(0., times, poses)], keys, speed, blend_duration=.12)

    def segment(clip, loop=False):
        times, poses = rig.segment(rig.clip('guard', clip), loop=loop)
        for pose in poses:
            arm(pose, READY)
        return times, poses

    times, idle = segment('@combatidle', True)
    plant_feet(rig, 'guard', idle)
    write_loop('idle1t', times, idle)
    for direction, compass, axis in [('left', 'W', (-1, 0, 0)), ('right', 'E', (1, 0, 0)),
                                     ('forward', 'N', (0, 1, 0)), ('back', 'S', (0, -1, 0))]:
        for gait, source in [('walk', 'Combatwalk'), ('run', 'Run')]:
            group = gait + direction + '1t'
            times, poses = segment('a_' + source + compass, True)
            write_loop(group, times, poses, rig.stride_velocity(group, times, poses, axis))
        if direction in ('left', 'right'):
            times, poses = segment('@Dodge_' + direction)
            rig.write(out, 'brutal_throw_dodge_' + direction, [(0., times, poses)],
                      [(0., 'start'), (times[-1], 'stop')], blend_duration=.1)

    times, poses = segment('@combatidle')
    plant_feet(rig, 'guard', poses)
    for t, pose in zip(times, poses):
        a = .38*np.sin(2*np.pi*t/times[-1])
        head = 'Bip01 Head'
        world = rig.target_world(pose)
        c, s = np.cos(a), np.sin(a)
        pose[head] = matrix_quat(world[rig.parents[head]][:3, :3].T
                                 @ np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]]) @ world[head][:3, :3])
    rig.write(out, 'brutal_throw_search', [(0., times, poses)], [(0., 'start'), (times[-1], 'stop')])

    # The release key is an actual sample. The native controller determines
    # charge and consumes one item only when this key is reached.
    times = np.unique(np.round(np.r_[np.arange(0., 2.04, 1./60.), KEYS[:, 0]], 6))
    attack = []
    for t in times:
        pose = idle[0].copy()
        arm(pose, motion(t), np.interp(t, [.95, 1.01, 1.09], [0., 1., 0.]),
            np.interp(t, [.82, 1.01, 1.09, 1.40], [25., 90., 90., 25.]))
        attack.append(pose)
    marks = [(0., 'start'), (0., 'equip start'), (.12, 'equip attach'), (.36, 'equip stop'),
             (.40, 'shoot start'), (.40, 'brutal continuous release'), (.51, 'shoot min attack'),
             (.82, 'shoot max attack'), (.82, 'shoot min hit'), (1.01, 'shoot release'),
             (1.01, 'shoot follow start'), (1.40, 'shoot follow attach'), (1.64, 'shoot follow stop'),
             (1.68, 'unequip start'), (1.94, 'unequip detach'), (2.04, 'unequip stop'), (2.04, 'stop')]
    for bone in (upper, fore, hand):
        rot = np.array([pose[bone] for pose in attack])
        dots = np.abs(np.sum(rot[1:]*rot[:-1], axis=1))
        if not np.all(dots > np.cos(np.deg2rad(35./2.))):
            raise ValueError(f'Throw joint snapped at {bone}, {times[np.argmin(dots)]:.3f}s')
    release = rig.target_world(attack[np.searchsorted(times, 1.01)])['Weapon Bone']
    if not np.allclose(release[:3, :3], np.eye(3), atol=.001):
        raise ValueError('Throwing hand is misaligned at release')
    rig.segment_records.append(dict(clip='procedural overarm throw', duration=2.04))
    rig.write(out, 'throwweapon', [(0., times, attack)], marks, blend_duration=.08)
