"""Close guard breakers, baked in actor space (+Y forward, +Z up)."""
import numpy as np

from npc_paired_motion import sample
from npc_paired_rig import (X, Y, Z, frame, leg, mix, mv, rotate,
                            solve_leg, tr, unit)


def body(baker, t, shoulder):
    rig, idle = baker.rig, baker.neutral
    pose = {key: np.repeat(value, len(t), axis=0) for key, value in baker.idle.items()}
    # Unweight the front foot, drive through the plant, then bring the
    # trailing foot under the hips. Match sampleBrutalNpcActionPos in the
    # engine so that the planted boot stays in world space during the step.
    hit, advance = (.44, 28.) if shoulder else (.36, 16.)

    def curve(*points):
        return sample(t, [(at, [value]) for at, value in points])[:, 0]

    root = np.interp(t, [0., .14, hit-.11, hit, hit+.10], [0., 0., advance*.46, advance, advance])
    load = curve((0., 0.), (.14, 1.), (hit, 0.))
    if shoulder:
        # Load the rear leg, then drive the hips through the planted knee.
        # Carry the shoulder past contact before rising out of the lunge.
        drive = curve((0., 0.), (.14, .04), (hit-.10, .63), (hit+.02, 1.),
                      (hit+.13, .94), (.87, .32), (t[-1], 0.))
    else:
        drive = curve((0., 0.), (.13, .08), (hit-.09, .66), (hit+.035, 1.), (hit+.16, .91), (t[-1], 0.))
    left = curve((.06, 0.), (hit-.055, 1.))
    rear = curve((hit-(.10 if shoulder else .045), 0.), (hit+.32, 1.))
    height = 4.*load+(10. if shoulder else 6.5)*drive
    # Tilt the trunk in the direction of travel independently of yaw.
    # Head counter-turn keeps the opponent in view over the lead shoulder.
    turn = (45. if shoulder else -22.)*drive-9.*load
    lean = (36. if shoulder else 15.)*drive-5.*load
    shift = -1. if shoulder else -3.
    forward = 7. if shoulder else 3.
    offset = np.column_stack((2.*load+shift*drive, -2.*load+forward*drive, -height))
    for name, yaw, pitch in [('Pelvis', .38, .36 if shoulder else 0.), ('Spine', .52, .62 if shoulder else .48),
                             ('Spine1', .76, .83), ('Spine2', 1., 1.),
                             ('Neck', 1., .48 if shoulder else .86), ('Head', .14, .12)]:
        key = 'Bip01 '+name
        parent = rig.parents[key]
        world = rig.world(pose)
        target = rotate(X, -lean*pitch) @ rotate(Z, -turn*yaw) @ idle[key][0, :3, :3]
        if shoulder and name not in ('Pelvis', 'Head'):
            # Tilt away from the contact side. The head stays beside and
            # behind the pauldron, including at point-blank range.
            bank = 26. if name == 'Neck' else 11.*pitch
            target = rotate(Y, bank*drive) @ target
        pose[key][:, :3, :3] = tr(world[parent][..., :3, :3]) @ target
        if name == 'Pelvis':
            pose[key][:, :3, 3] += offset @ world[parent][:3, :3]

    world = rig.world(pose)
    for side, progress in [('L', left), ('R', rear)]:
        thigh, _, foot, _ = leg(side)
        ankle = idle[foot][:, :3, 3]+(progress*advance-root)[:, None]*Y
        ankle += (np.sin(np.pi*progress)*6.)[:, None]*Z
        if shoulder and side == 'L':
            # A longer stance without increasing gameplay range. Lift the
            # lead foot back to guard only once the rear boot has landed.
            recover = curve((hit+.34, 0.), (t[-1]-.12, 1.))
            ankle += (8.*(left-recover))[:, None]*Y + (4.*np.sin(np.pi*recover))[:, None]*Z
        pivot = (-9.*drive if shoulder else 3.*drive) if side == 'L' else -5.*drive
        sole = rotate(Z, pivot) @ idle[foot][:, :3, :3]
        axis = mv(rotate(Z, pivot), idle[thigh][:, :3, 2])
        solve_leg(rig, pose, side, world[thigh][:, :3, 3], ankle, axis, sole)
    return pose


def arms(baker, pose, t, shoulder, armed):
    """The striking hand has an open and an item-carrying version."""
    hit = .44 if shoulder else .36
    ready, drive = sample(t, [
        (0., (0., 0.)), (.19, (1., 0.)),
        (hit-.07, (1., .48)), (hit+.025, (1., 1.)),
        (hit+.13, (1., .94)), (hit+.34, (.78, .36)),
        (t[-1], (0., 0.))]).T
    rig = baker.rig
    world = rig.world(pose)
    neck = world['Bip01 Neck']
    for side, sign in [('L', -1), ('R', 1)]:
        clav, upper, fore, hand = ['Bip01 '+side+' '+part for part in ('Clavicle', 'UpperArm', 'Forearm', 'Hand')]
        grip = side == 'R' and armed
        # The collarbones follow the turning chest. Round both shoulders
        # into the hand shove, or raise only the tucked leading shoulder.
        lift = (30 if sign < 0 else -5) if shoulder else 18
        protract = (-12 if shoulder and sign > 0 else 13)
        collar = (rotate(X, (45. if shoulder and sign < 0 else 0.)*drive)
                  @ rotate(Z, sign*protract*drive) @ rotate(Y, -sign*lift*drive)
                  @ world[clav][:, :3, :3])
        pose[clav][:, :3, :3] = tr(neck[:, :3, :3]) @ collar
        if shoulder and side == 'L':
            # Keep the elbow below the deltoid and the fist across the ribs.
            upper_dir, lower_dir = [-.52, .19, -.84], [.72, .58, .38]
            strike, follow = [-.24, -.06, -.97], [.72, -.42, .55]
        elif shoulder:
            upper_dir, lower_dir = [.53, -.27, -.80], [.24, .93, -.28]
            strike, follow = [.24, -.83, -.49], [.48, -.36, -.80]
        else:
            upper_dir, lower_dir = [sign*.43, -.20, -.88], [-sign*.34, .72, .69]
            # Bring both wrists just below Spine2 of an upright opponent.
            # The heels of the palms land on the chest, below eye level.
            strike, follow = [sign*.12, .91, -.40], [-sign*.16, .98, .10]
        a = unit(upper_dir+drive[:, None]*np.subtract(strike, upper_dir))
        b = unit(lower_dir+drive[:, None]*np.subtract(follow, lower_dir))
        hinge = unit(np.cross(b, a))
        humerus = frame(a, hinge)
        elbow = frame(b, hinge)
        if shoulder or grip:
            # +Z of the right wrist is the weapon's long axis. Keep the
            # point outside the player's silhouette, clear of the lead arm.
            aim = np.array([.78, 0., .62]) if not shoulder else np.array([.70, .12, .70])
            if sign < 0:
                aim = -Z
            wrist = frame(b, unit(aim-b*(b @ aim)[:, None]))
        else:
            # +X along the fingers, +Y out of the palm. Extend the wrist
            # as the elbows unfold. Mirror the thumb toward the centre.
            wrist = rotate(Y, sign*(12.-6.*drive)) @ rotate(X, -16.+11.*drive) @ frame(Z, -X)
        local = tr(elbow) @ wrist
        roll = np.rad2deg(np.unwrap(np.arctan2(local[:, 1, 2]-local[:, 2, 1],
                                               -local[:, 1, 1]-local[:, 2, 2])))
        roll -= 360.*round(float(np.median(roll))/360.)
        elbow = elbow @ rotate(X, np.clip(.62*roll, -85., 85.))
        for key, r in [(upper, tr(collar) @ humerus), (fore, tr(humerus) @ elbow), (hand, tr(elbow) @ wrist)]:
            pose[key][:, :3, :3] = mix(pose[key][:, :3, :3], r, ready)
        if not shoulder and not grip:
            for key, m in pose.items():
                if not key.startswith('Bip01 '+side+' Finger'):
                    continue
                finger = key.split('Finger')[1]
                # The native relaxed pose still has curled finger tips.
                r = rig.nodes[key].rotation if finger.startswith('0') else rotate(
                    Y, sign*{'1': -7., '2': 7.}.get(finger, 0.))
                m[:, :3, :3] = mix(m[:, :3, :3], r, ready)
    return pose
