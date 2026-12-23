"""Close guard breakers, baked in actor space (+Y forward, +Z up)."""
import numpy as np

from npc_paired_motion import sample
from npc_paired_rig import (X, Y, Z, frame, leg, mix, mv, rotate,
                            solve_leg, tr, unit)


def shoulder_step(baker, pose, t, curve):
    """Push off the right toe, catch the weight on the left, then step back."""
    rig, idle = baker.rig, baker.neutral
    world = rig.world(pose)
    # The engine closes as much of the gap as is free during the split
    # step. Both footprints below are relative to that final position.
    step = curve((.14, 0.), (.25, .48), (.35, 1.))
    catch = curve((.83, 0.), (1.14, 1.))
    trail = curve((.20, 0.), (.31, .68), (.39, 1.))
    gather = curve((.58, 0.), (.81, 1.))
    heel = curve((.13, 0.), (.23, 18.), (.36, 32.), (.46, 24.), (.58, 23.), (.80, 0.))
    for side in 'LR':
        thigh, _, foot, _ = leg(side)
        boot = idle[foot][0]
        if side == 'L':
            # Turn the knee with the boot in flight. Once down, the foot
            # stays still while the knee advances and the hips sink.
            stride = step-catch
            pivot = 5.*stride
            sole = rotate(Z, pivot) @ boot[:3, :3]
            ankle = boot[:3, 3] + stride[:, None]*np.array([1., 18., 0.])
            ankle += (9.*np.sin(np.pi*step)+5.*np.sin(np.pi*catch))[:, None]*Z
        else:
            # Rotate around the tip of the sole so the heel can rise
            # without pushing the toe through the ground.
            stride = trail-gather
            pivot = 16.*stride
            tip = np.array([6.35, 15.3, 0.])
            sole = rotate(Z, pivot) @ boot[:3, :3] @ rotate(Z, -heel)
            toe = boot[:3, 3]+boot[:3, :3] @ tip + stride[:, None]*np.array([-6., -25., 0.])
            toe += (3.*np.sin(np.pi*trail)+6.*np.sin(np.pi*gather))[:, None]*Z
            ankle = toe-mv(sole, tip)
        axis = mv(rotate(Z, pivot), idle[thigh][:, :3, 2])
        solve_leg(rig, pose, side, world[thigh][:, :3, 3], ankle, axis, sole)


def body(baker, t, shoulder):
    rig, idle = baker.rig, baker.neutral
    pose = {key: np.repeat(value, len(t), axis=0) for key, value in baker.idle.items()}

    def curve(*points):
        return sample(t, [(at, [value]) for at, value in points])[:, 0]

    if shoulder:
        # Load the rear hip. Carry the pelvis forward past the foot plant
        # and through contact (.44), then let the leading knee straighten.
        right, forward, drop, turn, lean = sample(t, [
            (0., (0., 0., 0., 0., 0.)),
            (.15, (5., -7., 9., -15., 3.)),
            (.25, (2., -2., 7., -4., 12.)),
            (.35, (-3., 9., 11., 23., 32.)),
            (.44, (-7., 18., 17., 49., 49.)),
            (.50, (-7.5, 20., 18., 51., 50.)),
            (.61, (-7., 18., 16., 46., 45.)),
            (.82, (-4., 9., 9., 24., 22.)),
            (1.08, (1., 0., 3., -4., 4.)),
            (t[-1], (0., 0., 0., 0., 0.))]).T
        offset = np.column_stack((right, forward, -drop))
    else:
        hit = .36
        load = curve((0., 0.), (.14, 1.), (hit, 0.))
        drive = curve((0., 0.), (.13, .08), (hit-.09, .66), (hit+.035, 1.), (hit+.16, .91), (t[-1], 0.))
        turn = -22.*drive-9.*load
        lean = 15.*drive-5.*load
        offset = np.column_stack((2.*load-3.*drive, -2.*load+3.*drive, -4.*load-6.5*drive))

    # Tilt the trunk in the direction of travel independently of yaw.
    for name, yaw, pitch in [('Pelvis', .38, .52 if shoulder else 0.), ('Spine', .52, .78 if shoulder else .48),
                             ('Spine1', .76, .93 if shoulder else .83), ('Spine2', 1., 1.),
                             ('Neck', 1., .42 if shoulder else .86), ('Head', .14, .12)]:
        key = 'Bip01 '+name
        parent = rig.parents[key]
        world = rig.world(pose)
        target = rotate(X, -lean*pitch) @ rotate(Z, -turn*yaw) @ idle[key][0, :3, :3]
        if shoulder and name not in ('Pelvis', 'Head'):
            # Keep the head beside the leading pauldron.
            bank = 26. if name == 'Neck' else 11.*pitch
            target = rotate(Y, bank*lean/50.) @ target
        pose[key][:, :3, :3] = tr(world[parent][..., :3, :3]) @ target
        if name == 'Pelvis':
            pose[key][:, :3, 3] += offset @ world[parent][:3, :3]

    if shoulder:
        shoulder_step(baker, pose, t, curve)
        return pose

    # Compensate for the palm shove's travel in sampleBrutalNpcActionPos.
    advance = 16.
    root = np.interp(t, [0., .14, hit-.11, hit, hit+.10], [0., 0., advance*.46, advance, advance])
    left = curve((.06, 0.), (hit-.055, 1.))
    rear = curve((hit-.045, 0.), (hit+.32, 1.))
    world = rig.world(pose)
    for side, progress in [('L', left), ('R', rear)]:
        thigh, _, foot, _ = leg(side)
        ankle = idle[foot][:, :3, 3]+(progress*advance-root)[:, None]*Y
        ankle += (np.sin(np.pi*progress)*6.)[:, None]*Z
        pivot = (3. if side == 'L' else -5.)*drive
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
