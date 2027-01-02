"""Offline articulated arm solve for NPCs. No runtime pose searches.

The two wrist sockets are measured together on the native third-person grip.
The hand may roll about the handle and slide longitudinally. Reach corrections
move the common weapon, never a wrist or an arm bone in isolation.
"""
import numpy as np


X, Y, Z = np.eye(3)


def unit(x):
    return x / np.maximum(length(x)[..., None], 1.e-9)


def length(x):
    return np.sqrt(np.sum(x*x, axis=-1))


def dot(x, y):
    return (x*y).sum(axis=-1)


def tr(m):
    return m.swapaxes(-1, -2)


def mv(m, v):
    return (m @ v[..., None])[..., 0]


def rotate(axis, degrees):
    """Broadcast axis-angle rotations."""
    theta = np.deg2rad(degrees)
    x, y, z = np.moveaxis(axis, -1, 0)
    c, s = np.cos(theta), np.sin(theta)
    v = 1 - c
    return np.stack((c+x*x*v, x*y*v-z*s, x*z*v+y*s,
                     y*x*v+z*s, c+y*y*v, y*z*v-x*s,
                     z*x*v-y*s, z*y*v+x*s, c+z*z*v), axis=-1).reshape(*theta.shape, 3, 3)


def matrix(r, p):
    result = np.zeros((*np.broadcast_shapes(r.shape[:-2], p.shape[:-1]), 4, 4))
    result[..., :3, :3] = r
    result[..., :3, 3] = p
    result[..., 3, 3] = 1
    return result


def quats(rotations):
    """Batch version of retarget_kf.matrix_quat, KF order (w,x,y,z)."""
    x, y, z = tr(rotations).transpose(1, 2, 0)
    k = np.empty((len(rotations), 4, 4))
    k[:, 0, 0] = x[0]+y[1]+z[2]
    k[:, 1, 0], k[:, 2, 0], k[:, 3, 0] = y[2]-z[1], z[0]-x[2], x[1]-y[0]
    k[:, 1, 1], k[:, 2, 2], k[:, 3, 3] = x[0]-y[1]-z[2], y[1]-z[2]-x[0], z[2]-x[0]-y[1]
    k[:, 2, 1], k[:, 3, 1], k[:, 3, 2] = x[1]+y[0], x[2]+z[0], y[2]+z[1]
    q = np.linalg.eigh(k)[1][:, :, -1]
    # A stable hemisphere also makes interpolation across clips continuous.
    q[0] *= -1 if q[0, 0] < 0 else 1
    q[1:] *= np.cumprod(np.where(dot(q[1:], q[:-1]) < 0, -1., 1.))[:, None]
    return q


def rotations(q):
    w, x, y, z = unit(q).T
    return np.stack((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w),
                     2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w),
                     2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)), axis=-1).reshape(-1, 3, 3)


def mix(r, s, weight):
    """Short arc, with exact endpoints, for the spine, neck and finger tracks."""
    a, b = quats(r), quats(np.broadcast_to(s, r.shape))
    b[dot(a, b) < 0] *= -1
    return rotations(a + (b-a)*np.asarray(weight)[..., None])


def smooth(values, passes=2):
    for _ in range(passes):
        pad = np.pad(values, ((1, 1), (0, 0)), mode='edge')
        values = .25*(pad[2:] + 2*pad[1:-1] + pad[:-2])
    return values


def frame(direction, hinge):
    x = unit(direction)
    return np.stack((x, np.cross(hinge, x), hinge), axis=-1)


def pole(axis, sign):
    # Transport an outward, low elbow from a forward reach. Unlike a
    # projected world-down vector, this has no singularity above the head.
    low = np.array([sign*.77, 0., -1.])
    v = np.cross(Y, axis)
    swung = low + np.cross(v, low) + np.cross(v, np.cross(v, low))/np.maximum(.05, 1+axis[..., 1:2])
    return unit(swung - axis*dot(axis, swung)[..., None])


def closest(centres, shaft, point, low, high):
    along = dot(point-centres, shaft).clip(low, high)
    return length(centres + along[..., None]*shaft - point)


class Arm:
    def __init__(self, side, ref, nodes, neck, action, open_hand):
        self.sign = 1 if side == 'R' else -1
        self.names = ['Bip01 '+side+' '+part for part in ('Clavicle', 'UpperArm', 'Forearm', 'Hand')]
        c, u, f, h = self.names
        self.socket = np.linalg.inv(ref['Weapon Bone']) @ ref[h]
        self.origin = np.array([0., -1. if side == 'R' else (-21. if self.socket[1, 3] < -15 else -7.), 0.])
        self.dist = action[:, 8 if side == 'R' else 9]
        self.extend, self.tuck = action[:, 10:12].T
        self.guide_elbow = np.any(self.extend) or np.any(self.tuck)
        self.a = length(nodes[f].translation)
        self.b = length(nodes[h].translation)
        self.clavicle = nodes[u].translation.astype(float)
        self.base = neck[:, :3, 3] + mv(neck[:, :3, :3], nodes[c].translation)
        # Native clavicles are mirrored. The right and left sockets
        # share a common item transform even on a large change of reach.
        self.rest = np.linalg.inv(ref['Bip01 Neck'])[:3, :3] @ ref[c][:3, :3]
        self.clav_rot = neck[:, :3, :3] @ self.rest
        self.open = open_hand if side == 'L' else np.zeros(len(action))

    def shoulder(self, lift, protract):
        r = rotate(Z, self.sign*protract) @ rotate(Y, -self.sign*lift) @ self.clav_rot
        return r, self.base + mv(r, self.clavicle)

    def hands(self, centre, prop, roll):
        # Around the handle centre, not around the wrist. The leading hand
        # never lets go. The trailing hand peels away during draw/sheathing.
        grip = prop @ rotate(Y, roll)
        palm = grip @ self.socket[:3, :3]
        wrist = (centre + prop[..., :, 1]*self.dist[:, None]
                 + mv(grip, self.socket[:3, 3]-self.origin))
        if self.sign < 0 and np.any(self.open):
            target = self.base + [-19., 13., -20.]
            wrist += (target-wrist)*self.open[:, None]
            wrist[:, 0] -= 4*np.sin(np.pi*self.open)
            # Palm inward with the fingertips reaching up to meet the haft.
            relaxed = frame(unit(np.array([.37, .82, -.44])), unit(np.array([0., .44, .82])))
            palm = mix(palm, relaxed, self.open)
        return palm, wrist

    def init_roll(self, centre, prop):
        # Choose the side of the haft before the continuous fit. Starting a
        # local solve at the opposite side would invert a wrist at a reversal.
        guide = self.base + np.array([self.sign*17., 2., -11.])
        delta = centre + prop[:, :, 1]*self.dist[:, None] - guide
        desired = mv(tr(prop), delta)
        v = self.socket[:3, 0]
        angle = np.arctan2(v[2], v[0])-np.arctan2(desired[:, 2], desired[:, 0])
        # A forearm can become nearly parallel to a haft mid-swing. Near
        # that pole an independent per-frame atan2 can turn a closed fist
        # through a full revolution. Choose a continuous route for the
        # whole cut, weighting the radial target by its reliability.
        confidence = np.hypot(desired[:, 0], desired[:, 2]) / 22.
        samples = np.linspace(-np.pi, np.pi, 32, endpoint=False)
        error = (1-np.cos(samples-angle[:, None]))*confidence[:, None]
        travel = 8*(1-np.cos(samples[None, :]-samples[:, None]))
        cost = error[0]
        path = []
        for row in error[1:]:
            prev = cost[:, None]+travel
            path.append(np.argmin(prev, axis=0))
            cost = row+np.min(prev, axis=0)
        choice = [int(np.argmin(cost))]
        for prev in reversed(path):
            choice.append(prev[choice[-1]])
        return np.rad2deg(np.unwrap(samples[choice[::-1]]))

    def solve(self, centre, prop, setting, final=False):
        lift, protract, roll, swivel, flex = setting.T
        clav, shoulder = self.shoulder(lift, protract)
        palm, wrist = self.hands(centre, prop, roll)
        line = wrist-shoulder
        axis = unit(line)
        bend = mv(rotate(axis, swivel), pole(axis, self.sign))
        reach = length(line)
        # Optimise on a softly bent virtual arm. For the final output the
        # common rigid handle has been brought into both reach spheres.
        d = reach if final else np.sqrt(self.a**2+self.b**2+2*self.a*self.b*np.cos(np.deg2rad(flex)))
        front = (d*d + self.a**2-self.b**2)/(2*np.maximum(d, .001))
        elbow = shoulder+axis*front[:, None]+bend*np.sqrt(np.maximum(.001, self.a**2-front**2))[:, None]
        hinge = np.cross(axis, bend)
        fore = frame(wrist-elbow, hinge)
        relative = tr(fore) @ palm
        roll_error = np.rad2deg(np.arctan2(relative[:, 1, 2]-relative[:, 2, 1],
                                          -relative[:, 1, 1]-relative[:, 2, 2]))
        if final:
            upper = frame(elbow-shoulder, hinge)
            # Share pronation with the sleeve. The hand itself must keep
            # the exact native socket after the forearm has rotated.
            twist = smooth(np.unwrap(roll_error, period=360.)[:, None], 2)[:, 0]
            twist -= 360*round(float(np.median(twist))/360.)
            fore = fore @ rotate(X, np.clip(twist*.61, -82, 82))
            return (dict(zip(self.names, (matrix(clav, self.base), matrix(upper, shoulder),
                                          matrix(fore, elbow), matrix(palm, wrist)))),
                    np.rad2deg(np.arccos(np.clip(relative[:, 0, 0], -1, 1))), reach)
        local = self.sign*(elbow[:, 0]-self.base[:, 0])
        along = prop[:, :, 1]
        clearance = closest(centre, along, elbow, -42, 44)
        residual = np.column_stack((
            (reach-d)*6, np.maximum(0., 18-flex)*.15, np.maximum(0., flex-132)*.2,
            (fore[:, :, 0]-palm[:, :, 0])*2.4,
            np.minimum(0., relative[:, 0, 0]-.67)*10,
            np.minimum(0., local-5.)*.46,
            np.minimum(0., clearance-8.)*.55,
            np.maximum(0., np.abs(roll_error)-94)*.025,
            np.minimum(0., elbow[:, 1]-self.base[:, 1]+11.)*.38))
        if self.guide_elbow:
            # Let the hands fold back beside the shoulder, then open
            # both elbows through the cut without locking either arm.
            residual = np.column_stack((
                residual, self.extend*np.maximum(0., flex-26.)*.22,
                self.tuck*np.maximum(0., elbow[:, 2]-wrist[:, 2]+10.)*1.1))
        return residual


def fit(action, rib, neck, head, reference, nodes, free, wide, lock_grip=None):
    """Regularised two-arm IK. Solve the complete clip in one NumPy batch."""
    arms = [Arm(side, reference, nodes, neck, action, free) for side in 'RL']
    nominal = rib+action[:, :3]
    h, p, e = action[:, 3:6].T
    initial = rotate(Z, -h) @ rotate(X, p) @ rotate(Y, e)
    rolls = [smooth(arm.init_roll(nominal, initial)[:, None], 3)[:, 0] for arm in arms]
    offsets = np.zeros((len(action), 15))
    unit_step = np.eye(offsets.shape[1])
    spread = np.array([3., 3., 2.8, 6., 6.])
    bounds = np.array([14., 16., 28., 30., 34.])
    prior = np.array([0., 10., 0., 0., 75.])

    def evaluate(z, finish=False):
        dx = z[:, :5]*spread
        centre = nominal+dx[:, :3]
        prop = rotate(Z, -h-dx[:, 3]) @ rotate(X, p+dx[:, 4]) @ rotate(Y, e)
        rows = []
        for i, arm in enumerate(arms):
            controls = z[:, 5+5*i:10+5*i]*bounds+prior
            controls[:, 2] += rolls[i]
            rows.append(arm.solve(centre, prop, controls, finish))
        if finish:
            return centre, prop, rows
        shaft = prop[:, :, 1]
        low, high = (-55, 55) if wide else (-21, 78)
        # An offset grip lets the pommel or the butt pass beside the torso.
        rows.append(np.column_stack([np.minimum(0., closest(centre, shaft, point, low, high)-radius)*.85
                                     for point, radius in ((head, 13.), (rib, 12.), (rib-[0., 0., 17.], 12.))]))
        return np.hstack(rows)

    for step in range(8):
        error = evaluate(offsets)
        jac = np.stack([(evaluate(offsets+e*.001)-error)*1000 for e in unit_step], axis=2)
        jt = tr(jac)
        delta = np.linalg.solve(jt@jac + unit_step*1.1, (-mv(jt, error)-offsets)[..., None])[..., 0]
        offsets += delta*np.minimum(.83, 1.4/np.maximum(length(delta), .001))[:, None]
        offsets = smooth(offsets, 2 if step < 5 else 1)
        offsets[:, [7, 12]] = smooth(offsets[:, [7, 12]], 3)

        if lock_grip is not None and step >= 4:
            # From the brace onwards the live guard solver steers one rigid
            # weapon. Preserve each hand's full socket, including its roll.
            for j, i in enumerate((7, 12)):
                angle = rolls[j][lock_grip]+offsets[lock_grip, i]*bounds[2]
                offsets[lock_grip:, i] = (angle-rolls[j][lock_grip:])/bounds[2]

    # Project onto the intersection of the reach spheres, including a
    # little reserve so an interpolated elbow never reverses at extension.
    centre, prop, rows = evaluate(offsets, True)
    correction = np.zeros_like(centre)
    for step in range(8):
        for arm, (pose, _, _) in zip(arms, rows):
            line = pose[arm.names[3]][:, :3, 3]-pose[arm.names[1]][:, :3, 3]+correction
            excess = length(line)-(arm.a+arm.b-.45)
            adjust = .3*np.logaddexp(0., excess/.3) if step == 0 else np.maximum(0., excess)
            correction -= unit(line)*adjust[:, None]
    offsets[:, :3] += correction/spread[:3]
    centre, prop, rows = evaluate(offsets, True)
    solved = {'Weapon Bone': matrix(prop, centre)}
    max_bend = 0.
    for arm, (pose, bend, reach) in zip(arms, rows):
        if np.max(reach) > arm.a+arm.b+.001 or np.min(reach) <= abs(arm.a-arm.b):
            raise ValueError(f'Unreachable paired hand {arm.names[-1]}: {reach.min():.2f}..{reach.max():.2f}')
        solved.update(pose)
        max_bend = max(max_bend, float(np.max(bend)))
    return solved, max_bend


BALL = np.array([6.1, 12.5, 0.])


def leg(side):
    return tuple('Bip01 '+side+' '+part for part in ('Thigh', 'Calf', 'Foot', 'Toe0'))


def solve_leg(rig, pose, side, hip, ankle, axis, sole, rising=False):
    """Two rigid segments in the target skeleton's knee plane."""
    thigh, calf, foot, _ = leg(side)
    a, b = length(rig.nodes[calf].translation), length(rig.nodes[foot].translation)
    distance = length(ankle-hip)
    direction = unit(ankle-hip)
    bend = unit(np.cross(axis, direction))
    hinge = np.cross(direction, bend)
    d = np.clip(distance, abs(a-b)+1., a+b-.35)

    def thigh_offset(extent):
        front = (extent*extent+a*a-b*b)/(2.*extent)
        return direction*front[:, None]+bend*np.sqrt(np.maximum(0., a*a-front*front))[:, None]

    upper = thigh_offset(d)
    if rising:
        # Starting prone, the hock lies behind the human ankle. A fixed
        # footprint here would fold the knee through the floor. Let the
        # toes trail further out until the knee can clear it, preserving
        # the same bend axis and the full bone lengths during the roll.
        lo, hi = d, np.full_like(d, a+b-.001)
        low = hip[:, 2]+upper[:, 2] < 3.5
        for _ in range(12):
            mid = (lo+hi)*.5
            blocked = hip[:, 2]+thigh_offset(mid)[:, 2] < 3.5
            lo, hi = np.where(blocked, mid, lo), np.where(blocked, hi, mid)
        d = np.where(low, hi, d)
        # Releasing the floor constraint can otherwise fold a nearly
        # straight leg in one frame. Bound the bend in both directions
        # while always allowing at least the required extension.
        angle = np.arccos(np.clip((d*d-a*a-b*b)/(2.*a*b), -1., 1.))
        ramp = np.arange(len(d))*np.deg2rad(14.)
        angle = np.minimum.accumulate(angle-ramp)+ramp
        angle = np.minimum.accumulate((angle+ramp)[::-1])[::-1]-ramp
        d = np.sqrt(a*a+b*b+2.*a*b*np.cos(angle))
        upper = thigh_offset(d)
    lower = direction*d[:, None]-upper
    thigh_rot, calf_rot = frame(upper, hinge), frame(lower, hinge)
    spine = rig.world({key: pose[key] for key in ('Bip01 Pelvis', 'Bip01 Spine')})['Bip01 Spine']
    pose[thigh] = matrix(tr(spine[:, :3, :3]) @ thigh_rot, rig.nodes[thigh].translation)
    pose[calf] = matrix(tr(thigh_rot) @ calf_rot, rig.nodes[calf].translation)
    pose[foot] = matrix(tr(calf_rot) @ sole, rig.nodes[foot].translation)


def step_pose(rig, idle, turn, motion, pitch=None):
    """Plant one sole. Turn the hips from the moving foot into the blow."""
    moving, shift, travel, progress = motion
    pose = {name: np.repeat(m, len(shift), axis=0) for name, m in idle.items()}
    neutral = rig.world(idle)
    parent = rig.parents['Bip01 Pelvis']
    yaw = rotate(Z, -.52*(turn-turn[0]))
    if pitch is not None:
        yaw = rotate(X, -pitch) @ yaw
    pelvis = neutral['Bip01 Pelvis']
    pose['Bip01 Pelvis'] = np.linalg.inv(neutral[parent]) @ matrix(
        yaw @ pelvis[:, :3, :3], pelvis[:, :3, 3]+shift)
    world = rig.world(pose)
    for side in 'LR':
        thigh, _, foot, _ = leg(side)
        active = moving == side
        plant = neutral[foot]
        angle = plant[:, :3, :3]
        contact = plant[:, :3, 3]+mv(angle, BALL)
        if active:
            contact = contact+travel
        pivot = (-.19*(turn-turn[0]) if not active else (14. if side == 'R' else 6.)*progress)
        sole = rotate(Z, pivot) @ angle
        ankle = contact-mv(sole, BALL)
        hip = world[thigh][:, :3, 3]
        axis = mv(rotate(Z, .6*pivot-.17*(turn-turn[0])), neutral[thigh][:, :3, 2])
        solve_leg(rig, pose, side, hip, ankle, axis, sole)
    return pose


def ground_boots(rig, pose):
    """Fit the human ankle to the heel, sides and toe of a standard boot.

    The guard's stride was captured for feet with a different pivot. Roll
    the toe up first, then absorb the remaining correction at the knee.
    Keep the swing foot and the whole upper body on the original paths.
    """
    if 'Bip01 L Foot' not in pose:
        return pose
    world = rig.world(pose)
    result = pose.copy()
    for side in 'LR':
        thigh, calf, foot, _ = leg(side)

        def clearance(rotation):
            x, y, z = rotation[:, 2].T
            return (world[foot][:, 2, 3] + 6.35*x + np.minimum(-1.5*y, 15.3*y)
                    - 2.35*np.abs(z))

        sole = world[foot][:, :3, :3]
        pitch = np.maximum(0., np.arctan2(-sole[:, 2, 1], -sole[:, 2, 0]))
        depth = .28*np.logaddexp(0., (-.08-clearance(sole))/.28)
        correction = np.minimum(.75*pitch, .38*np.tanh(depth*.15))
        sole = sole @ rotate(Z, np.rad2deg(correction))
        lift = .28*np.logaddexp(0., (-.08-clearance(sole))/.28)
        ankle = world[foot][:, :3, 3] + lift[:, None]*Z
        solve_leg(rig, result, side, world[thigh][:, :3, 3], ankle, world[thigh][:, :3, 2], sole)
        weight = np.minimum(depth*.75, 1.)
        weight = weight*weight*(3.-2.*weight)
        for key in (thigh, calf, foot):
            result[key][:, :3, :3] = mix(pose[key][:, :3, :3], result[key][:, :3, :3], weight)
            result[key][:, :3, 3] = pose[key][:, :3, 3]
    return result


def beast_legs(pose, human, beast, rising=False):
    """Retarget steps and kicks to the long hocks of the beast skeleton.

    The human ankle is only about six units above a planted foot. Moving
    the long beast foot there puts the toes below ground. Match the ball
    of the foot and solve the knee again, preserving the original bend
    plane even in the air. Upper-body tracks remain identical.
    """
    if 'Bip01 L Foot' not in pose:
        return pose
    result = pose.copy()
    src = human.world(pose)
    for side in 'LR':
        thigh, calf, foot, toe = leg(side)
        for key in (thigh, calf, foot):
            result[key] = pose[key].copy()
            result[key][:, :3, 3] = beast.nodes[key].translation
        hip = beast.world(result)[thigh][:, :3, 3]
        angle = src[foot][:, :3, :3]
        contact = src[foot][:, :3, 3] + mv(angle, BALL)
        contact[:, 2] = np.maximum(.55, contact[:, 2])
        tilt = 36. - 8.*np.clip(contact[:, 2]/26., 0., 1.)
        sole = angle @ rotate(Z, -tilt)
        ankle = contact-mv(sole, beast.nodes[toe].translation)
        if rising:
            ankle[:, 2] = np.maximum(6., ankle[:, 2])
        solve_leg(beast, result, side, hip, ankle, src[thigh][:, :3, 2], sole, rising)
        result[toe] = matrix(rotate(Z, 90.+tilt), beast.nodes[toe].translation)
        # Keep the long digitigrade claws from stabbing below the floor when the
        # ankle pitches backward (e.g. kneeling during impale or rising from prone).
        toe_world = beast.world(result)[toe]
        tz = toe_world[:, 2, 3]
        tx, ty, tz_axis = toe_world[:, 2, 0], toe_world[:, 2, 1], toe_world[:, 2, 2]
        min_x = np.clip((1.0 + 5. * np.abs(tz_axis) - tz) / 16., -1., 1.)
        radius = np.hypot(tx, ty)
        need = (tx < min_x) & (radius > 1e-6)
        if np.any(need):
            phi = np.arctan2(ty, tx)
            cos_val = np.clip(np.minimum(min_x, radius - 1e-6) / np.maximum(radius, 1e-6), -1., 1.)
            delta = np.arccos(cos_val)
            a1 = np.arctan2(np.sin(phi + delta), np.cos(phi + delta))
            a2 = np.arctan2(np.sin(phi - delta), np.cos(phi - delta))
            angle = np.where(np.abs(a1) < np.abs(a2), a1, a2)
            angle = np.clip(np.where(need, angle, 0.), -np.deg2rad(85.), np.deg2rad(85.))
            result[toe] = matrix(result[toe][:, :3, :3] @ rotate(Z, np.rad2deg(angle)), beast.nodes[toe].translation)
    return result
