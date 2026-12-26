#!/usr/bin/env python3
"""Build a sliding spear grip and a middle-to-high first-person thrust chain.

The staff supplies the native arm rig, contact frame and lateral cuts. The
left palm guides the low jabs and lets go before the right raises the point.
One reversible guard curve connects interrupted high jabs, fresh taps,
side attacks and idle.
"""
import argparse
import hashlib
import json
import re
import shutil
from pathlib import Path

import numpy as np

from import_two_hand_viewmodel import (
    Grasp, ITEM, Pose, Rig, basis, inverse, keys, lerp, load, matrix, matrix_quat, native_starts, nif, quat_matrix,
    sample, slerp, tracks, turn_about, unit,
)
from arm_steering import LocalPose, blend, ease, steer_arm
from import_staff_native_grasp import swing as rotate_between

# The straight jab inside DM's charged staff attack, relative to its hit2 key.
READY_BEFORE_HIT = .032   # both palms on the shaft, elbows still bent
JAB_END = .06             # brief impact lock after charged hit before crisp recovery
QUICK_CHAMBER = 4. / 60.
QUICK_DRIVE = 6. / 60.
QUICK_FOLLOW = .024
QUICK_SETTLE = .058
QUICK_RETURN = .217
CHARGED_DRIVE = .125
CHARGED_FOLLOW = .027
CHARGED_RETURN = .36
GUARD_CHANGE = .20
HIGH_PAUSE = .12
RELEASE_END = .55  # fraction of a guard change with the guide still departing
RATE = 60.
# A charged release moves the wrist through its most tightly bent pose quickly.
# Extra samples keep the shaft and closed hand together between rotation keys.
CHARGED_SAMPLE_RATE = 3 * RATE
SWEEPS = {
    # Use the two passes across the front in the staff's charged slash. The
    # quick staff combo twirls the haft behind the player between attacks.
    'faststrafeleft': ('slashright', 'slash hit2', .136, .060),
    'faststraferight': ('slash', 'slash hit', .106, .070),
}
SWEEP_ENTRY, SWEEP_RETURN = .35, .46
SWEEP_LEAD, SWEEP_TAIL = .065, .112
SWEEP_DIP = (0., 12., -5.)            # clear the view without folding the rear arm against its shoulder
# The staff's own sections (side swing, draw, sheathe) start and end in the
# staff guard, haft across the view with the point up and left. Blending from
# the spear guard straight into it swings the haft through the camera in a
# few frames. DM's side swing passes through a point-forward pose twice: the
# early wind-up (SWING_JOIN) and the recovery after the second impact
# (SWING_LEAVE). The spear joins and leaves the swing there.
SWING_JOIN, SWING_LEAVE = .5, .24     # after 'slash start' / after 'slash hit2'
JOIN, LEAVE = .53, .54                # blend lengths into and out of the swing
DIP = (0., 6., -16.)                  # the hands' detour under the eye during those blends
DRAW_EARLY = .1                       # leave DM's draw this long before the attach key
# Shaft station in eye space (right, forward, up), target on the far
# plane (right, up), guide slide, high-grip weight, rear shoulder yaw.
MIDDLE = (6., 27., -10., .3, -.7, 0., 0., 0.)
HIGH = (10., 22., 2.8, 1., 1.8, 0., 1., -5.)
CHAMBERS = {
    'fasta':     (6.6, 21., -10.7,   0., -2.0, 5., 0.,  -6.),
    'fastb':     (8.5, 21.,  -8.7,  -2.,  1.5, 5., 0.,  -7.),
    'fastc':     (12., 17.,   4.3,   3.,  4.5, 0., 1.,  -9.),
    'fastd':     (9.5, 16.,   6.4,   1., -3.2, 0., 1., -10.),
    'fastloopa': (5.4, 20., -11.2,   3., -2.5, 6., 0.,  -6.),
    'thrust':    (12., 13.,   5.2,   2.,  2.8, 0., 1., -12.),
}
CHAMBERS['neutral'] = CHAMBERS['thrust']
# Point on the aim plane at impact, wrist roll on the draw and lateral
# bias of the return. Author each attack once so replay and hits agree.
STRIKES = {
    'fasta':     ( 2.1,  -.8, -5.,   .9),
    'fastb':     (-6.2,  5.4,  6., -1.2),
    'fastc':     ( 8.5,  6.6, -9.,  1.8),
    'fastd':     (-3.5, -6.7,  8., -1.5),
    'fastloopa': ( 6.6, -5.7, -4.,  1.2),
    'thrust':    ( -.8, -2.4, -7.,  1.4),
    'neutral':   ( 3.4, -1.5,  5., -1.1),
}


def recovery_clock(elapsed, duration):
    u = min(1., max(0., elapsed / duration))
    return SWEEP_TAIL * (1. - (1. - u)**(duration / SWEEP_TAIL))


def sweep_clock(elapsed, start, stop):
    """Donor time and weight, with a matching clock speed on both joins."""
    if elapsed < SWEEP_ENTRY:
        u = max(0., elapsed / SWEEP_ENTRY)
        return start - SWEEP_LEAD * (1. - u**(SWEEP_ENTRY / SWEEP_LEAD)), ease(u)
    elapsed -= SWEEP_ENTRY
    if elapsed <= stop - start:
        return start + elapsed, 1.
    recovery = elapsed - (stop - start)
    return stop + recovery_clock(recovery, SWEEP_RETURN), 1. - ease(recovery / SWEEP_RETURN)


def sampled_poses(segments):
    samples = {}
    for begin, stop, fn, rate in segments:
        for t in np.linspace(begin, stop, max(2, int(np.ceil((stop - begin) * rate)) + 1)):
            samples[float(t)] = fn(float(t - begin))
    return samples


def replace_frames(stream, samples, intervals, stop_time=None):
    """Merge generated frames into the donor's controllers."""
    times = np.array(sorted(samples))
    names = (e.string_data for e in stream.root.extra_datas if isinstance(e, nif.NiStringExtraData))
    for name, controller in zip(names, stream.root.controllers):
        if name not in samples[times[0]]:
            continue
        for index, field in enumerate((controller.data.rotations, controller.data.translations)):
            original = field.keys
            if original is None or not len(original):
                continue
            keep = np.ones(len(original), dtype=bool)
            for begin, stop in intervals:
                keep &= (original[:, 0] < begin - 1e-5) | (original[:, 0] > stop + 1e-5)
            values = [matrix_quat(samples[t][name][:3, :3]) if index == 0 else samples[t][name][:3, 3]
                      for t in times]
            merged = np.vstack((original[keep], np.column_stack((times, values)))).astype(np.float32)
            merged = merged[np.argsort(merged[:, 0], kind='stable')]
            if index == 0:
                for i in range(1, len(merged)):
                    if merged[i - 1, 1:] @ merged[i, 1:] < 0.:
                        merged[i, 1:] *= -1
            field.keys = merged
        if stop_time is not None:
            controller.stop_time = max(controller.stop_time, stop_time)


def retime_gait(stream, ratio):
    """Keep the first-person gait on the same loop clock as the visible body."""
    text = keys(stream)
    text.keys = np.array([(time * ratio, label) for time, label in text.keys], dtype=text.keys.dtype)
    for controller in stream.root.controllers:
        controller.start_time *= ratio
        controller.stop_time *= ratio
        for channel in (controller.data.rotations, controller.data.translations, controller.data.scales):
            if channel is not None and channel.keys is not None and len(channel.keys):
                scaled = channel.keys.copy()
                scaled[:, 0] *= ratio
                channel.keys = scaled


def body_footwork(body, weapon):
    """Fit the imported walking footfalls to the spear's actual contact keys."""
    folder = body / 'Animations/brutal_firstperson'
    idle = folder / 'idle1h.kf'
    walking = folder / 'walkforward1h.kf'
    stride = tracks(walking)
    period = native_starts(walking)['walkforward1h: loop stop']
    stance = tracks(idle)
    stream = load(idle)
    text = keys(stream)
    marks = {name.removeprefix('weapononehand: '): time for name, time in native_starts(weapon).items()}
    group = 'brutal_spear_step: '
    ranges = {}
    for clip in ('fasta', 'fastb', 'fastc', 'fastd', 'fastloopa'):
        start, plant, hit, weight, stop = [marks[clip+' '+key] for key in
                                          ('start','plant','thrust hit','weight forward','stop')]
        lead = .5 if clip in ('fastb', 'fastd') else 0.
        ranges[clip] = [(start, lead-.13, 0.), (plant, lead-.05, .36),
                        (hit, lead+.19, .72), (weight, lead+.25, .84),
                        (hit+QUICK_SETTLE, lead+.29, .82), (stop, lead+.48, 0.)]
    for letter in 'abcd':
        name = 'fastend'+letter
        ranges[name] = [(marks[name+' start'], 0., 0.), (marks[name+' stop'], 0., 0.)]
    draw, back, release, hit, end = [marks['thrust '+key] for key in
                                     ('start','max attack','min hit','hit','large follow stop')]
    ranges['thrust'] = [(draw, .65, 0.), (back, .78, .45), (release, .78, .45),
                        (hit, 1.22, .9), (hit+.13, 1.30, .86), (end, 1.53, 0.)]
    ranges['thrust hold'] = [(marks['thrust hold '+key], .78, .45) for key in ('start','stop')]
    labels = [(time, group+label) for label,time in marks.items()
              if label.startswith(('fast', 'thrust ')) and not label.startswith('faststrafe')]
    # Secondary animation.play() resolves the hold's generic loop range.
    for key in ('loop start','loop stop'):
        labels.append((marks['thrust hold '+key], group+key))
    final_time = max(t for t,_ in labels)
    labels.extend([(0., group+'start'), (final_time, group+'stop')])
    text.keys = np.array(sorted(labels), dtype=text.keys.dtype)
    frames = {}
    for curve in ranges.values():
        for (begin,p0,w0), (end,p1,w1) in zip(curve,curve[1:]):
            for t in np.linspace(begin,end,max(2,int(np.ceil((end-begin)*60))+1)):
                u = ease((t-begin)/(end-begin))
                frames[t] = (lerp(p0,p1,u)%1.*period, lerp(w0,w1,u))
    times = sorted(frames)
    names = [e.string_data for e in stream.root.extra_datas if isinstance(e, nif.NiStringExtraData)]
    for name, ctl in zip(names, stream.root.controllers):
        for index, field in enumerate((ctl.data.rotations, ctl.data.translations)):
            n, interpolate = (4, slerp) if index == 0 else (3, lerp)
            rest = stance[name][index][0,1:]
            values = []
            for t in times:
                phase, weight = frames[t]
                donor = sample(stride[name][index], phase, n, interpolate)
                value = interpolate(rest, donor, weight)
                if index == 0 and values and value @ values[-1] < 0.:
                    value = -value
                values.append(value)
            field.keys = np.column_stack((times,values)).astype(np.float32)
        ctl.start_time, ctl.stop_time = 0., final_time
    stream.save(folder / 'brutal_spear_step.kf')


def build(arms, body=None, manifest_out=None):
    folder = arms / 'Animations/brutal_fp_staff'
    source = folder / 'weapononehand.kf'
    target = folder.with_name('brutal_fp_spear')
    target.mkdir(exist_ok=True)
    stream = load(source)
    text = keys(stream)
    marks = {line.removeprefix('weapononehand: '): float(t)
             for t, label in text.keys for line in label.splitlines()}
    channels = tracks(source)               # source data, sampled below
    rig = Rig(arms / 'meshes/brutal_fp/xbase_anim.1st.nif')
    animated = list(channels)

    hit2 = marks['thrust hit2']
    ready_time = hit2 - READY_BEFORE_HIT

    def at(t, source_channels=channels):
        pose = Pose(rig, source_channels, t)
        return {n: pose.local(n) for n in animated}

    segments = []          # (start, stop, fn(elapsed) -> local transforms, sample rate)
    labels = []

    def section(start, length, fn, name, events, rate=RATE):
        segments.append((start, start + length, fn, rate))
        labels.extend((start + t, 'weapononehand: ' + name + ' ' + e) for t, e in events)

    contact_pose = Pose(rig, channels, hit2)
    grasps = {side: Grasp(contact_pose, side, False) for side in 'RL'}

    # The calibrated native grasp places the center of the shaft inside the
    # curl of the fingers. Finger joints on the right rig mirror their local Z.
    profile = json.loads((arms / 'staff-native-grasp-profile.json').read_text())
    contact_item = contact_pose.world(ITEM)
    mirror_local = np.diag((1., 1., -1.))
    mirror_world = np.diag((-1., 1., 1.))
    shaft_axis = np.array((0., 1., 0.))
    # Extra local flexion of base, middle and tip joints for a slim shaft.
    # Measured against the iron spear and steel halberd in the native hand.
    finger_curl = ((16., -15., -24.), (23., -5., 24.), (10., 24., 0.),
                   (-3., 32., -3.), (7., 22., -10.))
    # Oppose each thumb toward the index finger so the pad lies against
    # the shaft. Curling only about local Z leaves the tip jutting rearward.
    thumb_opposition = (-21., 3., 13.)
    palm_anchor = np.array(profile['shaft_anchor_native_hand']) + (.44, -.87, 0.)
    lead_station, rear_station = -7., -28.
    source_pose = Pose(rig, channels, ready_time)
    eye = source_pose.world('Camera')[:3, 3]
    rest = np.array(MIDDLE[:3])
    drive_axis = unit(np.array((MIDDLE[3], 92., MIDDLE[4])) - rest)
    guard_frame = rotate_between(contact_item[:3, 1], drive_axis) @ contact_item[:3, :3]
    # The calibrated positive finger axis runs from pinky to index. Match
    # it to the point on both hands in the middle guard.
    for side, station, inward in (('L', lead_station, (.61, 0., .79)), ('R', rear_station, (-.44, 0., .90))):
        grasp = grasps[side]
        reflection = mirror_local if side == 'R' else np.eye(3)
        reference = reflection @ profile['shaft_axis_native_hand_reference']
        radial = reflection @ palm_anchor
        rotation = basis(shaft_axis, guard_frame.T @ inward) @ basis(reference, radial).T
        grasp.grip = matrix(rotation, station * shaft_axis - rotation @ radial)
        for digit, bends in enumerate(finger_curl):
            for joint, (suffix, degrees) in enumerate(zip(('', '1', '2'), bends)):
                name = f'Bip01 {side} Finger{digit}{suffix}'
                left_finger = name.replace(' R ', ' L ')
                closed = profile['closed_finger_local_rotations'][left_finger] @ turn_about((0., 0., 1.), degrees)
                if digit == 0:
                    closed = (closed @ turn_about((0., 1., 0.), thumb_opposition[joint])
                              @ turn_about((1., 0., 0.), 3.))
                grasp.fingers[name][:3, :3] = reflection @ closed @ reflection

    # In middle guard the shaft crosses each palm diagonally. These
    # local rotation vectors (degrees, thumb to pinky) wrap the fingers
    # underneath and bring the thumb across the top. Mirror the bends
    # before blending into the open hand for the airborne catch.
    middle_bends = (
        ((-21.4, -21.9, -44.5), (-1.1, -2.0, 38.6), (0.5, -2.4, 30.0)),
        ((25.4, 18.6, -21.7), (1.5, -4.5, 18.4), (0.0, -1.5, -0.9)),
        ((18.6, 6.5, -3.4), (1.1, -3.9, 0.1), (0.0, -1.7, -1.9)),
        ((14.3, -0.7, 25.1), (0.5, -2.9, -14.6), (-0.1, -1.4, -5.5)),
        ((9.9, -4.4, 50.6), (0.6, -1.1, -26.4), (-0.2, -0.9, -24.8)),
    )
    middle_fingers = {}
    palm_axes = {}
    for side, grasp in grasps.items():
        center = (rear_station if side == 'R' else lead_station) * shaft_axis
        ray = center - grasp.grip[:3, 3]
        ray = unit(ray - shaft_axis * (ray @ shaft_axis))
        palm_axes[side] = center, ray, np.cross(shaft_axis, ray)
        for digit, joints in enumerate(middle_bends):
            for suffix, vector in zip(('', '1', '2'), joints):
                name = f'Bip01 {side} Finger{digit}{suffix}'
                finger = grasp.fingers[name].copy()
                axis = np.array(vector) * ((1., 1., 1.) if side == 'R' else (-1., -1., 1.))
                finger[:3, :3] = finger[:3, :3] @ turn_about(unit(axis), np.linalg.norm(axis))
                middle_fingers[name] = finger

    # Pivot through the shaft inside the fist. The little finger leads
    # and the thumb faces the butt in the one-handed overhand grip.
    seat = rear_station * shaft_axis
    radial = seat - grasps['R'].grip[:3, 3]
    pivot = unit(radial - shaft_axis * (radial @ shaft_axis))

    # The bind fingers curl into the shaft during the turn. Extend the
    # four fingers from the measured closed grasp, keeping the thumb opposed.
    spread = {}
    extensions = ((54., 60., 24.), (48., 58., 24.), (44., 60., 22.), (40., 45., 37.))
    for digit, bends in enumerate(extensions, 1):
        for suffix, bend in zip(('', '1', '2'), bends):
            name = f'Bip01 R Finger{digit}{suffix}'
            opened = grasps['R'].fingers[name].copy()
            opened[:3, :3] = opened[:3, :3] @ turn_about((0., 0., 1.), -bend)
            spread[name] = opened

    def overhand_mount(high, push, peel, roll):
        # Roll out over the fingers. Following the opposite semicircle
        # twists the forearm across the shaft on the way back down.
        roll += -26. * high + 10. * push
        turn = (turn_about(shaft_axis, roll) @ turn_about(pivot, -180. * high)
                @ turn_about(shaft_axis, -15. * peel))
        # Let go briefly. Pass the open hand under the airborne shaft.
        # Clear the thumb as the fist opens and closes, then seat the
        # shaft at exactly the same station for both closed grips.
        across = 6.8 * (1. - high) * peel
        clearance = 7.6 * peel ** 2
        pad = seat + across * np.cross(shaft_axis, pivot) + clearance * pivot
        return matrix(turn, seat - turn @ pad + 1.5 * peel ** 2 * shaft_axis)

    bind_pose = Pose(rig, {}, 0.)
    bind_wrists = {side: bind_pose.local(grasp.names[-1])[:3, :3] for side, grasp in grasps.items()}
    right_fingers_open = {name: bind_pose.local(name) for name in grasps['R'].fingers}
    left_fingers_open = {name: bind_pose.local(name) for name in grasps['L'].fingers}

    # The free hand stays down by the ribs in eye space. Its rotation
    # must be independent of the shaft even when the point changes line.
    rest_palm = guard_frame @ grasps['L'].grip[:3, :3]
    low_hand = matrix(turn_about((0., 0., 1.), 22.) @ rest_palm, eye + (-10., 19., -26.5))

    def fitted_grip(item, lead_slide=0., r_clav_yaw=0., regrip=0., left_release=0.,
                    r_pronation=None, r_slide=0., r_clav_pitch=0., high=0., opening=0., free_hand=None,
                    middle_weight=1.):
        result = {n: source_pose.local(n) for n in animated}
        low = (1. - regrip) * (1. - high) * middle_weight
        rear_roll = -62. * low
        push = high * ease(r_clav_yaw / 12.)
        # Draw the shoulder back with the rear fist on the low wind-up.
        r_clav_yaw -= 24. * low * ease(-r_clav_yaw / 7.)
        peel = np.sin(np.pi * high) if 0. < high < 1. else 0.
        for side, grasp in grasps.items():
            clavicle, upper, fore, wrist = grasp.names
            opposite = clavicle.replace(' L ', ' R ') if side == 'L' else clavicle.replace(' R ', ' L ')
            other = source_pose.world(opposite)
            shoulder_base = matrix(mirror_world @ other[:3, :3] @ mirror_local, mirror_world @ other[:3, 3])
            if side == 'R':
                shoulder_base = blend(source_pose.world(clavicle), shoulder_base, .4)
                if abs(r_clav_yaw) > 1e-4 or abs(r_clav_pitch) > 1e-4:
                    # Pure rotation around clavicle socket: zero socket drift,
                    # natural shoulder retraction on chamber & full torso lunge forward.
                    c_rot = turn_about((0., 0., 1.), r_clav_yaw) @ turn_about((1., 0., 0.), r_clav_pitch)
                    shoulder_base = matrix(c_rot @ shoulder_base[:3, :3], shoulder_base[:3, 3])
            result[clavicle] = inverse(source_pose.world(rig.parents[clavicle])) @ shoulder_base
            shoulder = (shoulder_base @ source_pose.local(upper))[:3, 3]
            offset = matrix(np.eye(3), shoulder - grasp.shoulder)
            mount = item.copy()
            if side == 'L':
                mount[:3, :3] = item[:3, :3] @ turn_about(shaft_axis, 18. * low)
                mount[:3, 3] += item[:3, 1] * lead_slide
            elif regrip:
                # Pivot about the shaft centre and move the rear hand slightly
                # forward. The lead hand continues to carry the spear.
                mount = item @ matrix(turn_about(shaft_axis, rear_roll + 110. * regrip),
                                      shaft_axis * (5. * regrip))
            elif high:
                mount = item @ overhand_mount(high, push, peel, rear_roll)
            else:
                mount[:3, :3] = item[:3, :3] @ turn_about(shaft_axis, rear_roll)
                # Slide the right hand toward the butt end for maximum reach on
                # the one-handed outstretched rush lunge.
                mount[:3, 3] += item[:3, 1] * r_slide
            if low:
                # Tilt each hand about its own station and seat the shaft
                # between thumb and fingers without moving the weapon.
                sign = 1. if side == 'R' else -1.
                center, ray, across = palm_axes[side]
                turn = turn_about(across, -26. * low) @ turn_about(ray, -sign * 34. * low)
                pad = (.766 * ray - .616 * sign * across) * low
                mount = mount @ matrix(turn, center - turn @ center + pad)
            hand = mount @ grasp.grip
            if side == 'L' and left_release > 0.:
                if free_hand is None:  # Running lunge counterbalance.
                    free_pos = eye + np.array((-9.5, 16.5, -17.5))
                    free_rot = turn_about((0., 0., 1.), 18.) @ turn_about((1., 0., 0.), -16.) @ hand[:3, :3]
                    free_hand = matrix(free_rot, free_pos)
                hand = blend(hand, free_hand, left_release)
            if side == 'L':
                # Keep the lead elbow naturally low and out of view instead of
                # chicken-winging up into the frame.
                pole = lerp(np.array((-1., .38, -.67)), np.array((-1., .24, -.50)), low * (1. - left_release))
            else:
                # Follow the point with the driving elbow on the high line.
                pole = np.array((1., .23 + .66 * push, -.76 - .29 * push))
                pole = lerp(pole, np.array((1., -.35, -.28)), low)
                if regrip:
                    wrist_axis = unit(hand[:3, 3] - shoulder)
                    pole = turn_about(wrist_axis, 48. * regrip) @ pole
                elif r_slide:
                    # Keep the extended right elbow slightly below and outside
                    # the shaft so the butt never clips through the forearm.
                    pole = pole + np.array((.45, 0., -.55)) * min(1., abs(r_slide) / 3.)
            if side == 'L' and left_release > 0.:
                chain, _ = grasp.fit_hand(inverse(offset) @ hand, elbow_hint=grasp.shoulder + pole,
                                          swivels=np.zeros(1))
            else:
                chain, _ = grasp.fit(inverse(offset) @ mount, elbow_hint=grasp.shoulder + pole, swivels=np.zeros(1))
            worlds = [offset @ joint for joint in chain[1:]]
            pronation = 1. if side == 'L' else (r_pronation if r_pronation is not None else 1. - .34 * regrip)
            if pronation:
                # Share axial rotation with the forearm around its bone axis.
                fore_w, hand_w = worlds[1].copy(), worlds[2]
                rel_x = fore_w[:3, :3].T @ (hand_w[:3, :3] @ bind_wrists[side].T)
                add_tw = np.degrees(np.arctan2(rel_x[2, 1] - rel_x[1, 2], rel_x[1, 1] + rel_x[2, 2]))
                fore_w[:3, :3] = fore_w[:3, :3] @ turn_about((1., 0., 0.), pronation * add_tw)
                worlds[1] = fore_w
            parent = shoulder_base
            for name, world in zip((upper, fore, wrist), worlds):
                result[name] = inverse(parent) @ world
                parent = world
            for name, closed in grasp.fingers.items():
                result[name] = blend(closed, middle_fingers[name], low)
            if side == 'R' and (0. < regrip < 1. or peel):
                target = right_fingers_open if regrip else spread
                loosen = .42 * np.sin(np.pi * regrip) if regrip else min(1., 2.8 * peel)
                for name, opened in target.items():
                    result[name] = blend(result[name], opened, loosen)
            elif side == 'L' and (left_release > 0. or opening > 0.):
                release = min(1., left_release * 1.15) * .68
                for name in grasp.fingers:
                    # Retain thumb/index contact and soften the other
                    # fingers during travel. Close on the actual hit key.
                    digit = int(name.split('Finger')[1][0])
                    loose = (.02, .055, .105, .13, .15)[digit] * opening
                    result[name] = blend(result[name], left_fingers_open[name], max(release, loose))
        result[ITEM] = inverse(LocalPose(rig, result).world(rig.parents[ITEM])) @ item
        return result

    def line_pose(state, travel=0., opening=0., release=0., roll=0., overhand=None, middle_weight=1.):
        x, y, z, tx, tz, slide, high, yaw = state
        station = np.array((x, y, z))
        axis = unit(np.array((tx, 92., tz)) - station)
        rotation = rotate_between(contact_item[:3, 1], axis) @ contact_item[:3, :3]
        rotation = turn_about(axis, roll) @ rotation
        item = matrix(rotation, eye + station + (travel - lead_station) * axis)
        return fitted_grip(item, lead_slide=slide, r_clav_yaw=yaw, opening=opening,
                           high=high if overhand is None else overhand, left_release=release, free_hand=low_hand,
                           middle_weight=middle_weight)

    middle, high_guard = np.array(MIDDLE), np.array(HIGH)
    guard_local = line_pose(middle)

    def lift(progress):
        # The left palm peels away first. Reverse the timing on the catch
        # so the left hand never reaches up to meet the descending shaft.
        # Start the toss while the guide is still low. The small arc adds
        # lift during the release and eases off as the fingers close.
        turn = ease(progress)
        height = ease((progress - .2) / .8) + .13 * np.sin(np.pi * turn) ** 2
        return height, ease(progress / RELEASE_END), turn

    def change_guard(progress):
        height, release, overhand = lift(progress)
        return line_pose(lerp(middle, high_guard, height), release=release, overhand=overhand)

    def drive(name, elapsed, recovery, charged=False):
        chamber = np.array(CHAMBERS[name])
        tx, tz, twist, bias = STRIKES[name]
        hit, follow, settle, duration = ((CHARGED_DRIVE, CHARGED_FOLLOW, JAB_END, CHARGED_RETURN)
                                        if charged else (QUICK_DRIVE, QUICK_FOLLOW, QUICK_SETTLE, QUICK_RETURN))
        high = bool(chamber[6])
        # Drive the shoulder forward with the rear fist. Steer the high
        # grip inward on extension, leaving a bend in the elbow at full reach.
        # Depth is the forward station in eye space before the aiming rotation.
        if charged:
            depth, yaw, inward = 62.1, 55., 1.75
        elif high:
            depth, yaw, inward = 57.7, 37., 1.4
        else:
            depth, yaw, inward = 52.3, 14., 0.
        reach = depth - chamber[1]
        # Accelerate late, brake over the first two frames after the hit,
        # then let the wrist yield slightly before the longer withdrawal.
        penetration = 3.7 if high else 2.4
        contact = 1. - penetration / reach
        u = np.clip(elapsed / hit, 0., 1.)
        slope = 2. * penetration * hit / (follow * reach)
        travel = u * u * (contact * (3. - 2. * u) - slope * (1. - u))
        after = np.clip((elapsed - hit) / follow, 0., 1.)
        travel += (1. - contact) * after * (2. - after)
        yield_weight = ease((elapsed - hit - follow) / (settle - follow))
        travel -= .04 * yield_weight
        back = (elapsed - hit - settle) / duration
        if charged and back > 0.:
            # Linger at full extension before the catch. Keep the same
            # contact, chain and recovery keys as the shorter stroke.
            back *= .45 + .55 * back
        retract = ease(back)
        travel *= 1. - retract

        state = chamber.copy()
        # Lead with the point. The rear wrist rolls through a shallow arc
        # and returns on the outside of the outgoing line.
        arc = np.sin(np.pi * ease(u))
        state[3:5] = lerp(chamber[3:5], np.array((tx, tz)), ease(u))
        state[3] += bias * arc
        state[4] -= .75 * arc + .85 * ease(after) - .45 * yield_weight
        roll = twist * (1. - 1.45 * ease(u)) * (1. - retract)
        state[0] -= inward * travel
        # Let more shaft pass through the guide before it locks at impact.
        state[5] = lerp(chamber[5], -13.2, travel)
        state[7] = lerp(chamber[7], yaw, travel)
        opening = 1. - ease((u - .62) / .38)
        release = float(high)
        overhand = None
        if back > 0.:
            shift = retract
            if recovery[6] != chamber[6]:
                height, release, overhand = lift(1. - back if high else back)
                shift = 1. - height if high else height
            state = lerp(state, recovery, shift)
            state[0] += bias * np.sin(np.pi * retract)
            state[2] -= 1.25 * np.sin(np.pi * retract)
            opening = ease(back / .22) * (1. - ease((back - .64) / .36))
        return line_pose(state, reach * travel, opening, release, roll, overhand)

    def quick_jab(elapsed, name):
        if elapsed < QUICK_CHAMBER:
            start = high_guard if name in ('fastc', 'fastd') else middle
            w = ease(elapsed / QUICK_CHAMBER)
            state = lerp(start, np.array(CHAMBERS[name]), w)
            if name == 'fastb':
                # Disengage around the other weapon, pivoting in the guide.
                arc = np.pi * w
                state[3] += 2.4 * np.sin(2. * arc)
                state[4] -= 3.6 * np.sin(arc)
            return line_pose(state, opening=w, release=start[6], roll=STRIKES[name][2] * w)
        recovery = high_guard if name in ('fastb', 'fastc') else middle
        return drive(name, elapsed - QUICK_CHAMBER, recovery)

    def charged_chamber_pose(name, draw, breath=0.):
        # A tap shares the opening of the windup before button release.
        height, release, overhand = lift((draw - .14) / .56)
        state = lerp(middle, high_guard, height)
        pull = ease((draw - .28) / .72)
        state = lerp(state, np.array(CHAMBERS[name]), pull)
        state[:3] += np.array((.12, -.18, .16)) * breath
        return line_pose(state, release=release, overhand=overhand, roll=STRIKES[name][2] * pull)

    cursor = max(float(t) for t, _ in text.keys) + 1.
    hit = QUICK_CHAMBER + QUICK_DRIVE
    length = hit + QUICK_SETTLE + QUICK_RETURN
    events = [(0., 'start'), (QUICK_CHAMBER * .72, 'plant'), (QUICK_CHAMBER, 'swing'),
              (hit, 'thrust hit'), (hit + QUICK_FOLLOW, 'weight forward'),
              (hit + QUICK_SETTLE + .025, 'settle end'), (length, 'stop')]
    for letter in 'abcd':
        raised = letter in 'bc'
        for name in (('fasta', 'fastloopa') if letter == 'a' else ('fast' + letter,)):
            # An isolated high jab needs a lift. A buffered continuation skips
            # this prefix and starts exactly where the preceding return ended.
            if letter in 'cd':
                section(cursor, GUARD_CHANGE, lambda e: change_guard(e / GUARD_CHANGE), name, [(0., 'lift')])
                cursor += GUARD_CHANGE
            markers = events + ([(length, 'raised')] if raised else [])
            section(cursor, length, lambda e, clip=name: quick_jab(e, clip), name, markers, rate=CHARGED_SAMPLE_RATE)
            cursor += length + .2
        end_name = 'fastend' + letter
        if raised:
            # Put a closed-fist key exactly on the interruption point.
            section(cursor, HIGH_PAUSE, lambda e: change_guard(1.), end_name, [(0., 'start')])
            cursor += HIGH_PAUSE
            section(cursor, GUARD_CHANGE, lambda e: change_guard(1. - e / GUARD_CHANGE),
                    end_name, [(0., 'lower'), (GUARD_CHANGE, 'stop')])
            cursor += GUARD_CHANGE
        else:
            section(cursor, .05, lambda e: guard_local, end_name, [(0., 'start'), (.05, 'stop')])
            cursor += .05
        cursor += .2

    # Recoil preserves the grip of the interrupted jab. The wall
    # solver supplies the actual surface normal and clearance at contact.
    def rebound(elapsed, raised):
        start = high_guard if raised else middle
        pulled = np.array((10., 16., 3.8, 2., 6., 8., 1., -10.) if raised else
                          (7., 22., -10.6, 3., 4., 4., 0., -8.))
        if elapsed < .15:
            weight = 1. - (1. - elapsed / .15) ** 2
            return line_pose(lerp(start, pulled, weight), opening=weight, release=float(raised))
        if raised:
            height, release, overhand = lift((.49 - elapsed) / .34)
            return line_pose(lerp(middle, pulled, height), release=release, overhand=overhand)
        back = ease((elapsed - .15) / .34)
        return line_pose(lerp(pulled, middle, back), opening=1. - back)

    for name in ('bouncejab', 'bouncehigh'):
        events = [(0., 'start'), (.49, 'stop')]
        if name == 'bouncehigh':
            events.append((.49 - .34 * RELEASE_END, 'catch'))
        section(cursor, .49, lambda e, raised=name == 'bouncehigh': rebound(e, raised), name, events)
        cursor += .69

    # One-handed shoulder draw, breathing hold and release.
    holds = []
    total = CHARGED_DRIVE + JAB_END + CHARGED_RETURN
    for kind in ('thrust', 'neutral'):
        start, maximum, release = (marks[kind + ' ' + k] for k in ('start', 'max attack', 'min hit'))
        section(start, maximum - start,
                lambda e, s=maximum - start, clip=kind: charged_chamber_pose(clip, e / s),
                kind, [(0., 'start'), (marks[kind + ' min attack'] - start, 'min attack'), (maximum - start, 'max attack')])
        hold, hold_stop = marks[kind + ' hold start'], marks[kind + ' hold stop']
        hold_len = hold_stop - hold
        holds.append((hold, hold_stop))
        section(hold, hold_len,
                lambda e, hl=hold_len, clip=kind: charged_chamber_pose(clip, 1., np.sin(2. * np.pi * e / hl)),
                kind + ' hold',
                [(0., 'start'), (0., 'loop start'), (hold_len * .5, 'breath'),
                 (hold_len, 'loop stop'), (hold_len, 'stop')])
        section(release, total, lambda e, clip=kind: drive(clip, e, middle, charged=True),
                kind, [(0., 'min hit'), (0., 'plant'), (CHARGED_DRIVE, 'hit'),
                       (CHARGED_DRIVE + CHARGED_FOLLOW, 'weight forward'),
                       (CHARGED_DRIVE + JAB_END + .04, 'settle end'),
                       (CHARGED_DRIVE + JAB_END + .08, 'chain')] +
                [(t, size + ' follow ' + edge) for t, edge in ((CHARGED_DRIVE + .001, 'start'), (total, 'stop'))
                 for size in ('small', 'medium', 'large')], rate=CHARGED_SAMPLE_RATE)

    # Moving between the spear guard and a staff pose: DM regrips the arms
    # (upper arms differ by ~170 degrees of twist), so blending the bones
    # spins the hands and the spear in them. The spear moves on its own
    # world path instead; both palms follow it on their grips and the arms
    # reach them.
    class Mix:
        """Blend two moving poses without flips. The rotation between a staff
        pose and the guard can be near 180 degrees, so the shortest way round
        changes side from one sample to the next. Each channel keeps the side
        it starts on for the whole transition."""
        def __init__(self, held=True, dip=DIP, follow_elbows=False, regrip=None, detour=None):
            self.detour = detour
            self.regrip = regrip
            self.signs = {}
            self.held = held
            self.dip = np.array(dip)
            self.follow_elbows = follow_elbows
            self.elbow_turns = {}

        def turn(self, key, a, b, w):
            qa, qb = matrix_quat(a[:3, :3]), matrix_quat(b[:3, :3])
            last = self.signs.get(key)
            if last is None:
                qb = qb if qa @ qb >= 0 else -qb
            else:
                qa = qa if qa @ last[0] >= 0 else -qa
                qb = qb if qb @ last[1] >= 0 else -qb
            self.signs[key] = (qa, qb)
            angle = np.arccos(np.clip(qa @ qb, -1., 1.))
            if angle < 1e-6:
                q = qa
            else:
                q = (np.sin((1 - w) * angle) * qa + np.sin(w * angle) * qb) / np.sin(angle)
            return matrix(quat_matrix(q[[1, 2, 3, 0]]), a[:3, 3] + w * (b[:3, 3] - a[:3, 3]))

        def arm(self, side, start, end, base, grasp, hand, weight, parent):
            clavicle, upper, fore, wrist = grasp.names
            clavicle_world = base.world(clavicle).copy()
            shoulder = base.world(upper)[:3, 3].copy()
            delta = hand[:3, 3] - shoulder
            distance = np.linalg.norm(delta)
            axis = delta / distance
            upper_length, fore_length = grasp.segments
            reach = np.clip(distance, abs(upper_length - fore_length) + .35, upper_length + fore_length - .35)
            excess = distance - reach
            shoulder += axis * excess
            clavicle_world[:3, 3] += axis * excess

            def arm_frame(pose):
                u, f, h = (pose.world(n) for n in (upper, fore, wrist))
                first, second = f[:3, 3] - u[:3, 3], h[:3, 3] - f[:3, 3]
                line = unit(first + second)
                pole = unit(first - line * (line @ first))
                normal = np.cross(first, second)
                first_offset = basis(first, normal).T @ u[:3, :3]
                second_offset = basis(second, normal).T @ f[:3, :3]
                return rotate_between(line, axis) @ pole, first_offset, second_offset

            from_pole, from_upper, from_fore = arm_frame(start)
            to_pole, to_upper, to_fore = arm_frame(end)
            # Blend around the arm's bend circle. Interpolating two elbow
            # positions can pass through the wrist axis and flip the upper arm.
            turn = np.degrees(np.arctan2(axis @ np.cross(from_pole, to_pole), from_pole @ to_pole))
            if side in self.elbow_turns:
                turn += 360. * round((self.elbow_turns[side] - turn) / 360.)
            self.elbow_turns[side] = turn
            pole = turn_about(axis, weight * turn) @ from_pole
            along = (upper_length**2 - fore_length**2 + reach**2) / (2. * reach)
            elbow = shoulder + axis * along + pole * np.sqrt(max(0., upper_length**2 - along**2))
            first, second = elbow - shoulder, hand[:3, 3] - elbow
            normal = np.cross(first, second)

            def joint(name, direction, origin, frame_a, frame_b):
                offset = self.turn(name, matrix(frame_a, (0., 0., 0.)), matrix(frame_b, (0., 0., 0.)), weight)
                return matrix(basis(direction, normal) @ offset[:3, :3], origin)

            upper_world = joint(upper + ' bend', first, shoulder, from_upper, to_upper)
            fore_world = joint(fore + ' bend', second, elbow, from_fore, to_fore)
            # The hand changing sides briefly releases the shaft. Carry its
            # local wrist bend with the forearm instead of interpolating the
            # opposed grips in shaft space through a full wrist rotation.
            wrist_local = inverse(fore_world) @ hand
            if self.regrip == side:
                wrist_local = self.turn(wrist + ' release', start.local(wrist), end.local(wrist), weight)
            return {clavicle: inverse(parent) @ clavicle_world, upper: inverse(clavicle_world) @ upper_world,
                    fore: inverse(upper_world) @ fore_world, wrist: wrist_local}

        def __call__(self, a, b, w):
            w = min(1., max(0., w))
            if self.follow_elbows and w in (0., 1.):
                return a if w == 0. else b
            out = {n: self.turn(n, a[n], b[n], w) for n in animated}
            if not self.held:
                return out
            A, B = LocalPose(rig, a), LocalPose(rig, b)
            spear = self.turn('spear', A.world(ITEM), B.world(ITEM), w)
            # The guard's hands sit beside the head; on the way to a staff
            # pose they pass under the eye instead of across it.
            spear[:3, 3] += self.dip * np.sin(np.pi * w)
            now = LocalPose(rig, out)
            for side, grasp in grasps.items():
                hand = grasp.names[-1]
                grip = self.turn('grip ' + side, inverse(A.world(ITEM)) @ A.world(hand),
                                 inverse(B.world(ITEM)) @ B.world(hand), w)
                if side == self.regrip:
                    release = .52 * np.sin(np.pi * w)
                    if self.detour is not None:
                        # Pass under the other fist while reaching for the butt.
                        grip[:3, 3] += spear[:3, :3].T @ self.detour * np.sin(np.pi * w)
                    for name in grasp.fingers:
                        out[name] = blend(out[name], bind_pose.local(name), release)
                neck = now.world(rig.parents[grasp.names[0]])
                if self.follow_elbows:
                    out.update(self.arm(side, A, B, now, grasp, spear @ grip, w, neck))
                else:
                    out.update(steer_arm(now, now, grasp, spear @ grip, 0., parent=neck))
                now = LocalPose(rig, out)
            out[ITEM] = inverse(now.world(rig.parents[ITEM])) @ spear
            return out

    # Side swing: from the guard straight into DM's wind-up, which keeps
    # running (slower, to the same max attack key); leave the recovery when
    # the point faces forward again and settle into the guard. The follow
    # stops move to the end of that settle.
    swing, wound = marks['slash start'], marks['slash max attack']
    joined = swing + SWING_JOIN
    section(swing, wound - swing,
            lambda e, mix=Mix(follow_elbows=True, regrip='L'):
                mix(guard_local, at(joined + e / (wound - swing) * (wound - joined)), ease(e / JOIN)),
            'slash', [(0., 'start'), (marks['slash min attack'] - swing, 'min attack'),
                      (wound - swing, 'max attack')])
    leave = marks['slash hit2'] + SWING_LEAVE
    section(leave, LEAVE, lambda e, mix=Mix(dip=SWEEP_DIP, follow_elbows=True):
                mix(at(leave + recovery_clock(e, LEAVE)), guard_local, ease(e / LEAVE)),
            'slash', [(LEAVE, size + ' follow stop') for size in ('small', 'medium', 'large')])

    for name, (kind, marker, lead, follow) in SWEEPS.items():
        contact = marks[marker]
        start, stop = contact - lead, contact + follow
        recovery = SWEEP_ENTRY + stop - start
        duration = recovery + SWEEP_RETURN

        left = name == 'faststrafeleft'
        entry = Mix(dip=SWEEP_DIP, follow_elbows=True, regrip='R' if left else 'L',
                    detour=None if left else np.array((-9., -2., -4.)))

        def sweep(e, a=start, b=stop, mix_in=entry, mix_out=Mix(dip=SWEEP_DIP, follow_elbows=True)):
            time, weight = sweep_clock(e, a, b)
            if weight == 0.:
                return guard_local
            authored = at(time)
            if weight == 1.:
                return authored
            # Square the rear palm before the lead hand passes under it.
            # Delaying that change until the sweep bends the wrist sideways.
            guard = guard_local
            if mix_in.regrip == 'L':
                guard = line_pose(middle, middle_weight=(1. - weight)**4)
            return (mix_in if e < SWEEP_ENTRY else mix_out)(guard, authored, weight)

        section(cursor, GUARD_CHANGE, lambda e: change_guard(1. - e / GUARD_CHANGE), name, [(0., 'lower')])
        cursor += GUARD_CHANGE
        section(cursor, duration, sweep, name,
                [(0., 'start'), (SWEEP_ENTRY, 'swing'), (SWEEP_ENTRY + lead, kind + ' hit'),
                 (recovery, 'recovery'), (duration, 'stop')])
        cursor += duration + .2

    # Draw and sheathe: DM's full staff draw pulls the haft over the shoulder
    # and twirls it into the final two-hand catch (~0.30 s before equip stop).
    # Let that flourish play cleanly, then pivot straight from the catch into
    # the forward spear guard instead of blending across the mid-draw spin.
    drawn_end = marks['equip stop']
    drawn_at = max(marks['equip attach'] - DRAW_EARLY, drawn_end - .30)
    section(drawn_at, drawn_end - drawn_at,
            lambda e, mix=Mix(dip=(0., 6., -4.), follow_elbows=True):
                mix(at(drawn_at + e), guard_local, ease(e / (drawn_end - drawn_at))), 'equip', [])
    sheathe, sheathe_to = marks['unequip start'], marks['unequip detach'] + .25
    # The stow clip blends local keys after release. Preserve the
    # original weapon path independently of the new parent wrist.
    stow_guard = line_pose(middle, middle_weight=0.)

    def stow(e, hands=Mix(held=False), path=Mix(held=False)):
        target = at(sheathe + e)
        weight = ease(e / (sheathe_to - sheathe))
        pose = hands(guard_local, target, weight)
        item = LocalPose(rig, path(stow_guard, target, weight)).world(ITEM)
        pose[ITEM] = inverse(LocalPose(rig, pose).world(rig.parents[ITEM])) @ item
        return pose

    section(sheathe, sheathe_to - sheathe, stow, 'unequip', [])

    # Sample and merge: replace keys inside every authored interval.
    replace_frames(stream, sampled_poses(segments), [(begin, stop) for begin, stop, _, _ in segments], cursor)

    replaced = ('fasta ', 'fastb ', 'fastc ', 'fastd ', 'fastend', 'fastloopa ', 'thrust ', 'neutral ')
    kept = []
    for t, label in text.keys:
        lines = [l for l in label.splitlines()
                 if not l.removeprefix('weapononehand: ').startswith(replaced)
                 and l.removeprefix('weapononehand: ') not in (
                     'slash start', 'slash min attack', 'slash max attack',
                     'slash small follow stop', 'slash medium follow stop', 'slash large follow stop')
                 and not (any(h <= t <= e for h, e in holds)
                          and l in ('weapononehand: loop start', 'weapononehand: loop stop'))]
        if lines:
            kept.append((float(t), '\r\n'.join(lines)))
    kept += labels + [(t, 'weapononehand: loop ' + edge) for h, e in holds for t, edge in ((h, 'start'), (e, 'stop'))]
    kept.append((0., 'weapononehand: brutal spear grip'))
    kept.sort(key=lambda p: p[0])
    text.keys = np.array(kept, dtype=text.keys.dtype)
    stream.save(target / source.name)
    # Strokes start where the previous one ended: keep only a short blend.
    rules = source.with_suffix('.yaml').read_text()
    rules = re.sub(r"(to: 'weapononehand:fast(?:end)?[abcd] start'\s+easing: linear\s+duration: )0\.2[0-9]*",
                   r"\g<1>0.045", rules)
    for name in ('fastloopa', *SWEEPS):
        rules += f"  - from: '*'\n    to: 'weapononehand:{name} start'\n    easing: linear\n    duration: 0.045\n"
    for key in ('fastc lift', 'fastd lift', *(name + ' lower' for name in SWEEPS)):
        rules += f"  - from: '*'\n    to: 'weapononehand:{key}'\n    easing: linear\n    duration: 0.045\n"
    for key in ('bouncejab', 'bouncehigh'):
        rules += (f"  - from: '*'\n    to: 'weapononehand:{key} start'\n"
                  "    easing: sineInOut\n    duration: 0.12\n    clock: animation\n")
    (target / 'weapononehand.yaml').write_text(rules)

    guard_rotation = LocalPose(rig, guard_local).world(ITEM)[:3, :3]

    # Reuse the staff's held guard pose verbatim so brutal_blockhit1..3 and
    # brutal_parrybreak match with zero pose jump, while smoothly raising from
    # and lowering back to the spear ready guard.
    block = folder / 'brutal_block.kf'
    block_marks = native_starts(block)
    start, hold, lower, end = (block_marks[f'brutal_block: {key}']
                                for key in ('start', 'loop start', 'lower start', 'stop'))
    block_channels = tracks(block)
    staff_hold_pose = at(hold, block_channels)
    block_mix = Mix(dip=(0., 2., -2.5), follow_elbows=True, regrip='L')

    phases = np.linspace(0., 1., int(np.ceil(max(hold - start, end - lower) * (2 * RATE))) + 1)
    poses = [guard_local, *(block_mix(guard_local, staff_hold_pose, ease(p)) for p in phases[1:-1]), staff_hold_pose]
    block_samples = dict(zip(lerp(start, hold, phases), poses))
    block_samples.update(zip(lerp(lower, end, phases), reversed(poses)))
    block_stream = load(block)
    replace_frames(block_stream, block_samples, [(start, hold), (lower, end)])
    block_stream.save(target / block.name)
    block_yaml = block.with_suffix('.yaml').read_text()
    if "to: 'brutal_block:lower start'" not in block_yaml:
        block_yaml += (
            "  - from: '*'\n"
            "    to: 'brutal_block:lower start'\n"
            "    easing: sineOut\n"
            "    duration: 0.08\n"
            "    clock: simulation\n"
            "  - from: ''\n"
            "    to: 'brutal_block:lower start'\n"
            "    easing: linear\n"
            "    duration: 0\n"
        )
    (target / block.with_suffix('.yaml').name).write_text(block_yaml)

    # Sprint rush attack (brutal_rush.kf): replaces the staff's wild two-swing
    # flurry with a single explosive, full-body one-handed extended spear lunge.
    # The left hand releases immediately while the right shoulder & outstretched
    # arm throw the spear far forward near the butt grip, hold firmly at full
    # reach, then draw back into the two-handed guard.
    rush_src = folder / 'brutal_rush.kf'
    if rush_src.is_file():
        RUSH_COIL = .115       # snappy forward-leaning coil + immediate left-hand release
        RUSH_DRIVE = .130      # violent outstretched lunge to 'hit2' (at 0.245s)
        RUSH_FOLLOW = .045     # impact punch-through into full straight-arm lock (at 0.290s)
        RUSH_HOLD = .420       # deliberate extended fixation on outstretched right arm (to 0.710s)
        RUSH_RETURN = .440     # controlled withdrawal + smooth left-hand re-catch (to 1.150s)
        rush_hit = RUSH_COIL + RUSH_DRIVE
        rush_hold_start = rush_hit + RUSH_FOLLOW
        rush_hold_end = rush_hold_start + RUSH_HOLD
        rush_stop = rush_hold_end + RUSH_RETURN

        rush_chamber_anchor = np.array((2.6, 0., -2.8)) - drive_axis * 10.5
        rush_target_world = eye + np.array((.7, 132., -.2))
        rush_axis = unit(rush_target_world - (eye + rest + rush_chamber_anchor))
        # Total forward spear travel from chamber: 47.0 units (+36.5u past guard!),
        # driving the right arm to near-full straight extension (~0.95 reach).
        rush_travel = 47.0
        rush_contact_p = .93
        rush_r_slide = -2.5
        rush_end_anchor = rush_chamber_anchor + rush_axis * rush_travel + np.array((-1.8, 0., 1.8))

        def rush_pose(elapsed):
            if elapsed < RUSH_COIL:
                # Snappy coil while surging forward; left hand releases early.
                w = ease(elapsed / RUSH_COIL)
                rel = ease(max(0., (elapsed - RUSH_COIL * .35) / (RUSH_COIL * .65))) * .50
                anchor = eye + rest + rush_chamber_anchor * w
                axis = unit(lerp(drive_axis, rush_axis, w))
                roll_deg = -8. * w
                rot = turn_about(axis, roll_deg) @ rotate_between(contact_item[:3, 1], axis) @ contact_item[:3, :3]
                item = matrix(rot, anchor - lead_station * axis)
                return fitted_grip(item, lead_slide=5.0 * w * (1. - rel), r_clav_yaw=-12. * w,
                                   left_release=rel, r_pronation=1., middle_weight=1. - w)
            if elapsed < rush_hit:
                # Explosive full-body lunge along the locked strike line.
                u = (elapsed - RUSH_COIL) / RUSH_DRIVE
                p = rush_contact_p * (u * u * (2.3 - 1.3 * u))
                rel = min(1., .50 + .50 * ease(min(1., u / .35)))
                lateral = np.array((-1.8, 0., 1.8)) * p
                anchor = eye + rest + rush_chamber_anchor + rush_axis * (rush_travel * p) + lateral
                roll_deg = lerp(-8., 20., p)
                rot = turn_about(rush_axis, roll_deg) @ rotate_between(contact_item[:3, 1], rush_axis) @ contact_item[:3, :3]
                item = matrix(rot, anchor - lead_station * rush_axis)
                return fitted_grip(item, lead_slide=0., r_clav_yaw=lerp(-12., 28., p),
                                   left_release=rel, r_pronation=1. - .15 * p,
                                   r_slide=rush_r_slide * p, r_clav_pitch=-9. * p, middle_weight=0.)
            if elapsed < rush_hold_start:
                # Impact penetration into fully outstretched straight-arm lock.
                u = (elapsed - rush_hit) / RUSH_FOLLOW
                rem = 1. - u
                p = 1. - (1. - rush_contact_p) * rem * rem
                dip = -.75 * np.sin(np.pi * .5 * u)
                lateral = np.array((-1.8, 0., 1.8 + dip)) * p
                anchor = eye + rest + rush_chamber_anchor + rush_axis * (rush_travel * p) + lateral
                roll_deg = lerp(-8., 20., p)
                rot = turn_about(rush_axis, roll_deg) @ rotate_between(contact_item[:3, 1], rush_axis) @ contact_item[:3, :3]
                item = matrix(rot, anchor - lead_station * rush_axis)
                return fitted_grip(item, lead_slide=0., r_clav_yaw=lerp(-12., 28., p),
                                   left_release=1., r_pronation=.85,
                                   r_slide=rush_r_slide * p, r_clav_pitch=-9. * p, middle_weight=0.)
            if elapsed < rush_hold_end:
                # Deliberate fixation at maximum outstretched reach with taut
                # muscular settle.
                u = (elapsed - rush_hold_start) / RUSH_HOLD
                settle = np.array((0., -.40 * ease(u), -.75 + .30 * ease(u) + .12 * np.sin(2. * np.pi * u)))
                anchor = eye + rest + rush_end_anchor + settle
                roll_deg = 20. - 1.5 * ease(u)
                rot = turn_about(rush_axis, roll_deg) @ rotate_between(contact_item[:3, 1], rush_axis) @ contact_item[:3, :3]
                item = matrix(rot, anchor - lead_station * rush_axis)
                return fitted_grip(item, lead_slide=0., r_clav_yaw=28. - 1.5 * ease(u),
                                   left_release=1., r_pronation=.85,
                                   r_slide=rush_r_slide, r_clav_pitch=-9. + 1. * ease(u), middle_weight=0.)
            # Controlled withdrawal back to two-handed guard while left hand
            # rises smoothly to re-catch the shaft.
            u = min(1., (elapsed - rush_hold_end) / RUSH_RETURN)
            w = ease(u)
            catch = ease(max(0., (u - .14) / .72))
            rel = 1. - catch
            start_off = rush_end_anchor + np.array((0., -.40, -.45))
            arc = np.array((.8, 0., -1.4)) * np.sin(np.pi * w)
            anchor = eye + rest + lerp(start_off, np.zeros(3), w) + arc
            axis = unit(lerp(rush_axis, drive_axis, w))
            roll_deg = lerp(18.5, 0., w)
            rot = turn_about(axis, roll_deg) @ rotate_between(contact_item[:3, 1], axis) @ contact_item[:3, :3]
            item = matrix(rot, anchor - lead_station * axis)
            return fitted_grip(item, lead_slide=0., r_clav_yaw=lerp(26.5, 0., w),
                               left_release=rel, r_pronation=.85 + .15 * w,
                               r_slide=rush_r_slide * (1. - w), r_clav_pitch=-8. * (1. - w),
                               middle_weight=ease((u - .35) / .65))

        rush_times = np.linspace(0., rush_stop, int(np.ceil(rush_stop * CHARGED_SAMPLE_RATE)) + 1)
        rush_samples = {float(t): rush_pose(float(t)) for t in rush_times}
        rush_stream = load(rush_src)
        rush_text = keys(rush_stream)
        rush_events = [
            (0., 'brutal_rush: start'),
            (RUSH_COIL, 'brutal_rush: swing'),
            (rush_hit, 'brutal_rush: hit2'),
            (rush_hold_start, 'brutal_rush: hold start'),
            (rush_hold_end, 'brutal_rush: hold end'),
            (rush_stop, 'brutal_rush: stop'),
        ]
        rush_text.keys = np.array(rush_events, dtype=rush_text.keys.dtype)
        replace_frames(rush_stream, rush_samples, [(0., 10.)], stop_time=rush_stop)
        for ctl in rush_stream.root.controllers:
            ctl.start_time = 0.
            ctl.stop_time = rush_stop
        rush_stream.save(target / rush_src.name)
        rush_yaml = (
            "blending_rules:\n"
            "  - from: '*'\n"
            "    to: 'brutal_rush:start'\n"
            "    easing: linear\n"
            "    duration: 0.08\n"
            "    clock: animation\n"
            "  - from: ''\n"
            "    to: 'brutal_rush:start'\n"
            "    easing: linear\n"
            "    duration: 0\n"
        )
        (target / rush_src.with_suffix('.yaml').name).write_text(rush_yaml)

    def gait_pose(phase, mode):
        """Rigid, braced spear carry locked to the stride (no floppy tip whip).

        - walk:   subtle grounded step carry so the spear isn't a frozen statue.
        - run:    athletic braced guard with synced translational stride bounce
                  and tight angular discipline (<= ~1.8 deg).
        - sprint: couched battering-ram carry tucked firmly at the right side,
                  tip aimed steadily forward-low below the crosshair with heavy
                  linear drive and minimal angular wobble.
        """
        stride = 2. * np.pi * phase
        plant = 2. * stride - 1.16 * np.pi
        if mode == 'sprint':
            # Couched ram carry: dropped & tucked firmly into right ribs/hip,
            # rigid forward-low point, heavy rhythmic pump synced to footfalls.
            base_shift = np.array((2.4, -4.1, -3.4))
            travel = base_shift + np.array((
                .85 * np.sin(stride),
                1.35 * np.cos(plant - .25),
                -1.45 * np.cos(plant),
            ))
            yaw = -1.4 + .75 * np.sin(stride)
            pitch = -3.4 - .95 * np.cos(plant)
            roll = -7.5 + 1.1 * np.sin(stride)
            lead_slide = 1.8
            r_clav = -4.0
        elif mode == 'run':
            # Locked combat run: translational stride bounce, very tight angular hold.
            base_shift = np.array((.6, -.6, -1.1))
            travel = base_shift + np.array((
                1.05 * np.sin(stride),
                .75 * np.cos(plant - .2),
                -1.25 * np.cos(plant),
            ))
            yaw = .75 * np.sin(stride)
            pitch = -.6 - .85 * np.cos(plant)
            roll = 1.0 * np.sin(stride)
            lead_slide = .5
            r_clav = -1.0
        else:
            # Subtle, grounded walking rhythm.
            travel = np.array((
                .40 * np.sin(stride),
                .25 * np.cos(plant),
                -.45 * np.cos(plant),
            ))
            yaw = .30 * np.sin(stride)
            pitch = -.30 * np.cos(plant)
            roll = .40 * np.sin(stride)
            lead_slide = 0.
            r_clav = 0.
        rotation = (turn_about((0., 0., 1.), yaw) @ turn_about((1., 0., 0.), pitch)
                    @ turn_about(drive_axis, roll) @ guard_rotation)
        item = matrix(rotation, eye + rest + travel - lead_station * rotation[:, 1])
        return fitted_grip(item, lead_slide=lead_slide, r_clav_yaw=r_clav)

    # Keep the pose of both palms relative to the shaft through the gait.
    # The original trunk and camera tracks retain their motion.
    arm_bones = [name for grasp in grasps.values() for name in (*grasp.names, *grasp.fingers)] + [ITEM]
    for path in sorted(folder.glob('*1h.kf')):
        if not path.stem.startswith(('idle', 'walk', 'run', 'sneak', 'jump', 'brutal_sprint')):
            continue
        gait = load(path)
        sprint = path.stem.startswith('brutal_sprint')
        run = path.stem.startswith('run')
        walk = path.stem.startswith('walk')
        if sprint or run or walk:
            mode = 'sprint' if sprint else ('run' if run else 'walk')
            start_key, stop_key = (path.stem + ': ' + key for key in ('loop start', 'loop stop'))
            source_marks = native_starts(path)
            begin, end = source_marks[start_key], source_marks[stop_key]
            body_gait = body / 'Animations/brutal_firstperson' / path.name if body is not None else None
            if body_gait is not None and body_gait.is_file():
                body_marks = native_starts(body_gait)
                ratio = (body_marks[stop_key] - body_marks[start_key]) / (end - begin)
                if abs(ratio - 1.) > 1e-5:
                    retime_gait(gait, ratio)
                    begin, end = begin * ratio, end * ratio
            times = np.linspace(begin, end, int(np.ceil((end - begin) * RATE)) + 1)
            poses = {}
            for time in times:
                pose = gait_pose((time - begin) / (end - begin), mode)
                poses[float(time)] = {name: pose[name] for name in arm_bones if name in pose}
            replace_frames(gait, poses, [(begin, end)])
        else:
            gait_names = [e.string_data for e in gait.root.extra_datas if isinstance(e, nif.NiStringExtraData)]
            for name, controller in zip(gait_names, gait.root.controllers):
                if name not in arm_bones or name not in guard_local:
                    continue
                for index, field in enumerate((controller.data.rotations, controller.data.translations)):
                    old = field.keys
                    if old is None or not len(old):
                        continue
                    value = matrix_quat(guard_local[name][:3, :3]) if index == 0 else guard_local[name][:3, 3]
                    field.keys = np.column_stack((old[:, 0], np.tile(value, (len(old), 1)))).astype(np.float32)
        gait.save(target / path.name)
        if path.with_suffix('.yaml').exists():
            shutil.copyfile(path.with_suffix('.yaml'), target / path.with_suffix('.yaml').name)
    if body is not None:
        body_footwork(body, target / source.name)
    spear_outputs = {
        path.relative_to(arms).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in sorted(target.iterdir())
    }
    spear_info = {'base': 'brutal_fp_staff', 'jab': 'sliding middle and one-handed high guards',
                  'ready_before_hit': READY_BEFORE_HIT, 'quick_hit': hit, 'quick_stop': length,
                  'middle': MIDDLE, 'high': HIGH, 'chambers': CHAMBERS, 'strikes': STRIKES}
    if manifest_out is not None:
        manifest_out.write_text(json.dumps({'spear': spear_info, 'outputs': spear_outputs}, indent=1) + '\n')
        return
    manifest_path = arms / 'weapon-families-import.json'
    manifest = json.loads(manifest_path.read_text())
    manifest['outputs'].update(spear_outputs)
    manifest['spear'] = spear_info
    manifest_path.write_text(json.dumps(manifest, indent=1) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--arms', type=Path, required=True)
    parser.add_argument('--body', type=Path)
    parser.add_argument('--manifest-out', type=Path)
    args = parser.parse_args()
    build(args.arms, args.body, args.manifest_out)
