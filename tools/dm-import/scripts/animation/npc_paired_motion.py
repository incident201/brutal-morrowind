"""Choreography in actor space for the five NPC melee sets.

A beat describes the prop, not independent arm rotations. The actual wrists,
elbows and fingers are baked against the game's third-person skeleton at import.
X points right, Y forward, Z up. The handle origin is relative to the ribs,
the edge is +X in weapon space, and the striking end is +Y.
"""
from typing import NamedTuple

import numpy as np


class Beat(NamedTuple):
    x: float
    y: float
    z: float
    heading: float
    elevation: float
    edge: float
    turn: float = 0.      # chest lead, in degrees toward the actor's right
    lean: float = 0.
    right: float = -1.    # palm centres along the handle
    left: float = -9.
    extend: float = 0.    # carry the grip out at arm's length
    tuck: float = 0.      # bend the elbows below a high grip


# The supporting hand is further down the haft. A polearm is carried
# across the front of the body with room for its long butt past the hip.
READY = {
    'claymore': Beat(9, 24, -5, -29, 49, 78, -8),
    'axe': Beat(16, 18, -1, 41, 58, 60, 12, 5, 6, -11),
    'hammer': Beat(14, 14, 1, 49, 64, 51, 12, 3, 5, -10),
    'spear': Beat(-8, 23, -6, 12, 8, 38, -26, 6, 3, -21),
    'staff': Beat(5, 21, -2, 55, 34, 30, -15, 3, 6, -20),
}

# Meet the blow in front of the ribs. Close grips defend with the strong
# end of the blade or haft, polearms with the shaft between the palms.
# Bring the off-hand elbow down and leave room for both elbows to yield.
BRACE = {
    'claymore': Beat(-7, 25, -6, 73, 46, 34, -12, 4),
    'axe': Beat(-3, 26, -5, 65, 40, 64, -8, 6, 6, -11),
    'hammer': Beat(-4, 25, -5, 70, 50, 56, -6, 7, 5, -10),
    'spear': Beat(8, 28, 2, 78, 13, 44, -15, 5, 3, -21),
    'staff': Beat(6, 27, 4, 79, 23, 38, -9, 3, 6, -20),
}


def guard(family, raise_time, settle, end):
    ready, brace = READY[family], BRACE[family]
    # The incoming blend already carries the first part of the raise.
    # Catch the weight, then let the shoulders breathe without opening
    # either hand. A long haft needs less angular travel at the tip.
    wide = family in ('spear', 'staff')
    lift = 3. if wide else 5.
    load = brace._replace(y=brace.y+1.6, z=brace.z+2.4, elevation=brace.elevation+lift,
                          turn=brace.turn-4., lean=brace.lean+3.)
    yield_back = brace._replace(x=brace.x-1.6, y=brace.y-1., z=brace.z-1.5,
                                heading=brace.heading-3., elevation=brace.elevation-lift,
                                turn=brace.turn+3., lean=brace.lean-2.)
    shift = brace._replace(x=brace.x+1.2, y=brace.y+.75, z=brace.z+1.,
                           heading=brace.heading+2., elevation=brace.elevation+lift*.5,
                           turn=brace.turn-2., lean=brace.lean+1.)
    span = end-settle
    return [(0., Beat(*(.7*np.array(ready)+.3*np.array(load)))), (raise_time, load),
            (settle, brace), (settle+span*.39, yield_back), (settle+span*.78, shift), (end, brace)]


# Windup, travel to contact and recovery in animation seconds. Normal
# attacks also use the weapon's speed and the engine's windup fraction.
TEMPO = {
    'claymore': ((.46, .22, .61), (.48, .23, .62), (.36, .21, .53)),
    'axe':      ((.52, .23, .67), (.48, .25, .65), (.35, .19, .53)),
    'hammer':   ((.57, .26, .76), (.54, .28, .74), (.40, .22, .61)),
    'spear':    ((.44, .23, .53), (.42, .22, .57), (.33, .18, .49)),
    'staff':    ((.39, .21, .49), (.37, .22, .54), (.30, .18, .48)),
}


def sample(times, points):
    """Shape-preserving cubic. Keep velocity through the hit and stop at reversals."""
    knots, values = zip(*points)
    x, y = np.asarray(knots, float), np.asarray(values, float)
    width = np.diff(x)[:, None]
    if np.any(width <= 0):
        raise ValueError(f'Unordered motion beats: {knots}')
    slope = np.diff(y, axis=0) / width
    tangent = np.zeros_like(y)
    a, b = slope[:-1], slope[1:]
    np.divide(2*a*b, a+b, out=tangent[1:-1], where=a*b > 0)
    i = np.clip(np.searchsorted(x, times) - 1, 0, len(x)-2)
    u = np.clip((times[:, None] - x[i, None]) / width[i], 0, 1)
    return (y[i] + u*u*(3-2*u)*(y[i+1]-y[i])
            + width[i]*u*(1-u)*((1-u)*tangent[i]-u*tangent[i+1]))


def left_overhand(family):
    """Raise past the left shoulder with the right hand still leading."""
    if family == 'claymore':
        # Scoop the pommel across the chest, clear the brow with the
        # crossed forearms and uncross into a long cut past the right knee.
        return (Beat(-12, 24, 15, -32, 71, 68, -29, -1, tuck=.5),
                Beat(-14, 11, 46, 50, 154, 76, -48, -9, tuck=.4),
                Beat(-10, 30, 28, -19, 75, 66, -13, 6),
                Beat(2, 36, 2, 3, -4, 73, 26, 19, extend=.3),
                Beat(17, 26, -16, 43, -37, 71, 52, 24),
                Beat(15, 20, -8, 21, 14, 75, 18, 11))
    if family == 'axe':
        # Lift the head out on the left. Draw the butt toward the belt
        # as the top hand slides back, then let the edge bite down.
        return (Beat(-12, 23, 12, -54, 60, 75, -32, 3, 5, -11, tuck=.3),
                Beat(-19, 16, 48, 34, 164, 65, -48, -9, 8, -11),
                Beat(-19, 27, 21, -48, 54, 52, -26, 6, 6, -11),
                Beat(2, 37, 1, 3, -3, 54, 24, 20, -1, -11),
                Beat(22, 18, -14, 66, -46, 62, 54, 27, -1, -11),
                Beat(18, 19, -10, 46, -8, 66, 27, 16, 5, -11))
    # Lift beside the left shoulder with the right hand nearer the head
    # of the hammer. Keep the haft steep so the forearms stay apart.
    # Draw the lower hand down first, then let the head fall through.
    return (Beat(-7, 23, 16, -24, 69, 72, -22, 1, 6, -11, tuck=.3),
            Beat(-15, 2, 50, 38, 127, 81, -14, -14, 6, -10),
            Beat(-6, 29, 30, 8, 78, 87, 1, 8, 5, -11),
            Beat(1, 34, 2, 1, -5, 85, 19, 27, 0, -11),
            Beat(6, 26, -24, 9, -55, 89, 28, 41, -1, -11),
            Beat(13, 21, -15, 22, -24, 74, 16, 25, 5, -11))


def overhand(family):
    """Gather, peak, release, hit, overshoot, lift out of the follow-through."""
    if family == 'spear':
        # Hook down with the head of a halberd. A plain spear uses thrusts preferentially.
        return (Beat(5, 21, 1, 42, 30, 65, -12, 0, 4, -20),
                Beat(7, 17, 15, 27, 51, 82, 10, -5, 6, -21),
                Beat(2, 24, 16, 16, 39, 84, -5, 1, 4, -22),
                Beat(-8, 32, 3, 7, -6, 95, -30, 12, -3, -24),
                Beat(-10, 31, -7, 2, -22, 107, -32, 15, -3, -23),
                Beat(-9, 21, -12, 18, -5, 69, -24, 8, 2, -21))
    if family == 'staff':
        return (Beat(9, 21, 5, 61, 43, 50, 12, 2, 6, -18),
                Beat(14, 18, 12, 65, 58, 62, 20, -6, 5, -18),
                Beat(1, 26, 16, 32, 46, 70, 8, 5, 2, -19),
                Beat(-10, 34, 2, 9, -3, 91, -24, 9, -1, -21),
                Beat(-12, 31, -8, -6, -25, 99, -34, 12, 1, -20),
                Beat(0, 22, -9, 14, -2, 44, -15, 7, 4, -19))
    if family == 'claymore':
        # Close hands over the crown. Fold the point back, then send
        # the edge through the target and past the forward knee.
        return (Beat(15, 16, 21, -19, 86, 85, 23, -5),
                Beat(10, 4, 44, -43, 161, 98, 39, -12),
                Beat(6, 27, 32, -12, 88, 98, 2, 4),
                Beat(1, 39, 3, -2, -3, 94, -24, 21),
                Beat(-11, 29, -19, -31, -42, 106, -45, 28),
                Beat(-10, 22, -15, -38, -7, 94, -29, 13))
    if family == 'axe':
        # Load outside the right shoulder and let the upper hand run
        # down the haft as the head crosses towards the other thigh.
        return (Beat(24, 11, 12, 22, 75, 68, 34, -1, 7, -11),
                Beat(24, 1, 36, -34, 148, 115, 64, -9, 8, -11),
                Beat(16, 26, 22, 42, 59, 129, 22, 7, 4, -11),
                Beat(-1, 38, 2, -2, -4, 126, -26, 22, -1, -11),
                Beat(-20, 20, -17, -61, -42, 117, -56, 32, -1, -11),
                Beat(-11, 21, -13, -38, -18, 98, -32, 19, 3, -11))
    # Lift the hammer with a wide grip. Drop straight down and sit
    # into the blow before levering the heavy head back off the ground.
    return (Beat(17, 15, 19, 48, 76, 62, 16, -8, 8, -11),
            Beat(6, 6, 43, -61, 164, 113, 26, -16, 11, -11),
            Beat(3, 23, 33, -14, 95, 98, -3, 8, 8, -11),
            Beat(0, 34, 3, 0, -6, 90, -15, 29, -1, -11),
            Beat(-3, 28, -22, -3, -52, 94, -22, 43, -1, -11),
            Beat(6, 23, -19, 12, -32, 82, -4, 26, 4, -11))


def backhand(family):
    """Fold across the body and open with the left shoulder and elbow."""
    if family == 'claymore':
        # Keep the pommel forward as the point wraps behind the left
        # shoulder. Extend out of the crossed guard, finish on the right.
        return (Beat(-15, 25, 9, -88, 39, 43, -32, 1, tuck=.3),
                Beat(-34, -3, 17, -215, 4, 8, -87, -5, tuck=1.),
                Beat(-32, 31, 8, -90, 7, 8, -43, 3, extend=.8),
                Beat(1, 40, 4, 1, 5, 8, 22, 8, extend=.65),
                Beat(44, 19, 6, 97, 0, 8, 80, 7, extend=1.),
                Beat(29, 19, 6, 81, 1, 54, 42, 4, extend=.5))
    if family == 'axe':
        # Draw across with a short bottom-hand lever. Keep the high
        # elbow in front of the face until the axe clears the shoulder.
        return (Beat(-15, 24, 4, -68, 43, 49, -30, 3, 5, -11),
                Beat(-26, 14, 12, -139, 34, 31, -65, -7, 8, -11),
                Beat(-24, 29, 6, -77, 19, 31, -31, 7, 5, -11),
                Beat(2, 38, 1, 3, -2, 31, 24, 15, 0, -11),
                Beat(24, 19, -10, 82, -30, 31, 65, 21, 0, -11),
                Beat(15, 24, -6, 38, -7, 57, 26, 11, 4, -11))
    # Sink into the left hip. The bottom hand pushes out before the
    # head comes up on the right, with a wider grip to brake the swing.
    return (Beat(-17, 26, -12, -85, 10, 20, -31, 12, 6, -11),
            Beat(-26, 12, -15, -128, -25, -18, -66, 16, 8, -11),
            Beat(-25, 27, -9, -76, -15, -18, -32, 19, 5, -11),
            Beat(1, 37, -2, 1, 3, -18, 27, 12, -1, -11),
            Beat(28, 20, 15, 99, 29, -18, 71, -6, 3, -11),
            Beat(19, 19, 8, 71, 37, 27, 41, 2, 7, -11))


def cut(family, reverse=False):
    """A wide cut from the right, or the return cut from the opposite shoulder."""
    if family in ('spear', 'staff'):
        # Sweep with the head; on a reverse sweep strike with the butt.
        # At contact the striking end points at the target, with the other
        # end passing the outside of the hip.
        if reverse:
            return (Beat(7, 23, 1, 84, 16, 11, -7, 2, 6, -16),
                    Beat(5, 22, 3, 83, 9, 6, -36, -4, 8, -15),
                    Beat(12, 24, 4, 119, 8, 8, -15, 5, 9, -15),
                    Beat(11, 33, 1, 169, 1, 12, 29, 11, 14, -5),
                    Beat(9, 30, -5, 181, 9, 15, 32, 13, 14, -5),
                    Beat(10, 23, -8, 114, 18, 19, 16, 8, 9, -14))
        return (Beat(6, 21, -1, 67, 16, 12, 6, 2, 5, -18),
                Beat(9, 18, 2, 106, 20, 6, 34, -3, 7, -15),
                Beat(5, 27, 4, 58, 12, 12, 12, 3, 4, -18),
                Beat(-9, 34, 1, 8, -2, 27, -29, 11, -2, -22),
                Beat(-11, 32, -6, -4, -14, 44, -36, 12, -3, -23),
                Beat(-8, 24, -10, 21, -3, 30, -25, 9, 4, -20))
    if reverse:
        return backhand(family)
    if family == 'claymore':
        # Wrap around the shoulder, then unwind in a flat arc all
        # the way to the far side. Keep the point up on the exit.
        return (Beat(18, 22, 8, 93, 43, 123.5, 29, 0),
                Beat(34, -3, 17, 215, 4, 172, 78, -5, tuck=1.),
                Beat(32, 30, 7, 94, 3, 172, 40, 4, extend=.55),
                Beat(-1, 40, 3, -2, 0, 172, -19, 7, extend=.52),
                Beat(-44, 18, 5, -91, 3, 172, -72, 10, extend=1.),
                Beat(-32, 20, 2, -91, 7, 125, -60, 6, extend=.6))
    if family == 'axe':
        # Shorter descending hook. Set the cutting edge into the arc
        # early and carry the head low past the opposite hip.
        return (Beat(21, 15, 3, 71, 51, 107, 32, 1, 6, -11),
                Beat(26, 2, 12, 139, 34, 149, 65, -7, 8, -11),
                Beat(21, 27, 8, 71, 22, 149, 23, 8, 4, -11),
                Beat(-1, 38, 0, -2, -3, 149, -25, 18, -1, -11),
                Beat(-21, 21, -13, -77, -34, 149, -61, 26, -1, -11),
                Beat(-11, 25, -10, -47, -16, 110.5, -31, 14, 3, -11))
    # Start below the waist. Rise across the target and absorb the
    # momentum by catching the head high on the far side.
    return (Beat(21, 17, -8, 73, 15, 128, 31, 12, 6, -11),
            Beat(25, 9, -12, 124, -22, 198, 64, 15, 8, -11),
            Beat(22, 25, -8, 74, -12, 198, 26, 17, 4, -11),
            Beat(-1, 38, -2, -1, 2, 198, -28, 12, -1, -11),
            Beat(-24, 17, 12, -93, 26, 198, -74, -3, 1, -11),
            Beat(-16, 21, 10, -64, 34, 133, -49, 2, 6, -11))


def thrust(family):
    # Line up the point during the gather. Pull it straight back with
    # the hips, drive through the plant and withdraw on the same line.
    if family == 'claymore':
        return (Beat(4, 25, -5, -3, 5, 85, 2, 0),
                Beat(4, 14, -8, -3, 4, 87, 8, -8),
                Beat(2, 27, -4, -2, 3, 88, -3, 7),
                Beat(1, 39, 2, -1, 2, 93, -20, 22),
                Beat(0, 40, 2, 0, 1, 93, -23, 25),
                Beat(2, 20, -7, -2, 5, 82, -4, 10))
    if family in ('spear', 'staff'):
        # A long thrust slides the spear through the leading hand. Leave
        # enough wood behind the other fist even on a short iron halberd.
        slide = 11 if family == 'spear' else 0
        return (Beat(-5, 22, -5, 23, 8, 32, -14, 1, 3, -21),
                Beat(-12, 14, -10, 14, 9, 31, -1, -4, 8, -16),
                Beat(-9, 24, -6, 13, 6, 34, -15, 3, 4, -19),
                Beat(-8 - slide*.16, 43 + slide, -1, 9, 3, 39, -33, 16, -8 - slide, -28 - slide),
                Beat(-9 - slide*.16, 45 + slide, -1, 9, 3, 38, -34, 17, -9 - slide, -29 - slide),
                Beat(-12, 22, -7, 15, 6, 34, -16, 8, 4, -18))
    if family == 'axe':
        # A low jab with the top of the axe, guiding the haft up to the ribs.
        return (Beat(5, 25, -9, -3, 7, 74, 6, 5, 6, -11),
                Beat(5, 17, -14, -4, 9, 78, 11, -3, 8, -11),
                Beat(3, 26, -8, -2, 6, 81, -2, 8, 6, -11),
                Beat(1, 36, 0, -1, 5, 84, -19, 19, 2, -11),
                Beat(0, 37, 2, 0, 6, 89, -23, 21, 2, -11),
                Beat(3, 23, -9, -2, 9, 74, -3, 11, 6, -11))
    # Brace with a wide grip and shove the hammer head out from the chest.
    return (Beat(3, 25, 4, -2, 4, 67, 4, 3, 8, -11),
            Beat(3, 18, 3, -2, 0, 74, 6, -9, 10, -11),
            Beat(2, 26, 3, -1, 0, 81, -4, 9, 8, -11),
            Beat(0, 34, 2, 0, 0, 88, -17, 24, 4, -11),
            Beat(0, 35, -1, 0, -3, 93, -20, 28, 4, -11),
            Beat(4, 22, -6, -2, 3, 73, -6, 16, 7, -11))


def stroke(family, kind, wind, contact, end, reverse=False, wounded=False):
    ready = READY[family]
    if kind == 'chop':
        poses = left_overhand(family) if reverse else overhand(family)
    elif kind == 'slash':
        poses = cut(family, reverse)
    else:
        poses = thrust(family)
    gather, peak, drive, hit, over, recover = poses
    hang = .51 if family == 'hammer' else .38
    if wounded:
        ready = injured(family)
        peak = peak._replace(z=peak.z*.8-3, turn=peak.turn*.7)
    # A backhand gathers across the chest first and opens up earlier.
    cross = reverse and family in ('claymore', 'axe', 'hammer')
    return [(0, ready), (wind*(.42 if cross else .48), gather), (wind, peak),
            (wind + (contact-wind)*(.50 if cross else .54), drive), (contact, hit),
            (contact + (end-contact)*(.16 if kind == 'thrust' else .25), over),
            (contact + (end-contact)*(hang+.13), recover), (end, ready)]


def injured(family):
    base = READY[family]
    return base._replace(z=base.z-7, elevation=base.elevation-17, lean=15, turn=base.turn+9)


def carry(family, group, length, wounded=False):
    home = injured(family) if wounded else READY[family]
    run = group.startswith('run')
    if run:
        home = home._replace(y=home.y-4, z=home.z-5, elevation=home.elevation+10, lean=11)
    cycle = []
    for i in range(9):
        phase = i*np.pi/4
        bob = np.sin(2*phase) if not group.startswith('idle') else np.sin(phase)*.48
        sway = np.cos(phase) * (3 if run else 1.3)
        cycle.append((i*length/8, home._replace(x=home.x+sway, y=home.y-.5*bob,
                      z=home.z+1.35*bob, turn=home.turn+1.6*sway,
                      heading=home.heading+.9*sway, elevation=home.elevation+3*bob)))
    return cycle


def draw(family, length, reverse):
    home = READY[family]
    long = family in ('spear', 'staff')
    poses = [(0., Beat(19, 10, -23, 45, -30, 70, 5, 5, home.right, home.left)),
             (.29, Beat(17, 11, 20, 27, 123, 80, 14, -7, home.right, home.left)),
             (.48, Beat(17, 14, 26, 32, 108, 72, 11, -4, home.right, home.left)),
             (.68, Beat(16, 24, 11, 35, 49 if long else 74, 57, 3, 2, home.right, home.left)),
             (1., home)]
    if reverse:
        poses = [(1-t, p) for t, p in reversed(poses)]
    return [(t*length, p) for t, p in poses]


def rising():
    """Unwind from the right hip with the leading end of a quarterstaff."""
    return (Beat(6, 23, -8, 61, 8, 15, 2, 4, 5, -17),
            Beat(8, 22, -13, 72, -21, -16, 23, 12, 4, -16),
            Beat(0, 29, -11, 42, -19, -12, -3, 10, 2, -17),
            Beat(-10, 35, -4, 9, 3, 19, -26, 3, -3, -21),
            Beat(-8, 32, 6, 8, 33, 54, -32, -4, -1, -21),
            Beat(-3, 24, 4, 26, 51, 53, -20, -1, 3, -19))


def check(family, hit, end):
    """Strike at close range with the pommel, haft, or butt of a polearm."""
    home = READY[family]
    if family in ('spear', 'staff'):
        back = cut(family, True)
        return [(0., home), (hit*.43, back[1]), (hit*.73, back[2]),
                (hit, back[3]._replace(y=27, right=10, left=-9)),
                (hit+.13, back[4]._replace(y=27, right=10, left=-9)),
                (hit+(end-hit)*.54, back[5]), (end, home)]
    blade = family == 'claymore'
    brace = Beat(12, 19, 3, 57, 91 if blade else 57, 69, 13, -2, home.right, home.left)
    strike = Beat(3, 37, 6, 72 if blade else 96, 123 if blade else 14, 85 if blade else 7,
                  -20, 12, -1 if blade else 10, home.left)
    return [(0., home), (hit*.48, brace), (hit, strike),
            (hit+.085, strike._replace(y=38, lean=15)),
            (hit+(end-hit)*.55, brace._replace(z=-3, y=23, lean=6)), (end, home)]


def combo(family, first, second, end):
    """Don't return to idle between impacts. The first recovery loads the second."""
    home = READY[family]
    if family == 'spear':
        gather, peak, drive, hit, over, recover = thrust(family)
        return [(0., home), (.14, gather), (first-.18, peak),
                (first, hit._replace(y=35, z=4, right=-2, left=-22, lean=8)),
                (first+.08, over._replace(y=35, z=3, right=-2, left=-22, lean=8)),
                (second-.21, peak._replace(y=19, z=-12, lean=1)),
                (second-.1, drive), (second, hit), (second+.12, over),
                (second+.49, recover), (end, home)]
    gather, peak, drive, hit, _, _ = cut(family)
    _, back, return_drive, second_hit, over, recover = cut(family, True)
    if family == 'claymore':
        # The back edge cuts on the return. No half-turn of the hilt.
        gather = gather._replace(heading=61)
        peak = peak._replace(x=27, y=12, z=15, heading=129, turn=56)
        drive = drive._replace(x=23, y=26, z=9, heading=86, elevation=7, turn=26, lean=6)
        back = back._replace(x=-11, y=24, z=3, heading=-70, elevation=-16, edge=hit.edge)
        return_drive = return_drive._replace(x=-10, y=29, z=-2, heading=-38, elevation=-8, edge=hit.edge)
        second_hit = second_hit._replace(edge=hit.edge, elevation=6)
        over = over._replace(edge=hit.edge, z=3, elevation=14)
        recover = gather
    else:
        # Keep the shaft clear of the body while changing ends.
        peak = peak._replace(heading=85)
        back = back._replace(heading=72, z=-3)
        return_drive = return_drive._replace(heading=117)
    return [(0., home), (.17, gather), (first-.23, peak), (first-.115, drive),
            (first, hit), (first+.23, back), (second-.12, return_drive),
            (second, second_hit), (second+.18, over), (second+.52, recover), (end, home)]


def kick(family, hit, end):
    """Counterbalance the extended leg with the weapon outside the knee."""
    home = READY[family]
    brace = home._replace(x=14, y=18, z=2, heading=64, elevation=52, lean=-10, turn=14)
    return [(0., home), (hit*.58, brace._replace(z=-1, lean=-3)),
            (hit, brace), (hit+.14, brace._replace(z=4, turn=17)), (end, home)]


def kick_swing(family, heel, hit, end):
    home = READY[family]
    gather, peak, drive, contact, over, recover = overhand(family)
    return [(0., home), (.27, gather._replace(lean=-5)),
            (heel, gather._replace(lean=-13, turn=18)), (.72, gather),
            (hit-.29, peak), (hit-.135, drive), (hit, contact),
            (hit+.19, over), (hit+.44, recover), (end, home)]


def attack(family, move, marks):
    """Match the plant, launch and swing keys of the lower-body performance."""
    home = READY[family]
    end = marks['stop']
    if move == 'attack_fast':
        return combo(family, marks['hit1'], marks['hit2'], end), 'thrust' if family == 'spear' else 'slash'
    hit = marks['hit']
    if move == 'shoulder_bash':
        # Tuck the common grip down beside the right hip. Both hands
        # remain on the weapon as the left shoulder comes around.
        brace = home._replace(x=17, y=12, z=-12, heading=64, elevation=38, turn=68, lean=36)
        return [(0., home), (.15, home._replace(turn=9, lean=4)),
                (hit+.02, brace), (hit+.14, brace._replace(z=-14, turn=64, lean=32)),
                (.85, home._replace(turn=23, lean=10)), (end, home)], None
    if move == 'kick':
        return kick(family, hit, end), None
    if move == 'kick_swing':
        return kick_swing(family, marks['kick'], hit, end), 'chop'
    if move == 'weapon_check':
        return check(family, hit, end), None

    reverse = family != 'spear' and move in ('attack_right', 'dodgestrike_left', 'weapon_counter')
    if move == 'attack_jump' or (family in ('axe', 'hammer')
                                 and move in ('attack_long', 'weapon_counter')):
        kind = 'chop'
    elif (move == 'retreat_thrust' or family == 'spear' and move != 'attack_right'
          or family in ('claymore', 'staff') and move == 'attack_long'):
        kind = 'thrust'
    else:
        kind = 'slash'
    wind = min(marks['swing'], hit - (.19 if kind == 'thrust' else .26))
    beats = stroke(family, kind, wind, hit, end, reverse)
    if family == 'staff' and move in ('attack_right', 'weapon_counter'):
        poses = rising()
        beats[1:-1] = [(t, pose) for (t, _), pose in zip(beats[1:-1], poses)]
    elif move == 'attack_jump':
        # Load before taking off. The landing frame stays on the physics
        # clock and the blow comes down only after the feet have arrived.
        beats[2] = (marks['takeoff'], beats[2][1])
        beats[3] = (marks['swing']+.03, beats[3][1])
    elif move == 'retreat_thrust':
        beats[2] = (wind, beats[2][1]._replace(lean=-10))
        beats[4] = (hit, beats[4][1]._replace(lean=7))
    elif move == 'weapon_counter':
        # Begin in a high cover and riposte from there after a real parry.
        beats[0] = (0., home._replace(z=6, y=27, elevation=59, turn=0))
        lift = beats[1][1]
        beats[1] = (wind*.5, lift._replace(y=21, z=12) if kind == 'chop' else lift._replace(z=7))
    return beats, kind


def evade(family, name, end):
    home = READY[family]
    side = -1 if name == 'dodge_left' else 1 if name == 'dodge_right' else 0
    tuck = home._replace(x=home.x*.75-side*3, y=home.y-2, z=home.z-3,
                         heading=home.heading-side*9, elevation=home.elevation+13,
                         lean=13 if side else -7, turn=home.turn+side*13)
    return [(0., home), (end*.29, tuck), (end*.54, tuck._replace(lean=tuck.lean*.6, z=tuck.z+2)), (end, home)]


def recoil(family, name, end):
    home = READY[family]
    broken = name == 'brutal_parrybroken'
    side = -1 if name.endswith(('2', '4')) or '_right' in name else 1
    recoil = home._replace(x=home.x+side*4, z=home.z+(8 if broken else 3), y=home.y+2,
                           heading=home.heading+side*14, lean=-10, turn=home.turn+side*14,
                           elevation=home.elevation+(21 if broken else 9))
    return [(0., home), (end*.24, recoil), (end*.56, recoil._replace(z=home.z-5, lean=10)),
            (end, home)]


def footwork(t, family, kind, wind, hit, end, wounded=False, reverse=False):
    """Stationary attacks need an actual plant and a recoverable stance.

    The guard's moving attack clips exchange feet while travelling a full
    stride. Keeping those legs on a stationary actor would drag both soles
    through the floor. Anchor the support foot. Load it before stepping,
    then bring the other foot down just ahead of contact. The rear leg
    comes through on a heavy downward strike or long polearm thrust.
    """
    heavy = family in ('axe', 'hammer')
    sweep = family == 'claymore' and kind == 'slash'
    if sweep or (heavy and kind == 'chop'):
        # Step through with the cutting shoulder on a forehand.
        # The return is led by the left foot already in front.
        passing = right = not reverse
    else:
        passing = kind == 'thrust' and family in ('spear', 'staff')
        right = passing or reverse
    right = right and not wounded
    side = 1 if right else -1
    swing = family in ('claymore', 'axe', 'hammer') and kind in ('chop', 'slash', 'thrust')
    if swing:
        # The sword steps into a long point. The axe passes with the
        # cutting shoulder. The hammer drops deepest on the downstroke
        # but drives up from bent knees on a sweep.
        stride, load, drive, depth = {
            'claymore': {'chop': (18., 5., 13., 9.), 'slash': (40. if passing else 18., 7., 10., 9.),
                         'thrust': (23., 6., 15., 11.)},
            'axe': {'chop': (36., 7., 14., 12.), 'slash': (17., 7., 12., 10.), 'thrust': (17., 5., 12., 9.)},
            'hammer': {'chop': (38., 6., 15., 16.), 'slash': (19., 8., 13., 6.), 'thrust': (15., 5., 12., 10.)},
        }[family][kind]
        if reverse and kind == 'chop':
            stride = 18. if heavy else 28.
    else:
        stride = 33. if passing else 19. if kind == 'thrust' else 14. if kind == 'chop' else 11.
        load = 6. if heavy else 4.
        drive = 14. if kind == 'thrust' else 11. if kind == 'chop' else 8.
        depth = 11. if heavy else 8. if kind == 'thrust' else 6.
    if wounded:
        stride, load, drive, depth = 7., 2.5, 5., 5.
    lag = end-hit
    plant = hit - min(.065, (hit-wind)*.3)
    back = hit+lag*(.32 if passing else .42)
    settle = hit+lag*.93
    if swing:
        lift = wind*(.56 if passing else .74)
        squat = load*1.35 if family == 'hammer' and kind == 'slash' else load*.68
        coil = (-side*load*.8, -load, -squat)
        step = (-side*load, -.6*load, -squat)
    else:
        lift = wind*(.48 if passing else .68)
        coil = (-side*load*.64, -1.5, -load*.68)
        step = (-side*load, 1., -load*.74)
    # Relative translation of the pelvis, step progress and toe clearance.
    shift = sample(t, [
        (0., (0., 0., 0., 0., 0.)),
        (lift, (*coil, 0., 0.)),
        (lift+(plant-lift)*.47, (*step, .44, min(8., stride*.4))),
        (plant, (side*1.5, drive*.72, -depth*.7, 1., 0.)),
        (hit+lag*.16, (side*load, drive, -depth, 1., 0.)),
        (back, (side*load*.48, drive*.84, -depth*.93, 1., 0.)),
        ((back+settle)*.5, (-side*load*.5, drive*.31, -load, .48, min(6., stride*.32))),
        (settle, (0., 0., -.6, 0., 0.)),
        (end, (0., 0., 0., 0., 0.)),
    ])
    pelvis = shift[:, :3]
    if swing and kind == 'thrust':
        # Keep the drive on the centre line between the feet.
        pelvis[:, 0] *= .35
    travel = shift[:, 3]
    width = min(stride*.26, 10.) if sweep else min(stride*.17, 3.)
    foot = np.stack((travel*side*width, travel*stride, shift[:, 4]), axis=1)
    return 'R' if right else 'L', pelvis, foot, travel
