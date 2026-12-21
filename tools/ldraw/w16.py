"""Generate and check the war rig's W16: two V8s side by side, each hanging on its crank and leaning
away from the other onto a stop, with intake trumpets and a header out of every head.

Usage: python tools/ldraw/w16.py [--ldraw PATH] [--out models/engine] [--skip-gif] [--quick]

- The crank runs along x, built from the classic engine parts: a crankshaft end (2853) at each end
  and three centres (2854) between, so the four pins alternate half a turn.
- The banks lean 53.13 degrees either side of upright (a wide 106 degree V): with the 3-4-5
  triangle the inner bank axles and the frame land on the stud grid.
- Two rods share each pin, one per bank, as in a real V8, so each bank is a solid row of four
  cylinders. The pair of cylinders on a pin clear each other by 5 LDU at this angle (pair_gap()); at
  90 degrees their base lugs overlap. A 74 degree V (the other 3-4-5 angle) fails too: each bank's
  inner axle cuts about 3 LDU into the other bank's base lugs.
- Each bank's cylinders (2850b) are threaded on two 10L axles through their base holes. At each end
  a trapezoid end frame (6614, Kevin's) sits on the main shaft by its bottom bar's centre hole; its
  top corners take the inner bank axles and its bottom corners the outer ones, on the 3-4-5 line,
  which fixes the banks at 53.13 degrees.
- Trumpets (Kevin's design): three 2x2x2 cones (3942b), each on the bar of a half pin with bar
  (61184) in holes 1, 3 and 5 of a 5L bar, and extended by a 2x2 round brick. Blue 3L pins in
  holes 2 and 4 run back through a 3L bar into a T-liftarm's crossbar; a 2L pin joins the 3L bar's
  centre to it. The T's stem tip is pinned to the rear end frame's top bar, and a bar standing on
  the main shaft behind it holds the stem square.
- Headers: a 45 degree curved pipe (7324) pressed onto one of each head's four top studs (its end
  has a stud-sized recess), raked back. The banks that face the other V8 use the front studs of one
  V8 and the rear studs of the other, so the two rows interleave.
- W16 (Kevin's choice): the cranks are 4L apart. Each V8's main shafts turn in round holes in a 9L
  crossbar at each end, pinned across the tops of two legs on the tractor's frame rods, so the whole
  V8 is free to swing about its crank. Each leans far out, so the two middle banks stand nearly
  upright side by side, until its end frames land on a stop axle through the legs: at 46.5 degrees
  by the box check (rest_angle()); it is modelled at 46. Below 37.5 degrees the two V8s would hit
  each other (clear_angle()). Three 16T gears (a crank, an idler, a crank), inside the front crossbar, keep them in step.

Geometry from the LDraw part files, in LDU: crank throw 10; rod 40 between the crank pin and the
small-end ball; piston crown 16 above the ball; cylinder origin (bore top) 66 from the crank axis
at top dead centre, so the base holes, 26 below the origin, sit 40 (2L) from the crank axis.

Coordinates are the tractor's: x forward, y down, z to the left, in studs. s runs along the cranks
from the first pin: x = X0 + s.

Collision check: an axle may overlap a part only along one of that part's holes (HOLES).
"""

import argparse
from pathlib import Path

import numpy as np

import crab_walk_rig as rig
import front_axle as fa
import front_corner as fc
import gearboxes as gb
import tractor as tr

L = rig.L
CRANK_Y = -8  # L, both crank axes
CRANKS = (-2, 2)  # L, z of the right and left cranks: as close as the leaning V8s allow
RODS_Z = 4  # L, the tractor's upper frame rods are at z = +-4
DRIVEN = CRANKS[0]  # the crank the engine motor drives, by a chain from the right front fender
X0 = -9  # L, x of the first crank pin: the engine's front legs at x 2.5, where the frame rods end
PINS = tuple(range(0, 8, 2))  # s of the four pins; each carries a rod from both banks
FRONT = PINS[-1]  # s of the last pin: the front end of the engine is built from it
THROW, ROD, CROWN, DECK, LUG = 10.0, 40.0, 16.0, 66.0, 26.0  # LDU, see the module notes
X = np.array([1.0, 0, 0])
# Bank directions (x, y, z): u outward along the bore, t across it, away from the V's valley.
BANKS = {"L": (np.array([0, -0.6, 0.8]), np.array([0, 0.8, 0.6])),
         "R": (np.array([0, -0.6, -0.8]), np.array([0, 0.8, -0.6]))}
ENDS = (-1.5, FRONT + 1.5)  # s of the trapezoid end frames (6614), just outside the cylinders
BANK_Y = -10  # L, the inner bank axles: the end frame's top bar
PIPE, CYLINDER, BLOCK, CRANK, TRUMPET = 484, rig.GRAY, fc.DARK, rig.BLACK, rig.RED
rig.RGB[484] = (169, 85, 0)
rig.RGB.setdefault(72, (99, 95, 98))

AXLE = {2: "3704", 3: "4519", 4: "3705", 5: "32073", 6: "3706", 7: "44294", 8: "3707", 9: "60485",
        10: "3737", 11: "23948", 12: "3708", 16: "50451"}
rig.PARTS.update({
    "2850b": ("Technic Engine Cylinder Head with Bottom Slots", ""),
    "2851": ("Technic Engine Piston Round", ""),
    "2852": ("Technic Engine Connecting Rod", ""),
    "2853": ("Technic Engine Crankshaft", ""),
    "2854": ("Technic Engine Crankshaft Centre", ""),
    "3704": ("Technic Axle 2L", ""), "4519": ("Technic Axle 3L", ""), "3705": ("Technic Axle 4L", ""),
    "32073": ("Technic Axle 5L", ""), "3706": ("Technic Axle 6L", ""), "44294": ("Technic Axle 7L", ""),
    "3707": ("Technic Axle 8L", ""), "60485": ("Technic Axle 9L", ""), "3737": ("Technic Axle 10L", ""),
    "23948": ("Technic Axle 11L", ""), "3708": ("Technic Axle 12L", ""), "50451": ("Technic Axle 16L", ""),
    "32062": ("Technic Axle 2L Notched", "32062"),
    "59443": ("Technic Axle Connector 2L", "59443"),
    "4019": ("Technic Gear 16 Tooth", ""), "3648b": ("Technic Gear 24 Tooth", ""),
    "3713": ("Technic Bush", ""), "32123b": ("Technic Bush 1/2 Smooth", ""),
    "41239": ("Technic Liftarm Thick 1 x 13", ""), "32278": ("Technic Liftarm Thick 1 x 15", ""),
    "40490": ("Technic Liftarm Thick 1 x 9", ""), "32524": ("Technic Liftarm Thick 1 x 7", ""),
    "32316": ("Technic Liftarm Thick 1 x 5", ""), "32523": ("Technic Liftarm Thick 1 x 3", ""),
    "60484": ("Technic Liftarm Thick 3 x 3 T-Shape", ""),
    "60483": ("Technic Liftarm Thick 1 x 2 with Axle Hole", ""),
    "2780": ("Technic Pin with Friction Ridges and Slots", ""),
    "6536": ("Technic Cross Block 1 x 2 (Axle/Pin)", "6536"),
    "3749": ("Technic Axle Pin without Friction", "3749"),
    "62462": ("Technic Pin Connector Round 2L with Slot", "62462"),
    "18654": ("Technic Liftarm Thick 1 x 1 (round, pin hole)", "18654"),
    "3941": ("Brick 2 x 2 Round", "3941"),
    "32525": ("Technic Liftarm Thick 1 x 11", "32525"),
    "3942b": ("Cone 2 x 2 x 2 with Hollow Stud and Axlehole Teeth", "3942"),
    "61184": ("Technic Pin 1/2 with Bar 2L", "61184"),
    "7324": ("Brick Round 1 x 1 Curved 45 Degrees with axle holes (curved pipe)", "7324"),
    "32526": ("Technic Beam 3 x 5 Bent 90", "32526"),
    "43857": ("Technic Beam 2", "43857"),
    "6614": ("Technic Liftarm Modified Trapezoid Thick 3 x 5 (V engine end frame)", ""),
})
for _a in tuple(AXLE.values()) + ("32062",):
    if _a not in rig.AXLES:
        rig.AXLES += (_a,)
for _g in ("4019", "3648b", "3649"):
    if _g not in rig.GEARS:
        rig.GEARS += (_g,)
rig.CYLINDERS["4019"] = (2, 21.7, 10)
rig.CYLINDERS["62462"] = (0, 9, 20)  # Studio has no collision boxes for it
rig.BOXES["6536"] = [((0, 10, 0), (10, 19.5, 10))]  # Studio's single box is a small block inside it
rig.HOLDERS += tuple(h for h in ("62462", "6536", "32525", "41239", "32524", "32278", "40490", "32316",
                                 "32523", "60484", "60483", "18654", "32526", "43857", "6614") if h not in rig.HOLDERS)


def axis_z(z, x):
    """Rotation with local z along z and local x along x."""
    z, x = np.array(z, float), np.array(x, float)
    m = np.column_stack([x, np.cross(z, x), z])
    assert np.allclose(m.T @ m, np.eye(3), atol=1e-9)
    return m


def columns(x, y):
    """Rotation with local x and y along the given vectors."""
    x, y = np.array(x, float), np.array(y, float)
    return axis_z(np.cross(x, y), x)


def at(s, y, z):
    return np.array([X0 + s, y, z], float)


def crank_point(zc, s, r, w, bank):
    """A point r along the bank's bore and w across it, from crank zc at s, in L."""
    u, t = BANKS[bank]
    return at(s, CRANK_Y, zc) + r * u + w * t


ACROSS = rig.frame((0, -1, 0), (0, 0, 1))  # liftarm across the engine (along z), holes along x
UPRIGHT = fa.STAND_X  # liftarm standing up, holes along x
BUSH = tr.FACING  # bush, gear or connector on an axle along x


def line(m, y, z, pieces, colour=rig.BLACK, connectors=()):
    """Axles along x between the given s; a connector at each s in connectors."""
    for a, b in pieces:
        m.add(AXLE[round(b - a)], colour, at((a + b) / 2, y, z), np.eye(3))
    for s in connectors:
        m.add("59443", rig.GRAY, at(s, y, z), BUSH)


# --- Cranks, rods, pistons, cylinders -------------------------------------------

def crank(m, zc, theta):
    m.group = "Crank {}".format("right" if zc < 0 else "left")
    p = np.array([0, -np.cos(theta), np.sin(theta)])  # first pin's direction from the axis
    m.add("2853", CRANK, at(0, CRANK_Y, zc), axis_z(X, -p))
    for k in range(len(PINS) - 1):
        m.add("2854", CRANK, at(PINS[k] + 1, CRANK_Y, zc), axis_z(X, -p if k % 2 == 0 else p))
    m.add("2853", CRANK, at(PINS[-1], CRANK_Y, zc), axis_z(-X, p))
    for k in range(1, len(PINS) - 1):
        m.add("3704", CRANK, at(PINS[k], CRANK_Y, zc) + (-1) ** k * p * THROW / L, np.eye(3))
    m.group = "Main shafts"
    m.add("32073", rig.BLACK, at(-3, CRANK_Y, zc), np.eye(3))  # s -5.5 to -0.5
    m.add("32123b", rig.GRAY, at(-5.25, CRANK_Y, zc), BUSH)
    if zc == DRIVEN:  # 7L, out past the front legs to the chain sprocket from the fender motor
        m.add("44294", rig.BLACK, at(PINS[-1] + 4, CRANK_Y, zc), np.eye(3))
    else:  # 5L, from 0.5 past the last pin
        m.add("32073", rig.BLACK, at(PINS[-1] + 3, CRANK_Y, zc), np.eye(3))
    m.add("32123b", rig.GRAY, at(PINS[-1] + 5.25, CRANK_Y, zc), BUSH)  # outside the front crossbar

    for k, s in enumerate(PINS):
        q = p if k % 2 == 0 else -p
        centre = at(s, CRANK_Y, zc)
        pin = centre + q * THROW / L
        for bank, face in (("L", X), ("R", -X)):  # the two rods' big ends, back to back on the pin
            u, _ = BANKS[bank]
            w = np.cross(X, u)
            d = THROW * (q @ u) + np.sqrt(ROD ** 2 - (THROW * (q @ w)) ** 2)
            ball = centre + u * d / L
            along = (ball - pin) * L / ROD
            m.group = "Rods and pistons"
            m.add("2852", CRANK, pin, axis_z(face, np.cross(-along, face)))
            m.add("2851", rig.GRAY, ball, axis_z(X, np.cross(-u, X)))
            m.group = "Cylinders"
            m.add("2850b", CYLINDER, centre + u * DECK / L, axis_z(X, np.cross(-u, X)))


def stroke_check():
    theta = np.radians(np.arange(0, 360, 1.0))
    crown = THROW * np.cos(theta) + np.sqrt(ROD ** 2 - (THROW * np.sin(theta)) ** 2) + CROWN
    return crown.min(), crown.max()


def pair_gap(library, step=0.25):
    """Closest gap in LDU between the two cylinders on one pin, from their true outlines (both lie
    in the same slice, so the box check alone cannot clear them)."""
    from matplotlib.path import Path as Outline
    from scipy.ndimage import distance_transform_edt
    triangles = library.triangles("2850b.dat")
    zz, yy = np.mgrid[-100:100:step, -100:100:step]
    grid = np.column_stack([zz.ravel(), yy.ravel()])

    def silhouette(bank):
        u = BANKS[bank][0][[2, 1]]  # (z, y)
        w = np.array([-u[1], u[0]])
        local = np.column_stack([grid @ w, DECK - grid @ u])
        inside = np.zeros(len(grid), bool)
        for tri in triangles:
            q = tri[:, :2]
            if abs(np.cross(q[1] - q[0], q[2] - q[0])) < 1e-6:
                continue
            lo, hi = q.min(0), q.max(0)
            near = np.all((local >= lo) & (local <= hi), axis=1) & ~inside
            if near.any():
                inside[np.where(near)[0][Outline(q).contains_points(local[near])]] = True
        return inside.reshape(zz.shape)
    left, right = silhouette("L"), silhouette("R")
    return (distance_transform_edt(~left) * step)[right].min()


# --- Block ------------------------------------------------------------------------

# Each bank's two axles (w = -1 inner, on the V's valley side; 1 outer), as pieces in s: through
# both end frames.
BANK_RODS = {bank: {w: [(-2, FRONT + 2)] for w in (-1, 1)} for bank in "LR"}
# The trapezoid end frame 6614 in its own frame (LDU): 1L thick along z (0 to -20), holes along z.
# Its bottom bar's centre hole is the crank; the top corners take the inner bank axles and the bottom
# corners (axle holes) the outer ones, on the 3-4-5 line, so the banks sit at 53.13 degrees.
END_HOLES = [(-40, -40), (-20, -40), (0, -40), (-40, 0), (-20, 0), (0, 0), (-52, -24), (12, -24),
             (-64, -8), (24, -8)]
END_CRANK = np.array([-20, 0, -10.0])  # the crank hole's centre
END_FRAME = np.column_stack([(0, 0, 1.0), (0, 1.0, 0), (-1.0, 0, 0)])  # local x across, y down, z back


def block(m, zc):
    m.group = "Bank rods"
    for bank in "LR":
        u, t = BANKS[bank]
        for w, pieces in BANK_RODS[bank].items():
            y, z = (at(0, CRANK_Y, zc) + 2 * u + w * t)[1:]
            line(m, y, z, pieces)
    m.group = "End frames"
    for s in ENDS:  # the crank hole on the main shaft
        m.add("6614", BLOCK, at(s, CRANK_Y, zc) - END_FRAME @ END_CRANK / L, END_FRAME)


# --- Trumpets ---------------------------------------------------------------------------

TRUMPET_Y = BANK_Y - 2  # L: the T's stem tip lands on the end frame's top bar
TRUMPETS = (-2, 0, 2)  # z of the trumpets from the V8's centre: holes 1, 3 and 5 of the 5L bar
CONE_Y = np.array([[0, 1.0, 0], [-1.0, 0, 0], [0, 0, 1.0]])  # cone's axis (local y) forward
BAR_FORWARD = np.diag([-1.0, -1.0, 1.0])  # bar pin's bar (local -x) forward
STEM_DOWN = axis_z((0, -1, 0), (0, 0, 1))  # T-liftarm: stem tip down, crossbar across, holes along x


def trumpets(m, zc):
    """Three cones on a 5L bar; blue 3L pins in its other two holes run back through a 3L bar into
    a T-liftarm's crossbar. The T's stem tip is pinned to the rear end frame's top bar, and a bar
    standing on the main shaft behind it holds the stem square."""
    m.group = "Trumpets"
    bar, tee, stalk = ENDS[0], ENDS[0] - 1, ENDS[0] - 2  # s of the 3L bar, the T and the standing bar
    m.add("32316", TRUMPET, at(bar + 1, TRUMPET_Y, zc), ACROSS)  # 5L bar, z zc-2 to zc+2
    m.add("32523", BLOCK, at(bar, TRUMPET_Y, zc), ACROSS)  # 3L bar, z zc-1 to zc+1
    m.add("60484", BLOCK, at(tee, TRUMPET_Y + 2, zc), STEM_DOWN)  # crossbar at y -12, stem tip at y -10
    m.add("32316", BLOCK, at(stalk, -10, zc), UPRIGHT)  # y -12 to -8: down to the main shaft
    for e in (-1, 1):  # holes 2 and 4: 5L bar, 3L bar, T crossbar
        m.add("6558", rig.BLUE, at(bar, TRUMPET_Y, zc + e), np.eye(3))
    m.add("2780", rig.BLACK, at(bar - 0.5, TRUMPET_Y, zc), np.eye(3))  # 3L bar's centre, T crossbar
    m.add("2780", rig.BLACK, at(stalk + 0.5, TRUMPET_Y + 1, zc), np.eye(3))  # T stem to the standing bar
    m.add("6558", rig.BLUE, at(tee, BANK_Y, zc), np.eye(3))  # standing bar, T stem tip, end frame's top bar
    face = bar + 1.5  # the 5L bar's front face
    for e in TRUMPETS:
        m.add("61184", rig.BLACK, at(face - 0.8, TRUMPET_Y, zc + e), BAR_FORWARD)  # half pin in the 5L bar
        m.add("3942b", TRUMPET, at(face + 0.2, TRUMPET_Y, zc + e), CONE_Y)  # bar in the cone's hollow stud
        for k in (0,):  # a 2x2 round brick on the cone's mouth
            m.add("3941", TRUMPET, at(face + 2.6 + 1.2 * k, TRUMPET_Y, zc + e), CONE_Y)


# --- Headers ----------------------------------------------------------------------------

STUD = (10, -4, -10)  # LDU, the head's top stud each pipe sits on (cylinder frame): outer side, rear


def header(m, zc, s, bank, stud=STUD):
    """A 45 degree curved pipe pressed onto one of the head's top studs (its end has a stud recess),
    out along the bore and raked back."""
    u, t = BANKS[bank]
    centre = at(s, CRANK_Y, zc) + u * DECK / L
    top = centre + axis_z(X, np.cross(-u, X)) @ np.array(stud, float) / L  # the stud's top
    m.add("7324", PIPE, top - u * 0.2, columns(-X, -u))  # its end on the stud's root


def headers(m, zc, studs):
    m.group = "Headers"
    for bank, stud in studs.items():
        for s in PINS:
            header(m, zc, s, bank, stud)


FRONT_STUD = (STUD[0], STUD[1], -STUD[2])  # the same side of the head, front stud
# Each V8's headers: the outer bank on the rear studs; the inner banks, which point at each other,
# on the front studs of one V8 and the rear studs of the other, so their pipes interleave.
STUDS = {CRANKS[1]: {"L": STUD, "R": FRONT_STUD}, CRANKS[0]: {"R": STUD, "L": STUD}}
W_FRAME = (-3.5, FRONT + 5.5)  # s of the W16 frame's legs, on free stretches of the tractor's frame
#  rods (x -14.5 and 2.5); the rear legs share a layer with the trumpet stalks, outboard of them
CROSS_S = (-4.5, FRONT + 4.5)  # s of the top crossbars, beside the legs: they carry the main shafts at y -8
LOWER_S = (-4.5, FRONT + 4.5)  # s of the lower crossbars (y -6), which square the legs. The rear one
#  shares the top one's layer, behind the legs, clear of the gearbox below. The stop axles run
#  through their end holes and the legs.
SYNC_S = FRONT + 3.5  # s of the sync gears, in the slot between the front end frames and the front
#  crossbar: a 16T on each front main shaft and a 16T idler between
CHAIN_S = FRONT + 6.5  # s of the engine's chain sprocket, just ahead of the front legs
STOP_Y = -6  # y of the stop axles and the lower crossbars, through the legs at z = +-4
LEAN = 46.0  # degrees each V8 leans away from the other: its end frames land on the stop at 46.5


INNER = {CRANKS[1]: "R", CRANKS[0]: "L"}  # each V8's bank that faces the other V8


def v8(theta=0.0, zc=0, studs=None):
    """One V8 with its trumpets and both banks' headers, upright."""
    m = rig.Model()
    crank(m, zc, theta)
    block(m, zc)
    trumpets(m, zc)
    headers(m, zc, studs or {"L": STUD, "R": STUD})
    return m


def lean(m, zc, degrees):
    """Turn a V8 about its crank axis, its top towards -z for positive degrees."""
    a = np.radians(degrees)
    r = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    axis = at(0, CRANK_Y, zc) * L
    m.parts = [(p, c, r @ mat, r @ (pos - axis) + axis, g) for p, c, mat, pos, g in m.parts]
    return m


def build(theta=0.0, degrees=None):
    """The W16: two V8s side by side, each hanging on its crank's main shafts in the W16 frame and
    leaning out onto a stop axle."""
    degrees = LEAN if degrees is None else degrees
    m = rig.Model()
    for zc in CRANKS:
        side = "Left" if zc > 0 else "Right"
        half = lean(v8(theta, zc, STUDS[zc]), zc, -np.sign(zc) * degrees)  # tops away from each other
        m.parts += [(p, c, mat, pos, "{} V8 {}".format(side, g)) for p, c, mat, pos, g in half.parts]
    m.group = "W16 frame"
    for leg, top, low in zip(W_FRAME, CROSS_S, LOWER_S):
        m.add("40490", BLOCK, at(top, CRANK_Y, 0), ACROSS)  # z -4 to 4: the main shafts turn in it
        m.add("40490", BLOCK, at(low, STOP_Y, 0), ACROSS)  # held by the stop axles
        for z in (-RODS_Z, RODS_Z):
            m.add("2780", rig.BLACK, at((leg + top) / 2, CRANK_Y, z), np.eye(3))
        for z in (-RODS_Z, RODS_Z):
            m.add("32524", BLOCK, at(leg, -5, z), UPRIGHT)  # y -8 to -2, on a tractor frame rod
    m.group = "W16 sync"
    spin = np.degrees(theta)
    for zc in CRANKS:
        m.add("4019", rig.GRAY, at(SYNC_S, CRANK_Y, zc), BUSH @ rig.spin(spin))
    m.add("4519", rig.BLACK, at(SYNC_S + 0.5, CRANK_Y, 0), np.eye(3))  # idler axle, through the crossbar's centre
    m.add("4019", rig.GRAY, at(SYNC_S, CRANK_Y, 0), BUSH @ rig.spin(11.25 - spin))
    m.add("32123b", rig.GRAY, at(SYNC_S + 1.75, CRANK_Y, 0), BUSH)  # outside the crossbar
    m.group = "W16 drive"  # chain sprocket ahead of the front legs; the chain itself is not modelled
    m.add("4019", rig.GRAY, at(CHAIN_S, CRANK_Y, DRIVEN), BUSH @ rig.spin(spin))
    m.group = "W16 stop"
    for z in (-RODS_Z, RODS_Z):  # through the legs
        # Two stubs, held in a leg and a crossbar each, reaching in under each end frame: one long
        # axle would need a joint, and every place for one is in the way of a cylinder or a frame.
        line(m, STOP_Y, z, [(LOWER_S[0] - 0.5, ENDS[0] + 0.5), (ENDS[1] - 0.5, W_FRAME[1] + 0.5)])
    return m


def rest_angle(library, step=0.5, start=40, limit=60):
    """The lean, searching up from start, at which a V8 first touches the W16 frame, by the box check."""
    for k in range(int((limit - start) / step) + 1):
        hits = [h for h in collisions(library, build(0.0, start + k * step)) if h[2].split()[0] != h[5].split()[0]]
        if hits:
            return start + k * step, hits[0][1:3] + hits[0][4:6]
    return None, None


def clear_angle(library, step=0.5, start=40):
    """The lean, searching down from start, below which the two V8s touch each other."""
    k = 0
    while True:
        m = build(0.0, start - (k + 1) * step)
        if any("V8" in h[2] and "V8" in h[5] and h[2].split()[0] != h[5].split()[0] for h in collisions(library, m)):
            return start - k * step
        k += 1


# --- Checks ---------------------------------------------------------------------------

AXLE_PARTS = tuple(AXLE.values()) + ("32062",)
JOINTS = [
    {"2852", "2851"}, {"2852", "2853"}, {"2852", "2854"}, {"2852", "3704"}, {"2853", "2854"}, {"2851", "2850b"},
    {"2780", "6536"}, {"2780", "62462"}, {"2780", "18654"}, {"3749", "62462"}, {"3749", "7324"},
    {"2780", "60483"}, {"4019"}, {"3648b"}, {"3649"},
    {"61184", "32316"}, {"61184", "3942b"},  # bar pin: in the 5L bar, its bar in the cone
    {"7324", "2850b"},  # a header pipe on a head's top stud
    {"3942b"}, {"3941"}, {"3941", "3942b"},  # the trumpets' mouths touch; the round bricks' studs

] + [{pin, p} for pin in ("2780", "6558") for p in ("41239", "40490", "32524", "32278", "32316", "32523", "60484", "32525", "32526", "43857", "6614")]

Y_AXIS, Z_AXIS, X_AXIS = np.array([0, 1.0, 0]), np.array([0, 0, 1.0]), np.array([1.0, 0, 0])
STRAIGHT = {"43857": 2, "32525": 11, "41239": 13, "32278": 15, "40490": 9, "32524": 7, "32316": 5, "32523": 3}
# Each holed part's holes as lines in its own frame (point in LDU, direction); None: any direction
# through the origin (bushes, gears and connectors sit on their axle).
HOLES = {p: [((0, 0, 20 * (k - (n - 1) / 2)), Y_AXIS) for k in range(n)] for p, n in STRAIGHT.items()}
HOLES.update({
    "2850b": [((-20, 26, 0), Z_AXIS), ((20, 26, 0), Z_AXIS)],
    "60484": [((0, 0, 0), Y_AXIS), ((0, 0, 20), Y_AXIS)] + [((x, 0, 40), Y_AXIS) for x in (-20, 0, 20)],
    "60483": [((0, 0, 0), Y_AXIS), ((0, 0, 20), Y_AXIS)],
    "6614": [((x, y, -10), Z_AXIS) for x, y in END_HOLES],
    "32526": [((0, 0, 20 * k), Y_AXIS) for k in range(5)] + [((x, 0, 80), Y_AXIS) for x in (20, 40)],
    "6536": [((0, 0, 0), X_AXIS), ((0, 20, 0), Z_AXIS)],
    "2853": [((0, 0, 0), Z_AXIS)],
    "2854": [((-10, 0, 0), Z_AXIS), ((10, 0, 0), Z_AXIS)],
})
for _p in ("3713", "32123b", "4019", "3648b", "3649", "59443"):
    HOLES[_p] = [((0, 0, 0), None)]


def through_hole(axle, holed):
    """True if the axle's centre line runs along one of the holed part's holes."""
    direction = holed[2].T @ axle[2] @ X_AXIS
    point = holed[2].T @ (axle[3] - holed[3])
    for q, e in HOLES.get(holed[0], ()):
        e = direction if e is None else e
        if abs(direction @ e) < 0.999:
            continue
        off = point - np.array(q, float)
        if np.linalg.norm(off - (off @ e) * e) < 1.0:
            return True
    return False


def collisions(library, m, joints=JOINTS):
    out = []
    for depth, i, j in rig.collisions(m, library):
        a, b = m.parts[i], m.parts[j]
        if a[4].startswith("Gearbox") and b[4].startswith("Gearbox"):
            continue
        if {a[0], b[0]} in joints:
            continue
        if (a[0] in AXLE_PARTS and through_hole(a, b)) or (b[0] in AXLE_PARTS and through_hole(b, a)):
            continue
        out.append((round(depth, 1), a[0], a[4], tuple((a[3] / L).round(2)), b[0], b[4], tuple((b[3] / L).round(2))))
    return out


def mounted(theta=0.0, steer=0.0, bumps=((0, 0), (0, 0), (0, 0))):
    """The tractor with the W16 on it. The W16 frame's legs pin onto the frame's upper rods on free
    stretches, so nothing on the tractor is removed."""
    m = tr.build(steer, bumps)
    m.parts += build(theta).parts
    return m


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ldraw", default="C:/Program Files/Studio 2.0/ldraw")
    parser.add_argument("--out", default="models/engine")
    parser.add_argument("--bom", default="parts/bills_of_materials/engine_w16.csv")
    parser.add_argument("--skip-gif", action="store_true")
    parser.add_argument("--quick", action="store_true", help="fewer crank angles, one tractor pose, no images")
    args = parser.parse_args()
    library, out = gb.Library(args.ldraw), Path(args.out)

    low, high = stroke_check()
    print("piston crown from the crank axis: {:.0f} to {:.0f} LDU; bore top {:.0f}".format(low, high, DECK))
    gap = pair_gap(library)
    print("gap between the two cylinders on a pin: {:.1f} LDU".format(gap))
    if gap <= 0:
        raise SystemExit("The cylinders on a pin overlap")
    touch, pair = rest_angle(library)
    print("a V8 lands on the stop at a lean of {} degrees ({} on {}); modelled at {}".format(touch, pair[0], pair[2], LEAN))
    print("the two V8s clear each other down to a lean of {} degrees".format(clear_angle(library)))
    if touch is None or touch <= LEAN:
        raise SystemExit("The modelled lean is not clear of the touch")
    angles = range(0, 360, 90 if args.quick else 15)
    for deg in angles:
        hits = collisions(library, build(np.radians(deg)))
        if hits:
            for h in hits[:12]:
                print(*h)
            raise SystemExit("Collision at {} deg".format(deg))
    print("W16: no collisions at {} crank angles".format(len(angles)))

    up, down = fc.travel()
    lock = 0.58
    poses = [(0, ((0, 0), (0, 0), (0, 0))), (lock, ((up, down), (down, up), (up, down))),
             (-lock, ((down, up), (up, down), (down, up))), (0, ((up, up), (up, up), (up, up)))]
    # The skull's nose hub rests on the jaw's cross block; tractor.py's hub box is a cube, whose
    # corner, turned 45 degrees, reaches 0.8 LDU past the round hub into the full 6536 box used here.
    joints = tr.JOINTS + JOINTS + [{"32014", "6536"}]
    for k, (steer, bumps) in enumerate(poses[:1] if args.quick else poses):
        hits = collisions(library, mounted(np.radians(45 * k), steer, bumps), joints)
        if hits:
            for h in hits[:12]:
                print(*h)
            raise SystemExit("Collision on the tractor in pose {}".format(k))
    print("on the tractor: no collisions in {} poses".format(1 if args.quick else len(poses)))

    m = build()
    loose = rig.loose_pins(m, library)
    print("pins not fully held:", [(m.parts[i][0], m.parts[i][4], (m.parts[i][3] / L).round(2), k) for i, k in loose])
    print("parts:", len(m.parts), "(one V8: {})".format(len(v8().parts)))
    if args.quick:
        return

    out.mkdir(parents=True, exist_ok=True)
    rig.write_ldraw(m, out / "w16.ldr", "War rig W16: two leaning V8s with intake trumpets and headers", "w16.py")
    rig.write_bom(m, args.bom, "engine")
    one = v8()
    view = fc.view_from((-0.6, 0.55, -0.6))
    plt.imsave(out / "v8.png", np.clip(rig.rasterize(one, library, view, 2.0, (1100, 950),
                                                    (view @ (at(3, -12, 0) * L))[:2]), 0, 1))
    plt.imsave(out / "w16.png", np.clip(rig.rasterize(m, library, view, 1.6, (1300, 1000),
                                                     (view @ (at(3, -11, 0) * L))[:2]), 0, 1))
    view = fc.view_from((0.6, 0.45, -0.7))
    plt.imsave(out / "w16_rear.png", np.clip(rig.rasterize(m, library, view, 1.6, (1300, 1000),
                                                          (view @ (at(3, -11, 0) * L))[:2]), 0, 1))
    whole = mounted()
    rig.write_ldraw(whole, out / "tractor_w16.ldr", "War rig tractor with the W16 mounted", "w16.py")
    view = fc.view_from((-0.55, 0.4, -0.75))
    plt.imsave(out / "tractor_w16.png", np.clip(rig.rasterize(whole, library, view, 0.95, (1500, 950),
                                                             (view @ (np.array((-16, -8, 0.0)) * L))[:2]), 0, 1))
    view = fc.view_from((-1.0, 0.0, 0.0))
    middle = (view @ (at(3, -11, 0) * L))[:2]
    plt.imsave(out / "w16_front.png", np.clip(rig.rasterize(m, library, view, 1.8, (1000, 800), middle), 0, 1))

    if args.skip_gif:
        return
    from PIL import Image
    frames = []
    for deg in range(0, 360, 30):
        image = rig.rasterize(build(np.radians(deg)), library, view, 1.8, (1000, 800), middle)
        frames.append(Image.fromarray((np.clip(image, 0, 1) * 255).astype(np.uint8)))
    frames[0].save(out / "w16.gif", save_all=True, append_images=frames[1:], duration=100, loop=0)


if __name__ == "__main__":
    main()
