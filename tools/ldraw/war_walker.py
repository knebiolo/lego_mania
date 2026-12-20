"""Generate, check, and render the eight-legged war walker.

Uses the placement, collision, and drawing code in crab_walk_rig.py. The leg
geometry came from a search with tools/kinematics/klann_search.py. Coordinates
are in studs with x to the side, y up, and z along the vehicle (front is -z).
They are flipped to LDraw's y-down axes when parts are placed.

Usage: python tools/ldraw/war_walker.py [--ldraw PATH] [--out models/locomotion/klann]

Writes an LDraw model, a bill of materials, a picture, and a walking animation. It
stops with an error if parts collide anywhere in a full crank turn. Needs SciPy and
Pillow as well as the packages crab_walk_rig.py uses.
"""

import argparse
from pathlib import Path

import numpy as np

import crab_walk_rig as rig

L = rig.L
CRANK = 2
SHAFT_X = 3
A, B = np.array([4.0, -2.0]), np.array([8.0, 6.0])  # fixed pivots from the crankshaft
AC, BE = 6, 5  # rockers
MC, CD = 5, 2  # rod, straight
DE, EF = 6, 10  # leg, bent 90 degrees at E
PLATE = 4  # distance of each frame plate from the module center
MODULES = (-8, 8)  # z of the two drive modules

rig.PARTS.update({
    "32525": ("Technic Liftarm Thick 1 x 11", "32525"),
    "40490": ("Technic Liftarm Thick 1 x 9", "40490"),
    "32524": ("Technic Liftarm Thick 1 x 7", "32524"),
    "32316": ("Technic Liftarm Thick 1 x 5", "32316"),
    "23948": ("Technic Axle 11L", "23948"),
    "43093": ("Technic Axle Pin with Friction", "43093"),
    "3673": ("Technic Pin 2L without Friction", "3673"),
})
rig.CYLINDERS["3673"] = (0, 6, 20)
rig.AXLES += ("23948",)
rig.HOLDERS += ("32525", "40490", "32524", "32316")
BLACK, GRAY, DARK, RUST, TAN, BLUE = 0, 71, 72, 70, 19, 1
rig.RGB.update({72: (100, 103, 101), 70: (95, 49, 9)})
UPRIGHT = rig.frame((0, 1, 0), (1, 0, 0))  # pin along y, then roll


LEFT_PHASE = 351  # degrees, a multiple of one 40-tooth gear tooth (9); a left foot is down while the right foot opposite is up


def dyad(p, q, rp, rq, side):
    d = np.linalg.norm(q - p)
    a = (rp ** 2 - rq ** 2 + d ** 2) / (2 * d)
    u = (q - p) / d
    return p + a * u + side * np.sqrt(rp ** 2 - a ** 2) * np.array([-u[1], u[0]])


def pose(angle):
    """Joint positions M, C, D, E, F of a right leg, from its crankshaft."""
    t = np.radians(angle)
    m = CRANK * np.array([np.cos(t), np.sin(t)])
    c = dyad(m, A, MC, AC, 1)
    d = c + (c - m) * CD / MC
    e = dyad(d, B, DE, BE, -1)
    u = (e - d) / DE
    return m, c, d, e, e + EF * np.array([u[1], -u[0]])


def world(p, z):
    return np.array([p[0], -p[1], z])


def flip(v):
    return np.array([v[0], -v[1], 0.0])


def beam(model, part, color, start, end, z):
    """A straight liftarm centered between two points in a cross-section."""
    direction = flip(np.subtract(end, start) / np.linalg.norm(np.subtract(end, start)))
    matrix = rig.frame(np.cross((0, 0, 1), direction), direction)
    model.add(part, color, world((np.array(start, float) + end) / 2, z), matrix)


def add_leg(m, theta, side, plate, facing):
    """Add one leg outside a frame plate. side is -1 or 1, facing is the z direction out."""
    local = pose(theta if side > 0 else 180 - theta - LEFT_PHASE)

    def place(p):
        return np.array([side * (p[0] + SHAFT_X), p[1]])

    def z(layer):
        return plate + facing * layer

    o, a, b = place((0, 0)), place(A), place(B)
    mm, c, d, e, f = (place(p) for p in local)
    up, out = (d - e) / DE, (f - e) / EF
    m.group = "Legs"
    rig.add_l_shape(m, "32526", BLACK, world(e, z(2)), flip(up), flip(out), 4)
    beam(m, "32525", BLACK, e, f, z(3))
    beam(m, "32316", BLACK, e + 2 * up, d, z(3))
    for p in [e + k * out for k in (1, 2)] + [e + k * up for k in (2, 3, 4)]:
        m.add("2780", BLACK, world(p, z(2.5)), rig.ROD)
    along = (d - mm) / (MC + CD)
    beam(m, "40490", RUST, mm, d + along, z(2))
    beam(m, "32524", GRAY, a, c, z(1))
    beam(m, "32524", GRAY, b + (b - e) / BE, e, z(1))
    m.add("6558", BLUE, world(e, z(2)), rig.ROD)
    for p, layer in ((a, 0.5), (b, 0.5), (c, 1.5), (d, 2.5)):
        m.add("3673", TAN, world(p, z(layer)), rig.ROD)
    direction = flip((mm - o) / CRANK)
    for layer in (0.75, 1.25):
        m.add("6632", RUST, world(o, z(layer)), rig.frame(np.cross((0, 0, 1), direction), direction))
    turn = rig.spin(np.degrees(np.arctan2(direction[1], direction[0])))
    # The axle half of this pin points back into the crank.
    m.add("43093", BLUE, world(mm, z(1.5)), turn @ rig.frame((0, 0, -facing), (1, 0, 0)))


def add_module(m, center, theta):
    """A frame, two geared crankshafts, and four legs."""
    m.group = "Drive frame"
    for e in (-1, 1):
        plate = center + PLATE * e
        for y in (0, -2):
            beam(m, "32278", DARK, (-7, y), (7, y), plate)
        for s in (-1, 1):
            beam(m, "32525", DARK, (s, 6), (11 * s, 6), plate)
            for x in (6, 7):
                beam(m, "40490", BLACK, (x * s, -2), (x * s, 6), plate - e)
                for y in (-2, 0, 6):
                    if (x, y) != (7, -2):  # this hole carries the lower leg pivot
                        m.add("2780", BLACK, world((x * s, y), plate - e / 2), rig.ROD)
            for x in (2, 3, 4):
                m.add("2780", BLACK, world((x * s, 6), plate - e / 2), rig.ROD)
            add_leg(m, theta + (180 if e > 0 else 0), s, plate, e)
    for s in (-1, 1):
        m.add("64179", BLACK, world((3 * s, 6), center), np.eye(3))
    m.group = "Gearing"
    middle = rig.spin(5 * theta + 22.5)
    for s in (-1, 1):
        turn = rig.spin(-theta - (LEFT_PHASE if s < 0 else 0))
        shaft = np.array([SHAFT_X * s, 0])
        m.add("23948", BLACK, world(shaft, center), turn @ rig.ROD)
        m.add("3649", GRAY, world(shaft, center), turn)
        for k in (-1, 1):
            m.add("3713", GRAY, world(shaft, center + k), turn)
            m.add("3713", GRAY, world(shaft, center + 3 * k), turn)
    m.add("10928", TAN, world((0, 0), center), middle)
    for k in (-1, 1):
        m.add("3713", GRAY, world((0, 0), center + k), middle)


def build(theta):
    m = rig.Model()
    for center in MODULES:
        add_module(m, center, theta)
    return m


def gait(theta):
    """Foot positions (x, height, z) of all eight legs, before the body settles."""
    feet = []
    for center in MODULES:
        for e in (-1, 1):
            for s in (-1, 1):
                t = theta + (180 if e > 0 else 0)
                f = pose(t if s > 0 else 180 - t - LEFT_PHASE)[4]
                feet.append((s * (f[0] + SHAFT_X), f[1], center + e * (PLATE + 3)))
    return np.array(feet)


# --- Bodywork ------------------------------------------------------------------

SILVER, BONE, BLOOD = 179, 15, 320
rig.RGB.update({179: (150, 148, 146), 320: (114, 14, 15)})
rig.PARTS.update({
    "32271": ("Technic Liftarm Thick Bent 53.13 degrees, 7 - 3", ""),
    "43857": ("Technic Liftarm Thick 1 x 2", ""),
    "32184": ("Technic Cross Block 1 x 3 (Axle/Pin/Axle)", ""),
    "59443": ("Technic Axle Connector, Smooth", ""),
    "32062": ("Technic Axle 2L Notched", ""),
    "32073": ("Technic Axle 5L", ""),
    "3707": ("Technic Axle 8L", ""),
    "50451": ("Technic Axle 16L", ""),
    "41669": ("Technic Tooth 1 x 3 with Axle Hole", ""),
    "54272": ("Blade 16.5L with Teeth", ""),
    "44033": ("Blade 12L Curved", ""),
    "40341": ("Circular Saw with Axle 6L", ""),
    "47990": ("Brick 4 x 3 with Skull Relief and 2 Pins", ""),
    "40620": ("Exhaust Pipe with Pin", ""),
    "2850b": ("Technic Engine Cylinder Head", ""),
})
rig.CYLINDERS["59443"] = (2, 8.5, 20)
rig.AXLES += ("32062", "32073", "50451", "3707")
rig.HOLDERS += ("32271", "43857", "32184", "44033", "54272")
# Studio has no useful collision boxes for the cross block, so model its walls.
rig.BOXES["32184"] = [
    ((8 * s, 0, 0), (1.5, 29, 9)) for s in (-1, 1)
] + [((0, 20 * e, 8 * s), (9, 9, 1.5)) for s in (-1, 1) for e in (-1, 1)]
SPINE = 5  # x of the two long rails that carry the bodywork
BLOCKS = (-11, -9, 10, 12)  # z of the cross-block pairs that hold the tusks and tail
ACROSS = rig.frame((0, 1, 0), (1, 0, 0))  # bush on an axle along x
TAIL_START = (10, 9)  # z, y of the first hole of the tail
BEND = np.degrees(np.arctan2(4, 3))


def point(x, y, z):
    return np.array([x, -y, z], float)


UP = np.array([0, -1.0, 0])
SIDE = np.array([1.0, 0, 0])
AHEAD = np.array([0, 0, -1.0])
UPRIGHT_PIN = rig.frame((0, 1, 0), (0, 0, 1))


def rail(m, part, color, x, y, z):
    """A liftarm along the vehicle with its holes vertical."""
    m.add(part, color, point(x, y, z), np.eye(3))


def slat(m, part, color, y, z, x=0):
    """A liftarm across the vehicle with its holes vertical."""
    m.add(part, color, point(x, y, z), rig.frame((0, 0, -1), (1, 0, 0)))


def peg(m, x, y, z, part="2780"):
    m.add(part, BLACK, point(x, y, z), UPRIGHT_PIN)


def tooth(m, position, out, axle):
    """A spike pointing along out, on an axle along the given direction."""
    back = -np.array(out, float)
    m.add("41669", SILVER, position, rig.frame(np.cross(axle, back), back))


def cross_block(m, x, y, z, along):
    """Cross block with a vertical pin hole and an axle hole in each end, along z or x."""
    side = np.cross(along, UP)
    m.add("32184", BLACK, point(x, y, z), np.column_stack([side, along, np.cross(side, along)]))


def add_drive(m, theta):
    """One axle joins the two 8-tooth gears. Its rear end is the motor input."""
    m.group = "Drive axle"
    turn = rig.spin(5 * theta + 22.5)
    m.add("3708", BLACK, point(0, 0, -6), turn @ rig.ROD)
    m.add("50451", BLACK, point(0, 0, 8), turn @ rig.ROD)
    m.add("59443", GRAY, point(0, 0, 0), turn)


def add_spine(m):
    m.group = "Spine"
    for x in (-5, -1, 1, 5):
        if abs(x) == 1:
            rail(m, "32278", DARK, x, 7, 0)  # joins the two drive modules
        else:  # the rods rise above y = 7 near z = 2, so leave a gap there
            for s in (-1, 1):
                rail(m, "32316", DARK, x, 7, 6 * s)
        for z in (-7, -5, 5, 7):
            if abs(x) == 1 and abs(z) == 7:
                peg(m, x, 7, z, "6558")  # also holds the engine mount
            else:
                peg(m, x, 6.5, z)
    for x in (-SPINE, SPINE):
        for s in (-1, 1):
            rail(m, "32278", DARK, x, 8, 9 * s)
            for z in (6, 8):
                peg(m, x, 7.5, z * s)
            for z in (2, 3):
                peg(m, x, 8.5, z * s)
        rail(m, "40490", RUST, x, 9, 0)  # bridges the gap
    m.group = "Armor"
    for z, color in ((-11, RUST), (-9, DARK), (9, DARK), (10, RUST), (12, RUST), (13, DARK)):
        slat(m, "32278", color, 7, z)
        for s in (-1, 1):
            if z in BLOCKS:
                peg(m, SPINE * s, 8, z, "6558")
                cross_block(m, SPINE * s, 9, z, SIDE)
            else:
                peg(m, SPINE * s, 7.5, z)
    for z in BLOCKS:
        m.add("3707", BLACK, point(0, 9, z), np.eye(3))
        for s in (-1, 1):
            m.add("3713", GRAY, point((3 if z > 0 else 2) * s, 9, z), ACROSS)
    for z in (-11, -9, 10, 12):
        for s in (-1, 1):
            m.add("32062", BLACK, point(7 * s, 7.5, z), UPRIGHT_PIN)
            tooth(m, point(7 * s, 8, z), SIDE * s, UP)


def add_face(m):
    m.group = "Ram jaw"
    slat(m, "32278", RUST, 9, -16)
    for s in (-1, 1):
        peg(m, SPINE * s, 8.5, -16)
        cross_block(m, 7 * s, 10, -16, AHEAD)
        peg(m, 7 * s, 9.5, -16)
        m.add("40341", SILVER, point(7 * s, 10, -24.2), np.eye(3))
    for x in (-4, -2, 0, 2, 4):
        outer = abs(x) == 4  # the middle stays open so the skull shows
        m.add("4519" if outer else "32062", BLACK, point(x, 9 if outer else 9.5, -16), UPRIGHT_PIN)
        for y in (8, 10) if outer else (10,):
            tooth(m, point(x, y, -16), AHEAD, UP)
    m.group = "Skull"
    m.add("47990", BONE, point(0, 5.3, -13), np.eye(3))
    m.group = "Tusks"
    for s in (-1, 1):
        rig.add_l_shape(m, "32526", RUST, point(3 * s, 9, -11), UP, -AHEAD, 4)
        for y in (12, 13):
            m.add("2780", BLACK, point(2.5 * s, y, -11), np.eye(3))
        m.add("54272", SILVER, point(2 * s, 13, -10), np.eye(3))


def add_engine(m):
    m.group = "Engine"
    for e in (-1, 1):
        for y in (8, 9):
            m.add("32524", DARK, point(0, y, 5 * e), rig.ALONG_X)
        for s in (-1, 1):
            cross_block(m, s, 8, 7 * e, AHEAD)
            m.add("32062", BLACK, point(s, 8, 5.4 * e), rig.ROD)
            m.add("43857", RUST, point(2 * s, 8.5, 6 * e), rig.frame(SIDE, UP))
            for y in (8, 9):
                m.add("2780", BLACK, point(2 * s, y, 5.5 * e), rig.ROD)
    for x in (-2, 2):
        for z in (-3, -1, 1, 3):
            m.add("2850b", SILVER, point(x, 10.3, z), np.eye(3))
        for s in (-1, 1):
            m.add("3708", BLACK, point(x + s, 9, 0), rig.ROD)
            for e in (-1, 1):
                m.add("32123b", GRAY, point(x + s, 9, 5.75 * e), np.eye(3))
    m.group = "Exhaust stacks"
    for s in (-1, 1):
        for x in (8, 9, 10):
            for e in (-1, 1):
                m.add("40620", SILVER, point(x * s, 6, 4 * e), rig.frame((e, 0, 0), (0, 0, e)))


def add_tail(m):
    """The crane: a scorpion tail of bent liftarms that curls over the hull."""
    m.group = "Scorpion tail"
    place = np.array(TAIL_START, float)
    angle = 0.0
    for index, bent in enumerate((True, True, False, True, False, True)):
        t = np.radians(angle)
        d, left = np.array([np.cos(t), np.sin(t)]), np.array([-np.sin(t), np.cos(t)])

        def at(z, n=0):
            q = place + z * d + n * left
            return point(0, q[1], q[0])

        ahead, inside = at(1) - at(0), at(0, 1) - at(0)
        x = 1 + (index + 1) % 2
        color = RUST if index % 2 else DARK
        for s in (-1, 1):
            if bent:
                m.add("32271", color, at(0) + SIDE * x * s, rig.frame(inside, ahead))
            else:
                m.add("32524", color, at(3) + SIDE * x * s, rig.frame(inside, ahead))
            if index:
                m.add("2780", BLACK, at(1) + SIDE * 1.5 * s, np.eye(3))
        if index:
            # Spikes go where one of the two joined liftarms has an axle hole.
            for z in ((0,) if bent else ()) + ((2,) if was_bent else ()):
                m.add("32073", BLACK, at(z), rig.frame(SIDE, ahead))
                tooth(m, at(z), -inside, SIDE)
        if bent:
            place = place + 6 * d
            angle += BEND
        else:
            place = place + 4 * d
        was_bent = bent
    t = np.radians(angle)
    d, left = np.array([np.cos(t), np.sin(t)]), np.array([-np.sin(t), np.cos(t)])
    q = place
    ahead = point(0, d[1], d[0])
    for k in (0, 1):
        r = q + k * d
        m.add("6558", BLUE, point(0, r[1], r[0]), np.eye(3))
    m.add("44033", BLOOD, point(0, q[1], q[0]), rig.frame(-SIDE, -ahead))


def build_walker(theta):
    m = build(theta)
    add_drive(m, theta)
    add_spine(m)
    add_face(m)
    add_engine(m)
    add_tail(m)
    return m


# --- Balance, output, and drawing ------------------------------------------------

TITLE = "War walker"


def balance_point(model, library):
    """Estimated center of mass as (x, z) in studs.

    Plastic parts have roughly even walls, so surface area stands in for mass.
    """
    total, moment = 0.0, np.zeros(3)
    for part, _, matrix, position, _ in model.parts:
        t = library.triangles(part + ".dat") @ matrix.T + position
        area = np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1)
        total += area.sum()
        moment += (t.mean(1) * area[:, None]).sum(0)
    return moment[[0, 2]] / total / L


def stability(point_xz, step=3, settle=0.3):
    """Fewest feet down, and least distance from a point to the support edge (L)."""
    from scipy.spatial import ConvexHull

    feet, margin = 8, np.inf
    for theta in range(0, 360, step):
        f = gait(theta)
        down = f[f[:, 1] < f[:, 1].min() + settle][:, [0, 2]]
        edges = ConvexHull(down).equations
        feet = min(feet, len(down))
        margin = min(margin, -(edges[:, :2] @ point_xz + edges[:, 2]).max())
    return feet, margin


def travel(count):
    """Body travel and ride height (L) at evenly spaced crank angles over one turn."""
    fine = 720
    feet = np.array([gait(360 * k / fine) for k in range(fine + 1)])
    x = np.zeros(fine + 1)
    for k in range(fine):
        planted = feet[k, :, 1].argmin()  # a planted foot stays put, so the body moves
        x[k + 1] = x[k] - (feet[k + 1, planted, 0] - feet[k, planted, 0])
    pick = np.arange(count) * fine // count
    return x[pick], -feet[pick, :, 1].min(1), x[-1]


def camera(into):
    into = np.array(into, float) / np.linalg.norm(into)
    right = np.cross((0, 1, 0), into)
    right /= np.linalg.norm(right)
    return np.array([right, np.cross(into, right), into])


def scene(library, theta, view, scale, size, center, ride, moved):
    """Draw the walker on dusty ground under a dark orange sky."""
    width, height = size
    image = rig.rasterize(build_walker(theta), library, view, scale, size, center)
    empty = (image == 1).all(2)
    px, py = np.meshgrid(np.arange(width) + 0.5, np.arange(height) + 0.5)
    sx, sy = (px - width / 2) / scale + center[0], (py - height / 2) / scale + center[1]
    floor = (ride + 0.45) * L  # foot pivots sit half a liftarm above the ground
    # World position where each pixel's line of sight meets the ground.
    right, down, into = view
    depth = (floor - sx * right[1] - sy * down[1]) / into[1]
    x = sx * right[0] + sy * down[0] + depth * into[0] + moved * L
    z = sx * right[2] + sy * down[2] + depth * into[2]
    body_x = x - moved * L
    far = np.clip(np.hypot(body_x, z) / (48 * L), 0, 1)[..., None]
    near_color, far_color = np.array([0.50, 0.33, 0.21]), np.array([0.20, 0.11, 0.09])
    ground = near_color * (1 - far) + far_color * far
    stripe = np.abs((x / L + 4) % 8 - 4) < 0.12  # marks every 8 studs show the travel
    ground = np.where((stripe & (np.abs(z) < 30 * L))[..., None], ground * 0.72, ground)
    shadow = np.exp(-((body_x / (13 * L)) ** 4 + (z / (17 * L)) ** 4))[..., None]
    ground = ground * (1 - 0.55 * shadow)
    glow = np.clip(py / height, 0, 1)[..., None]
    sky = np.array([0.16, 0.09, 0.09]) * (1 - glow) + np.array([0.85, 0.40, 0.16]) * glow
    blend = np.clip((far - 0.75) / 0.25, 0, 1) * (body_x * into[0] + z * into[2] > 0)[..., None]
    image[empty] = (ground * (1 - blend) + sky * blend)[empty]
    return np.clip(image, 0, 1)


def render(library, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    _, ride, _ = travel(360)
    image = scene(library, 60, camera((0.52, 0.17, 0.84)), 1.65, (1800, 1500), (0, -180), ride[60], 0)
    plt.imsave(path, image)


def animate(library, path, frames=24):
    from PIL import Image

    moved, ride, total = travel(frames)
    moved = moved * round(total / 8) * 8 / total  # whole marks per loop, so it repeats cleanly
    images = []
    for k in range(frames):
        view = camera((0.35, 0.16, 0.9))
        # Follow the ride height so the ground, not the body, stays still.
        image = scene(library, 360 * k / frames, view, 0.95, (840, 720), (0, -175 + (ride[k] - ride[0]) * L), ride[k], moved[k])
        images.append(Image.fromarray((image * 255).astype(np.uint8)).quantize(128))
    images[0].save(path, save_all=True, append_images=images[1:], duration=90, loop=0)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ldraw", default="C:/Program Files/Studio 2.0/ldraw")
    parser.add_argument("--out", default="models/locomotion/klann")
    parser.add_argument("--bom", default="parts/bills_of_materials/locomotion_klann.csv")
    args = parser.parse_args()
    library = rig.Library(args.ldraw)
    angles = rig.check(library, build=build_walker)
    model = build_walker(60)
    print("{} parts, no collisions at {} crank angles".format(len(model.parts), angles))
    balance = balance_point(model, library)
    feet, margin = stability(balance)
    print("balance point x {:.1f}, z {:.1f} L; at least {} feet down; margin {:.1f} L".format(*balance, feet, margin))
    print("travel per crank turn {:.1f} L; ride height {:.2f} to {:.2f} L".format(
        travel(1)[2], *(f(travel(120)[1]) for f in (min, max))))
    out = Path(args.out)
    rig.write_ldraw(model, out / "war_walker.ldr", TITLE, "war_walker.py")
    rig.write_bom(model, args.bom, "locomotion/klann")
    render(library, out / "war_walker.png")
    animate(library, out / "war_walker.gif")


if __name__ == "__main__":
    main()
