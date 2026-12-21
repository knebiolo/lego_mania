"""Generate, check, and draw the launch rack, which holds three wound shredders and releases them in turn.

Usage: python tools/ldraw/launch_rack.py [--ldraw PATH] [--out models/drones]

Coordinates are in studs: x across the rack, y up from the cross axles, z forward, the way the drones
leave. Needs Pillow.
"""

import argparse
from functools import partial
from pathlib import Path

import numpy as np

import bench_legs as bench
import crab_walk_rig as rig
import shredder
import shredder_slim as slim
import war_walker as walker

L = rig.L
STATIONS = (0, -9, -18)  # z of each locking pin, first to leave first
DECK = 0.5  # height of the surface the drones stand on
PIN_Y = 2
HINGE_Z = -22  # cross axle that the rack swings on
OFFSET = np.sqrt(1.25)  # the pin is this far behind and below the drone's axle
CAMSHAFT = (5, -1)  # x, y
PULL = 1.95  # how far the cams draw the pins out
PIN_END = 1.6  # x of the pin's inner end when locked
rig.PARTS.update({
    "50451": ("Technic Axle 16L", ""),
    "6536": ("Technic Axle and Pin Connector Perpendicular", "6536"),
    "6632": ("Technic Liftarm Thin 1 x 3 with Axle Holes", ""),
})

ALONG_X = rig.frame((1, 0, 0), (0, 0, 1))  # axle or pin along x

rig.AXLES += ("50451",)
# Solid cams with rounded ends; Studio's boxes have square corners that reach too far.
rig.BOXES["6632"] = [((0, 0, 20), (9, 5, 20))] + [
    ((0, 0, z), size) for z in (0, 40) for size in ((6.4, 5, 6.4), (3.5, 5, 8.3), (8.3, 5, 3.5))]


def beam_yz(m, part, color, x, start, end):
    """A straight liftarm in the y-z plane between two (y, z) points, holes along x."""
    (y0, z0), (y1, z1) = start, end
    along = np.array([0, -(y1 - y0), z1 - z0], float)
    along /= np.linalg.norm(along)
    m.add(part, color, (x, -(y0 + y1) / 2, (z0 + z1) / 2), rig.frame(np.cross((1, 0, 0), along), along))


def shape_l(m, part, color, x, corner, long_dir, short_dir, length):
    """An L-shaped liftarm in the y-z plane. Directions are (y, z)."""
    def vector(v):
        return np.array([0, -v[0], v[1]], float)
    rig.add_l_shape(m, part, color, (x, -corner[0], corner[1]), vector(long_dir), vector(short_dir), length)


def drone(m, station, spin, travel=0, chaos=False):
    body = slim.build(spin, chaos=chaos)
    center = np.array([0, -(DECK + slim.RADIUS), STATIONS[station] + OFFSET + travel]) * L
    for part, color, matrix, position, _ in body.parts:
        m.parts.append((part, color, matrix, position + center, "Drone {}".format(station + 1)))


def build(turn=0, drones=(), pulled=(0, 0, 0), spin=0, chaos=False, travel=0):
    """The rack with the camshaft turned and each pin drawn out by part of PULL."""
    m = rig.Model()
    m.group = "Deck"
    for x in (-2, 0, 2):
        beam_yz(m, "32278", bench.DARK, x, (0, -12), (0, 2))
        beam_yz(m, "32525", bench.DARK, x, (0, -23), (0, -13))
    for z in STATIONS:
        for at in (z, z - 4):
            m.add("50451" if at == HINGE_Z else "3737", bench.BLACK, (0.5, 0, at), ALONG_X)
            for x in (-3, -1, 1, 3):
                m.add("3713", bench.GRAY, (x, 0, at), walker.ACROSS)
        for x in (4,) if z - 4 == HINGE_Z else (-4, 4):
            shape_l(m, "32526", rig.YELLOW, x, (0, z), (0, -1), (1, 0), 4)
        beam_yz(m, "32523", rig.YELLOW, 5, (0, z), (2, z))

    # The swing gear is fixed to a side beam by two pins, so the load does not twist the hinge axle.
    beam_yz(m, "32524", rig.YELLOW, -4, (0, HINGE_Z - 1), (0, HINGE_Z + 5))
    m.add("3649", bench.GRAY, (-5, 0, HINGE_Z), np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float))
    for dz in (-1, 1):
        m.add("43093", rig.BLUE, (-4.5, 0, HINGE_Z + dz), rig.frame((-1, 0, 0), (0, 0, 1)))

    m.group = "Pins"
    for z, out in zip(STATIONS, pulled):
        x = out * PULL
        m.add("32073", rig.RED, (PIN_END + 2.5 + x, -PIN_Y, z), ALONG_X)
        shape_l(m, "32140", rig.RED, 6 + x, (-1, z), (1, 0), (0, 1), 3)

    m.group = "Camshaft"
    x, y = CAMSHAFT
    m.add("50451", bench.BLACK, (x, -y, -6.5), rig.spin(turn) @ rig.ROD)
    m.add("3737", bench.BLACK, (x, -y, -19.5), rig.spin(turn) @ rig.ROD)
    m.add("59443", bench.GRAY, (x, -y, -14.5), rig.spin(turn))
    for k, z in enumerate(STATIONS):
        m.add("6536", bench.GRAY, (x, 0, z - 4), np.eye(3))
        # At rest the cams point up, away from the pins, and down.
        angle = np.radians(turn - 90 - 90 * k)
        arm = np.array([np.cos(angle), np.sin(angle), 0])
        for dz in (0.75, 1.25):
            m.add("6632", rig.RED, (x, -y, z + dz), rig.frame(np.cross((0, 0, 1), arm), arm))
    for z in (-3, -5):
        m.add("3713", bench.GRAY, (x, -y, z), rig.spin(turn))
    m.add("3648b", rig.BLUE, (x, -y, -24), rig.spin(turn))
    for k in drones:
        drone(m, k, spin, travel, chaos)
    return m



LOCKED = 296.565  # degrees; gear position that puts a free hole over the pin on a chaos drone
HINGE_HEIGHT = 9  # UNVERIFIED: hinge above the ground; the truck is not designed
LOWERED = -13  # degrees; lowest angle at which the cams stay off the ground at that height
MUZZLE = 2.5  # front end of the deck


def draw_out(angle):
    """Pin travel forced by a cam pointing the given number of degrees away from its pin."""
    a = np.radians(angle)
    if np.cos(a) <= 0:
        return 0.0
    tip = 2 * np.cos(a) + 0.45
    s = abs(np.sin(a))
    edge = (0.45 * np.cos(a) + 0.45) / s if s > 1e-6 else np.inf
    return max(0.0, min(tip, edge) - 0.5) / PULL


def pulled(turn):
    """Each pin after the camshaft has turned from rest. Pins stay out until pushed back by hand."""
    return tuple(1.0 if turn >= 90 * (k + 1) else draw_out(turn - 90 * (k + 1)) for k in range(3))


def rolled(distance):
    return LOCKED + np.degrees(distance / slim.RADIUS)


def clashes(m, library):
    """Collisions, apart from parts seated in each other and rubber brushing the deck."""
    seated = ({"3649", "43093"}, {"32073", "3649"}, {"12799", "44294"}, {"4519", "41669"},
              {"32062", "41669"}, {"32062", "3649"},
              {"6632", "50451"}, {"6632", "3737"})
    found = []
    for depth, i, j in rig.collisions(m, library):
        a, b = m.parts[i], m.parts[j]
        rubber = {"45590"} & {a[0], b[0]} and "Deck" in (a[4], b[4])
        if {a[0], b[0]} not in seated and not rubber:
            found.append("{} ({}) and {} ({}), {:.2f} LDU".format(a[0], a[4], b[0], b[4], depth))
    return found


def check(library):
    """Turn the camshaft through the launches, then run each drone out past the empty stations."""
    poses = []
    for turn in range(0, 361, 5):
        waiting = [k for k in range(3) if turn <= 90 * (k + 1)]
        poses.append(("camshaft at {}".format(turn), build(turn, waiting, pulled(turn), LOCKED, True)))
    for k in range(3):
        turn, length = 90 * (k + 1), MUZZLE - STATIONS[k]
        for distance in np.arange(0, length, 0.5):
            m = build(turn, range(k + 1, 3), pulled(turn), LOCKED, True)
            drone(m, k, rolled(distance), distance, True)
            poses.append(("drone {} after {} L".format(k + 1, distance), m))
    for name, m in poses:
        found = clashes(m, library)
        if found:
            raise SystemExit("{}: {}".format(name, found[0]))
    if rig.loose_pins(build(), library):
        raise SystemExit("A pin is not held along its full length")
    return len(poses)


def swing(m, angle):
    """Turn the rack about its hinge; 0 is level and 90 is upright."""
    lean = shredder.pitch(angle)
    hinge = np.array([0, 0, HINGE_Z]) * L
    m.parts = [(p, c, lean @ a, lean @ (x - hinge) + hinge, g) for p, c, a, x, g in m.parts]
    return m


def reach_down(library, angle):
    """Lowest point below the hinge for any camshaft position."""
    return max(((library.triangles(p + ".dat") @ a.T + x)[:, :, 1]).max() / L
               for turn in range(0, 360, 15) for p, _, a, x, _ in swing(build(turn), angle).parts)


def scene(angle, turn=0, distances=(0, 0, 0)):
    """The rack at an angle, with drones that have left it running on the ground."""
    m = build(turn, (), pulled(turn))
    for k, distance in enumerate(distances):
        if STATIONS[k] + distance < MUZZLE:
            drone(m, k, rolled(distance), distance, True)
    swing(m, angle)
    for k, distance in enumerate(distances):
        if STATIONS[k] + distance >= MUZZLE:
            drone(m, k, rolled(distance), distance, True)
            for n in range(len(m.parts) - 25, len(m.parts)):
                p, c, a, x, g = m.parts[n]
                m.parts[n] = (p, c, a, x + np.array([0, HINGE_HEIGHT + DECK, 0]) * L, g)
    return m


def frame(ldraw, pose):
    """Side view with the ground as a line."""
    from PIL import Image

    view = np.array([[0, 0, 1.0], [0, 1, 0], [-1, 0, 0]])  # from the right-hand side, muzzle to the right
    scale, size, center = 0.78, (900, 620), (-60, -170)
    image = rig.rasterize(scene(*pose), rig.Library(ldraw), view, scale, size, center)
    line = int((HINGE_HEIGHT * L - center[1]) * scale + size[1] / 2)
    image[line:line + 3] = 0.35
    return Image.fromarray((np.clip(image, 0, 1) * 255).astype(np.uint8))


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from concurrent.futures import ProcessPoolExecutor

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ldraw", default="C:/Program Files/Studio 2.0/ldraw")
    parser.add_argument("--out", default="models/drones")
    parser.add_argument("--bom", default="parts/bills_of_materials/drones_launch_rack.csv")
    args = parser.parse_args()
    library, out = rig.Library(args.ldraw), Path(args.out)
    print("{} parts, no collisions in {} poses".format(len(build().parts), check(library)), flush=True)
    loaded = build(0, (0, 1, 2), (0, 0, 0), LOCKED, True)
    points = np.concatenate([library.triangles(p + ".dat").reshape(-1, 3) @ a.T + x for p, _, a, x, _ in loaded.parts]) / L
    print("Loaded size in studs, across, high, long:", np.ptp(points, axis=0).round(1))
    for angle in (90, LOWERED):
        print("At {} degrees the rack reaches {:.1f} L below its hinge".format(angle, reach_down(library, angle)))
    rig.write_ldraw(loaded, out / "launch_rack.ldr", "Shredder launch rack, loaded", "launch_rack.py")
    rig.write_bom(build(), args.bom, "drones")
    view = bench.view_from((-0.68, 0.45, -0.58))
    middle = (view @ (np.array([1, -1, -9.5]) * L))[:2]
    plt.imsave(out / "launch_rack.png", np.clip(rig.rasterize(loaded, library, view, 1.75, (1300, 1000), middle), 0, 1))

    poses = [(a, 0) for a in np.linspace(90, LOWERED, 14)]
    times = [700] + [70] * 12 + [400]
    gone = [0.0, 0.0, 0.0]
    for k in range(3):
        for step in range(1, 4):
            poses.append((LOWERED, 90 * k + 30 * step, tuple(gone)))
            times.append(70)
            gone = [d + 5 if d else 0.0 for d in gone]
        for _ in range(8):
            gone = [d + 5 if d or n == k else 0.0 for n, d in enumerate(gone)]
            poses.append((LOWERED, 90 * (k + 1), tuple(gone)))
            times.append(60)
    poses += [(a, 360, (200, 200, 200)) for a in np.linspace(LOWERED, 90, 10)]
    times += [70] * 10
    with ProcessPoolExecutor() as pool:
        frames = [i.quantize(64) for i in pool.map(partial(frame, args.ldraw), poses)]
    frames[0].save(out / "launch_rack.gif", save_all=True, append_images=frames[1:], duration=times, loop=0)


if __name__ == "__main__":
    main()
