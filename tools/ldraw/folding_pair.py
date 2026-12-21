"""Generate, check, and draw a folding pair of large Jansen legs, one motor per pair.

Usage: python tools/ldraw/folding_pair.py [--ldraw PATH] [--out models/locomotion/jansen]

The legs are half a turn apart, so one foot is always down. They share one drive shaft, which is also
the hinge the pair folds on. Coordinates are in studs, as in heavy_leg.py: x outward from the vehicle, y up from the
crankshafts, z along the vehicle. Needs Pillow.
"""

import argparse
from pathlib import Path

import numpy as np

import bench_legs as bench
import crab_walk_rig as rig
import heavy_leg as heavy
import war_walker as walker

L, PITCH, LEGS = rig.L, 8, 2
PHASES = (0, 180)  # each crank has its own gear, so any whole tooth (9 degrees) would work
HINGE = np.array([-4.0, -2.0])  # drive shaft and fold axis
IDLER = (-4, 0)
SPACERS = ((-8, 0), (-6, -2))
TIES = (-7, 4, 5)
COVER = -2  # layer of the plate outside the first gears
rig.PARTS.update({
    "60485": ("Technic Axle 9L", ""),
    "3705": ("Technic Axle 4L", ""),
    "32062": ("Technic Axle 2L Notched", ""),
})
rig.AXLES += ("60485", "3705", "32062")


def add_leg(m, theta, z0):
    """One leg with its crank; layers are numbered as in heavy_leg.py, from z0."""
    leg = heavy.build(theta)
    keep = [p for p in leg.parts if p[4] in ("Crank", "Leg")]
    for part, color, matrix, position, group in keep:
        if part == "3737" or (part == "3713" and position[2] < 0) or position[2] > heavy.OUTER * L:
            continue  # the pivot axle and its outer bushes run through the whole pair
        m.parts.append((part, color, matrix, position + (0, 0, z0 * L), group))


def build(theta):
    """Pair in its walking position, with the first crank at theta degrees."""
    m = rig.Model()
    first = None
    for n, phase in enumerate(PHASES):
        at, z0 = heavy.pose(theta + phase), n * PITCH
        crank = walker.flip(at["M"] / heavy.CRANK)
        angle = np.degrees(np.arctan2(crank[1], crank[0]))
        turn, first = rig.spin(angle), angle if first is None else first
        m.group = "Drive"
        if n == 0:
            heavy.axle(m, "3705", bench.BLACK, (0, 0), 4, COVER - 0.5, turn)
        else:
            heavy.axle(m, "4519", bench.BLACK, (0, 0), 3, z0 - 1.5, turn)
        heavy.axle(m, "32062", bench.BLACK, (0, 0), 2, z0 + 4.5, turn)
        m.add("3649", bench.GRAY, walker.world((0, 0), z0 - 1), turn)
        idler = rig.spin(7.5 - angle * 5 / 3)
        heavy.axle(m, "4519", bench.BLACK, IDLER, 3, z0 - 2.5, idler)
        m.add("3648b", bench.RED, walker.world(IDLER, z0 - 1), idler)
        m.add("10928", bench.TAN, walker.world(HINGE, z0 - 1), rig.spin(5 * first))
        add_leg(m, theta + phase, z0)

    shaft = rig.spin(5 * first)
    m.group = "Drive"
    for n in range(LEGS + 1):
        heavy.axle(m, "3707", bench.BLACK, HINGE, 8, n * PITCH - 5, shaft)
    for n in range(LEGS):
        m.add("59443", bench.GRAY, walker.world(HINGE, n * PITCH + 3), shaft)
        for z in (1.5, 4.5):
            m.add("32123b", bench.GRAY, walker.world(HINGE, n * PITCH + z - 0.25 * np.sign(z - 3)), shaft)

    m.group = "Frame"
    for z in [COVER] + [n * PITCH + z for n in range(LEGS) for z in (0, heavy.OUTER)]:
        walker.beam(m, "32278", bench.DARK, (-8, 0), (6, 0), z)
        walker.beam(m, "32278", bench.DARK, (-7, -2), (7, -2), z)
    for n in range(LEGS):
        for x, y in SPACERS + ((7, -2),):
            last = n == LEGS - 1
            heavy.axle(m, "60485" if last else "3707", bench.BLACK, (x, y), 9 if last else 8, n * PITCH - 1.5)
            m.add("3713", bench.GRAY, walker.world((x, y), n * PITCH - 1), np.eye(3))
            if last:
                m.add("3713", bench.GRAY, walker.world((x, y), n * PITCH + 7), np.eye(3))
        for x, y in SPACERS:
            for part, z in (("59443", 1.5), ("59443", 3.5), ("3713", 5)):
                m.add(part, bench.GRAY, walker.world((x, y), n * PITCH + z), np.eye(3))
    for n in range(LEGS + 1):
        for x in TIES:
            walker.beam(m, "32523", bench.DARK, (x, -2), (x, 0), n * PITCH - 1)
            for y in (-2, 0):
                if n == LEGS:
                    m.add("2780", bench.BLACK, walker.world((x, y), n * PITCH - 1.5), rig.ROD)
                else:
                    m.add("6558", rig.BLUE, walker.world((x, y), n * PITCH - 1), rig.ROD)
    return m


# --- Layout study: where the pairs, wheels, and gearbox could sit on the vehicle ----------------

HALF_WIDTH = 13  # hinge to vehicle centerline
FOLD, PARK = 125, 54  # degrees: fold angle, and first-crank angle to stop at before folding
TIRE = "44772c01"  # UNVERIFIED: stand-in 94.8 mm tire until the owner chooses one
TIRE_RADIUS, TIRE_WIDTH = 94.8 / 16, 5.5
TIRE_LIFT = 10 / 8  # wanted gap under the tires when walking, 10 mm
TIRE_OUT = 1.0  # outer face of the tire, outboard of the hinge
SOLE = 0.5  # the foot is the rounded end of a beam
GEARBOX_DROP = 3  # middle of the gearbox below the hinges
ROW = 12  # distance of the front and rear pairs' centers from the vehicle's center


def soles(theta):
    return min(heavy.foot(theta + p)[1] for p in PHASES) - SOLE - HINGE[1]


def wheel_height():
    """Wheel center above the hinge (negative), set by the highest the body's support ever is."""
    return max(soles(t) for t in range(0, 360, 3)) + TIRE_LIFT + TIRE_RADIUS


def outline(theta, library):
    """Cross-section points of a pair, relative to the hinge, y up."""
    parts = build(theta).parts
    points = [library.triangles(p + ".dat").reshape(-1, 3) @ m.T + x for p, _, m, x, _ in parts]
    return np.unique((np.concatenate(points)[:, :2] / L * (1, -1) - HINGE).round(2), axis=0)


def turned(points, degrees):
    a = np.radians(degrees)
    return points @ np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])


def check_layout(library):
    """Margins in studs of the stand-in tire and the opposite pair, from part corner points."""
    low, high = wheel_height() - TIRE_RADIUS, wheel_height() + TIRE_RADIUS

    def gap(points):
        dx = np.maximum(points[:, 0] - TIRE_OUT, TIRE_OUT - TIRE_WIDTH - points[:, 0])
        dy = np.maximum(points[:, 1] - high, low - points[:, 1])
        return np.maximum(dx, dy).min()  # negative inside the tire

    walking = min(gap(outline(t, library)) for t in range(0, 360, 6))
    parked = outline(PARK, library)
    folding = min(gap(turned(parked, d)) for d in range(0, FOLD + 1, 5))
    folded = turned(parked, FOLD)
    opposite = 2 * (HALF_WIDTH + folded[:, 0].min())
    reach = max(outline(t, library)[:, 0].max() for t in range(0, 360, 6))
    planted = [heavy.foot(t)[0] - HINGE[0] for t in range(0, 360, 3)
               if heavy.foot(t)[1] <= heavy.foot(t + 180)[1]]
    print("Tire gap: {:.2f} walking, {:.2f} while folding. Gap between folded pairs: {:.2f}".format(
        walking, folding, opposite))
    print("Width: {:.1f} over tires, {:.1f} over folded legs, {:.1f} walking".format(
        2 * (HALF_WIDTH + TIRE_OUT), 2 * (HALF_WIDTH + folded[:, 0].max()), 2 * (HALF_WIDTH + reach)))
    print("Height when driving {:.1f}; hinge height when driving {:.1f}".format(folded[:, 1].max() - low, -low))
    print("Planted foot is {:.1f} to {:.1f} outboard of the hinge".format(min(planted), max(planted)))
    if min(walking, folding, opposite) < 0:
        raise SystemExit("The layout does not fit")


def layout(theta, fold, rows=(-ROW, ROW)):
    """Opposite pairs, wheels, and the three-speed gearbox, with the hinges at height 0."""
    import gearboxes

    m = rig.Model()
    tilt = rig.spin(-fold)
    center = np.array([HINGE[0], -HINGE[1], 7]) * L
    for row in rows:
        for side in (1, -1):
            place = np.diag([side, 1.0, side])  # the left pair is the right pair turned around
            offset = np.array([side * HALF_WIDTH, 0, row]) * L
            # The left cranks turn the other way, so that both sides walk in the same direction.
            pair = build(theta if side > 0 else 2 * PARK - theta).parts
            for part, color, matrix, position, group in pair:
                m.parts.append((part, color, place @ tilt @ matrix,
                                place @ tilt @ (position - center) + offset, "{} {}".format(side, row)))
            x = side * (HALF_WIDTH + TIRE_OUT - TIRE_WIDTH / 2)
            m.group = "Wheels"
            m.add(TIRE, bench.BLACK, (x, -wheel_height(), row), rig.frame((0, 0, -side), (side, 0, 0)))
    box = gearboxes.three_speed(1).parts
    middle = np.mean([p[3] for p in box], axis=0)
    for part, color, matrix, position, _ in box:
        m.parts.append((part, color, matrix, position - middle + (0, GEARBOX_DROP * L, 0), "Gearbox"))
    return m


def check_clearance(library):
    """Solid check between the pairs, wheels, and gearbox: walking, folding, and driving."""
    poses = [(t, 0) for t in range(PARK, PARK + 360, 15)] + [(PARK, f) for f in range(5, FOLD + 1, 5)]
    for theta, fold in poses:
        m = layout(theta, fold)
        for depth, i, j in rig.collisions(m, library):
            a, b = m.parts[i], m.parts[j]
            if a[4] != b[4]:
                raise SystemExit("Layout collision at crank {}, fold {}: {} {} and {} {}, {:.2f} LDU".format(
                    theta, fold, a[0], a[4], b[0], b[4], depth))
    return len(poses)


def ground(theta, fold):
    """Ground height relative to the hinges: the lower of the feet and the tires."""
    feet = [heavy.foot(t + p) - HINGE for t in (theta, 2 * PARK - theta) for p in PHASES]
    return min(min(turned(np.array(feet), fold)[:, 1]) - SOLE, wheel_height() - TIRE_RADIUS)


def picture(ldraw, pose, view=np.eye(3), scale=0.62, size=(1080, 660), middle=-430, rows=(-ROW,)):
    """The layout with the ground held at a fixed height in the picture."""
    from PIL import Image

    drop = np.array([0, ground(*pose) * L, 0])  # moves the model so that the ground is at zero
    image = rig.rasterize(layout(*pose, rows=rows), rig.Library(ldraw), view, scale, size, (0, middle),
                          (view @ drop)[:2])
    if np.allclose(view, np.eye(3)):
        line = int(-middle * scale + size[1] / 2)
        image[line:line + 3] = 0.35
    return Image.fromarray((np.clip(image, 0, 1) * 255).astype(np.uint8))


def main():
    from concurrent.futures import ProcessPoolExecutor
    from functools import partial
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ldraw", default="C:/Program Files/Studio 2.0/ldraw")
    parser.add_argument("--out", default="models/locomotion/jansen")
    parser.add_argument("--bom", default="parts/bills_of_materials/locomotion_jansen_folding_pair.csv")
    args = parser.parse_args()
    library, out = rig.Library(args.ldraw), Path(args.out)
    angles = rig.check(library, build=build)
    model = build(PARK)
    print("{} parts, no collisions at {} crank angles".format(len(model.parts), angles), flush=True)
    load = heavy.strength.forces(heavy.strength.SELECTED, LEGS)
    print("Per unit of load on one foot: torque {:.2f} L, largest link force {:.2f}; bounce {:.2f} L".format(
        load["torque"], max(load["links"].values()), load["bounce"]))
    check_layout(library)
    print("Layout: no collisions in {} poses".format(check_clearance(library)), flush=True)
    rig.write_ldraw(model, out / "folding_pair.ldr", "Folding pair of large Jansen legs", "folding_pair.py")
    rig.write_bom(model, args.bom, "locomotion/jansen")
    view = bench.view_from((-0.5, 0.28, -0.82))
    plt.imsave(out / "folding_pair.png",
               np.clip(rig.rasterize(model, library, view, 1.5, (1300, 1150), (30, 160)), 0, 1))

    view = bench.view_from((-0.55, 0.3, -0.78))
    still = partial(picture, args.ldraw, view=view, scale=0.58, size=(1050, 800), middle=-400, rows=(-ROW, ROW))
    walk = [(t, 0) for t in range(PARK, PARK + 360, 12)]
    fold = [(PARK, f) for f in np.linspace(0, FOLD, 16)]
    with ProcessPoolExecutor() as pool:
        stills = list(pool.map(still, [(PARK, 0), (PARK, FOLD)]))
        frames = list(pool.map(partial(picture, args.ldraw), walk + fold))
    both = np.concatenate([np.asarray(i) for i in stills], axis=1)
    plt.imsave(out / "folding_layout.png", both)
    frames = [i.quantize(64) for i in frames]
    frames += frames[:-17:-1]
    times = [80] * len(walk) + [80] * 15 + [1200] + [80] * 16
    frames[0].save(out / "folding_layout.gif", save_all=True, append_images=frames[1:], duration=times, loop=0)


if __name__ == "__main__":
    main()
