"""Generate, check, and draw a load-test rig for one large Jansen leg held at both ends.

Usage: python tools/ldraw/heavy_leg.py [--ldraw PATH] [--out models/locomotion/jansen]

The leg comes from tools/kinematics/jansen_strength.py. Coordinates are in studs: x along the
walking direction, y up, z outward from the inner plate of the leg. Needs Pillow.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path

import numpy as np

import bench_legs as bench
import crab_walk_rig as rig
import war_walker as walker
import jansen_strength as strength  # found through the path that bench_legs adds

L, CRANK = rig.L, 3
OUTER = 6  # layer of the outer plate
REAR = -8  # position of the rear plate, behind the gears
SIZE = dict(zip(strength.jansen.NAMES, strength.SELECTED))
SPARE_FIRST = "e"  # its spare hole is at the first joint; on other odd links, at the second
COLORS = dict(j=25, k=25, b=1, d=1, e=1, c=71, f=71, g=14, h=14, i=14)
rig.PARTS.update({
    "32449": ("Technic Liftarm Thin 1 x 4 with Axle Holes", ""),
    "3707": ("Technic Axle 8L", ""),
    "41239": ("Technic Liftarm Thick 1 x 13", ""),
    "59443": ("Technic Axle Connector, Smooth", ""),
})
BEAM = dict(bench.BEAM)
BEAM.update({13: "41239", 15: "32278"})
rig.HOLDERS += ("41239",)
rig.AXLES += ("3707",)
rig.CYLINDERS["59443"] = (2, 8.5, 20)


def pose(angle):
    strength.jansen.CRANK = CRANK
    at = strength.joints(strength.SELECTED, np.radians([angle]))
    return {n: p[0] * (-1, 1) for n, p in at.items()}  # leg on the +x side


def foot(angle):
    return pose(angle)["F"]


def axle(m, part, color, position, length, start, turn=np.eye(3)):
    m.add(part, color, walker.world(position, start + length / 2), turn @ rig.ROD)


def plate(m, z, tie):
    """Two beams tied by 3L uprights in the layer beside them."""
    walker.beam(m, "32525", bench.DARK, (-8, 0), (2, 0), z)
    walker.beam(m, "32525", bench.DARK, (-1, -2), (9, -2), z)
    for x in (1, 2):
        walker.beam(m, "32523", bench.DARK, (x, -2), (x, 0), z + tie)
        for y in (-2, 0):
            m.add("2780", bench.BLACK, walker.world((x, y), z + tie / 2), rig.ROD)


def build(theta):
    m, at = rig.Model(), pose(theta)
    origin, pivot = at["O"], at["A"]
    m.group = "Frame"
    plate(m, REAR, 1)
    plate(m, 0, -1)
    for x, y, holes in ((-7, 0, (-7, -6)), (8, -2, (8, 9))):
        m.add("64179", bench.DARK, walker.world((x, y), REAR / 2), np.eye(3))
        for hole in holes:
            for z in (REAR + 0.5, -0.5):
                m.add("2780", bench.BLACK, walker.world((hole, y), z), rig.ROD)

    m.group = "Drive"
    crank = walker.flip((at["M"] - origin) / CRANK)
    turn = rig.spin(np.degrees(np.arctan2(crank[1], crank[0])))
    fast = rig.spin(22.5 - 5 * np.degrees(np.arctan2(crank[1], crank[0])))
    axle(m, "3737", bench.BLACK, origin, 10, REAR - 0.5, turn)
    m.add("3649", bench.GRAY, walker.world(origin, -4), turn)
    axle(m, "3708", bench.BLACK, (-3, 0), 12, REAR - 3.5, fast)
    m.add("10928", bench.TAN, walker.world((-3, 0), -4), fast)
    m.add("3648b", bench.RED, walker.world((-3, 0), REAR - 3), fast)
    for x, spin in ((0, turn), (-3, fast)):
        for z in (REAR + 1, -5, -3, -1):
            m.add("3713", bench.GRAY, walker.world((x, 0), z), spin)

    m.group = "Crank"
    for z in (0.75, 1.25, 4.75, 5.25):
        m.add("32449", bench.RED, walker.world(at["M"] / 2, z), rig.frame(np.cross((0, 0, 1), crank), crank))
    axle(m, "32073", bench.BLACK, at["M"], 5, 0.5, turn)
    m.add("3713", bench.GRAY, walker.world(at["M"], 2), turn)

    m.group = "Leg"
    for name, (p, q) in strength.ENDS.items():
        start, end = at[p], at[q]
        spare = (end - start) / SIZE[name] * (SIZE[name] % 2)
        start, end = (start - spare, end) if name in SPARE_FIRST else (start, end + spare)
        walker.beam(m, BEAM[SIZE[name] + 1 + SIZE[name] % 2], COLORS[name], start, end, strength.LAYER[name])
    for joint, part, z in (("F", "3673", 1.5), ("P", "32556", 2), ("R", "32556", 3), ("S", "32556", 3)):
        m.add(part, bench.TAN, walker.world(at[joint], z), rig.ROD)
    axle(m, "32073", bench.BLACK, at["Q"], 5, 0)
    for z in (0.25, 4.75):
        m.add("32123b", bench.GRAY, walker.world(at["Q"], z), np.eye(3))
    axle(m, "3737", bench.BLACK, pivot, 10, -2.5)  # held by the cross frame and both plates
    for z in (-2, 4, 5, OUTER + 1):
        m.add("3713", bench.GRAY, walker.world(pivot, z), np.eye(3))

    m.group = "Outer support"
    plate(m, OUTER, 1)
    axle(m, "4519", bench.BLACK, origin, 3, 4.5, turn)
    m.add("3713", bench.GRAY, walker.world(origin, OUTER + 1), turn)
    for x in (-8, -5):
        axle(m, "3707", bench.BLACK, (x, 0), 8, -0.5)
        for part, z in (("59443", 1.5), ("59443", 3.5), ("3713", 5), ("3713", OUTER + 1)):
            m.add(part, bench.GRAY, walker.world((x, 0), z), np.eye(3))
    return m


def frame_image(ldraw, theta):
    """Side view with the foot path. The outer plate is left out so the leg can be seen."""
    from PIL import Image, ImageDraw

    size, scale, center = (760, 820), 1.15, (110, 110)
    model = build(theta)
    model.parts = [p for p in model.parts if p[4] != "Outer support"]
    flip_z = np.diag([1.0, 1.0, -1.0])
    image = rig.rasterize(model, rig.Library(ldraw), flip_z, scale, size, center)
    picture = Image.fromarray((np.clip(image, 0, 1) * 255).astype(np.uint8))
    draw = ImageDraw.Draw(picture)

    def px(p):
        return tuple((np.array([p[0], -p[1]]) * L - center) * scale + np.array(size) / 2)

    draw.line([px(foot(a)) for a in range(0, 361, 3)], fill=(200, 30, 20), width=3)
    x, y = px(foot(theta))
    draw.ellipse((x - 7, y - 7, x + 7, y + 7), fill=(200, 30, 20), outline=(255, 255, 255), width=2)
    return picture


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ldraw", default="C:/Program Files/Studio 2.0/ldraw")
    parser.add_argument("--out", default="models/locomotion/jansen")
    parser.add_argument("--bom", default="parts/bills_of_materials/locomotion_jansen_heavy.csv")
    args = parser.parse_args()
    library, out = rig.Library(args.ldraw), Path(args.out)
    angles = rig.check(library, build=build)
    model = build(60)
    print("{} parts, no collisions at {} crank angles".format(len(model.parts), angles), flush=True)
    rig.write_ldraw(model, out / "heavy_leg.ldr", "Large Jansen leg, load-test rig", "heavy_leg.py")
    rig.write_bom(model, args.bom, "locomotion/jansen")
    view = bench.view_from((-0.5, 0.28, -0.82))
    plt.imsave(out / "heavy_leg.png", np.clip(rig.rasterize(model, library, view, 1.7, (1300, 1250), (-10, 110)), 0, 1))
    with ProcessPoolExecutor() as pool:
        images = [i.quantize(64) for i in pool.map(partial(frame_image, args.ldraw), range(0, 360, 10))]
    images[0].save(out / "heavy_leg.gif", save_all=True, append_images=images[1:], duration=80, loop=0)


if __name__ == "__main__":
    main()
