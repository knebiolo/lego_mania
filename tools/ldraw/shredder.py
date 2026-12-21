"""Generate, check, and draw the shredder, a rolling ground drone driven by a pullback motor.

Usage: python tools/ldraw/shredder.py [--ldraw PATH] [--out models/drones]

Coordinates are in studs: x across, y up from the axle, z forward. Needs Pillow.
"""

import argparse
from pathlib import Path

import numpy as np

import bench_legs as bench
import crab_walk_rig as rig
import war_walker as walker

L = rig.L
RADIUS = 3.5  # tire
WHEEL = 3.5  # distance of each wheel center from the middle
BLADE = WHEEL + 2
TAIL = (-4, -8)  # z of the first and last holes of the tail beams
PIVOT = np.array([TAIL[1], -1.0])  # z, y of the claw
rig.PARTS.update({
    "12799": ("Pullback Motor 6 x 5 x 3", "12787c01"),
    "56908": ("Wheel 43.2 x 26 with 6 Pin Holes", ""),
    "41897": ("Tire 56 x 28 ZR Street", "41897"),
    "18651": ("Technic Axle 2L with Pin with Friction Ridges", "18651"),
})
rig.HOLDERS += ("12799",)
TIRE = 256
rig.RGB[TIRE] = (40, 41, 44)


def pitch(degrees):
    """Rotation about the x axis that lowers the tail for positive angles."""
    a = np.radians(degrees)
    return np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])


def tilt():
    """Angle at which the round ends of the tail beams rest on the floor."""
    reach, end = np.hypot(*PIVOT), 9 / L
    return np.degrees(np.arcsin((RADIUS - end) / reach) - np.arcsin(-PIVOT[1] / reach))


def build(spin=0):
    m = rig.Model()
    lean = pitch(tilt())

    def body(part, color, x, y, z, matrix):
        m.add(part, color, lean @ np.array([x, -y, z], float), lean @ matrix)

    across = rig.frame((1, 0, 0), (0, 0, 1))  # axle or pin along x
    beam = rig.frame((0, 1, 0), (0, 0, 1))  # beam along z, holes along x
    m.group = "Motor and tail"
    body("12799", bench.GRAY, 0, 0, 0, np.eye(3))
    for s in (-1, 1):
        body("32316", bench.DARK, s, -1, sum(TAIL) / 2, beam)
    for z in (-4, -5):
        body("6558", rig.BLUE, 0, -1, z, across)
    body("32073", bench.BLACK, 0, PIVOT[1], PIVOT[0], across)
    for s in (-1, 1):
        body("3713", bench.GRAY, 2 * s, PIVOT[1], PIVOT[0], walker.ACROSS)
    # The claw hangs loose, so it trails flat along the floor whatever the lean.
    hub = lean @ np.array([0, -PIVOT[1], PIVOT[0]])
    walker.tooth(m, hub, (0, 0, -1), (1, 0, 0))

    m.group = "Wheels and blades"
    roll = pitch(-spin)  # rolling forward
    m.add("3708", bench.BLACK, (0, 0, 0), roll @ across)
    for s in (-1, 1):
        for offset in (2, WHEEL + 1.5):
            m.add("3713", bench.GRAY, (s * offset, 0, 0), roll @ walker.ACROSS)
        face = np.array([[0, 0, s], [0, 1, 0], [-s, 0, 0]], float)  # local z outward
        m.add("56908", bench.RED, (s * WHEEL, 0, 0), roll @ face)
        m.add("41897", TIRE, (s * WHEEL, 0, 0), roll @ face)
        for k in range(6):
            a = np.radians(60 * k)
            out = roll @ np.array([0, np.sin(a), np.cos(a)])
            m.add("18651", bench.TAN, out + (s * (WHEEL + 1), 0, 0), rig.frame((s, 0, 0), out))
            walker.tooth(m, out + (s * BLADE, 0, 0), out, (s, 0, 0))
    return m



def check(library, build=build, radius=RADIUS, turn=60, soft=()):
    """Check a drone whose blades repeat every turn degrees; return the gap under the blades.

    Soft parts are meant to hit the floor."""
    # An axle in the part's own cross hole. The motor's socket turns with the axle, but not in
    # Studio's collision file.
    sockets = ({"12799", "44294"}, {"12799", "3708"}, {"32073", "41669"}, {"4519", "41669"}, {"32062", "41669"},
               {"32062", "3649"})
    lowest = 0
    for spin in range(0, turn, 3):
        m = build(spin)
        for depth, i, j in rig.collisions(m, library):
            a, b = m.parts[i], m.parts[j]
            if {a[0], b[0]} not in sockets:
                raise SystemExit("Collision at {} deg: {} and {}, {:.2f} LDU".format(spin, a[0], b[0], depth))
        for part, _, matrix, position, _ in m.parts:
            low = (library.triangles(part + ".dat") @ matrix.T + position)[:, :, 1].max() / L
            if part == "41669" and abs(position[0]) > L:
                lowest = max(lowest, low)
            elif part not in soft and low > radius + 0.05:
                raise SystemExit("{} is {:.2f} L below the floor".format(part, low - radius))
    if rig.loose_pins(build(), library):
        raise SystemExit("A pin is not held along its full length")
    return radius - lowest


def main():
    import matplotlib
    matplotlib.use("Agg")

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ldraw", default="C:/Program Files/Studio 2.0/ldraw")
    parser.add_argument("--out", default="models/drones")
    parser.add_argument("--bom", default="parts/bills_of_materials/drones_shredder.csv")
    args = parser.parse_args()
    library, out = rig.Library(args.ldraw), Path(args.out)
    gap, model = check(library), build()
    print("{} parts, no collisions. Blade tips clear the floor by {:.2f} L; the body leans {:.1f} degrees".format(
        len(model.parts), gap, tilt()))
    export(library, build, out / "shredder", "Shredder ground drone", "shredder.py", args.bom, 60)


def export(library, build, path, title, script, bom, turn, step=6):
    """Write the LDraw file, parts list, picture, and animation of a drone."""
    import matplotlib.pyplot as plt
    from PIL import Image

    rig.write_ldraw(build(), path.with_suffix(".ldr"), title, script)
    rig.write_bom(build(), bom, "drones")
    view = bench.view_from((-0.62, 0.38, -0.68))
    middle = (view @ np.array([0, 10, -50]))[:2]
    image = rig.rasterize(build(), library, view, 3.1, (1100, 900), middle)
    plt.imsave(path.with_suffix(".png"), np.clip(image, 0, 1))
    frames = []
    for spin in range(0, turn, step):
        image = rig.rasterize(build(spin), library, view, 1.9, (680, 560), middle)
        frames.append(Image.fromarray((np.clip(image, 0, 1) * 255).astype(np.uint8)).quantize(64))
    frames[0].save(path.with_suffix(".gif"), save_all=True, append_images=frames[1:], duration=50, loop=0)


if __name__ == "__main__":
    main()
