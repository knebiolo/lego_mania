"""Generate, check, and draw the slim shredder, ground drones that roll on 40-tooth gears.

The chaos version has a rubber hoof on each gear, half a turn apart, so that it lurches.

Usage: python tools/ldraw/shredder_slim.py [--ldraw PATH] [--out models/drones]

Coordinates are as in shredder.py. Needs Pillow.
"""

import argparse
from functools import partial
from pathlib import Path

import numpy as np

import bench_legs as bench
import crab_walk_rig as rig
import shredder
import war_walker as walker

L = rig.L
RADIUS = rig.CYLINDERS["3649"][1] / L  # tips of the gear teeth
rig.AXLES += ("44294", "32062")
TAIL = np.array([-5.0, -1.0])  # z, y of the rearmost pin hole in the motor
rig.PARTS.update({
    "44294": ("Technic Axle 7L", ""),
    "43093": ("Technic Axle Pin with Friction", ""),
    "45590": ("Technic Axle Joiner Double Flexible", ""),
    "32062": ("Technic Axle 2L Notched", ""),
})


def tilt():
    """Angle at which the round rear corner of the motor rests on the floor."""
    reach = np.hypot(*TAIL)
    return np.degrees(np.arcsin((RADIUS - 0.5) / reach) - np.arcsin(-TAIL[1] / reach))


def build(spin=0, chaos=False):
    m = rig.Model()
    lean, roll = shredder.pitch(tilt()), shredder.pitch(-spin)
    across = rig.frame((1, 0, 0), (0, 0, 1))
    m.group = "Motor and tail"
    m.add("12799", bench.GRAY, (0, 0, 0), lean)
    end = lean @ np.array([0, -TAIL[1], TAIL[0]])
    m.add("4519", bench.BLACK, end, across)
    for s in (-1, 1):
        walker.tooth(m, end + (s, 0, 0), (0, 0, -1), (1, 0, 0))  # trails flat on the floor

    m.group = "Wheels and claws"
    m.add("44294", bench.BLACK, (0, 0, 0), roll @ across)
    for s in (-1, 1):
        m.add("3649", bench.GRAY, (2 * s, 0, 0), roll @ np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float))
        m.add("3713", bench.GRAY, (3 * s, 0, 0), roll @ walker.ACROSS)
        start = 180 * (chaos and s < 0)  # the left gear is half a turn behind
        for k in (1, 2) if chaos else range(4):
            # The gear's four outer cross holes are 1L from its center and fix each blade's
            # direction. Rolling forward, the top moves forward, so the blades sweep back.
            turn = roll @ shredder.pitch(90 * k + start)
            hole, out = turn @ np.array([0, -1.0, 0]), turn @ np.array([0, 0, -1.0])
            m.add("32062", bench.BLACK, hole + (2.5 * s, 0, 0), rig.frame((1, 0, 0), out))
            walker.tooth(m, hole + (3 * s, 0, 0), out, (s, 0, 0))
        if chaos:
            turn = roll @ shredder.pitch(start)
            out = turn @ np.array([0, -1.0, 0])
            for z in (-0.5, 0.5):
                hole = turn @ np.array([0, -1.5, z])
                m.add("43093", rig.BLUE, hole + (2.5 * s, 0, 0), rig.frame((s, 0, 0), out))
                m.add("45590", bench.RED, hole + (3 * s, 0, 0), rig.frame(out, (1, 0, 0)))
    return m


def lurch(library, spin=0):
    """The chaos version with its body rocked so that both gears or hooves touch the floor."""
    m = build(spin, chaos=True)
    low = {-1: RADIUS, 1: RADIUS}
    for part, _, matrix, position, _ in m.parts:
        if part == "45590":
            reach = (library.triangles(part + ".dat") @ matrix.T + position)[:, :, 1].max() / L
            side = int(np.sign(position[0]))
            low[side] = max(low[side], reach)
    rock = rig.spin(-np.degrees(np.arctan2(low[1] - low[-1], 5)))
    lift = np.array([0, RADIUS - (low[1] + low[-1]) / 2, 0]) * L
    m.parts = [(p, c, rock @ a, rock @ x + lift, g) for p, c, a, x, g in m.parts]
    return m


def main():
    import matplotlib
    matplotlib.use("Agg")

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ldraw", default="C:/Program Files/Studio 2.0/ldraw")
    parser.add_argument("--out", default="models/drones")
    parser.add_argument("--bom", default="parts/bills_of_materials/drones_shredder_slim.csv")
    args = parser.parse_args()
    library = rig.Library(args.ldraw)
    gap = shredder.check(library, build, RADIUS, 90)
    points = np.concatenate([library.triangles(p + ".dat").reshape(-1, 3) @ r.T + x for p, _, r, x, _ in build().parts])
    print("{} parts, no collisions. Blades clear the floor by {:.2f} L; the body leans {:.1f} degrees".format(
        len(build().parts), gap, tilt()))
    print("Width, height, length in mm:", (np.ptp(points, axis=0) * 0.4).round())
    shredder.export(library, build, Path(args.out) / "shredder_slim", "Slim shredder ground drone",
                    "shredder_slim.py", args.bom, 90)

    wild = partial(build, chaos=True)
    shredder.check(library, wild, RADIUS, 360, soft=("45590",))
    kick = max((library.triangles("45590.dat") @ a.T + x)[:, :, 1].max() / L
               for s in range(0, 360, 3) for p, _, a, x, _ in wild(s).parts if p == "45590") - RADIUS
    print("Chaos: {} parts, no collisions. Each hoof lifts its side by {:.2f} L".format(len(wild().parts), kick))
    shredder.export(library, partial(lurch, library), Path(args.out) / "shredder_chaos", "Chaos shredder ground drone",
                    "shredder_slim.py", args.bom.replace("_slim", "_chaos"), 360, 10)


if __name__ == "__main__":
    main()
