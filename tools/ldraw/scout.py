"""Generate, check, and animate the scout: an eight-legged walker on the small Jansen legs.

Usage: python tools/ldraw/scout.py [--ldraw PATH] [--out models/locomotion/jansen]

Coordinates are in studs: x forward, y up, z to the left. Each side has a double frame
plate with gears between its two layers and four legs: a forward-facing pair on the
front crank and a rear-facing pair on the rear crank. The two legs of a pair are on
opposite faces of the plate, half a turn apart, so every corner always has a foot down.
A 40-tooth idler above the gears turns both cranks the same way; it is the side's input.
The left and right sides have separate inputs, so the scout steers like a tank.
"""

import argparse
from pathlib import Path

import numpy as np

import bench_legs as bench
import crab_walk_rig as rig
import war_walker as walker

L = rig.L
CRANK_X = 3  # x of the front crank; the rear crank is at -CRANK_X
IDLER = (0, 4)  # 40-tooth idler: 5 studs from both cranks
SIDE = 8  # z of each side's gear layer; its plates are 1 stud either side
TIE_X = 5  # x of the cross axles that join the two sides, at y = 6
REAR_PHASE = 0  # deg; set by main() from the search in phase()
rig.PARTS.update({
    "50451": ("Technic Axle 16L", "50451"),
    "60485": ("Technic Axle 9L", ""),
})
rig.AXLES += ("50451", "60485", "32073")
TURN_Y = np.diag([-1.0, 1, -1])  # half a turn about the vertical


def move(m, start, matrix, offset):
    """Turn the parts added since start, then shift them by offset studs."""
    for k in range(start, len(m.parts)):
        part, color, r, p, group = m.parts[k]
        m.parts[k] = (part, color, matrix @ r, matrix @ p + np.array(offset, float) * L, group)


def corner(m, angle, side_z, rear):
    """Two legs on one crank, built at the origin and then placed."""
    start = len(m.parts)
    for plate, facing, a in ((1, 1, angle), (-1, -1, angle + 180)):
        bench.add_jansen_leg(m, a, plate, facing)
    # The legs share one 9L axle at the fixed pivot, in place of their own 5L axles and bushes.
    pivot = walker.world(bench.jansen_pose(0)["A"], 0)
    m.parts[start:] = [p for p in m.parts[start:]
                       if not (p[0] in ("32073", "3713") and np.allclose(p[3][:2], pivot[:2] * L))]
    m.group = "Cranks"
    m.add("60485", rig.BLACK, pivot, rig.ROD)
    d = walker.flip(bench.jansen_pose(angle)["M"] / 2)
    turn = rig.spin(np.degrees(np.arctan2(d[1], d[0])))
    m.add("32073", rig.BLACK, (0, 0, 0), turn @ rig.ROD)
    m.add("3649", rig.GRAY, (0, 0, 0), turn)
    move(m, start, TURN_Y if rear else np.eye(3), (-CRANK_X if rear else CRANK_X, 0, side_z))
    return np.degrees(np.arctan2(d[1], d[0])) * (-1 if rear else 1)


def side(m, theta):
    """One side, built on the left at the given crank angle."""
    start = len(m.parts)
    m.group = "Side frame"
    for z in (SIDE - 1, SIDE + 1):
        for y in (-1, 0, 4, 6):
            walker.beam(m, "32278", bench.DARK, (-7, y), (7, y), z)
    for x in (-7, 7):
        walker.beam(m, "40490", bench.DARK, (x, -1), (x, 7), SIDE)
        for y in (0, 4, 6):
            m.add("6558", rig.BLUE, walker.world((x, y), SIDE), rig.ROD)
    front = corner(m, theta, SIDE, False)
    corner(m, REAR_PHASE - theta, SIDE, True)
    m.group = "Input"
    idler = rig.spin(4.5 - front)
    m.add("3649", rig.RED, walker.world(IDLER, SIDE), idler)
    m.add("60485", rig.BLACK, walker.world(IDLER, 5), idler @ rig.ROD)
    return start


def build(left=0, right=0):
    """The scout with each side's front crank at the given angle."""
    m = rig.Model()
    side(m, left)
    start = side(m, -right)
    move(m, start, TURN_Y, (0, 0, 0))
    m.group = "Cross axles"
    for x in (-TIE_X, TIE_X):
        m.add("50451", rig.BLACK, walker.world((x, 6), 0), rig.ROD)
        for z in (-SIDE, SIDE):
            m.add("3713", rig.GRAY, walker.world((x, 6), z), np.eye(3))
    return m


def feet(theta, rear_phase):
    """Lowest joint height of the front and rear pairs on one side."""
    def low(a):
        return min(bench.jansen_pose(a)["F"][1], bench.jansen_pose(a + 180)["F"][1])
    return low(theta), low(rear_phase - theta)


def phase():
    """Rear-crank phase, in 40-tooth gear teeth, that keeps the body most level."""
    best = None
    for k in range(0, 360, 9):
        pitch = np.ptp([np.subtract(*feet(t, k)) for t in range(0, 360, 3)])
        if best is None or pitch < best[0]:
            best = (pitch, k)
    return best[1]


def ground(library, m):
    """Height of the lowest point of every part, in studs below the crankshafts."""
    return max((library.triangles(p + ".dat") @ r.T + c)[:, :, 1].max() for p, _, r, c, _ in m.parts) / L


def check(library, step=6):
    """Collisions through a full turn, with the two sides at several phases apart."""
    poses = [(t, t + lag) for lag in (0, 90, 180) for t in range(0, 360, step)]
    for pose in poses:
        m = build(*pose)
        hits = rig.collisions(m, library)
        if hits:
            depth, i, j = max(hits)
            a, b = m.parts[i], m.parts[j]
            raise SystemExit("Collision at {}: {} at {} and {} at {}, {:.2f} LDU".format(
                pose, a[0], (a[3] / L).round(2), b[0], (b[3] / L).round(2), depth))
    loose = rig.loose_pins(build(), library)
    if loose:
        raise SystemExit("Loose pins at {}".format([(build().parts[i][3] / L).round(2) for i, _ in loose]))
    return len(poses)


def main():
    global REAR_PHASE
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from PIL import Image, ImageDraw, ImageFont

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ldraw", default="C:/Program Files/Studio 2.0/ldraw")
    parser.add_argument("--out", default="models/locomotion/jansen")
    parser.add_argument("--bom", default="parts/bills_of_materials/locomotion_jansen_scout.csv")
    parser.add_argument("--skip-check", action="store_true")
    args = parser.parse_args()
    library, out = rig.Library(args.ldraw), Path(args.out)
    REAR_PHASE = phase()
    pitch = np.ptp([np.subtract(*feet(t, REAR_PHASE)) for t in range(0, 360, 3)])
    print("rear phase {} deg, front-to-rear foot height difference {:.2f} L".format(REAR_PHASE, pitch), flush=True)
    m = build()
    if not args.skip_check:
        print("no collisions in {} poses".format(check(library)), flush=True)
    points = np.concatenate([library.triangles(p + ".dat").reshape(-1, 3) @ r.T + c for p, _, r, c, _ in m.parts])
    print("{} parts, size {} mm".format(len(m.parts), (np.ptp(points, axis=0) * 0.4).round()), flush=True)
    rig.write_ldraw(m, out / "scout.ldr", "Scout: eight-legged Jansen walker", "scout.py")
    rig.write_bom(m, args.bom, "locomotion/jansen")

    view = bench.view_from((0.55, 0.45, 0.7))
    middle = (view @ np.array([0, 4 * L, 0]))[:2]
    plt.imsave(out / "scout.png", np.clip(rig.rasterize(m, library, view, 2.0, (1300, 1000), middle), 0, 1))

    font = ImageFont.load_default(20)
    frames = []
    for left, right, label in ((10, 10, "Both sides: walk forward"), (10, -10, "Sides opposite: turn on the spot")):
        for k in range(18):
            image = rig.rasterize(build(left * k, right * k), library, view, 1.0, (760, 580), middle)
            frame = Image.fromarray((np.clip(image, 0, 1) * 255).astype(np.uint8))
            ImageDraw.Draw(frame).text((14, 10), label, fill=(0, 0, 0), font=font)
            frames.append(frame.quantize(64))
    frames[0].save(out / "scout.gif", save_all=True, append_images=frames[1:], duration=90, loop=0)


if __name__ == "__main__":
    main()
