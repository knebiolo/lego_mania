"""Generate, check, and animate two bare bench rigs: a pair of Klann legs and a pair of Jansen legs.

Usage: python tools/ldraw/bench_legs.py [--ldraw PATH] [--out models/locomotion]

Each rig has one crankshaft with a leg at each end, half a turn apart, turned through an
8:40 gear pair by a 24-tooth gear used as a knob. Coordinates are in studs: x along the
walking direction, y up, z along the crankshaft. Needs Pillow for the animation.
"""

import argparse
import sys
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path

import numpy as np

import crab_walk_rig as rig
import war_walker as walker

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "kinematics"))
import jansen_search as jansen  # noqa: E402

L = rig.L
BLACK, GRAY, DARK, RED, BLUE, YELLOW, ORANGE, GREEN, TAN = 0, 71, 72, 4, 1, 14, 25, 2, 19
rig.RGB.update({25: (254, 138, 24), 2: (35, 120, 65)})
rig.PARTS.update({
    "32556": ("Technic Pin 3L without Friction", ""),
    "3749": ("Technic Axle Pin without Friction", ""),
    "43857": ("Technic Liftarm Thick 1 x 2", ""),
})
rig.CYLINDERS["32556"] = (0, 6, 30)
PLATE = walker.PLATE
BEAM = {3: "32523", 5: "32316", 7: "32524", 9: "40490", 11: "32525"}  # holes: part
rig.PARTS["32523"] = ("Technic Liftarm Thick 1 x 3", "32523")
rig.HOLDERS += ("32523", "43857")

# Jansen leg found with tools/kinematics/jansen_search.py, in the order of its NAMES.
SIZE = dict(zip(jansen.NAMES, (4, 1, 5, 6, 7, 8, 6, 6, 8, 5, 6, 8)))
# Link: (joint, joint, layer out from the frame plate, color). An odd length needs a beam
# one hole longer than the link; the spare hole goes beyond the second joint.
LINKS = {
    "j": ("P", "M", 3, ORANGE), "k": ("Q", "M", 4, ORANGE),
    "b": ("P", "A", 1, BLUE), "d": ("A", "R", 3, BLUE), "e": ("P", "R", 2, BLUE),
    "c": ("A", "Q", 2, GRAY), "f": ("R", "S", 4, GRAY),
    "g": ("Q", "S", 3, YELLOW), "h": ("S", "F", 2, YELLOW), "i": ("F", "Q", 1, YELLOW),
}


def jansen_pose(angle):
    """Joint positions with the leg on the +x side of the crankshaft."""
    joints = jansen.pose(list(SIZE.values()), np.radians(angle))
    named = {n: np.array(p).reshape(2) * (-1, 1) for n, p in zip("MPQRSF", joints)}
    return dict(named, A=np.array([SIZE["a"], -SIZE["l"]], float), O=np.zeros(2))


def add_jansen_leg(m, angle, plate, facing):
    at = jansen_pose(angle)
    z = lambda layer: plate + facing * layer  # noqa: E731
    m.group = "Leg"
    for name, (p, q, layer, color) in LINKS.items():
        length = SIZE[name]
        start, end = at[p], at[q]
        if length % 2:
            end = end + (end - start) / length
        walker.beam(m, BEAM[length + 1 + length % 2], color, start, end, z(layer))
    direction = walker.flip((at["M"] - at["O"]) / 2)
    for layer in (0.75, 1.25):
        m.add("6632", RED, walker.world(at["O"], z(layer)), rig.frame(np.cross((0, 0, 1), direction), direction))
    m.add("3673", TAN, walker.world(at["F"], z(1.5)), rig.ROD)
    for joint, layer in (("P", 2), ("R", 3), ("S", 3)):
        m.add("32556", TAN, walker.world(at[joint], z(layer)), rig.ROD)
    turn = rig.spin(np.degrees(np.arctan2(direction[1], direction[0])))
    for joint, middle, bushes, spin in (
            ("M", 3, (("3713", 2), ("3713", 5)), turn),
            ("A", 1, (("3713", -1),), np.eye(3)),
            ("Q", 2.5, (("32123b", 0.25), ("32123b", 4.75)), np.eye(3))):
        m.add("32073", BLACK, walker.world(at[joint], z(middle)), spin @ rig.ROD)
        for part, layer in bushes:
            m.add(part, GRAY, walker.world(at[joint], z(layer)), spin)


def add_drive(m, shaft, knob, theta):
    """Crankshaft, 40-tooth gear, and an 8-tooth gear on the knob axle."""
    m.group = "Drive"
    turn, fast = rig.spin(theta), rig.spin(22.5 - 5 * theta)
    m.add("23948", BLACK, walker.world(shaft, 0), turn @ rig.ROD)
    m.add("3649", GRAY, walker.world(shaft, 0), turn)
    for k in (-3, -1, 1, 3):
        m.add("3713", GRAY, walker.world(shaft, k), turn)
    add_knob(m, knob, fast)
    m.add("10928", TAN, walker.world(knob, 0), fast)
    for k in (-1, 1):
        m.add("3713", GRAY, walker.world(knob, k), fast)


def add_knob(m, knob, turn):
    m.add("50451", BLACK, walker.world(knob, -3), turn @ rig.ROD)
    m.add("3648b", RED, walker.world(knob, -10.5), turn)
    for z in (-5, 3):
        m.add("3713", GRAY, walker.world(knob, z), turn)


def jansen_rig(theta):
    m = rig.Model()
    m.group = "Frame"
    for e in (-1, 1):
        plate = PLATE * e
        walker.beam(m, "32525", DARK, (-8, 0), (2, 0), plate)
        walker.beam(m, "40490", DARK, (0, -1), (8, -1), plate)
        for x in (1, 2):
            walker.beam(m, "43857", DARK, (x, -1), (x, 0), plate - e)
            for y in (-1, 0):
                m.add("2780", BLACK, walker.world((x, y), plate - e / 2), rig.ROD)
        for x, y in ((-8, 0), (-7, 0), (-6, 0), (6, -1), (7, -1), (8, -1)):
            m.add("2780", BLACK, walker.world((x, y), plate - e / 2), rig.ROD)
        add_jansen_leg(m, theta + (180 if e > 0 else 0), plate, e)
        m.group = "Frame"
    for x, y in ((-7, 0), (7, -1)):
        m.add("64179", DARK, walker.world((x, y), 0), np.eye(3))
    add_drive(m, (0, 0), (-3, 0), theta)
    return m


# Klann leg found with "klann_search.py --straight-rod". The leg is an L with its corner at E.
KA, KB = np.array([3.0, -1.0]), np.array([5.0, 8.0])
AC, BE, MC, CD, DE, EF = 3, 6, 3, 2, 4, 11


def klann_pose(angle):
    t = np.radians(angle)
    crank = 2 * np.array([np.cos(t), np.sin(t)])
    c = walker.dyad(crank, KA, MC, AC, 1)
    d = c + (c - crank) * CD / MC
    e = walker.dyad(d, KB, DE, BE, -1)
    u = (e - d) / DE
    out = np.array([u[1], -u[0]])
    return {"M": crank, "C": c, "D": d, "E": e, "F": e + EF * out, "out": out, "up": -u}


def add_klann_leg(m, angle, plate, facing):
    at = klann_pose(angle)
    z = lambda layer: plate + facing * layer  # noqa: E731
    c, d, e, out, up = (at[n] for n in ("C", "D", "E", "out", "up"))
    m.group = "Leg"
    # Two beams have a spare hole: the rod beyond D, the lower rocker beyond C.
    walker.beam(m, "32524", ORANGE, at["M"], d + (d - at["M"]) / (MC + CD), z(2))
    walker.beam(m, "32316", GRAY, KA, c + (c - KA) / AC, z(1))
    walker.beam(m, "32524", GRAY, KB, e, z(1))
    # An L-shaped liftarm joins the long and short beams of the leg.
    rig.add_l_shape(m, "32526", BLUE, walker.world(e, z(2)), walker.flip(out), walker.flip(up), 4)
    walker.beam(m, "32525", BLUE, e + out, at["F"], z(3))
    walker.beam(m, "32316", BLUE, e, d, z(3))
    for p in (e + out, e + 3 * out, e + 4 * out, e + up, e + 2 * up):
        m.add("2780", BLACK, walker.world(p, z(2.5)), rig.ROD)
    m.add("32556", TAN, walker.world(e, z(2)), rig.ROD)
    for p, layer in ((KA, 0.5), (KB, 0.5), (c, 1.5), (d, 2.5)):
        m.add("3673", TAN, walker.world(p, z(layer)), rig.ROD)
    direction = walker.flip(at["M"] / 2)
    for layer in (0.75, 1.25):
        m.add("6632", RED, walker.world((0, 0), z(layer)), rig.frame(np.cross((0, 0, 1), direction), direction))
    turn = rig.spin(np.degrees(np.arctan2(direction[1], direction[0])))
    m.add("3749", TAN, walker.world(at["M"], z(1.5)), turn @ rig.frame((0, 0, -facing), (1, 0, 0)))


def klann_rig(theta):
    m = rig.Model()
    m.group = "Frame"
    for e in (-1, 1):
        plate = PLATE * e
        walker.beam(m, "32525", DARK, (-8, 0), (2, 0), plate)
        walker.beam(m, "40490", DARK, (0, -1), (8, -1), plate)
        walker.beam(m, "32524", DARK, (1, 8), (7, 8), plate)
        for x in (1, 2):
            walker.beam(m, "32525", DARK, (x, -2), (x, 8), plate - e)
        for x, y in ((1, -1), (2, -1), (6, -1), (7, -1), (8, -1), (1, 8), (2, 8), (4, 8), (6, 8),
                     (1, 0), (2, 0), (-8, 0), (-7, 0), (-6, 0)):
            m.add("2780", BLACK, walker.world((x, y), plate - e / 2), rig.ROD)
        add_klann_leg(m, theta + (180 if e > 0 else 0), plate, e)
        m.group = "Frame"
    for x, y in ((-7, 0), (7, -1), (5, 8)):
        m.add("64179", DARK, walker.world((x, y), 0), np.eye(3))
    add_drive(m, (0, 0), (-3, 0), -theta)
    return m


def klann_foot(theta):
    return klann_pose(theta)["F"]


def jansen_foot(theta):
    return jansen_pose(theta)["F"]


RIGS = {
    "klann": (klann_rig, klann_foot, "Klann leg pair"),
    "jansen": (jansen_rig, jansen_foot, "Jansen leg pair"),
}


def foot_report(foot):
    """How a pair of these legs walks. A foot is planted while it is lower than its partner."""
    path = np.array([foot(a) for a in range(360)])
    gap = np.roll(path[:, 1], 180) - path[:, 1]  # partner height minus this foot's
    planted = gap >= 0
    start = np.flatnonzero(planted & ~np.roll(planted, 1))
    if len(start) != 1:
        raise SystemExit("The feet change over more than once per half turn")
    speed = ((np.roll(path[:, 0], -1) - np.roll(path[:, 0], 1)) / 2)[planted]
    mid_swing = [(start[0] + 180 + k) % 360 for k in range(36, 145)]
    return {"stride": abs(speed.sum()), "lift": np.ptp(path[:, 1]), "bounce": np.ptp(path[planted, 1]),
            "swing clearance": -gap[mid_swing].max(), "unevenness": np.ptp(speed) / abs(speed.mean())}


# --- Drawing -----------------------------------------------------------------------

def view_from(into):
    into = np.array(into, float) / np.linalg.norm(into)
    right = np.cross((0, 1, 0), into)
    right /= np.linalg.norm(right)
    return np.array([right, np.cross(into, right), into])


SIZE_PX, SCALE, CENTER = (640, 620), 1.15, (60, 25)


def frame_image(name, ldraw, theta):
    """Side view with the path of each foot: red for the near leg, gray for the far one."""
    from PIL import Image, ImageDraw

    build, foot, title = RIGS[name]
    image = rig.rasterize(build(theta), rig.Library(ldraw), np.eye(3), SCALE, SIZE_PX, CENTER)
    picture = Image.fromarray((image * 255).astype(np.uint8))
    draw = ImageDraw.Draw(picture)

    def px(p):
        return tuple((np.array([p[0], -p[1]]) * L - CENTER) * SCALE + np.array(SIZE_PX) / 2)

    path = [px(foot(a)) for a in range(0, 361, 3)]
    draw.line(path, fill=(200, 30, 20), width=3)
    for angle, color in ((theta + 180, (130, 130, 130)), (theta, (200, 30, 20))):
        x, y = px(foot(angle))
        draw.ellipse((x - 7, y - 7, x + 7, y + 7), fill=color, outline=(255, 255, 255), width=2)
    draw.text((14, 10), title, fill=(0, 0, 0), font_size=24)
    return picture


def animate(ldraw, path, frames=36):
    from PIL import Image

    angles = [360 * k / frames for k in range(frames)]
    with ProcessPoolExecutor() as pool:
        left, right = (list(pool.map(partial(frame_image, n, ldraw), angles)) for n in RIGS)
    images = []
    for a, b in zip(left, right):
        both = Image.new("RGB", (SIZE_PX[0] * 2, SIZE_PX[1]), "white")
        both.paste(a, (0, 0))
        both.paste(b, (SIZE_PX[0], 0))
        images.append(both.quantize(64))
    images[0].save(path, save_all=True, append_images=images[1:], duration=70, loop=0)


def still(library, name, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    model = RIGS[name][0](60)
    plt.imsave(path, np.clip(rig.rasterize(model, library, view_from((0.45, 0.3, 0.85)), 1.9, (1250, 1150), (75, 25)), 0, 1))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ldraw", default="C:/Program Files/Studio 2.0/ldraw")
    parser.add_argument("--out", default="models/locomotion")
    parser.add_argument("--bom", default="parts/bills_of_materials")
    args = parser.parse_args()
    library, out = rig.Library(args.ldraw), Path(args.out)
    for name, (build, foot, title) in RIGS.items():
        print(name, {k: round(float(v), 2) for k, v in foot_report(foot).items()}, flush=True)
        angles = rig.check(library, build=build)
        model = build(60)
        print("  {} parts, no collisions at {} crank angles".format(len(model.parts), angles), flush=True)
        rig.write_ldraw(model, out / name / (name + "_pair.ldr"), title, "bench_legs.py")
        rig.write_bom(model, Path(args.bom) / ("locomotion_" + name + "_pair.csv"), "locomotion/" + name)
        still(library, name, out / name / (name + "_pair.png"))
    animate(args.ldraw, out / "leg_pairs.gif")


if __name__ == "__main__":
    main()
