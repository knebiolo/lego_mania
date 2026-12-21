"""Generate and check the war rig tractor's rolling chassis: 6x6, skull grille.

Usage: python tools/ldraw/tractor.py [--ldraw PATH] [--out models/chassis] [--quick]

- Frame: four long rods along x, joined end to end with axle connectors, threaded through
  every cross member, as in the gearbox housing. The rods at y = +-2, z = +-4 are also the
  wishbone hinge axles of all three axles, so the arms hang straight on the frame.
- Front axle from front_axle.py, steered. Two rear axles from the same script, unsteered and
  turned a half turn, so their pinions face forward and their shocks lean to the front.
- Three-speed gearbox from gearboxes.py, threaded on the upper rods above the driveline,
  output forward. Three 16T gears drop its output 4L to the driveline.
- Driveline along the centreline at hub height, to the front pinion and the first rear
  pinion. The second rear axle is driven over the first by a 24T gear pair up and another
  down, which cancel each other's reversal.
- Skull grille: a wire outline of tube bars (axle connectors 59443 joined by red 2L axles)
  bent at angle connectors: a cranium with 135 degree corners, square eye sockets and a diamond
  nose with 90 degree corners, and five fangs 3L apart hanging off cross blocks: three in the
  jaw bar and one outside each cheek, on the jaw corner connectors. Hubs
  that fall on the stud grid are pinned to rows of liftarms on three uprights; red rows glow
  behind the eyes.

Coordinates are in studs on LDraw axes: x forward, y down, z to the left. The origin is the
centre of the front differential, at hub height with the suspension at rest.
"""

import argparse
from pathlib import Path

import numpy as np

import crab_walk_rig as rig
import front_axle as fa
import front_corner as fc
import gearboxes as gb

L = rig.L
REAR = (-34, -46)  # L, rear axles
GEARBOX_X = -25.5  # L, the gearbox's first housing plane; its output points forward
GEARBOX_Y = -4  # L, the gearbox's main shafts; its lower rods are the frame's upper rods
DROP_X = -5  # L, the three 16T gears from the gearbox to the driveline
BYPASS = (-28, -40)  # L, 24T gear pairs over the first rear axle
BYPASS_Y = -3  # L, the shaft over the first rear axle
RODS = {  # (y, z lines) and their axles along x: (start, end); a connector at each joint
    -2: [(2, -6), (-6, -17), (-17, -28), (-28, -40), (-40, -50)],
    2: [(8.5, -3.5), (-3.5, -15.5), (-15.5, -21.5), (-21.5, -29.5), (-29.5, -41.5), (-41.5, -51.5)],
}
AXLE = {2: "32062", 3: "4519", 4: "3705", 5: "32073", 6: "3706", 7: "44294", 8: "3707", 10: "3737", 11: "23948",
        12: "3708", 16: "50451"}
SKULL_X, ROWS_X, UPRIGHT_X = 10, 9, 8  # L, layers of the skull, back to front
UPRIGHTS = (-4, 0, 4)  # z of the skull's uprights, on the lower rods
MOUNT_ROWS = (-10, -7, -4)  # y of the dark rows the skull's hubs pin into
RED_ROWS = (-6, -5)  # y of the red 3L bars behind the eye sockets
BONE = rig.WHITE
R2 = np.sqrt(0.5)
# Angle connectors: file, angle between arms; arm B is along local -z, arm A as given (local y, z).
CONNECTOR = {180: ("32034", (0, 1)), 135: ("32192", (-R2, R2)), 90: ("32014", (-1, 0))}

rig.PARTS.update({
    "4019": ("Technic Gear 16 Tooth", ""),
    "3707": ("Technic Axle 8L", ""),
    "44294": ("Technic Axle 7L", ""),
    "50451": ("Technic Axle 16L", ""),
    "23948": ("Technic Axle 11L", ""),
    "32524": ("Technic Liftarm Thick 1 x 7", ""),
    "32525": ("Technic Liftarm Thick 1 x 11", ""),
    "43857": ("Technic Liftarm Thick 1 x 2", ""),
    "59443": ("Technic Axle Connector 2L", "59443"),
    "32034": ("Technic Angle Connector #2 (180 degree)", "32034"),
    "32192": ("Technic Angle Connector #4 (135 degree)", "32192"),
    "32014": ("Technic Angle Connector #6 (90 degree)", "32014"),
    "6536": ("Technic Cross Block 1 x 2 (Axle/Pin)", "6536"),
    "3749": ("Technic Axle Pin without Friction", "3749"),
    "41239": ("Technic Liftarm Thick 1 x 13", ""),
    "3706": ("Technic Axle 6L", ""),
})
for _c in ("32034", "32192", "32014"):  # Studio has no collision boxes for them: the hub only
    rig.BOXES[_c] = [((0, 0, 0), (9, 8, 9))]
rig.GEARS += ("4019",)
rig.CYLINDERS["4019"] = (2, 21.7, 10)
rig.AXLES += tuple(AXLE.values())
rig.HOLDERS += ("32524", "32525", "43857", "32526", "41239", "32034", "32192", "32014", "6536")

ALONG = np.eye(3)  # axle or pin along x
VERTICAL = fa.VERTICAL  # axle or pin along y
FACING = fa.FACING  # gear, bush, or connector on an axle along x
GEARBOX = rig.frame((0, 0, -1), (1, 0, 0))  # the gearbox's shafts (its z) along x


def place(m, sub, matrix, offset, prefix):
    fa.place(m, sub, matrix, offset, prefix)


def gearbox():
    """The three-speed in first, without its lower rods: the frame's upper rods replace them.

    Its last output axle is 8L instead of 5L, to reach the drop gear."""
    g = gb.three_speed(1)
    keep = []
    for p in g.parts:
        part, _, _, pos, group = p
        rod = part in tuple(gb.AXLE.values()) + ("59443",)
        if group == "Housing" and rod and np.isclose(pos[1], 2 * L) and np.isclose(abs(pos[0]), 4 * L):
            continue
        if group == "Output" and part == "32073" and np.isclose(pos[2], 16.6 * L):
            p = ("3707", p[1], p[2], pos + (0, 0, 1.5 * L), group)
        keep.append(p)
    g.parts = keep
    return g


def frame(m):
    m.group = "Frame rods"
    for y, segments in RODS.items():
        for z in (-4, 4):
            for k, (a, b) in enumerate(segments):
                m.add(AXLE[round(a - b)], rig.BLACK, ((a + b) / 2, y, z), ALONG)
                if k:
                    m.add("59443", rig.GRAY, (a, y, z), FACING)


def bearing(m, x, y, shaft_y, group):
    """A cross beam threaded on two rods, and a 3L post pinned to it, holding a shaft along x."""
    m.group = group
    m.add("40490", fc.DARK, (x, y, 0), fa.CROSS)
    post_y = y + np.sign(shaft_y - y)  # 3 holes from the beam's row toward the shaft
    m.add("32523", fc.DARK, (x - 1, post_y, 0), fa.STAND_X)
    m.add("2780", rig.BLACK, (x - 0.5, y, 0), ALONG)


def driveline(m, drive=0.0):
    m.group = "Drop gears"
    m.add("3713", rig.GRAY, (DROP_X + 1, GEARBOX_Y, 0), FACING)
    for k, y in enumerate((GEARBOX_Y, GEARBOX_Y + 2, 0)):
        m.add("4019", rig.GRAY, (DROP_X, y, 0), FACING @ rig.spin((-1) ** k * drive + 11.25 * k))
    m.add("4519", rig.BLACK, (DROP_X + 0.5, GEARBOX_Y + 2, 0), ALONG)
    m.add("32123b", rig.GRAY, (DROP_X - 0.75, GEARBOX_Y + 2, 0), FACING)
    m.add("40490", fc.DARK, (DROP_X + 1, GEARBOX_Y + 2, 0), fa.CROSS)

    m.group = "Driveline"
    for a, b in ((-1.5, -13.5), (-13.5, -25.5), (-25.5, REAR[0] + 1.5)):
        m.add(AXLE[round(a - b)], rig.BLACK, ((a + b) / 2, 0, 0), ALONG)
    for x in (-13.5, -25.5):
        m.add("59443", rig.GRAY, (x, 0, 0), FACING)
    for x in (-8, -20):
        bearing(m, x, 2, 0, "Driveline bearings")

    m.group = "Bypass"
    for x in BYPASS:
        for y in (0, BYPASS_Y):
            m.add("3648b", rig.TAN, (x, y, 0), FACING @ rig.spin(drive if y == 0 else -drive + 7.5))
    a, b = BYPASS[0] - 0.5, BYPASS[1] - 0.5
    m.add(AXLE[round(a - b)], rig.BLACK, ((a + b) / 2, BYPASS_Y, 0), ALONG)
    a, b = BYPASS[1] + 0.5, REAR[1] + 1.5
    m.add(AXLE[round(a - b)], rig.BLACK, ((a + b) / 2, 0, 0), ALONG)  # the second rear pinion's shaft
    for x in (BYPASS[0] - 1.5, BYPASS[1] + 2.5):
        bearing(m, x, -2, BYPASS_Y, "Bypass bearings")


def connector(m, hub, a, b):
    """An angle connector at hub (y, z) with its arms toward unit vectors a and b in the skull's plane."""
    a, b = np.array([0, *a], float), np.array([0, *b], float)
    angle = round(np.degrees(np.arccos(np.clip(a @ b, -1, 1))), 1)
    part, (ay, az) = CONNECTOR[angle]
    local_z = -b
    local_y = (a + az * b) / ay if ay else np.cross(local_z, (1, 0, 0))
    matrix = np.column_stack([np.cross(local_y, local_z), local_y, local_z])
    m.add(part, BONE, (SKULL_X, *hub), matrix)


def bar(m, start, end, tubes=None):
    """Tubes joined end to end by red 2L axles between two hubs (y, z). The arms take 1.5L at each end."""
    start, end = np.array(start, float), np.array(end, float)
    d = (end - start) / np.linalg.norm(end - start)
    n = (np.linalg.norm(end - start) - 3) / 2 if tubes is None else tubes
    assert abs(n - round(n)) < 1e-6, "a bar must be 3 + 2n long"
    along = np.column_stack([(0, *d), np.cross((1, 0, 0), (0, *d)), (1, 0, 0)])  # local x along the bar
    tube = np.column_stack([np.cross((0, *d), (1, 0, 0)), (1, 0, 0), (0, *d)])  # local z along the bar
    for k in range(round(n) + 1):
        m.add("32062", rig.RED, (SKULL_X, *(start + d * (1.5 + 2 * k))), along)
    for k in range(round(n)):
        m.add("59443", BONE, (SKULL_X, *(start + d * (2.5 + 2 * k))), tube)


def cranium():
    """Hubs (y, z) of the cranium, clockwise from the top centre as seen from the front; the jaw bar closes it."""
    h = 3 * R2  # a 3L bar at 45 degrees
    right = [(-10, 5), (-10 + h, 5 + h), (-3 + h, 5 + h), (-3 + 2 * h, 5)]
    return [(-10, 0)] + right + [(y, -z) for y, z in reversed(right)]


def skull(m):
    m.group = "Skull frame"
    for u in UPRIGHTS:
        m.add("41239", fc.DARK, (UPRIGHT_X, -4, u), fa.STAND_X)  # holes from y = -10 to 2; the lower rods pass
    for y in MOUNT_ROWS:
        m.add("32525", fc.DARK, (ROWS_X, y, 0), fa.CROSS)
    for y in RED_ROWS:  # red only behind the eye sockets
        for e in (-1, 1):
            m.add("32523", rig.RED, (ROWS_X, y, 3 * e), fa.CROSS)
    pinned = {(-10, 0), (-10, 5), (-10, -5), (-4, 0)}
    for e in (-1, 1):
        pinned |= {(y, e * z) for y in (-7, -4) for z in (2, 5)}
    for y in MOUNT_ROWS + RED_ROWS:
        for u in UPRIGHTS if y in MOUNT_ROWS else (-4, 4):
            if (y, u) in pinned:  # one 3L pin through upright, row, and hub
                m.add("6558", rig.BLUE, (ROWS_X, y, u), ALONG)
            else:
                m.add("2780", rig.BLACK, (ROWS_X - 0.5, y, u), ALONG)
    for y, z in pinned:
        if z not in UPRIGHTS:
            m.add("2780", rig.BLACK, (ROWS_X + 0.5, y, z), ALONG)

    m.group = "Skull"
    hubs = cranium()
    jaw_y = hubs[4][0]
    for k, hub in enumerate(hubs):
        prev, nxt = np.array(hubs[k - 1], float), np.array(hubs[(k + 1) % len(hubs)], float)
        a, b = nxt - hub, prev - hub
        connector(m, hub, a / np.linalg.norm(a), b / np.linalg.norm(b))
        if k != 4:  # the jaw bar from the right cheek to the left one is built below
            bar(m, hub, nxt)
    for e in (-1, 1):  # eye sockets, 3L squares
        square = [(-7, 2 * e), (-7, 5 * e), (-4, 5 * e), (-4, 2 * e)]
        for k, hub in enumerate(square):
            prev, nxt = np.array(square[k - 1], float), np.array(square[(k + 1) % 4], float)
            connector(m, hub, (nxt - hub) / 3, (prev - hub) / 3)
            bar(m, hub, nxt)
    h = 3 * R2
    nose = [(-4, 0), (-4 + h, h), (-4 + 2 * h, 0), (-4 + h, -h)]
    for k, hub in enumerate(nose):
        prev, nxt = np.array(nose[k - 1], float), np.array(nose[(k + 1) % 4], float)
        connector(m, hub, (nxt - hub) / 3, (prev - hub) / 3)
        bar(m, hub, nxt)

    # The jaw bar, 10L between the cheeks: three cross blocks for fangs, with tubes between.
    m.group = "Skull jaw"
    along = np.column_stack([(0, 0, 1), (0, -1, 0), (1, 0, 0)])  # local x along z
    block = rig.frame((0, 0, 1), (0, 1, 0))  # axle hole along z, pin hole 1L ahead, upright
    for z in (-3, 0, 3):
        m.add("4519", rig.BLACK, (SKULL_X, jaw_y, z), along)
        m.add("6536", fc.DARK, (SKULL_X, jaw_y, z), block)
        m.add("3749", rig.BLACK, (SKULL_X + 1, jaw_y + 0.5, z), VERTICAL)  # pin up into the block, axle down
        m.add("59443", BONE, (SKULL_X + 1, jaw_y + 2, z), rig.frame((1, 0, 0), (0, 1, 0)))  # the fang
    for z in (-1.5, 1.5):
        m.add("59443", BONE, (SKULL_X, jaw_y, z), rig.frame((0, -1, 0), (0, 0, 1)))
    # Two more fangs (Kevin), one outside each cheek, so the five are 3L apart: an axle pin in the
    # jaw corner connector's free pin hole, a cross block on it whose pin hole is 1L further out.
    for e in (-1, 1):
        m.add("3749", rig.BLACK, (SKULL_X + 0.5, jaw_y, 5 * e), ALONG)  # pin in the hub, axle forward
        m.add("6536", fc.DARK, (SKULL_X + 1, jaw_y, 5 * e), np.column_stack([(1, 0, 0), (0, 0, e), (0, -e, 0)]))
        m.add("3749", rig.BLACK, (SKULL_X + 1, jaw_y + 0.5, 6 * e), VERTICAL)
        m.add("59443", BONE, (SKULL_X + 1, jaw_y + 2, 6 * e), rig.frame((1, 0, 0), (0, 1, 0)))


def build(steer=0.0, bumps=((0, 0), (0, 0), (0, 0)), drive=0.0):
    m = rig.Model()
    place(m, fa.build(steer, *bumps[0], drive=drive, rods=True, pinion_shaft=False), np.eye(3), (0, 0, 0), "Front axle")
    for k, x in enumerate(REAR):
        rear = fa.build(0, *bumps[k + 1], drive=drive, steered=False, rods=True, pinion_shaft=False)
        place(m, rear, fa.TURN, (x, 0, 0), "Rear axle {}".format(k + 1))
    place(m, gearbox(), GEARBOX, (GEARBOX_X, GEARBOX_Y, 0), "Gearbox")
    frame(m)
    driveline(m, drive)
    skull(m)
    return m


JOINTS = fa.JOINTS + [
    {"59443", p} for p in AXLE.values()] + [
    {"40490", p} for p in AXLE.values()] + [
    {"57515", p} for p in AXLE.values()] + [
    {"32316", p} for p in AXLE.values()] + [
    {"32526", p} for p in AXLE.values()] + [
    {"32523", p} for p in AXLE.values()] + [
    {"32525", p} for p in AXLE.values()] + [
    {"3713", p} for p in AXLE.values()] + [
    {"32123b", p} for p in AXLE.values()] + [
    {"4019", p} for p in AXLE.values()] + [
    {"3648b", p} for p in AXLE.values()] + [
    {"6589", p} for p in AXLE.values()] + [
    {"4019"}, {"3648b"}, {"2780", "32524"}, {"2780", "32525"}, {"2780", "43857"}, {"2780", "18654"},
    {"2780", "32316"}, {"6558", "32525"}, {"6558", "43857"}, {"6558", "18654"}, {"40490", "32523"}, {"32525", "40490"}, {"32525", "32524"}, {"32525", "32523"},
    {"32525", "43857"}, {"32525", "18654"}, {"32525", "32316"}, {"32523", "32524"}, {"32523", "18654"},
    {"40490", "18654"}, {"40490", "32524"}, {"40490", "43857"},
    {"41239", "32525"}, {"41239", "2780"}, {"41239", "6558"}, {"32525", "6558"}, {"6536", "3749"}, {"59443", "3749"},
    {"6536", "59443"}, {"6536", "32192"}, {"59443", "32192"}, {"59443", "32014"}, {"59443", "32034"},
    {"32192", "2780"}, {"32014", "2780"}, {"32034", "2780"}, {"32192", "6558"}, {"32014", "6558"}, {"32034", "6558"},
] + [{"41239", p} for p in AXLE.values()] + [
    {c, a} for c in ("32034", "32192", "32014", "6536") for a in AXLE.values()]


def collisions(library, m):
    out = []
    for depth, i, j in rig.collisions(m, library):
        a, b = m.parts[i], m.parts[j]
        inside = a[4].startswith("Gearbox") and b[4].startswith("Gearbox")  # checked by gearboxes.py
        if not inside and {a[0], b[0]} not in JOINTS:
            out.append((round(depth, 1), a[0], a[4], tuple((a[3] / L).round(2)), b[0], b[4], tuple((b[3] / L).round(2))))
    return out


def export(m, path, title):
    """Write the model with each gearbox part's own library origin, as gearboxes.py does."""
    kept = m.parts
    m.parts = [(p, c, r, pos - r @ gb.ORIGIN.get(p, np.zeros(3)), g) for p, c, r, pos, g in kept]
    rig.write_ldraw(m, path, title, "tractor.py")
    m.parts = kept


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ldraw", default="C:/Program Files/Studio 2.0/ldraw")
    parser.add_argument("--out", default="models/chassis")
    parser.add_argument("--bom", default="parts/bills_of_materials/chassis_tractor.csv")
    parser.add_argument("--quick", action="store_true", help="check the rest pose only")
    args = parser.parse_args()
    library, out = gb.Library(args.ldraw), Path(args.out)

    up, down = fc.travel()
    poses = [(0, ((0, 0), (0, 0), (0, 0)))]
    if not args.quick:
        lock = 0.58  # L, the front axle's slide travel at full lock
        poses += [(lock, ((up, down), (down, up), (up, down))), (-lock, ((down, up), (up, down), (down, up))),
                  (0, ((up, up), (up, up), (up, up))), (0, ((down, down), (down, down), (down, down)))]
    for steer, bumps in poses:
        hits = collisions(library, build(steer, bumps))
        if hits:
            for h in hits[:8]:
                print(*h)
            raise SystemExit("Collision in pose {}".format((steer, bumps)))
    print("no collisions in {} poses".format(len(poses)))
    m = build()
    loose = [i for i, _ in rig.loose_pins(m, library) if not m.parts[i][4].endswith(("Wheel", "Shock"))]
    print("loose pins outside the corners' known cases:", [(m.parts[i][0], m.parts[i][4], (m.parts[i][3] / L).round(2)) for i in loose])
    xs = np.array([p[3] for p in m.parts]) / L
    print("parts {}; extent x {:.1f} to {:.1f}, y {:.1f} to {:.1f}, z {:.1f} to {:.1f} (part origins)".format(
        len(m.parts), *xs[:, 0].min(keepdims=True), xs[:, 0].max(), xs[:, 1].min(), xs[:, 1].max(), xs[:, 2].min(), xs[:, 2].max()))

    out.mkdir(parents=True, exist_ok=True)
    export(m, out / "tractor.ldr", "War rig tractor, rolling chassis")
    listed = rig.Model()
    listed.parts = [(("73129",) + p[1:]) if p[0] == "4255" else p for p in m.parts if p[0] not in ("4254", "70038")]
    rig.write_bom(listed, args.bom, "chassis")
    for name, into, scale, size, centre in (("tractor", (-0.55, 0.4, -0.75), 0.95, (1500, 900), (-20, -2, 0)),
                                            ("tractor_skull", (-1, 0.12, -0.25), 2.3, (900, 800), (9, -4, 0))):
        view = fc.view_from(into)
        middle = (view @ (np.array(centre, float) * L))[:2]
        image = rig.rasterize(m, library, view, scale, size, middle)
        plt.imsave(out / (name + ".png"), np.clip(image, 0, 1))


if __name__ == "__main__":
    main()
