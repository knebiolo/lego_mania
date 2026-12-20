"""Generate, check, and draw the three-speed and four-speed gearboxes.

Usage: python tools/ldraw/gearboxes.py [--ldraw PATH] [--out models/transmission]

Uses the placement, collision, and drawing code in crab_walk_rig.py. Coordinates are
in studs: x sideways, y up, z from the front of the gearbox to the rear. Ratios are not
typed in: they are solved from the gears as placed, for every selector position.
"""

import argparse
from pathlib import Path

import numpy as np

import crab_walk_rig as rig

L = rig.L
BLACK, GRAY, DARK, TAN = 0, 71, 72, 19
RED, ORANGE, BLUE, YELLOW, GREEN = 4, 25, 1, 14, 2
rig.RGB.update({72: (100, 103, 101), 25: (254, 138, 24), 2: (35, 120, 65)})
rig.PARTS.update({
    "40490": ("Technic Liftarm Thick 1 x 9", "40490"),
    "32523": ("Technic Liftarm Thick 1 x 3", "32523"),
    "32270": ("Technic Gear 12 Tooth Double Bevel", "32270"),
    "94925": ("Technic Gear 16 Tooth", "94925"),
    "18946": ("Technic Gear 16 Tooth with Clutch on Both Sides", "18946"),
    "35185": ("Technic Gear 20 Tooth Double Bevel with Clutch on Both Sides", "35185"),
    "18947": ("Technic Driving Ring 3L", "18947"),
    "18948": ("Technic Axle Joiner 3L with Ridges for Driving Ring", "18948"),
    "35188": ("Technic Changeover Rotary Catch", "35188"),
    "59443": ("Technic Axle Connector, Smooth", ""),
    "3705": ("Technic Axle 4L", ""),
    "32073": ("Technic Axle 5L", ""),
    "3707": ("Technic Axle 8L", ""),
    "23948": ("Technic Axle 11L", "23948"),
    "50451": ("Technic Axle 16L", ""),
})
AXLE = {4: "3705", 5: "32073", 8: "3707", 10: "3737", 11: "23948", 12: "3708", 16: "50451"}
TEETH = {"32270": 12, "94925": 16, "18946": 16, "32269": 20, "35185": 20}
TIP = {12: 17.0, 16: 21.8, 20: 27.0}  # LDU, outer radius
rig.AXLES += tuple(AXLE.values())
rig.GEARS += tuple(TEETH)
rig.HOLDERS += ("40490", "32523")
rig.CYLINDERS.update({p: (2, TIP[n], 10) for p, n in TEETH.items()})
rig.CYLINDERS.update({"18947": (2, 18, 28), "18948": (2, 9, 30), "59443": (2, 8.5, 20), "35188": (2, 27.4, 15)})
# These two library files do not have their origin on the axis of rotation.
ORIGIN = {"35185": np.array([0, -26.66, 0]), "35188": np.array([0, -27.5, 0])}
RING_TRAVEL = 0.5  # L, measured from the catch geometry


class Library(rig.Library):
    def triangles(self, name):
        return super().triangles(name) - ORIGIN.get(name.replace(".dat", ""), 0)


class Gearbox(rig.Model):
    """A model that also records its shafts, gears, and driving rings."""

    def __init__(self, name, gears):
        super().__init__()
        self.name, self.names = name, gears
        self.shafts = {}  # name: (x, y)
        self.gears = []  # (shaft, z, teeth, rotating body)
        self.rings = []  # (shaft, z, shift)

    def place(self, part, color, x, y, z, matrix=np.eye(3)):
        self.add(part, color, (x, -y, z), matrix)

    def axle(self, shaft, length, start, color=BLACK, turn=0):
        x, y = self.shafts[shaft]
        self.place(AXLE[length], color, x, y, start + length / 2, rig.spin(turn) @ rig.ROD)

    def on(self, shaft, part, color, z, matrix=np.eye(3)):
        self.place(part, color, *self.shafts[shaft], z, matrix)

    def gear(self, shaft, part, z, color):
        free = part in ("18946", "35185")  # clutch gears spin freely until engaged
        self.gears.append((shaft, z, TEETH[part], (shaft, z) if free else shaft))
        self.on(shaft, part, color, z)

    def ring(self, shaft, catch, z, shift):
        """A driving ring, its joiner, and its rotary catch. shift is -1, 0, 1, or -0."""
        self.rings.append((shaft, z, shift))
        self.on(shaft, "18948", DARK, z)
        self.on(shaft, "18947", RED, z + RING_TRAVEL * shift)

    def catch(self, selector, shaft, z, rim):
        """Turn the catch so that the given rim angle faces the ring. 90 pushes it to +z."""
        (sx, sy), (x, y) = self.shafts[selector], self.shafts[shaft]
        facing = np.degrees(np.arctan2(-(y - sy), x - sx))
        self.on(selector, "35188", ORANGE, z, rig.spin(facing - rim))


def rows(m, y, planes, color=DARK):
    for z in planes:
        m.place("40490", color, 0, y, z, rig.ALONG_X)


def upright(m, x, y, z):
    """A 3L liftarm standing on a frame rod, centered at height y."""
    m.place("32523", GRAY, x, y, z, rig.frame((1, 0, 0), (0, 1, 0)))


def housing(m, planes, upper, lengths):
    """Cross beams threaded on four long rods, spaced by bushes, with uprights."""
    m.group = "Housing"
    last = planes[-1]
    rows(m, 0, planes)
    lower = [z for z in planes if z != planes[1]]
    rows(m, -2, lower)
    front, back = upper
    rows(m, 2, (front[0], back[0]))
    for x in (-4, 4):
        for row, stand in upper:
            upright(m, x, 1, stand)
            m.place("2780", BLACK, x, 2, (row + stand) / 2, rig.ROD)
        for z in (-1, last + 1):
            upright(m, x, -1, z)
        for y, used in ((0, list(planes) + [s for _, s in upper]), (-2, lower)):
            used = sorted(used)
            join = -1.5 + lengths[0]
            m.place(AXLE[lengths[0]], BLACK, x, y, -1.5 + lengths[0] / 2, rig.ROD)
            m.place(AXLE[lengths[1]], BLACK, x, y, join + lengths[1] / 2, rig.ROD)
            m.place("59443", GRAY, x, y, join)
            full = set(used) | {join - 0.5, join + 0.5}
            for z in used:  # a bush on each free side keeps the beam from sliding
                for k in (z - 1, z + 1):
                    if k not in full and -1 < k < last + 1:
                        full.add(k)
                        m.place("3713", GRAY, x, y, k)


def selector_rims(position):
    """Rim angles that the two catches show their rings in positions 0 to 3.

    Both sit on one axle, a quarter turn apart, so each quarter turn moves one ring
    into gear and the other to neutral: ring A front, B front, A rear, B rear.
    """
    return (270 - 90 * position) % 360, (360 - 90 * position) % 360


SHIFT = {90: 1, 270: -1, 0: 0, 180: 0}


def three_speed(position=1):
    """Positions: 0 reverse, 1 first, 2 second, 3 third."""
    m = Gearbox("three_speed", ("Reverse", "1st", "2nd", "3rd"))
    m.shafts = {"input": (0, 0), "output": (0, 0), "slow": (-2, 0), "fast": (2, 0),
                "idler": (-1, 2), "selector": (0, -2)}
    housing(m, (0, 3, 5, 11, 17), ((3, 4), (7, 6)), (10, 10))
    m.group = "Input"
    m.axle("input", 5, -1.5)
    m.gear("input", "32270", 1, GRAY)
    m.gear("input", "32269", 2, GRAY)
    m.group = "Slow shaft"
    m.axle("slow", 16, -0.5)
    m.gear("slow", "32269", 1, BLUE)
    m.gear("slow", "94925", 4, BLUE)
    m.gear("slow", "94925", 10, BLUE)
    m.gear("slow", "32270", 12, BLUE)
    m.group = "Fast shaft"
    m.axle("fast", 8, -0.5)
    m.axle("fast", 10, 7.5)
    m.on("fast", "59443", GRAY, 7.5)
    m.gear("fast", "32270", 2, GREEN)
    m.gear("fast", "32270", 16, GREEN)
    m.group = "Reverse idler"
    m.axle("idler", 5, 2.5)
    m.gear("idler", "32269", 4, YELLOW)
    m.gear("idler", "94925", 6, YELLOW)
    m.group = "Output"
    m.axle("output", 4, 3.9)
    m.axle("output", 5, 8.5)
    m.axle("output", 5, 14.1)
    m.gear("output", "35185", 6, YELLOW)
    m.gear("output", "18946", 10, BLUE)
    m.gear("output", "35185", 12, BLUE)
    m.gear("output", "35185", 16, GREEN)
    add_selector(m, position, (8, 14), (5, 16))
    return m


def four_speed(position=0, reverse=False):
    """Positions 0 to 3 are first to fourth. The reverser acts on all of them."""
    m = Gearbox("four_speed", ("1st", "2nd", "3rd", "4th"))
    m.shafts = {"input": (1, 2), "reverse": (-1, 2), "middle": (0, 0), "output": (0, 0),
                "slow": (-2, 0), "fast": (2, 0), "selector": (0, -2), "direction": (3, 2)}
    housing(m, (0, 4, 5, 12, 18), ((0, 1), (7, 6)), (10, 11))
    m.group = "Input and reverser"
    m.axle("input", 5, -1.1)
    m.axle("input", 4, 4.1)
    m.gear("input", "18946", 2, GRAY)
    m.gear("input", "18946", 6, YELLOW)
    rim = 90 if reverse else 270
    m.ring("input", "direction", 4, SHIFT[rim])
    m.axle("direction", 10, -2.5)
    m.catch("direction", "input", 4, rim)
    m.axle("reverse", 8, -0.5)
    m.gear("reverse", "94925", 1, YELLOW)
    m.gear("reverse", "94925", 6, YELLOW)
    m.group = "Middle shaft"
    m.axle("middle", 5, -0.5)
    m.gear("middle", "32269", 1, YELLOW)
    m.gear("middle", "32269", 2, GRAY)
    m.gear("middle", "32270", 3, GRAY)
    m.group = "Slow shaft"
    m.axle("slow", 16, -0.5)
    m.gear("slow", "32269", 3, BLUE)
    m.gear("slow", "32270", 7, BLUE)
    m.gear("slow", "94925", 13, BLUE)
    m.group = "Fast shaft"
    m.axle("fast", 8, -0.5)
    m.axle("fast", 11, 7.5)
    m.on("fast", "59443", GRAY, 7.5)
    m.gear("fast", "32270", 2, GREEN)
    m.gear("fast", "32270", 11, GREEN)
    m.gear("fast", "94925", 17, GREEN)
    m.group = "Output"
    m.axle("output", 4, 4.9)
    m.axle("output", 5, 9.5)
    m.axle("output", 5, 15.1)
    m.gear("output", "35185", 7, BLUE)
    m.gear("output", "35185", 11, GREEN)
    m.gear("output", "18946", 13, BLUE)
    m.gear("output", "18946", 17, GREEN)
    add_selector(m, position, (9, 15), (8, 12))
    return m


def add_selector(m, position, rings, lengths):
    m.group = "Selector"
    m.axle("selector", lengths[0], -1.5)
    m.axle("selector", lengths[1], -1.5 + lengths[0])
    m.on("selector", "59443", GRAY, -1.5 + lengths[0])
    for z, rim in zip(rings, selector_rims(position)):
        m.ring("output", "selector", z, SHIFT[rim])
        m.catch("selector", "output", z, rim)


# --- Checks ----------------------------------------------------------------------

def meshes(m):
    """Pairs of meshing gears. Stops if two gears in one plane overlap without meshing."""
    found = []
    for i, (s1, z1, n1, _) in enumerate(m.gears):
        for j, (s2, z2, n2, _) in enumerate(m.gears[:i]):
            if z1 != z2:
                continue
            d = np.hypot(*np.subtract(m.shafts[s1], m.shafts[s2]))
            if abs(d - (n1 + n2) / 16) < 0.02:  # L
                found.append((i, j))
            elif d * L < TIP[n1] + TIP[n2]:
                raise SystemExit("Gears clash at z = {}: {} and {}".format(z1, s1, s2))
    return found


def ratio(m):
    """Input speed over output speed; negative is reverse. Checks that exactly one path drives."""
    bodies = sorted({g[3] for g in m.gears} | {"input", "output"}, key=str)
    index = {b: k for k, b in enumerate(bodies)}
    equations = []
    for i, j in meshes(m):  # meshing teeth pass at the same speed, in opposite directions
        row = np.zeros(len(bodies))
        row[index[m.gears[i][3]]] = m.gears[i][2]
        row[index[m.gears[j][3]]] += m.gears[j][2]
        equations.append(row)
    for shaft, z, shift in m.rings:
        if shift:
            row = np.zeros(len(bodies))
            row[index[shaft]], row[index[(shaft, z + 2 * shift)]] = 1, -1
            equations.append(row)
    a = np.array(equations)
    u, size, v = np.linalg.svd(a)
    free = v[np.sum(size > 1e-9):]
    if len(free) != 1:
        raise SystemExit("{}: {} independent motions, expected 1".format(m.name, len(free)))
    speed = free[0]
    if abs(speed[index["input"]]) < 1e-9:
        raise SystemExit(m.name + ": locked")
    return speed[index["input"]] / speed[index["output"]]


# The four-speed has one more mesh, so going forward its output turns against its input.
FORWARD = {"three_speed": 1, "four_speed": -1}
COAXIAL_OK = {frozenset(p) for p in (("18947", "18948"), ("18947", "18946"), ("18947", "35185"))}


def clashes(m, library):
    bad = []
    for depth, i, j in rig.collisions(m, library):
        a, b = m.parts[i], m.parts[j]
        pair = frozenset((a[0], b[0]))
        same_axis = np.allclose(a[3][:2], b[3][:2])
        if same_axis and (pair in COAXIAL_OK or a[0] in rig.AXLES or b[0] in rig.AXLES):
            if not (a[0] in rig.AXLES and b[0] in rig.AXLES) and not pair & set(rig.HOLDERS):
                continue
        if pair == {"18947", "35188"} and abs(a[3][2] - b[3][2]) <= RING_TRAVEL * L + 1e-6:
            continue  # the catch runs in the groove of its ring
        bad.append((round(float(depth), 2), a[0], (a[3] / L).round(2).tolist(), b[0], (b[3] / L).round(2).tolist()))
    return bad


def configurations():
    for k in range(4):
        m = three_speed(k)
        yield m, m.names[k]
    for reverse in (False, True):
        for k in range(4):
            m = four_speed(k, reverse)
            yield m, m.names[k] + (" reversed" if reverse else "")


# --- Output ------------------------------------------------------------------------

def mesh_phases(m, library):
    """Turn each shaft so that meshing teeth interleave, for the drawing and the model."""
    tooth = {}
    for part, n in TEETH.items():
        p = library.triangles(part + ".dat").reshape(-1, 3)
        r, a = np.hypot(p[:, 0], p[:, 1]), np.degrees(np.arctan2(p[:, 1], p[:, 0]))
        top = a[r > r.max() - 0.4]
        tooth[n, part] = np.degrees(np.angle(np.exp(1j * np.radians(top * n)).mean())) / n
    parts = {}
    for g in m.gears:
        x, y = m.shafts[g[0]]
        for k, p in enumerate(m.parts):
            if p[0] in TEETH and TEETH[p[0]] == g[2] and np.allclose(p[3], (x * L, -y * L, g[1] * L)):
                parts[g] = k
    turn = {"input": 0.0}
    links = meshes(m)
    while True:
        new = [(i, j) if m.gears[i][3] in turn else (j, i) for i, j in links
               if (m.gears[i][3] in turn) != (m.gears[j][3] in turn)]
        if not new:
            rest = [g[3] for g in m.gears if g[3] not in turn]
            if not rest:
                break
            turn[rest[0]] = 0.0
            continue
        i, j = new[0]
        g, h = m.gears[i], m.gears[j]
        (x1, y1), (x2, y2) = m.shafts[g[0]], m.shafts[h[0]]
        line = np.degrees(np.arctan2(-(y2 - y1), x2 - x1))
        at = (line - turn[g[3]] - tooth[g[2], m.parts[parts[g]][0]]) * g[2] / 360  # tooth pitches
        # The second gear turns the other way and needs a gap where the first has a tooth.
        turn[h[3]] = line + 180 - tooth[h[2], m.parts[parts[h]][0]] + (at + 0.5) * 360 / h[2]
    for k, (part, color, matrix, position, group) in enumerate(m.parts):
        owner = next((g[3] for g, n in parts.items() if n == k), None)
        if owner is None and part in rig.AXLES + ("18947", "18948", "59443") and group != "Housing":
            near = [s for s, (x, y) in m.shafts.items() if np.allclose((x * L, -y * L), position[:2]) and s in turn]
            owner = near[0] if near else None
            if len(near) > 1:
                owner = "output" if group in ("Output", "Selector") else [s for s in near if s != "output"][0]
        if owner in turn:
            m.parts[k] = (part, color, rig.spin(turn[owner]) @ matrix, position, group)


def export(m, path, title):
    """Write the model with each part's own library origin."""
    kept = m.parts
    m.parts = [(p, c, r, pos - r @ ORIGIN.get(p, np.zeros(3)), g) for p, c, r, pos, g in kept]
    rig.write_ldraw(m, path, title, "gearboxes.py")
    m.parts = kept


def view_from(into):
    into = np.array(into, float) / np.linalg.norm(into)
    right = np.cross((0, 1, 0), into)
    right /= np.linalg.norm(right)
    return np.array([right, np.cross(into, right), into])


def draw(m, library, path, title, table):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(16, 14), dpi=100, facecolor="white")
    fig.text(0.03, 0.96, title, fontsize=26, fontweight="bold")
    inside = rig.Model()
    inside.parts = [p for p in m.parts if p[4] != "Housing"]
    view = view_from((0.75, 0.55, 0.62))
    middle = view[:2] @ np.array([0, 0, 8.5 * L])
    for model, box, label, scale in ((inside, (0.0, 0.40, 0.74, 0.55), "Gears only. Front is lower right", 2.35),
                                     (m, (0.0, 0.0, 0.62, 0.40), "With housing", 1.75)):
        ax = fig.add_axes(box)
        size = (1180, 770) if model is inside else (990, 560)
        ax.imshow(rig.rasterize(model, library, view, scale, size, middle))
        ax.set_title(label, fontsize=14, loc="left", x=0.05, y=0.94)
        ax.axis("off")
    fig.text(0.70, 0.36, table, fontsize=14, family="monospace", va="top")
    key = ("Blue: slow shaft and its gears\nGreen: fast shaft and its gears\nYellow: reverse\n"
           "Red: driving rings\nOrange: rotary catches")
    fig.text(0.76, 0.90, key, fontsize=14, va="top", linespacing=1.5)
    fig.savefig(path)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ldraw", default="C:/Program Files/Studio 2.0/ldraw")
    parser.add_argument("--out", default="models/transmission")
    parser.add_argument("--bom", default="parts/bills_of_materials")
    args = parser.parse_args()
    library, out = Library(args.ldraw), Path(args.out)
    tables = {}
    failed = False
    for m, label in configurations():
        value = ratio(m) * FORWARD[m.name]
        tables.setdefault(m.name, []).append("{:<14}{:>7.3f}".format(label, value))
        bad, loose = clashes(m, library), rig.loose_pins(m, library)
        print("{:<12} {:<13} ratio {:>7.3f}  clashes {}  loose pins {}".format(
            m.name, label, value, len(bad), len(loose)))
        for b in bad[:12]:
            print("   ", *b)
        failed = failed or bad or loose
    if failed:
        raise SystemExit("Not written: fix the clashes first")
    for m, title in ((three_speed(1), "Three-speed gearbox with reverse"),
                     (four_speed(0), "Four-speed gearbox with reverse")):
        mesh_phases(m, library)
        export(m, out / (m.name + ".ldr"), title)
        rig.write_bom(m, Path(args.bom) / ("transmission_" + m.name + ".csv"), "transmission")
        table = "Input turns per\noutput turn\n(minus = reverse)\n\n" + "\n".join(tables[m.name])
        draw(m, library, out / (m.name + ".png"), title, table)
        print(m.name, len(m.parts), "parts")


if __name__ == "__main__":
    main()
