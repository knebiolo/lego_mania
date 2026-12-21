"""Generate, check, and render the outrigger crab-walk test rig.

Usage: python tools/ldraw/crab_walk_rig.py [--ldraw PATH] [--out models/outriggers]

Writes an LDraw model, a bill of materials, and a four-position image. It stops
with an error if parts collide anywhere in a full crank turn. Needs the LDraw
library and the collider files supplied with BrickLink Studio, plus NumPy and
Matplotlib.

Axes are LDraw's: x is sideways, y is down, z runs along the vehicle. Positions
are in studs (L) and converted to LDraw units (1 L = 20 LDU) when parts are placed.
"""

import argparse
import csv
import functools
from collections import Counter
from pathlib import Path

import numpy as np

L = 20.0
CRANK = 2.0  # L, crank radius
ROWS = (-4, 0)  # L, heights of the two frame beams at each end
SHAFT_X = 3  # L, distance of each crankshaft from the centreline
GROUND = 4.5  # L, floor level below the crankshafts
TOP = 180  # deg; 0 is the bottom of the crank circle

GRAY, BLACK, RED, YELLOW, BLUE, TAN, WHITE = 71, 0, 4, 14, 1, 19, 15
RGB = {71: (160, 165, 169), 0: (55, 58, 62), 4: (201, 26, 9), 14: (242, 205, 55),
       1: (0, 85, 191), 19: (228, 205, 158), 15: (244, 244, 244)}

# LDraw file: (description, BrickLink ID where the owner's lists or the catalog give one)
PARTS = {
    "32278": ("Technic Liftarm Thick 1 x 15", "32278"),
    "32526": ("Technic Liftarm Thick L-Shape 3 x 5", "32526"),
    "32140": ("Technic Liftarm Thick L-Shape 2 x 4", "32140"),
    "64179": ("Technic Frame 5 x 7 Open Center", "64179"),
    "6632": ("Technic Liftarm Thin 1 x 3 with Axle Holes", ""),
    "3708": ("Technic Axle 12L", ""),
    "3737": ("Technic Axle 10L", ""),
    "4519": ("Technic Axle 3L", "4519"),
    "3649": ("Technic Gear 40 Tooth", "3649"),
    "3648b": ("Technic Gear 24 Tooth", "3648"),
    "10928": ("Technic Gear 8 Tooth", "10928"),
    "32269": ("Technic Gear 20 Tooth Double Bevel", "32269"),
    "3713": ("Technic Bush", "3713"),
    "32123b": ("Technic Half Bush", "4265c"),
    "2780": ("Technic Pin 2L with Friction", "2780"),
    "6558": ("Technic Pin 3L with Friction", "6558"),
}


# --- Placement ---------------------------------------------------------------

def frame(x, z):
    """Rotation whose columns are the images of local x, y, and z."""
    x, z = np.array(x, float), np.array(z, float)
    return np.column_stack([x, np.cross(z, x), z])


def spin(degrees):
    """Rotation about the world z axis."""
    a = np.radians(degrees)
    return np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])


ALONG_X = frame((0, 1, 0), (1, 0, 0))  # liftarm lying sideways, holes along z
ROD = frame((0, 0, 1), (1, 0, 0))  # axle or pin lying along z


class Model:
    def __init__(self):
        self.parts = []  # (file, color, matrix, position in LDU, group)
        self.group = ""

    def add(self, part, color, position, matrix):
        self.parts.append((part, color, matrix, np.array(position, float) * L, self.group))


def add_l_shape(model, part, color, corner, long_dir, short_dir, length):
    """Place an L-shaped liftarm by its corner hole."""
    matrix = frame(short_dir, -np.array(long_dir, float))
    model.add(part, color, np.array(corner, float) + np.array(long_dir) * length, matrix)


def build(theta):
    """Build the rig with the cranks at theta degrees from the bottom."""
    m = Model()
    for e in (-1, 1):  # front and rear ends
        m.group = "Frame"
        for y in ROWS:
            m.add("32278", GRAY, (0, y, 4 * e), ALONG_X)
        for s in (-1, 1):
            add_l_shape(m, "32526", BLACK, (7 * s, 0, 3 * e), (0, 1, 0), (-s, 0, 0), 4)
            add_l_shape(m, "32526", BLACK, (7 * s, -4, 5 * e), (0, 1, 0), (-s, 0, 0), 4)
            m.add("6558", BLUE, (7 * s, 0, 4 * e), ROD)
            for x in (5, 6):
                m.add("2780", BLACK, (x * s, 0, 3.5 * e), ROD)
                m.add("6558", BLUE, (x * s, -4, 4 * e), ROD)
            m.add("2780", BLACK, (7 * s, -4, 4.5 * e), ROD)
            m.add("2780", BLACK, (4 * s, -4, 3.5 * e), ROD)
    for s in (-1, 1):
        m.add("64179", GRAY, (5 * s, -4, 0), np.eye(3))

    # Both crankshafts turn together; the 8-tooth gear turns five times faster.
    turn = spin(-theta)
    # The 22.5 degree offset puts a tooth gap of the 8-tooth gear at each mesh.
    center, upper = spin(5 * theta + 22.5), spin(-25 / 3 * theta)
    m.group = "Gearing"
    for s in (-1, 1):
        m.add("3708", BLACK, (SHAFT_X * s, 0, 0), turn @ ROD)
        m.add("3649", GRAY, (SHAFT_X * s, 0, 0), turn)
        for e in (-1, 1):
            m.add("3713", GRAY, (SHAFT_X * s, 0, 1 * e), turn)
            m.add("3713", GRAY, (SHAFT_X * s, 0, 3 * e), turn)
            m.add("32123b", GRAY, (SHAFT_X * s, 0, 4.75 * e), turn)
    m.add("3737", BLACK, (0, 0, 0), center @ ROD)
    m.add("10928", TAN, (0, 0, 0), center)
    m.add("3713", GRAY, (0, 0, 1), center)
    m.add("3649", GRAY, (0, 0, 2), center)
    m.add("3708", BLACK, (0, -4, -1), upper @ ROD)
    m.add("3648b", TAN, (0, -4, 2), upper)
    m.add("3713", GRAY, (0, -4, 3), upper)
    m.add("3713", GRAY, (0, -4, -3), upper)
    m.add("32269", WHITE, (0, -4, -6.5), upper)
    for e in (-1, 1):
        m.add("32123b", GRAY, (0, 0, 4.75 * e), center)
    m.add("32123b", GRAY, (0, -4, 4.75), upper)

    a = np.radians(theta)
    direction = np.array([np.sin(a), np.cos(a), 0])
    pin = CRANK * direction
    m.group = "Walking beams"
    for e in (-1, 1):
        for s in (-1, 1):
            shaft = np.array([SHAFT_X * s, 0, 0])
            for z in (5.25, 5.75):
                m.add("6632", RED, shaft + (0, 0, z * e), frame(np.cross((0, 0, 1), direction), direction))
            m.add("4519", BLACK, shaft + pin + (0, 0, 6.5 * e), turn @ ROD)
            m.add("3713", GRAY, shaft + pin + (0, 0, 7.5 * e), turn)
            add_l_shape(m, "32140", YELLOW, pin + (7 * s, 0, 7.5 * e), (0, 1, 0), (-s, 0, 0), 3)
            for x in (6, 7):
                m.add("2780", BLACK, pin + (x * s, 0, 7 * e), ROD)
        m.add("32278", YELLOW, pin + (0, 0, 6.5 * e), ALONG_X)
    return m


# Studio's collision boxes are missing or incomplete for these round parts, so they
# are checked as solid cylinders: axis, radius, and half length in LDU. Gears use
# their tip radius.
CYLINDERS = {
    "3713": (2, 9, 10),
    "32123b": (2, 9, 5),
    "10928": (2, 12.5, 10),
    "3649": (2, 52.4, 10),
    "3648b": (2, 32.5, 10),
    "32269": (2, 27, 10),
    "2780": (0, 6, 20),
    "6558": (0, 6, 30),
}
BOXES = {}  # (center, half size) boxes that replace Studio's, in LDU
HOLDERS = ("32278", "32526", "32140", "64179")  # parts that pins fit into
AXLES = ("3708", "3737", "4519")
GEARS = ("3649", "3648b", "10928", "32269")
SKIN = 0.5  # LDU (0.2 mm) removed from every surface, so touching parts pass
STUDIO_SKIN = 1.5  # LDU already removed in Studio's boxes


def cylinder(axis, radius, half, slabs=12):
    """Boxes that together fill a cylinder along local x (0) or z (2)."""
    step = 180 / slabs
    size = (radius * np.cos(np.radians(step / 2)), radius * np.sin(np.radians(step / 2)), half)
    base = np.eye(3) if axis == 2 else ALONG_X
    turns = [base @ spin(step * k) for k in range(slabs)]
    return np.array(turns), np.zeros((slabs, 3)), np.array([size] * slabs)


# --- LDraw library -------------------------------------------------------------

class Library:
    def __init__(self, root):
        self.root = Path(root)

    def find(self, name):
        for folder in ("parts", "p", "p/48", "UnOfficial/parts", "UnOfficial/p"):
            path = self.root / folder / name.replace("\\", "/")
            if path.exists():
                return path
        raise FileNotFoundError(name)

    @functools.lru_cache(None)
    def triangles(self, name):
        out = [np.zeros((0, 3, 3))]
        for line in self.find(name).read_text(errors="replace").splitlines():
            t = line.split()
            if not t:
                continue
            if t[0] == "1":
                v = np.array(t[2:14], float)
                out.append(self.triangles(" ".join(t[14:]).lower()) @ v[3:].reshape(3, 3).T + v[:3])
            elif t[0] in ("3", "4"):
                q = np.array(t[2:2 + 3 * int(t[0])], float).reshape(-1, 3)
                out.append(q[[0, 1, 2]][None])
                if t[0] == "4":
                    out.append(q[[0, 2, 3]][None])
        return np.concatenate(out)

    @functools.lru_cache(None)
    def boxes(self, name):
        """Solid collision boxes: rotations, centers, half sizes."""
        if name in CYLINDERS:
            axis, radius, half = CYLINDERS[name]
            return cylinder(axis, radius - SKIN, half - SKIN)
        if name in BOXES:
            centers, sizes = (np.array(v, float) for v in zip(*BOXES[name]))
            return np.array([np.eye(3)] * len(centers)), centers, sizes - SKIN
        rows = []
        for line in (self.root / "collider" / (name + ".col")).read_text().splitlines():
            t = line.split()
            if t and t[0] == "9":
                rows.append([float(v) for v in t[2:17]])
        a = np.array(rows).reshape(-1, 15)  # a part may have a single box
        return a[:, :9].reshape(-1, 3, 3), a[:, 9:12], a[:, 12:15] + STUDIO_SKIN - SKIN


# --- Collision check -------------------------------------------------------------

def penetration(a, b):
    """Deepest overlap in LDU between two sets of boxes (separating axis test)."""
    (ra, ca, ha), (rb, cb, hb) = a, b
    reach = np.linalg.norm(ha, axis=1)[:, None] + np.linalg.norm(hb, axis=1)[None]
    i, j = np.nonzero(np.linalg.norm(ca[:, None] - cb[None], axis=2) < reach)
    if not len(i):
        return 0.0
    ra, ca, ha, rb, cb, hb = ra[i], ca[i], ha[i], rb[j], cb[j], hb[j]
    axes = [ra[:, :, k] for k in range(3)] + [rb[:, :, k] for k in range(3)]
    axes += [np.cross(ra[:, :, k], rb[:, :, n]) for k in range(3) for n in range(3)]
    depth = np.full(len(ra), np.inf)
    for axis in axes:
        size = np.linalg.norm(axis, axis=1)
        good = size > 1e-6
        u = axis / np.where(good, size, 1)[:, None]
        ea = (np.abs(np.einsum("nij,ni->nj", ra, u)) * ha).sum(1)
        eb = (np.abs(np.einsum("nij,ni->nj", rb, u)) * hb).sum(1)
        gap = ea + eb - np.abs(np.einsum("ni,ni->n", ca - cb, u))
        depth = np.where(good, np.minimum(depth, gap), depth)
    return max(0.0, depth.max())


def may_touch(a, b):
    """True for gears in mesh, and for an axle through a gear, bush, or connector."""
    if a[0] in GEARS and b[0] in GEARS:
        return abs(a[3][2] - b[3][2]) < 1  # same plane
    for round_part, axle in ((a, b), (b, a)):
        if round_part[0] in GEARS + ("3713", "32123b", "59443") and axle[0] in AXLES:
            offset = round_part[3] - axle[3]
            return np.allclose(np.cross(offset, axle[2][:, 0]), 0)
    return False


def collisions(model, library, tolerance=0.05):
    solids = []
    for part, _, matrix, position, _ in model.parts:
        r, c, h = library.boxes(part)
        center = c @ matrix.T + position
        solid = (matrix @ r, center, h)
        extent = np.abs(solid[0]) @ h[:, :, None]
        solids.append((solid, (center - extent[:, :, 0]).min(0), (center + extent[:, :, 0]).max(0)))
    found = []
    for i, (a, low_a, high_a) in enumerate(solids):
        for j in range(i + 1, len(solids)):
            if may_touch(model.parts[i], model.parts[j]):
                continue
            b, low_b, high_b = solids[j]
            if (low_a < high_b - tolerance).all() and (low_b < high_a - tolerance).all():
                depth = penetration(a, b)
                if depth > tolerance:
                    found.append((depth, i, j))
    return found


def loose_pins(model, library):
    """Pins with any 1L section that is not surrounded by a liftarm or frame."""
    loose = []
    for index, (part, _, matrix, position, _) in enumerate(model.parts):
        if part not in ("2780", "6558"):
            continue
        count = int(CYLINDERS[part][2] * 2 / L)
        for k in range(count):
            r, _, h = cylinder(0, 9, 4)  # wider than a hole, so it must touch the rim
            center = position + matrix[:, 0] * (k - (count - 1) / 2) * L
            probe = (matrix @ r, np.repeat(center[None], len(r), 0), h)
            held = False
            for other, _, m2, p2, _ in model.parts:
                if other in HOLDERS:
                    r2, c2, h2 = library.boxes(other)
                    held = held or penetration(probe, (m2 @ r2, c2 @ m2.T + p2, h2)) > 0.5
            if not held:
                loose.append((index, k))
    return loose


def check(library, step=3, build=build):
    """Raise an error if the model collides or has loose pins at any crank angle."""
    for theta in range(0, 360, step):
        model = build(theta)
        hits = collisions(model, library)
        if hits:
            depth, i, j = max(hits, key=lambda h: h[0])
            a, b = model.parts[i], model.parts[j]
            raise SystemExit("Collision at {} deg: {} at {} and {} at {}, {:.2f} LDU".format(
                theta, a[0], a[3] / L, b[0], b[3] / L, depth))
    if loose_pins(build(TOP), library) or loose_pins(build(0), library):
        raise SystemExit("A pin is not held along its full length")
    return len(range(0, 360, step))


# --- Output ------------------------------------------------------------------------

def write_ldraw(model, path, title="Outrigger crab-walk test rig", script="crab_walk_rig.py"):
    lines = ["0 " + title, "0 Name: " + path.name,
             "0 Author: generated by tools/ldraw/" + script,
             "0 // CONCEPT: checked digitally for collisions, not physically built", ""]
    group = model.parts[0][4]
    lines.append("0 // " + group)
    for part, color, matrix, position, name in model.parts:
        if name != group:
            group = name
            lines += ["0 STEP", "0 // " + group]
        values = " ".join("{:.6g}".format(round(v, 6) + 0.0) for v in (*position, *matrix.ravel()))
        lines.append("1 {} {} {}.dat".format(color, values, part))
    lines += ["0 STEP", ""]
    path.write_bytes("\r\n".join(lines).encode("ascii"))


def write_bom(model, path, subsystem="outriggers"):
    counts = Counter(part for part, *_ in model.parts)
    if set(counts) - set(PARTS):
        raise SystemExit("No description for: {}".format(sorted(set(counts) - set(PARTS))))
    with open(path, "w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(["lego_design_id", "lego_element_id", "bricklink_part_id", "description",
                         "color", "ldraw_part_file", "quantity_required", "subsystem", "notes"])
        for part, (description, bricklink) in PARTS.items():
            if not counts[part]:
                continue
            note = "Any color" if bricklink else "Any color. BrickLink ID not verified"
            writer.writerow(["", "", bricklink, description, "", part + ".dat",
                             counts[part], subsystem, note])


def rasterize(model, library, view, scale, size, center, shift=(0, 0)):
    """Draw the model with a depth buffer. view rows are right, down, and into the screen."""
    width, height = size
    image = np.ones((height, width, 3))
    depth = np.full((height, width), np.inf)
    owner = np.full((height, width), -1)
    light = np.array([-0.35, -0.75, -0.56])
    for index, (part, color, matrix, position, _) in enumerate(model.parts):
        tris = (library.triangles(part + ".dat") @ matrix.T + position) @ view.T
        normal = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
        length = np.linalg.norm(normal, axis=1)
        tris, normal = tris[length > 1e-9], normal[length > 1e-9] / length[length > 1e-9, None]
        normal *= -np.sign(normal[:, 2:3] + 1e-12)  # face the viewer
        shade = 0.5 + 0.5 * np.clip(normal @ light, 0, 1)
        tris = tris.copy()
        tris[:, :, :2] = (tris[:, :, :2] - center + shift) * scale + np.array(size) / 2
        for t, tone in zip(tris, shade):
            x0, y0 = np.maximum(np.floor(t[:, :2].min(0)).astype(int), 0)
            x1, y1 = np.minimum(np.ceil(t[:, :2].max(0)).astype(int) + 1, size)
            if x0 >= x1 or y0 >= y1:
                continue
            (ax, ay, az), (bx, by, bz), (cx, cy, cz) = t
            area = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay)
            if abs(area) < 1e-9:
                continue
            gx, gy = np.arange(x0, x1) + 0.5, np.arange(y0, y1)[:, None] + 0.5
            u = ((gx - ax) * (cy - ay) - (cx - ax) * (gy - ay)) / area
            v = ((bx - ax) * (gy - ay) - (gx - ax) * (by - ay)) / area
            z = az + u * (bz - az) + v * (cz - az)
            window = (slice(y0, y1), slice(x0, x1))
            hit = (u >= 0) & (v >= 0) & (u + v <= 1) & (z < depth[window])
            depth[window][hit] = z[hit]
            owner[window][hit] = index
            image[window][hit] = np.array(RGB[color]) / 255 * tone
    # Outline each part where its neighbor differs.
    edge = np.zeros_like(owner, bool)
    edge[:, 1:] |= owner[:, 1:] != owner[:, :-1]
    edge[1:] |= owner[1:] != owner[:-1]
    image[edge] *= 0.25
    return image


def render(library, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(14, 14.2), dpi=110, facecolor="white")
    grid = fig.add_gridspec(3, 2, height_ratios=[1.6, 1, 1], hspace=0.16, wspace=0.04,
                            left=0.02, right=0.98, top=0.95, bottom=0.02)
    fig.suptitle("Outrigger crab-walk test rig", fontsize=20, fontweight="bold")

    into = np.array([0.52, 0.42, 0.75]) / np.linalg.norm([0.52, 0.42, 0.75])
    right = np.cross((0, 1, 0), into)
    right /= np.linalg.norm(right)
    view = np.array([right, np.cross(into, right), into])
    ax = fig.add_subplot(grid[0, :])
    ax.imshow(rasterize(build(TOP), library, view, 3.2, (1460, 1080), (0, 0)))
    ax.axis("off")

    # Feet stay where they land, so the body moves while they carry the load.
    steps = [(TOP, 0, "1. Feet up, standing on the black legs"), (60, 0, "2. Feet touch the floor"),
             (0, np.sqrt(3), "3. Lifted 1 stud, halfway across"),
             (-60, 2 * np.sqrt(3), "4. Set down 3.5 studs to the side")]
    size, scale, middle = (1000, 560), 2.15, -15
    for k, (theta, travel, label) in enumerate(steps):
        ax = fig.add_subplot(grid[1 + k // 2, k % 2])
        lift = max(0, CRANK * np.cos(np.radians(theta)) - 1)
        shift = np.array([(travel - np.sqrt(3)) * L, -lift * L])
        ax.imshow(rasterize(build(theta), library, np.eye(3), scale, size, (0, middle), shift))
        floor = (GROUND * L - middle) * scale + size[1] / 2
        start = -np.sqrt(3) * L * scale + size[0] / 2
        ax.axhline(floor, color="#555555", lw=2)
        ax.axvline(start, color="#c91a09", lw=1.2, ls="--")
        ax.set_title(label, fontsize=13)
        ax.axis("off")
    fig.text(0.02, 0.005, "Red dashed line: where the rig's center started. Front views.", fontsize=11)
    fig.savefig(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ldraw", default="C:/Program Files/Studio 2.0/ldraw")
    parser.add_argument("--out", default="models/outriggers")
    parser.add_argument("--bom", default="parts/bills_of_materials/outriggers.csv")
    args = parser.parse_args()
    library = Library(args.ldraw)
    angles = check(library)
    model = build(TOP)
    print("{} parts, no collisions at {} crank angles".format(len(model.parts), angles))
    out = Path(args.out)
    write_ldraw(model, out / "crab_walk_rig.ldr")
    write_bom(model, args.bom)
    render(library, out / "crab_walk_rig.png")


if __name__ == "__main__":
    main()
