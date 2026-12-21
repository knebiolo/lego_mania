"""Generate, check, and draw the war rig's tread drive with two-differential steering.

Usage: python tools/ldraw/tread_drive.py [--ldraw PATH] [--out models/drivetrain]

Coordinates are in studs: x toward the front, y down, z to the left. The drive
differential is at the origin, on the axle of the rear sprockets. The steering
differential is 6 studs ahead.

Right side: four 16-tooth gears in a row, so its two differential outputs turn opposite ways.
Left side:  three 24-tooth gears in a row, so its two outputs turn the same way.
With D and S the speeds of the drive and steering cages:
    left tread = D + S      right tread = D - S
"""

import argparse
from pathlib import Path

import numpy as np

import crab_walk_rig as rig

L = rig.L
STEER = 6  # x of the steering differential
IDLER = 12  # x of the front sprockets
TRACK = 7  # z of each tread's middle
PITCH = 30 / L  # distance between the hinges of a 57518 link, measured from its geometry
TEETH = 10  # links around one sprocket
LINKS = round(TEETH + 2 * IDLER / PITCH)
HINGE = PITCH / (2 * np.sin(np.pi / TEETH))  # radius of the hinges on a sprocket
SOLE = 14 / L  # outside of a link, beyond its hinges
DARK = 72
rig.RGB[DARK] = (99, 95, 98)
rig.PARTS.update({
    "62821": ("Technic Differential with 28 Tooth Bevel Gear", "62821"),
    "6589": ("Technic Gear 12 Tooth Bevel", ""),
    "4019": ("Technic Gear 16 Tooth", ""),
    "57519": ("Technic Sprocket Wheel 40.4 mm", ""),
    "57518": ("Technic Link Tread Wide", ""),
    "6536": ("Technic Cross Block 1 x 2 (Axle/Pin)", ""),
    "43857": ("Technic Liftarm Thick 1 x 2", ""),
    "32523": ("Technic Liftarm Thick 1 x 3", ""),
    "3705": ("Technic Axle 4L", ""),
    "3707": ("Technic Axle 8L", ""),
    "44294": ("Technic Axle 7L", ""),
})
rig.GEARS += ("4019", "6589", "57519")
rig.AXLES += ("3705", "3707", "44294")
rig.HOLDERS += ("43857", "32523")
rig.CYLINDERS["4019"] = (2, 21.7, 10)

UP = rig.frame((-1, 0, 0), (0, 1, 0))  # liftarm standing up, holes along z
LENGTHWISE = np.eye(3)  # axle along x
FACING = {1: rig.frame((0, 0, 1), (1, 0, 0)), -1: rig.frame((0, 0, 1), (-1, 0, 0))}  # local z along x


def tread(m, z, travel):
    """One closed loop of links. travel is the number of links it has moved forward."""
    straight = round(IDLER / PITCH)

    def hinge(u):
        u %= LINKS
        half = TEETH / 2
        if u < straight:  # along the top, toward the front
            return np.array([u * PITCH, -HINGE])
        if u < straight + half:
            a = np.pi * (u - straight) / half
            return np.array([IDLER + HINGE * np.sin(a), -HINGE * np.cos(a)])
        if u < 2 * straight + half:
            return np.array([IDLER - (u - straight - half) * PITCH, HINGE])
        a = np.pi * (u - 2 * straight - half) / half
        return np.array([-HINGE * np.sin(a), HINGE * np.cos(a)])

    for k in range(LINKS):
        tail, head = hinge(k - 1 + travel), hinge(k + travel)
        along = np.append(head - tail, 0) / np.linalg.norm(head - tail)
        m.add("57518", rig.BLACK, (*head, z), rig.frame((0, 0, -1), along))


def build(drive=0, steer=0):
    """Build the drive with the two differential cages turned by the given degrees."""
    m = rig.Model()
    turn = {1: drive + steer, -1: drive - steer}  # sprocket angles, left and right

    m.group = "Side walls"
    for s in (-1, 1):
        for x, y, z in ((3, 0, 2), (3, 1, 2), (6, 0, 4), (3, 1, 4)):
            m.add("32278", DARK, (x, y, s * z), rig.ALONG_X)
        for z in (2, 3):
            m.add("32523", DARK, (12, 0, s * z), rig.ALONG_X)
        for x in (-4, 10):
            m.add("43857", DARK, (x, 0.5, s * 3), UP)
        m.add("2780", rig.BLACK, (-4, 0, s * 2.5), rig.ROD)
        for x, y in ((-4, 1), (10, 0), (10, 1), (11, 0), (13, 0)):
            m.add("6558", rig.BLUE, (x, y, s * 3), rig.ROD)

    m.group = "Cross axles"
    for x in (-3, 9):
        m.add("44294", rig.BLACK, (x, 1, 0), rig.ROD)
        m.add("6536", rig.RED, (x, 1, 0), FACING[1])
        for z in (-3, -1, 1, 3):
            m.add("3713", rig.GRAY, (x, 1, z), np.eye(3))

    m.group = "Differentials"
    # Each cage holds two side gears on the output axles and one planet gear on its post.
    for x, cage, left, right in ((0, drive, turn[1], turn[-1]), (STEER, steer, turn[1], -turn[-1])):
        color = rig.YELLOW if x else rig.RED
        m.add("62821", color, (x, 0, 0), rig.spin(cage))
        m.add("6589", rig.TAN, (x, 0, 17 / L), rig.spin(left) @ np.diag([1, -1, -1]))
        m.add("6589", rig.TAN, (x, 0, -17 / L), rig.spin(right))
        planet = rig.frame((1, 0, 0), (0, 1, 0)) @ rig.spin(15 - (left - right) / 2)
        offset = rig.spin(cage) @ np.array([0, -17 / L, 0])
        m.add("6589", rig.TAN, offset + (x, 0, 0), rig.spin(cage) @ planet)
        # The input pinion sits in front of the steering cage and behind the drive cage.
        e = 1 if x else -1
        pinion = FACING[-e] @ rig.spin(15 + cage * 28 / 12)
        m.add("6589", color, (x + e * 37 / L, 0, 0), pinion)
        m.add("3705", rig.BLACK, (x + e * 3.5, 0, 0), pinion @ rig.ROD)
        m.add("32123b", rig.GRAY, (x + e * 2.25, 0, 0), pinion)
        m.add("3713", rig.GRAY, (x + e * 4, 0, 0), pinion)

    m.group = "Side gears"
    for k in range(3):  # left: same direction at both ends
        a = turn[1] if k % 2 == 0 else 7.5 - turn[1]
        m.add("3648b", rig.WHITE, (3 * k, 0, 3), rig.spin(a))
        if k == 1:
            m.add("4519", rig.BLACK, (3 * k, 0, 3), rig.spin(a) @ rig.ROD)
    for k in range(4):  # right: opposite directions at the ends
        a = turn[-1] if k % 2 == 0 else 11.25 - turn[-1]
        m.add("4019", rig.BLUE, (2 * k, 0, -3), rig.spin(a))
        if k in (1, 2):
            m.add("4519", rig.BLACK, (2 * k, 0, -3), rig.spin(a) @ rig.ROD)
    m.add("3705", rig.BLACK, (STEER, 0, 2.5), rig.spin(turn[1]) @ rig.ROD)
    m.add("3705", rig.BLACK, (STEER, 0, -2.5), rig.spin(11.25 - turn[-1]) @ rig.ROD)

    m.group = "Treads"
    for s in (-1, 1):
        for x in (0, IDLER):
            wheel = rig.spin(turn[s])
            m.add("3707", rig.BLACK, (x, 0, s * 4.5), wheel @ rig.ROD)
            m.add("3713", rig.GRAY, (x, 0, s * 5), wheel)
            m.add("32123b", rig.GRAY, (x, 0, s * 5.75), wheel)
            m.add("57519", DARK, (x, 0, s * TRACK), wheel @ rig.spin(PHASE))
            m.add("32123b", rig.GRAY, (x, 0, s * 8.2), wheel)
            if x:
                m.add("3713", rig.GRAY, (x, 0, s), wheel)
        tread(m, s * TRACK, turn[s] / 360 * TEETH)
    return m


PHASE = 0  # deg, sprocket against its axle


def allowed(a, b):
    """Contacts that are the mechanism working, which the box check cannot judge."""
    names = {a[0], b[0]}
    if names <= {"57518"} or names == {"57518", "57519"}:
        return True  # hinged links, and links on a sprocket
    if names == {"62821", "6589"} or names == {"6589"}:
        return True  # bevel gears inside or against a cage
    return names == {"6589", "3705"} or names == {"6589", "3707"}


def check(library):
    poses = [(d, 0) for d in range(0, 36, 6)] + [(0, s) for s in range(0, 36, 6)]
    poses += [(d, d / 3) for d in range(0, 360, 45)]
    for pose in poses:
        m = build(*pose)
        for depth, i, j in rig.collisions(m, library):
            a, b = m.parts[i], m.parts[j]
            if not allowed(a, b):
                raise SystemExit("Collision at {}: {} at {} and {} at {}, {:.2f} LDU".format(
                    pose, a[0], a[3] / L, b[0], b[3] / L, depth))
    loose = rig.loose_pins(build(), library)
    if loose:
        raise SystemExit("Loose pins: {}".format([build().parts[i][3] / L for i, _ in loose]))
    return len(poses)


def view_from(into):
    into = np.array(into, float) / np.linalg.norm(into)
    right = np.cross((0, 1, 0), into)
    right /= np.linalg.norm(right)
    return np.array([right, np.cross(into, right), into])


def without_treads(m):
    m.parts = [p for p in m.parts if p[0] not in ("57518", "57519")]
    return m


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from PIL import Image, ImageDraw, ImageFont

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ldraw", default="C:/Program Files/Studio 2.0/ldraw")
    parser.add_argument("--out", default="models/drivetrain")
    parser.add_argument("--bom", default="parts/bills_of_materials/drivetrain_tread_drive.csv")
    args = parser.parse_args()
    library, out = rig.Library(args.ldraw), Path(args.out)
    m = build()
    poses = check(library)
    points = np.concatenate([library.triangles(p + ".dat").reshape(-1, 3) @ r.T + c for p, _, r, c, _ in m.parts])
    print("{} parts, {} links a side, no collisions in {} poses, size {} mm, belly {:.1f} mm".format(
        len(m.parts), LINKS, poses, (np.ptp(points, axis=0) * 0.4).round(), (HINGE + SOLE - 1.5) * 8))
    rig.write_ldraw(m, out / "tread_drive.ldr", "Tread drive with two-differential steering", "tread_drive.py")
    rig.write_bom(m, args.bom, "drivetrain")

    view = view_from((-0.5, 0.62, -0.6))
    middle = (view @ np.array([6 * L, 0, 0]))[:2]
    fig, axes = plt.subplots(2, 1, figsize=(12, 17), dpi=90, facecolor="white")
    for ax, model, title in ((axes[0], build(), "Tread drive"),
                             (axes[1], without_treads(build()), "Same view without treads and sprockets")):
        ax.imshow(np.clip(rig.rasterize(model, library, view, 1.95, (1080, 740), middle), 0, 1))
        ax.set_title(title, fontsize=20, fontweight="bold")
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(out / "tread_drive.png")

    font = ImageFont.load_default(20)
    frames = []
    for drive, steer, label in ((6, 0, "Drive motor only: straight ahead"),
                                (6, 2, "Both motors: curve to the right"),
                                (0, 6, "Steering motor only: spin on the spot")):
        for k in range(8):
            image = rig.rasterize(build(drive * k, steer * k), library, view, 1.1, (620, 430), middle)
            frame = Image.fromarray((np.clip(image, 0, 1) * 255).astype(np.uint8))
            ImageDraw.Draw(frame).text((16, 12), label, fill=(0, 0, 0), font=font)
            frames.append(frame.quantize(64))
    frames[0].save(out / "tread_drive.gif", save_all=True, append_images=frames[1:], duration=140, loop=0)


if __name__ == "__main__":
    main()
