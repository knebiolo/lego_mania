"""Generate, check, and animate the war rig tractor's steered, driven front axle.

Usage: python tools/ldraw/front_axle.py [--ldraw PATH] [--out models/steering] [--skip-gif]

Two front corners from front_corner.py, mirrored about the centreline, with:
- a differential 62821 at the centre, driven from the rear by a 12T bevel pinion, with a 3L
  output axle each side into the corner's universal joint;
- a U-shaped steering slide: two 3L arms carry the inner towball pins 6628 beside the
  differential, at the wishbone hinges' plane, so each tie rod is parallel to and as long as
  its wishbones (zero bump steer, zero toe). The arms meet at a 9L cross beam ahead of the
  differential, with a gear rack 18942 on top, teeth forward. A 12T double-bevel pinion 32270
  on a vertical axle in front of the rack drives it. That axle is the steering input;
- the inboard hinges of the wishbones on two 9L cross beams per height, shared by both sides.

Coordinates are in studs on LDraw axes: x forward, y down, z to the left. The origin is the
centre of the differential, at hub height with the suspension at rest.

Geometry inferred from the LDraw parts, not from a LEGO assembly:
- 18942 has pin holes 1.5L either side of its middle and its tooth pitch line 25 LDU from its
  hole line, so a 12T gear (pitch radius 15 LDU) meshes with its axle 2L from the holes.
"""

import argparse
from pathlib import Path

import numpy as np

import crab_walk_rig as rig
import front_corner as fc

L = rig.L
KINGPIN = 9  # L, kingpin axis from the centreline
BALL_Z = KINGPIN - fc.ARM  # L, the slide's towballs: in the hinge plane, so the tie rods match the wishbones
SLIDE_X = 4  # L, the slide's cross beam and the rack's hole line, ahead of the differential
PINION_X = SLIDE_X + 2  # L, 12T pinion: pitch radius 15 LDU + 25 LDU to the pitch line
ARM_Y, CROSS_Y, RACK_Y = -0.5, -1.5, -2.5  # L, layers of the slide, above the tie rods
HINGE_Y = fc.PIVOT_Y  # L, height of the wishbone hinge axles, on the stud grid
ANCHOR_X = fc.BALL_X + 0.5  # L, fixed tie-rod anchor of an unsteered axle: a towball pin's ball is 0.5L from its hole
BEAM_X = 1.5  # L, cross beams either side of the wishbone forks
DRIVE_X = -37 / L  # L, input pinion behind the differential, as in tread_drive.py

rig.PARTS.update({
    "62821": ("Technic Differential with 28 Tooth Bevel Gear", "62821"),
    "6589": ("Technic Gear 12 Tooth Bevel", ""),
    "18942": ("Technic Gear Rack 1 x 14 with Bottom Beam", ""),
    "32270": ("Technic Gear 12 Tooth Double Bevel", ""),
    "40490": ("Technic Liftarm Thick 1 x 9", ""),
    "32316": ("Technic Liftarm Thick 1 x 5", ""),
    "32523": ("Technic Liftarm Thick 1 x 3", ""),
    "32073": ("Technic Axle 5L", ""),
    "18654": ("Technic Liftarm Thick 1 x 1", ""),
})
rig.BOXES["18654"] = [((0, 0, 0), (9, 10, 9))]  # Studio has no collision boxes for it
rig.GEARS += ("6589", "32270")
rig.AXLES += ("3705", "32073")
rig.HOLDERS += ("40490", "32316", "32523", "18942", "18654")

FACING = rig.frame((0, 0, 1), (1, 0, 0))  # local z along x: gears, bushes
CROSS = rig.frame((0, -1, 0), (0, 0, 1))  # liftarm along z, holes along x
FLAT_Z = np.eye(3)  # liftarm along z, holes vertical
FLAT_X = rig.frame((0, 0, -1), (1, 0, 0))  # liftarm along x, holes vertical
STAND_Z = rig.frame((-1, 0, 0), (0, 1, 0))  # liftarm standing up, holes along z
STAND_X = fc.UP  # liftarm standing up, holes along x
VERTICAL = rig.frame((0, 1, 0), (1, 0, 0))  # axle or pin along y
TURN = np.diag([-1.0, 1, -1])  # half turn about y: the right-hand corner onto the left


def rack_ball(r, side):
    """The rack's towball for rack shift r (+ to the left), in the corner's own axes."""
    world = np.array([fc.BALL_X, 0, side * -BALL_Z + r])
    if side == 1:  # right corner, kingpin at z = -KINGPIN, not turned
        return world - (0, 0, -KINGPIN)
    return TURN @ (world - (0, 0, KINGPIN))


def steer(r, side, bump=0.0):
    """Corner steering angle that keeps the link at its length; + turns to the right."""
    target = rack_ball(r, side)
    f = lambda s: np.linalg.norm(fc.ball(bump, s, side) - target) - fc.LINK  # noqa: E731
    grid = np.linspace(-45, 45, 181)
    vals = np.array([f(s) for s in grid])
    roots = [i for i in range(180) if np.sign(vals[i]) != np.sign(vals[i + 1])]
    if not roots:
        return np.nan  # the link cannot reach
    i = min(roots, key=lambda k: abs(grid[k]))
    lo, hi = grid[i], grid[i + 1]
    for _ in range(50):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if np.sign(f(mid)) == np.sign(f(lo)) else (lo, mid)
    return (lo + hi) / 2


def place(model, corner, matrix, offset, prefix):
    for part, color, m, pos, group in corner.parts:
        model.parts.append((part, color, matrix @ m, matrix @ pos + np.array(offset, float) * L,
                            prefix + " " + group))


def build(r=0.0, bump_right=0.0, bump_left=0.0, drive=0.0, steered=True, rods=False, pinion_shaft=True):
    """The axle. steered=False holds the steering links on fixed towballs, for a rear axle.

    rods=True leaves out the hinge axles, for a chassis whose rods run through the hinges.
    pinion_shaft=False leaves out the pinion's axle, for a chassis that lays its own driveline."""
    m = rig.Model()
    if not steered:
        r = 0.0
    for side, bump, matrix, z, name in ((1, bump_right, np.eye(3), -KINGPIN, "Right"),
                                        (-1, bump_left, TURN, KINGPIN, "Left")):
        s = steer(r, side, bump)
        spin = drive if side == 1 else -drive
        corner = fc.build(bump, s, spin=spin, side=side, rack_ball=rack_ball(r, side), chassis=False)
        place(m, corner, matrix, (0, 0, z), name)

    m.group = "Hinge beams"
    for y in (-HINGE_Y, HINGE_Y):
        for x in (-BEAM_X, BEAM_X):
            m.add("40490", fc.DARK, (x, y, 0), CROSS)
        for z in (-(KINGPIN - fc.ARM), KINGPIN - fc.ARM):
            if not rods:
                m.add("32073", rig.BLACK, (0, y, z), np.eye(3))
                for x in (-2.25, 2.25) if steered else (-2.25,):  # the anchor beam holds the other end
                    m.add("32123b", rig.GRAY, (x, y, z), FACING)

    m.group = "Shock towers"
    for e in (-1, 1):  # L-shaped liftarms: corner on the upper hinge line, short leg out to the shock top
        rig.add_l_shape(m, "32526", fc.DARK, (-fc.SHOCK_X - 1, -3, e * BALL_Z), (0, 1, 0), (0, 0, e), 4)

    m.group = "Differential"
    m.add("62821", rig.RED, (0, 0, 0), rig.spin(drive))
    m.add("6589", rig.TAN, (0, 0, 17 / L), rig.spin(-drive) @ np.diag([1, -1, -1]))
    m.add("6589", rig.TAN, (0, 0, -17 / L), rig.spin(drive))
    m.add("6589", rig.TAN, rig.spin(drive) @ np.array([0, -17 / L, 0]),
          rig.spin(drive) @ rig.frame((1, 0, 0), (0, 1, 0)) @ rig.spin(15))
    pinion = FACING @ rig.spin(15 + drive * 28 / 12)
    m.add("6589", rig.RED, (DRIVE_X, 0, 0), pinion)
    if pinion_shaft:
        m.add("3705", rig.BLACK, (-3.5, 0, 0), pinion @ rig.ROD)
    m.add("32123b", rig.GRAY, (-2.25, 0, 0), pinion)
    m.add("32523", fc.DARK, (-3, 0, 0), STAND_X)
    m.add("3713", rig.GRAY, (-4, 0, 0), pinion)
    for e in (-1, 1):
        m.add("4519", rig.BLACK, (0, 0, e * 1.5), rig.spin(drive * e) @ rig.ROD)
        m.add("32523", fc.DARK, (0, 0, e * 2), STAND_Z)

    if not steered:
        m.group = "Tie-rod anchors"
        for e in (-1, 1):
            m.add("32316", fc.DARK, (ANCHOR_X, 0, e * BALL_Z), STAND_X)
            m.add("6628", rig.BLACK, (ANCHOR_X, 0, e * BALL_Z), np.eye(3))  # ball 0.5L behind the hole, at the link
        return m

    m.group = "Steering slide"
    for e in (-1, 1):
        m.add("32523", fc.DARK, (fc.BALL_X + 1, ARM_Y, e * BALL_Z + r), FLAT_X)
        m.add("6628", rig.BLACK, (fc.BALL_X, ARM_Y, e * BALL_Z + r), rig.frame((0, -1, 0), (1, 0, 0)))  # ball hangs to hub height
        m.add("2780", rig.BLACK, (SLIDE_X, ARM_Y - 0.5, e * BALL_Z + r), VERTICAL)
    m.add("40490", fc.DARK, (SLIDE_X, CROSS_Y, r), FLAT_Z)
    m.add("18942", rig.GRAY, (SLIDE_X, RACK_Y, 0.5 + r), rig.frame((0, 0, 1), (0, -1, 0)))  # teeth forward
    for z in (-1, 2):
        m.add("2780", rig.BLACK, (SLIDE_X, RACK_Y + 0.5, z + r), VERTICAL)
    m.group = "Steering input"
    turn = -r * L / 15 * 180 / np.pi  # pinion angle, deg: rack travel over the pitch radius
    m.add("32270", rig.TAN, (PINION_X, RACK_Y, 0), rig.frame((1, 0, 0), (0, 1, 0)) @ rig.spin(turn))
    m.add("3705", rig.BLACK, (PINION_X, RACK_Y - 1.5, 0), VERTICAL)  # steering input, up to the motor
    m.add("32316", fc.DARK, (5, RACK_Y - 1, 0), FLAT_X)  # pinion bearing, and holds the rack down
    m.add("3713", rig.GRAY, (PINION_X, RACK_Y - 2, 0), VERTICAL)
    m.add("32316", fc.DARK, (3, CROSS_Y, 0), FLAT_Z)  # rear guide for the cross beam
    m.add("18654", fc.DARK, (3, RACK_Y, 0), FLAT_Z)  # spacer in the rack's layer
    m.add("6558", rig.BLUE, (3, RACK_Y, 0), VERTICAL)  # ties the bearing to the guide
    return m


# Contacts that are joints, fits, or sliding faces, which the box check cannot judge.
JOINTS = fc.JOINTS + [
    {"62821", "6589"}, {"6589", "3705"}, {"6589", "4519"}, {"62821", "4519"}, {"61903", "4519"},
    {"32523", "4519"}, {"32523", "3705"}, {"32523", "3713"}, {"32523", "32123b"}, {"32523", "62821"},
    {"40490", "32073"}, {"57515", "32073"}, {"32123b", "32073"}, {"40490", "32123b"},
    {"32523", "6628"}, {"32523", "2780"}, {"40490", "2780"}, {"18942", "2780"}, {"18942", "40490"},
    {"32523", "40490"}, {"40490", "32316"}, {"18942", "32316"}, {"32316", "6558"}, {"18942", "32270"},
    {"32270", "3705"}, {"32316", "3705"}, {"32316", "3713"}, {"32316", "32270"}, {"18654", "6558"}, {"18654", "32316"}, {"3713", "3705"},
    {"2739a", "6628"}, {"32123b", "3705"}, {"6589"}, {"32526", "2780"}, {"32316", "6628"},
]


def collisions(library, m):
    out = []
    for depth, i, j in rig.collisions(m, library):
        a, b = m.parts[i], m.parts[j]
        if {a[0], b[0]} not in JOINTS:
            out.append((round(depth, 1), a[0], tuple((a[3] / L).round(2)), b[0], tuple((b[3] / L).round(2))))
    return out


def rack_limit(lock):
    """Largest rack shift, in L, that turns neither wheel past the corner's lock."""
    lo, hi = 0.0, 4.0
    for _ in range(40):
        mid = (lo + hi) / 2
        ok = all(abs(steer(e * mid, side)) <= lock for e in (-1, 1) for side in (-1, 1))
        lo, hi = (mid, hi) if ok else (lo, mid)
    return lo


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from PIL import Image, ImageDraw, ImageFont

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ldraw", default="C:/Program Files/Studio 2.0/ldraw")
    parser.add_argument("--out", default="models/steering")
    parser.add_argument("--bom", default="parts/bills_of_materials/steering_front_axle.csv")
    parser.add_argument("--skip-gif", action="store_true")
    args = parser.parse_args()
    library, out = rig.Library(args.ldraw), Path(args.out)

    up, down = fc.travel()
    print("toe at rest: right {:.2f} deg, left {:.2f} deg".format(steer(0, 1), steer(0, -1)))
    lock = min(fc.lock(library, b, e, step=1) for b in (up, 0, down) for e in (-1, 1))  # over the whole travel
    r = rack_limit(lock)
    print("corner lock {} deg; rack travel +-{:.2f} L ({:.2f} pinion turns each way)".format(
        lock, r, r * L / (2 * np.pi * 15)))
    a, b = steer(r, 1), steer(r, -1)
    print("full lock: right wheel {:+.1f} deg, left wheel {:+.1f} deg".format(a, b))
    for bump in (up, down):
        print("bump steer at {:+.2f} L, rack centred: {:+.2f} deg".format(bump, steer(0, 1, bump) - steer(0, 1)))
    track = 2 * KINGPIN
    outer = (-fc.RIM + 44 / 8 / 2) + KINGPIN  # tire 18450 is 44 mm wide
    print("track {} L ({:.0f} mm) at the kingpins; overall width {:.1f} L ({:.0f} mm)".format(
        track, track * 8, 2 * outer, 2 * outer * 8))

    poses = [(0, 0, 0), (r, 0, 0), (-r, 0, 0), (0, up, down), (0, down, up), (0, up, up), (0, down, down),
             (r, up, down), (-r, down, up), (r, up, up), (-r, down, down)]
    for pose in poses:
        hits = collisions(library, build(*pose))
        if hits:
            raise SystemExit("Collision at {}: {}".format(pose, hits[:3]))
    print("no collisions in {} poses".format(len(poses)))
    m = build()
    # Expected: rim pins cross the 1L gap between hub and rim; shock-top pins sit half in the shock's eye.
    loose = [i for i, _ in rig.loose_pins(m, library) if not m.parts[i][4].endswith(("Wheel", "Shock"))]
    print("loose pins outside the corners' known cases:", [(m.parts[i][0], (m.parts[i][3] / L).round(2)) for i in loose])

    rig.write_ldraw(m, out / "front_axle.ldr", "War rig front axle", "front_axle.py")
    listed = rig.Model()
    listed.parts = [(("73129",) + p[1:]) if p[0] == "4255" else p for p in m.parts if p[0] not in ("4254", "70038")]
    rig.write_bom(listed, args.bom, "steering")
    view = fc.view_from((-0.75, 0.45, -0.5))
    plt.imsave(out / "front_axle.png", np.clip(rig.rasterize(m, library, view, 1.9, (1200, 860), (0, 0)), 0, 1))
    if args.skip_gif:
        return

    font = ImageFont.load_default(20)
    frames = []
    steps = [(x, 0, 0, "Steering") for x in np.r_[np.linspace(0, r, 4), np.linspace(r, -r, 7), np.linspace(-r, 0, 4)]]
    steps += [(0, b, down * b / up if b < 0 else up * b / down, "Articulation")  # one side up, one down
              for b in np.r_[np.linspace(0, up, 4), np.linspace(up, down, 6), np.linspace(down, 0, 3)]]
    look = fc.view_from((-1, 0.25, -0.12))
    for k, (x, br, bl, label) in enumerate(steps):
        image = rig.rasterize(build(x, br, bl, drive=12 * k), library, look, 1.22, (820, 520), (0, 0))
        frame = Image.fromarray((np.clip(image, 0, 1) * 255).astype(np.uint8))
        ImageDraw.Draw(frame).text((14, 10), label, fill=(0, 0, 0), font=font)
        frames.append(frame.quantize(64))
    frames[0].save(out / "front_axle.gif", save_all=True, append_images=frames[1:], duration=110, loop=0)


if __name__ == "__main__":
    main()
