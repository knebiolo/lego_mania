"""Generate, check, and animate one front corner of the war rig's tractor.

Usage: python tools/ldraw/front_corner.py [--ldraw PATH] [--out models/steering]

Double wishbones from suspension arms 57515 on towball pins 6628 (Kevin's parts), steering hub 11949 with the brake-disc hub 35189, a CV-driven wheel
(rim 56908, tire 18450), a 6.5L shock absorber, and a 6L steering link.

Coordinates are in studs on LDraw axes: x forward, y down, z inboard. The origin is the
kingpin axis at hub height with the suspension at rest.

Geometry inferred from the LDraw parts, not from a LEGO assembly:
- 11949 has pin holes at y = +-1.5L and tie-rod balls at x = +-2L. A towball pin 6628 in each
  pin hole puts its ball center 0.5L beyond the hole, at y = +-2L. The socket at the end of 57515 is
  5L from its hinge hole and 3 LDU off its center plane, toward the arm's local -y. With the
  hinges on the stud grid at y = +-2L, each arm is tilted 1.7 degrees so its socket meets its ball:
  the lines from hinge to socket stay parallel, so the linkage is still a parallelogram.
- 35189 sits in 11949 with its CV ball on the kingpin axis, so its origin is 31 LDU outboard.
- The disc of 35189 (r 53 LDU) is wider than the inside of rim 56908 (r 46.9 LDU), so the rim
  stands 1L off the hub on 3L pins.
"""

import argparse
from pathlib import Path

import numpy as np

import crab_walk_rig as rig

L = rig.L
ARM = 5  # L, hinge hole to ball socket of suspension arm 57515
LINK = 5  # L, ball spacing of the 6L steering link
PIVOT_Y = 2  # L, wishbone height above and below the hub center
HINGE_Z = ARM  # L, inboard hinges of the wishbones, at y = +-PIVOT_Y; the balls are on the kingpin axis
SOCKET_Y = 3 / L  # L, the socket's offset from the arm's center plane
TILT = np.degrees(np.arctan2(SOCKET_Y, ARM))  # deg, arm body tilt that puts the socket level with the hinge
SHOCK_Z = 3  # L, shock's lower eye: the axle holes in the fork of 57515, 2L from the hinge
SHOCK_X = 2  # L, the shock rides outside the fork on a 4L axle, at x = -SHOCK_X * side
SHOCK = 5.5  # L, eye to eye of the 6.5L shock absorber, extended
STROKE = 1.0  # L. UNVERIFIED: the shock's travel; the LDraw part has one length only
REST = SHOCK - STROKE / 2  # shock length with the wishbones level
HUB_F = -31 / L  # L, origin of 35189 from the kingpin axis
RIM = HUB_F - 2.5  # L, rim center: 3L pins, 1L in the hub, a 1L gap, 1L in the rim
TIRE_R = 104.3 / L  # L, measured from 18450
BALL_X = 2  # L, tie-rod ball on 11949: x = BALL_X * side, ahead of the axle for side 1

rig.PARTS.update({
    "11949": ("Technic Steering Hub with 2 Ball Joint Arms", "11949"),
    "35189": ("Technic Steering Hub with Brake Disc and 3 Pin Holes", "35189"),
    "92906": ("Technic CV Joint Cup", "92906"),
    "56908": ("Wheel 43.2 x 26 Technic with 6 Pin Holes", "56908"),
    "18450": ("Tire 81.6 x 44 R", "18450"),
    "6536": ("Technic Cross Block 1 x 2 (Axle/Pin)", "6536"),
    "3749": ("Technic Axle Pin without Friction", ""),
    "2739a": ("Technic Steering Link 6L", ""),
    "61903": ("Technic Universal Joint 3L", ""),
    "73129": ("Technic Shock Absorber 6.5L", ""),
    "43857": ("Technic Liftarm Thick 1 x 2", ""),
    "2736": ("Technic Axle Towball", ""),
    "3705": ("Technic Axle 4L", ""),
    "57515": ("Technic Suspension Arm 2 x 6", "57515"),
    "6628": ("Technic Pin Towball with Friction", "6628"),
    "32062": ("Technic Axle 2L Notched", ""),
})
rig.CYLINDERS["61903"] = (2, 10, 30)
rig.CYLINDERS["70038"] = (2, 2, 2)  # spring: no Studio collision boxes; it only touches its own shock
rig.HOLDERS += ("43857", "6536", "73129", "35189", "56908")
UP = rig.frame((0, 0, 1), (0, 1, 0))  # liftarm standing up, holes along x
ARM_BEAM = rig.frame((0, 1, 0), (0, 0, 1))  # liftarm along z, holes along x
ALONG_X = np.eye(3)  # pin along x (a pin's length is its local x)
TIRE, DARK = 256, 72
rig.RGB[DARK] = (99, 95, 98)
rig.RGB[TIRE] = (40, 41, 44)


def about_x(deg):
    a = np.radians(deg)
    return np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])


def about_y(deg):
    a = np.radians(deg)
    return np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])


def along(direction, roll=0):
    """Rotation taking local z to direction."""
    d = np.array(direction, float) / np.linalg.norm(direction)
    helper = np.array([1.0, 0, 0]) if abs(d[0]) < 0.9 else np.array([0, 1.0, 0])
    x = np.cross(helper, d)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(d, x), d]) @ rig.spin(roll)


def upright(bump):
    """Translation of the hub carrier and the wishbone angle, for bump in L (+ is down)."""
    phi = np.degrees(np.arcsin(bump / ARM))
    return np.array([0, bump, ARM * (1 - np.cos(np.radians(phi)))]), phi


def ball(bump, steer, side=1):
    shift, _ = upright(bump)
    return shift + about_y(steer) @ np.array([BALL_X * side, 0, 0])


def rack_z(steer):
    """Inboard position of the rack's ball for a steering angle, at rest."""
    b = ball(0, steer)
    return b[2] + np.sqrt(LINK ** 2 - (b[0] - BALL_X) ** 2 - b[1] ** 2)


def bump_steer(bump, rack):
    """Steering angle the link forces at a bump, with the rack held."""
    lo, hi = -40.0, 40.0
    target = np.array([BALL_X, 0, rack])
    f = lambda s: np.linalg.norm(ball(bump, s) - target) - LINK  # noqa: E731
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if np.sign(f(mid)) == np.sign(f(lo)) else (lo, mid)
    return (lo + hi) / 2


def build(bump=0, steer=0, spin=0, rack=None, side=1, rack_ball=None, chassis=True):
    """One corner. side -1 swaps front and rear, for the corner that is then turned to the right.

    chassis=False leaves out the hinge pins, the blocks, and the rack's ball, for the axle model."""
    m = rig.Model()
    shift, phi = upright(bump)
    turn = about_y(steer)
    wheel = turn @ rig.spin(spin)

    m.group = "Wishbones"
    swing = about_x(phi)
    for y in (-PIVOT_Y, PIVOT_Y):
        e = np.sign(y)  # the lower arm is turned over, so its socket opens upward
        flip = np.eye(3) if e < 0 else np.diag([-1.0, -1, 1])
        hinge = np.array([0, y, HINGE_Z])
        m.add("57515", rig.BLACK, hinge, swing @ about_x(-e * TILT) @ flip)  # origin at the fork's hinge hole, the arm along -z
        if chassis:
            m.add("2780", rig.BLACK, hinge, ALONG_X)
            m.add("43857", DARK, hinge + (0, -0.5, 0), UP)  # chassis block between the prongs
    m.group = "Hub"
    m.add("11949", DARK, shift, turn)
    for e in (-1, 1):  # towball pins: the pin in the hub, the ball in the arm's socket
        m.add("6628", rig.BLACK, shift + turn @ (0, e * (PIVOT_Y - 0.5), 0), turn @ rig.frame((0, -e, 0), (1, 0, 0)))
    m.add("35189", rig.GRAY, shift + turn @ (0, 0, HUB_F), wheel)
    m.group = "Wheel"
    for k in range(3):
        a = np.radians(90 + 120 * k)
        p = np.array([np.cos(a), -np.sin(a), HUB_F - 1.5])
        m.add("6558", rig.BLUE, shift + turn @ rig.spin(spin) @ p, wheel @ rig.ROD)
    m.add("56908", rig.YELLOW, shift + turn @ (0, 0, RIM), wheel)
    m.add("18450", TIRE, shift + turn @ (0, 0, RIM), wheel)
    m.group = "Drive"
    u = np.array([0, 0, float(ARM)])
    line = u - shift
    m.add("92906", rig.GRAY, shift, along(-line, spin))
    m.add("3705", rig.BLACK, shift + line / np.linalg.norm(line) * 3, along(line, spin) @ rig.ROD)
    m.add("61903", rig.GRAY, u, along(line, spin))  # drawn straight along the shaft; it bends at its centre
    m.group = "Steering"
    b = ball(bump, steer, side)
    if rack_ball is None:
        r = np.array([BALL_X * side, 0, rack if rack is not None else rack_z(steer)])
    else:
        r = np.array(rack_ball, float)
    m.add("2739a", rig.GRAY, b, along(r - b))
    if chassis:
        m.add("2736", rig.BLACK, r, rig.ROD)
    m.group = "Shock"
    sx = -SHOCK_X * side
    low = np.array([sx, PIVOT_Y, HINGE_Z]) + swing @ about_x(-TILT) @ (0, 0, SHOCK_Z - HINGE_Z)
    top = np.array([sx, PIVOT_Y - REST, SHOCK_Z])
    d = (top - low) / np.linalg.norm(top - low)
    shock = np.column_stack([np.cross(d, (1, 0, 0)), d, (1, 0, 0)])
    m.add("4255", rig.YELLOW, low, shock)
    m.add("4254", rig.YELLOW, top, shock)
    m.add("70038", rig.YELLOW, low + d * 56 / L, shock)
    out = np.sign(sx)
    m.add("3705", rig.BLACK, low + (out - sx, 0, 0), ALONG_X)  # 4L axle through both prongs and the shock eye
    m.add("2780", rig.BLACK, top + (out * 0.5, 0, 0), ALONG_X)
    if chassis:
        m.add("43857", DARK, top + (out, -0.5, 0), UP)
    return m


# Contacts that are joints or fits, which the box check cannot judge.
JOINTS = [{"11949", "35189"}, {"35189", "92906"}, {"92906", "3705"}, {"3705", "61903"}, {"56908", "18450"},
          {"35189", "6558"}, {"56908", "6558"}, {"11949", "3749"}, {"6536", "3749"}, {"2739a", "11949"},
          {"2739a", "2736"}, {"4254", "4255"}, {"4254", "70038"}, {"4255", "70038"}, {"6536", "6558"},
          {"32524", "6558"}, {"43857", "6558"}, {"4255", "2780"}, {"4254", "2780"}, {"32524", "2780"},
          {"43857", "2780"}, {"57515", "2780"}, {"57515", "32062"}, {"4255", "32062"}, {"57515", "43857"},
          {"6628", "11949"}, {"6628", "57515"}, {"57515", "3705"}, {"4255", "3705"}]


def collisions(library, m):
    out = []
    for depth, i, j in rig.collisions(m, library):
        a, b = m.parts[i], m.parts[j]
        if {a[0], b[0]} not in JOINTS:
            out.append((round(depth, 1), a[0], tuple((a[3] / L).round(2)), b[0], tuple((b[3] / L).round(2))))
    return out


def shock_length(bump):
    _, phi = upright(bump)
    low = np.array([0, PIVOT_Y, HINGE_Z]) + about_x(phi) @ about_x(-TILT) @ (0, 0, SHOCK_Z - HINGE_Z)
    return np.linalg.norm(np.array([0, PIVOT_Y - REST, SHOCK_Z]) - low)


def travel():
    """Wheel movement, in L, between the shock topping out (+, down) and bottoming (-, up)."""
    def solve(target):
        lo, hi = -4.0, 4.0
        for _ in range(60):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if shock_length(mid) < target else (lo, mid)
        return (lo + hi) / 2
    return solve(REST - STROKE / 2), solve(REST + STROKE / 2)


def lock(library, bump, sign, step=2):
    """Largest steering angle, in steps, that collides with nothing."""
    best = 0
    for a in range(step, 60, step):
        if collisions(library, build(bump, sign * a)):
            break
        best = a
    return best


def clearance(library, bump):
    """Gap from the ground to the lowest part that is not the tire, in L."""
    m = build(bump)
    ground = TIRE_R + bump  # the body stays put; the wheel moves by bump
    low = max((library.triangles(p + ".dat") @ r.T + c)[:, :, 1].max() / L
              for p, _, r, c, _ in m.parts if p not in ("18450", "56908"))
    return ground - low


def view_from(into):
    into = np.array(into, float) / np.linalg.norm(into)
    right = np.cross((0, 1, 0), into)
    right /= np.linalg.norm(right)
    return np.array([right, np.cross(into, right), into])


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from PIL import Image, ImageDraw, ImageFont

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ldraw", default="C:/Program Files/Studio 2.0/ldraw")
    parser.add_argument("--out", default="models/steering")
    parser.add_argument("--bom", default="parts/bills_of_materials/steering_front_corner.csv")
    args = parser.parse_args()
    library, out = rig.Library(args.ldraw), Path(args.out)

    up, down = travel()
    print("wheel travel {:.2f} L up, {:.2f} L down (stroke {} L assumed)".format(-up, down, STROKE))
    for bump in (up, 0, down):
        hits = collisions(library, build(bump))
        if hits:
            raise SystemExit("Collision at bump {:.2f}: {}".format(bump, hits[0]))
    locks = {}
    for bump in (up, 0, down):
        locks[round(bump, 2)] = (lock(library, bump, 1), lock(library, bump, -1))
    print("steering lock (outward, inward turn) by bump:", locks)
    rack = rack_z(0)
    print("bump steer, rack held: {:.1f} deg at full bump, {:.1f} deg at full droop".format(
        bump_steer(up, rack), bump_steer(down, rack)))
    print("rack travel for 30 deg: {:.2f} L".format(rack_z(30) - rack))
    print("ground clearance under the arms: {:.2f} L at rest, {:.2f} L at full bump".format(
        clearance(library, 0), clearance(library, up)))

    m = build()
    rig.write_ldraw(m, out / "front_corner.ldr", "War rig front corner", "front_corner.py")
    # The shock is drawn as its three parts; the parts list counts it once, as 73129.
    listed = rig.Model()
    listed.parts = [(("73129",) + p[1:]) if p[0] == "4255" else p for p in m.parts if p[0] not in ("4254", "70038")]
    rig.write_bom(listed, args.bom, "steering")
    view = view_from((-0.6, 0.35, -0.7))
    middle = (view @ np.array([0, 0, 40.0]))[:2]
    plt.imsave(out / "front_corner.png", np.clip(rig.rasterize(m, library, view, 3.6, (1100, 900), middle), 0, 1))

    font = ImageFont.load_default(20)
    frames = []
    lim = min(min(v) for v in locks.values())
    poses = [(0, a, "Steering") for a in list(range(0, lim + 1, 3)) + list(range(lim, -lim - 1, -3)) + list(range(-lim, 1, 3))]
    poses += [(b, 0, "Suspension") for b in np.r_[np.linspace(0, up, 6), np.linspace(up, down, 10), np.linspace(down, 0, 5)]]
    look = view_from((0.15, 0.25, -1))
    centre = (look @ np.array([0, 0, 30.0]))[:2]
    for k, (bump, steer, label) in enumerate(poses):
        image = rig.rasterize(build(bump, steer, spin=8 * k), library, look, 2.6, (700, 560), centre)
        frame = Image.fromarray((np.clip(image, 0, 1) * 255).astype(np.uint8))
        ImageDraw.Draw(frame).text((14, 10), label, fill=(0, 0, 0), font=font)
        frames.append(frame.quantize(64))
    frames[0].save(out / "front_corner.gif", save_all=True, append_images=frames[1:], duration=90, loop=0)


if __name__ == "__main__":
    main()
