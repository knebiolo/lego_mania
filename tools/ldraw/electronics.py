"""Block out the war rig tractor's electronics on the tractor with the W16, and check where they fit.

Usage: python tools/ldraw/electronics.py [--ldraw PATH] [--out models/electronics]

Kevin's choices (2026-12-20): EV3 brick, buried, with an EV3 Medium Motor and a touch sensor for
shifting; Power Functions on the remote for the rest, on one IR receiver and a battery box: it
drives (an XL clone, on/off) and steers (an M motor geared down by a worm, as on a car Kevin built).
The W16 is not powered (2026-12-21: Kevin can live without it; steering is the must-have); its
chain sprocket stays, for a motor later. The parts are Studio's models of the genuine LEGO parts:
Kevin's XL clone may differ.

This is a layout study, not a design: the parts are placed where they fit, with the gears that join
the motors to what they turn. Mounts and the shift motor are not modelled yet.

Cables are not modelled as parts (a real cable sags and bends where it is pushed). Each one's length is
estimated along a path of waypoints and checked against the leads and extension wires:
Power Functions extension wires are 20 cm (8886) and 50 cm (8871); a motor's own lead is taken as
about 20 cm (UNVERIFIED: an M motor with its cable is listed as about 26 cm long; Kevin's XL clone's
lead is unknown).

Coordinates are the tractor's: x forward, y down, z to the left, in studs.
"""

import argparse
from pathlib import Path

import numpy as np

import crab_walk_rig as rig
import front_corner as fc
import gearboxes as gb
import w16

L = rig.L
rig.PARTS.update({
    "95646c01": ("Electric Mindstorms EV3 with Rechargeable Battery", ""),
    "95658": ("Electric Mindstorms EV3 Large Motor", ""),
    "99455": ("Electric Mindstorms EV3 Medium Motor", ""),
    "95648": ("Electric Mindstorms EV3 Touch Sensor", ""),
    "58121": ("Electric Power Functions XL Motor (Kevin's is a clone)", ""),
    "58120": ("Electric Power Functions Medium Motor", ""),
    "58123": ("Electric Power Functions IR Receiver", ""),
    "84599": ("Electric Power Functions Rechargeable Battery Box", ""),
    "76019": ("Technic Gear 24 Tooth Clutch", ""),
    "4716": ("Technic Worm Gear", "4716"),
    "58119": ("Electric Power Functions 9V Battery Box (AA)", ""),
})
# Studio has no collision shape for the EV3 brick: use its bounding box (LDU, centre and half size).
rig.BOXES["95646c01"] = [((0, 44.5, 0), (90, 63.5, 139))]

I = np.eye(3)
BACK = np.column_stack([(0, 0, 1.0), (0, 1.0, 0), (-1.0, 0, 0)])  # local z (motor axis, body) toward -x
VERTICAL = w16.tr.VERTICAL  # an axle along y
UPRIGHT_CONNECTOR = rig.frame((1, 0, 0), (0, 1, 0))  # an axle connector along y
ACROSS = np.column_stack([(1.0, 0, 0), (0, 1.0, 0), (0, 0, 1.0)])  # local z (motor axis, body) toward +z
AXLE_Z = np.column_stack([(0, 0, 1.0), (1.0, 0, 0), (0, 1.0, 0)])  # an axle (local x) along z
GEAR_UP = np.column_stack([(1.0, 0, 0), (0, 0, -1.0), (0, 1.0, 0)])  # a gear on an axle along y

# name: (part, colour, position in studs, rotation)
LAYOUT = {
    "EV3 brick": ("95646c01", rig.WHITE, (-19.5, -12.9, 0), I),  # across the cab, screen up under a
    # lift-off roof (Kevin); its port ends face the side windows
    "IR receiver": ("58123", rig.GRAY, (-30.5, -16.7, 0), I),  # on the battery box: drive and steering
    "Drive motor": ("58121", rig.GRAY, (-27.5, -8, 0), BACK),  # behind the cab, above the bypass gears
    "Battery box": ("84599", rig.GRAY, (-30.5, -15.3, 0), BACK),  # on the drive motor; the receiver on it
    "Steering motor": ("58120", rig.GRAY, (4, -10, 1.5), ACROSS),  # ahead of the engine, across
}


def drives(m):
    """The gears and axles that join the motors to what they turn (no mounts yet)."""
    m.group = "Electronics drive gears"
    m.add("3704", rig.BLACK, (-27, -8, 0), I)  # drive motor hub to the 40T
    m.add("3649", rig.GRAY, (-26.5, -8, 0), w16.BUSH)  # 40T, down onto the gearbox input
    m.add("3648b", rig.GRAY, (-26.5, -4, 0), w16.BUSH)  # 24T on the input's rear end: 1.67 times faster
    m.group = "Electronics steering"
    m.add("59443", rig.GRAY, (6, -6, 0), UPRIGHT_CONNECTOR)  # onto the steering input's top end
    m.add("32073", rig.BLACK, (6, -8.5, 0), VERTICAL)  # y -6 to -11
    m.add("76019", rig.WHITE, (6, -10, 0), GEAR_UP)  # 24T clutch gear: slips at full lock
    m.add("3705", rig.BLACK, (4, -10, 0.5), AXLE_Z)  # z -1.5 to 2.5, into the M motor
    m.add("4716", rig.GRAY, (4, -10, 0), ACROSS)  # worm, 2L from the clutch gear: 24 to 1


def build(layout=LAYOUT, theta=0.0, steer=0.0, bumps=((0, 0), (0, 0), (0, 0))):
    m = w16.tr.build(steer, bumps)
    m.parts += w16.build(theta).parts
    for name, (part, colour, pos, mat) in layout.items():
        m.group = "Electronics " + name
        m.add(part, colour, np.array(pos, float), mat)
    drives(m)
    return m


# Axles in motor outputs and gears, a connector on an axle: fits, not clashes.
JOINTS = [{a, b} for a in ("3704", "32073", "4519", "3705") for b in ("58121", "58120", "59443", "3649", "3648b", "4019", "76019", "4716")]
JOINTS += [{"4716", "76019"}]  # worm in mesh


def clashes(library, m):
    """Collisions that involve an electronics part."""
    joints = w16.tr.JOINTS + w16.JOINTS + JOINTS + [{"32014", "6536"}]
    return [h for h in w16.collisions(library, m, joints) if "Electronics" in h[2] + h[5]]


CM = 0.8  # cm per stud
LEAD, EXTENSIONS = 20, (20, 50)  # cm: a motor's own lead (UNVERIFIED), the extension wires
# Each cable: from the motor's cable exit to its receiver's output, by waypoints (studs).
CABLES = {
    "Drive motor to the receiver": [(-32.9, -10.1, 0), (-33.2, -10.1, 0), (-33.2, -21, 0), (-30.5, -21, -0.5), (-30.5, -20.4, -0.5)],
    "Steering motor to the receiver": [(4, -11.15, 7.4), (4, -12.5, 8.5), (-14, -12.5, 8.5), (-29, -12.5, 8.5),
                                       (-29, -21, 8.5), (-30.5, -21, 0.5), (-30.5, -20.4, 0.5)],
}


def cable_length(points):
    return float(np.sum(np.linalg.norm(np.diff(np.array(points, float), axis=0), axis=1))) * CM


def wiring(length):
    """The shortest way to cover a length in cm: the motor's lead, plus extension wires."""
    for extra in ((), (20,), (50,), (20, 50), (50, 50)):
        if LEAD + sum(extra) >= length:
            return extra
    return None


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ldraw", default="C:/Program Files/Studio 2.0/ldraw")
    parser.add_argument("--out", default="models/electronics")
    args = parser.parse_args()
    library, out = gb.Library(args.ldraw), Path(args.out)
    m = build()
    hits = clashes(library, m)
    for h in hits:
        print(h)
    print("electronics clashes:", len(hits))
    for name, pts in CABLES.items():
        length = cable_length(pts)
        extra = wiring(length)
        print("{}: {:.0f} cm; {}".format(name, length, "the lead alone" if extra == () else
                                          "the lead and {} cm extension(s)".format(" + ".join(map(str, extra))) if extra else "too long"))
    out.mkdir(parents=True, exist_ok=True)
    rig.write_ldraw(m, out / "tractor_electronics.ldr", "War rig tractor: electronics layout study", "electronics.py")
    for name, eye in (("tractor_electronics.png", (-0.55, 0.4, -0.75)), ("tractor_electronics_side.png", (0, 0, -1.0)),
                      ("tractor_electronics_top.png", (0, 1.0, 0.001))):
        view = fc.view_from(eye)
        plt.imsave(out / name, np.clip(rig.rasterize(m, library, view, 0.95, (1500, 950),
                                                     (view @ (np.array((-18, -6, 0.0)) * L))[:2]), 0, 1))


if __name__ == "__main__":
    main()
