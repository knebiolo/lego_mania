"""Find large Jansen legs that can be held at both ends, and solve the force in every link.

Usage: python tools/kinematics/jansen_strength.py [--crank N] [--samples N] [--seed N] [--search]

Without --search it reports the selected leg, SELECTED. Lengths are in studs. Forces are per
unit of load on the foot, for rigid weightless links and frictionless joints. Needs NumPy.
"""

import argparse
import itertools

import numpy as np

import jansen_search as jansen

SELECTED = (7, 2, 7, 10, 8, 11, 9, 8, 14, 11, 9, 14)  # for a 3L crank, in the order of NAMES
ENDS = dict(j="PM", k="QM", b="PA", c="AQ", d="AR", e="PR", f="RS", g="QS", h="SF", i="FQ")
# Layer of each link, counted outward from the frame plate.
LAYER = dict(crank=1, i=1, b=1, c=2, e=2, h=2, j=3, g=3, d=3, k=4, f=4)


def joints(size, angles):
    m, p, q, r, s, f = jansen.pose(np.repeat(np.array(size, float)[None], len(angles), 0), angles)
    a = np.broadcast_to([-size[0], -size[1]], m.shape).astype(float)
    return dict(M=m, P=p, Q=q, R=r, S=s, F=f, A=a, O=np.zeros_like(m))


def forces(size, phases, steps=360):
    """Largest link, crankpin, and torque loads while planted, and bounce, for legs spread over a turn."""
    angles = np.linspace(0, 2 * np.pi, steps, endpoint=False)
    at, free = joints(size, angles), "PQRSF"
    matrix, unit = np.zeros((steps, 10, 10)), {}
    for n, (link, (u, v)) in enumerate(ENDS.items()):
        w = at[v] - at[u]
        unit[link] = w / np.linalg.norm(w, axis=1)[:, None]
        for joint, sign in ((u, 1), (v, -1)):
            if joint in free:
                k = 2 * free.index(joint)
                matrix[:, k:k + 2, n] += sign * unit[link]
    ground = np.zeros((steps, 10, 1))
    ground[:, 9] = -1  # balances one unit of upward force on the foot
    tension = np.linalg.solve(matrix, ground)[:, :, 0]
    pin = sum(tension[:, list(ENDS).index(n), None] * -unit[n] for n in "jk")  # on the crankpin
    torque = at["M"][:, 0] * pin[:, 1] - at["M"][:, 1] * pin[:, 0]
    heights = np.array([np.roll(at["F"][:, 1], steps * k // phases) for k in range(phases)])
    lowest = heights.min(0)
    planted = heights[0] <= lowest
    return {"links": {n: float(np.abs(tension[planted, k]).max()) for k, n in enumerate(ENDS)},
            "crankpin": float(np.linalg.norm(pin[planted], axis=1).max()),
            "torque": float(np.abs(torque[planted]).max()), "bounce": float(np.ptp(lowest))}


def to_point(p, a, b):
    w = b - a
    t = np.clip(((p - a) * w).sum(-1) / (w * w).sum(-1), 0, 1)
    return np.linalg.norm(p - a - t[:, None] * w, axis=-1)


def apart(a, b, c, d):
    """Smallest distance between segments AB and CD over the turn; 0 if they cross."""
    def cross(u, v):
        return u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0]

    gap = np.minimum.reduce([to_point(a, c, d), to_point(b, c, d), to_point(c, a, b), to_point(d, a, b)])
    over = (cross(b - a, c - a) * cross(b - a, d - a) < 0) & (cross(d - c, a - c) * cross(d - c, b - c) < 0)
    return np.where(over, 0, gap).min()


def fits(size):
    """Which odd links carry their spare hole at the first joint, or None if the links collide."""
    at = joints(size, np.linspace(0, 2 * np.pi, 72, endpoint=False))
    length = dict(zip(jansen.NAMES, size))
    ends = dict(ENDS, crank="OM")

    def segment(link, at_start):
        a, b = at[ends[link][0]], at[ends[link][1]]
        if link != "crank" and length[link] % 2:
            spare = (b - a) / length[link]
            return (a - spare, b) if at_start else (a, b + spare)
        return a, b

    choices = {}
    for link, layer in LAYER.items():
        choices[link] = []
        for at_start in (0, 1) if link != "crank" and length[link] % 2 else (0,):
            clear = True
            for joint in "MPQRSFA":
                used = [LAYER[n] for n in ENDS if joint in ENDS[n]]
                low, high = min(used) - 0.6, max(used) + 0.6
                if joint == "A":
                    low, high = 0, 6  # this axle runs through to the outer plate
                elif joint == "M":
                    low = 1  # spans from the crank
                if joint not in ends[link] and low < layer < high:
                    clear = clear and to_point(at[joint], *segment(link, at_start)).min() > 0.98
            if clear:
                choices[link].append(at_start)
    same = [(x, y) for x, y in itertools.combinations(LAYER, 2) if LAYER[x] == LAYER[y]]
    for pick in itertools.product(*choices.values()):
        chosen = dict(zip(LAYER, pick))
        if all(apart(*segment(x, chosen[x]), *segment(y, chosen[y])) > 1 for x, y in same):
            return "".join(n for n in chosen if chosen[n])
    return None


def search(crank, samples, seed, keep=12):
    rng = np.random.default_rng(seed)
    size = np.rint(jansen.JANSEN / 2 * crank + rng.uniform(-2, 2, (samples, 12)))
    size[:, 1] = np.clip(size[:, 1], 0, 3)
    size = np.unique(size[(size[:, 2:] <= 14).all(1)], axis=0)  # 15L is the longest beam
    parts = [jansen.score(s, 48) for s in np.array_split(size, max(1, len(size) // 20000))]
    good, stride, lift, bounce, clear, uneven = (np.concatenate(v) for v in zip(*parts))
    value = np.minimum(stride, 15) - 4 * bounce - 3 * uneven - 8 * np.maximum(1.4 - clear, 0)
    value -= 2 * np.maximum(lift - 6.5, 0)
    value = np.where(good & (clear > 0.9) & (lift > 3), value, -np.inf)
    found = []
    for n in np.argsort(-value)[:60000]:
        if np.isfinite(value[n]) and fits(size[n].astype(int)) is not None:
            found.append(tuple(int(v) for v in size[n]))
            if len(found) == 40:
                break
    rated = [(forces(s, 3), s) for s in found]
    rated.sort(key=lambda r: max(r[0]["links"].values()) + r[0]["torque"] + r[0]["bounce"])
    return [s for _, s in rated[:keep]]


def report(size):
    angles = [float(v[0]) for v in jansen.score(np.array([size], float), 360)[1:]]
    load = forces(size, 3)
    print(size, "spare hole at first joint:", fits(size) or "none")
    print("  two legs: stride {:.1f}, lift {:.1f}, bounce {:.2f}, clearance {:.2f}, unevenness {:.2f}".format(*angles))
    print("  thirds: bounce {:.2f}, torque {:.2f} L, crankpin {:.2f}, links {}".format(
        load["bounce"], load["torque"], load["crankpin"], {k: round(v, 2) for k, v in load["links"].items()}))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--crank", type=int, default=3)
    parser.add_argument("--samples", type=int, default=3000000)
    parser.add_argument("--seed", type=int, default=5)
    parser.add_argument("--search", action="store_true")
    args = parser.parse_args()
    jansen.CRANK = args.crank
    for design in search(args.crank, args.samples, args.seed) if args.search else [SELECTED]:
        report(design)
