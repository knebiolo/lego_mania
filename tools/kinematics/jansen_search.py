"""Search for a Jansen leg whose links and pivots all fit the LEGO hole grid.

Usage: python tools/kinematics/jansen_search.py [--samples N] [--seed N]

Starts from Theo Jansen's published proportions, scaled to a 2L crank, and tries whole
numbers of studs close to them. The crank center O is the origin, y is up, 1 L = 8 mm.
Needs NumPy.

Links: j M-P, k M-Q (from crankpin M); b A-P, d A-R, e P-R (upper triangle);
c A-Q; f R-S; g Q-S, h S-F, i Q-F (lower triangle). A is the fixed pivot, F the foot.
"""

import argparse

import numpy as np

CRANK = 2
NAMES = "a l b c d e f g h i j k".split()
JANSEN = np.array([38, 7.8, 41.5, 39.3, 40.1, 55.8, 39.4, 36.7, 65.7, 49, 50, 61.9]) * CRANK / 15


def meet(p, q, rp, rq):
    """Point at rp from p and rq from q, to the left of the direction from p to q."""
    v = q - p
    d = np.linalg.norm(v, axis=-1)
    a = (rp ** 2 - rq ** 2 + d ** 2) / (2 * d)
    h2 = rp ** 2 - a ** 2
    h = np.sqrt(np.where(h2 > 0, h2, np.nan))
    u = v / d[..., None]
    return p + a[..., None] * u + h[..., None] * np.stack([-u[..., 1], u[..., 0]], -1)


def pose(size, angle):
    """Joints M, P, Q, R, S, F for link sizes (..., 12) and crank angles in radians."""
    a, l, b, c, d, e, f, g, h, i, j, k = np.moveaxis(np.asarray(size, float), -1, 0)
    m = np.stack(np.broadcast_arrays(CRANK * np.cos(angle), CRANK * np.sin(angle)), -1)
    pivot = np.stack([-a, -l], -1)
    pivot = np.broadcast_to(pivot, np.broadcast_shapes(pivot.shape, m.shape))
    p = meet(pivot, m, b, j)
    q = meet(m, pivot, k, c)
    r = meet(pivot, p, d, e)
    s = meet(q, r, g, f)
    foot = meet(q, s, i, h)
    return m, p, q, r, s, foot


def score(size, steps=72):
    """Validity, stride, lift, bounce, mid-swing clearance, and foot speed unevenness.

    Judged for two legs half a turn apart: a foot is planted while it is the lower one.
    """
    angle = np.linspace(0, 2 * np.pi, steps, endpoint=False)
    joints = pose(size[:, None, :], angle)
    good = np.all([np.isfinite(p).all((1, 2)) for p in joints[1:]], 0)
    x, y = np.nan_to_num(np.moveaxis(joints[-1], -1, 0))
    half = steps // 2
    gap = np.roll(y, half, 1) - y
    planted = gap >= 0
    begin = planted & ~np.roll(planted, 1, 1)
    good &= begin.sum(1) == 1
    speed = (np.roll(x, -1, 1) - np.roll(x, 1, 1)) / 2
    count = np.maximum(planted.sum(1), 1)
    stride = np.abs((speed * planted).sum(1))
    spread = np.where(planted, speed, -np.inf).max(1) - np.where(planted, speed, np.inf).min(1)
    bounce = np.where(planted, y, -np.inf).max(1) - y.min(1)
    swing = begin.argmax(1)[:, None] + half + np.arange(steps // 10, half - steps // 10 + 1)
    clear = -np.take_along_axis(gap, swing % steps, 1).max(1)
    return good, stride, np.ptp(y, 1), bounce, clear, spread / np.maximum(stride / count, 1e-6)


def search(samples, seed):
    rng = np.random.default_rng(seed)
    size = np.unique(np.rint(JANSEN + rng.uniform(-1.5, 1.5, (samples, 12))), axis=0)
    size[:, 1] = np.clip(size[:, 1], 0, 2)
    size = np.unique(size, axis=0)
    results = [score(s) for s in np.array_split(size, max(1, len(size) // 20000))]
    good, stride, lift, bounce, clear, uneven = (np.concatenate(v) for v in zip(*results))
    value = np.minimum(stride, 10) - 5 * bounce - 2 * uneven - 8 * np.maximum(1 - clear, 0)
    value = np.where(good & (stride > 5), value, -np.inf)
    odd = (size[:, 2:] % 2).sum(1)
    return [(size[n].astype(int), odd[n], value[n], stride[n], lift[n], bounce[n], clear[n], uneven[n])
            for n in np.argsort(-value)[:20] if np.isfinite(value[n])]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--samples", type=int, default=1500000)
    parser.add_argument("--seed", type=int, default=1)
    args = parser.parse_args()
    print("Jansen's own proportions:", " ".join("{:.2f}".format(float(v[0])) for v in score(JANSEN[None])[1:]))
    print(" ".join("{:>2}".format(n) for n in NAMES), " odd  score  stride  lift  bounce  clear  uneven")
    for size, odd, *values in search(args.samples, args.seed):
        print(" ".join("{:>2}".format(v) for v in size), "{:4d}".format(int(odd)),
              " ".join("{:6.2f}".format(v) for v in values))
