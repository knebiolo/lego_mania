"""Search for Klann legs whose pivots and links all fit the LEGO hole grid.

Usage: python tools/kinematics/klann_search.py [--samples N] [--seed N]

The crank center is the origin, x is the walking direction, y is up, and lengths
are in studs (1 L = 8 mm). Needs NumPy and Numba (both ship with Anaconda; Numba
makes checking millions of candidates practical).

Links:
  crank  O-M      rotates fully
  rod    M-C-D    bent at C; C is held by the lower rocker from fixed pivot A
  leg    D-E-F    bent at E; E is held by the upper rocker from fixed pivot B
F is the foot. Bends are limited to those of LEGO liftarms: straight, 53.13
degrees (a 3-4-5 triangle), and 90 degrees.
"""

import argparse

import numpy as np
from numba import njit, prange

BENDS = np.radians([0, 53.130102, -53.130102, 90, -90])
# ax, ay, bx, by, AC, BE, MC, CD, rod bend, DE, EF, leg bend, branch 1, branch 2
LOW = np.array([1, -5, 1, 0, 2, 2, 2, 2, 0, 2, 4, 0, 0, 0])
HIGH = np.array([9, 3, 12, 9, 6, 6, 8, 8, 4, 6, 11, 4, 1, 1])
# Weight on foot speed varying during a step: (fastest - slowest) / average. A low weight
# gives legs that slap the floor and make planted feet drag against each other.
EVENNESS = 2.0
CLEARANCE = 1.0  # L, wanted between a swinging foot and its planted partner in mid-swing
NAMES = "ax ay bx by AC BE MC CD rod_bend DE EF leg_bend branch1 branch2".split()


@njit(cache=True)
def dyad(px, py, qx, qy, p, q, side):
    """Joint at distance p from P and q from Q. The last value is the margin."""
    dx, dy = qx - px, qy - py
    d = np.sqrt(dx * dx + dy * dy)
    if d < 1e-6:
        return 0.0, 0.0, -1.0
    margin = min(p + q - d, d - abs(p - q))
    if margin <= 0:
        return 0.0, 0.0, margin
    a = (p * p - q * q + d * d) / (2 * d)
    h = np.sqrt(max(p * p - a * a, 0.0)) * side
    return px + (a * dx - h * dy) / d, py + (a * dy + h * dx) / d, margin


@njit(cache=True)
def extend(px, py, qx, qy, length, bend):
    """Continue from P through Q for a length, after turning by bend."""
    dx, dy = qx - px, qy - py
    d = np.sqrt(dx * dx + dy * dy)
    c, s = np.cos(bend), np.sin(bend)
    return qx + length * (dx * c - dy * s) / d, qy + length * (dx * s + dy * c) / d


@njit(cache=True)
def pose(g, angle, crank, bends):
    """Joint positions M, C, D, E, F and the smallest linkage margin."""
    mx, my = crank * np.cos(angle), crank * np.sin(angle)
    cx, cy, m1 = dyad(mx, my, g[0], g[1], g[6], g[4], 2 * g[12] - 1)
    out = np.zeros(11)
    out[10] = m1
    if m1 <= 0:
        return out
    dx, dy = extend(mx, my, cx, cy, g[7], bends[g[8]])
    ex, ey, m2 = dyad(dx, dy, g[2], g[3], g[9], g[5], 2 * g[13] - 1)
    out[10] = min(m1, m2)
    if m2 <= 0:
        return out
    fx, fy = extend(dx, dy, ex, ey, g[10], bends[g[11]])
    out[:10] = np.array([mx, my, cx, cy, dx, dy, ex, ey, fx, fy])
    return out


@njit(cache=True)
def apart(ax, ay, bx, by, cx, cy, dx, dy):
    """Distance between segments AB and CD; 0 if they cross."""
    def side(px, py, qx, qy, rx, ry):
        return (qx - px) * (ry - py) - (qy - py) * (rx - px)

    def reach(px, py, qx, qy, rx, ry):
        ux, uy = qx - px, qy - py
        t = min(max(((rx - px) * ux + (ry - py) * uy) / max(ux * ux + uy * uy, 1e-9), 0.0), 1.0)
        return np.sqrt((px + t * ux - rx) ** 2 + (py + t * uy - ry) ** 2)

    if (side(ax, ay, bx, by, cx, cy) * side(ax, ay, bx, by, dx, dy) < 0
            and side(cx, cy, dx, dy, ax, ay) * side(cx, cy, dx, dy, bx, by) < 0):
        return 0.0
    return min(reach(ax, ay, bx, by, cx, cy), reach(ax, ay, bx, by, dx, dy),
               reach(cx, cy, dx, dy, ax, ay), reach(cx, cy, dx, dy, bx, by))


@njit(cache=True)
def links_pass(g, p):
    """Smallest gap between the centerlines of links that share a layer; 1 L just touches.

    Layers outward from the frame: crank and both rockers; rod and the corner piece of the
    leg, which reaches 2 L toward D and 4 L toward F; then the leg itself.
    """
    mx, my, cx, cy, dx, dy, ex, ey, fx, fy = p[:10]
    gap = apart(0.0, 0.0, mx, my, g[0], g[1], cx, cy)
    gap = min(gap, apart(0.0, 0.0, mx, my, g[2], g[3], ex, ey))
    gap = min(gap, apart(g[0], g[1], cx, cy, g[2], g[3], ex, ey))
    ux, uy = ex + (dx - ex) * 2 / g[9], ey + (dy - ey) * 2 / g[9]
    vx, vy = ex + (fx - ex) * 4 / g[10], ey + (fy - ey) * 4 / g[10]
    for x1, y1, x2, y2 in ((mx, my, cx, cy), (cx, cy, dx, dy)):
        gap = min(gap, apart(x1, y1, x2, y2, ex, ey, ux, uy))
        gap = min(gap, apart(x1, y1, x2, y2, ex, ey, vx, vy))
    return gap


@njit(cache=True)
def score(g, crank, bends, steps):
    """Return score, stance fraction, stride, lift, bounce, unevenness, and swing clearance."""
    bad = np.array([-1e9, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    if (g[0] - g[2]) ** 2 + (g[1] - g[3]) ** 2 < 1 or g[0] ** 2 + g[1] ** 2 < 4:
        return bad
    if g[2] ** 2 + g[3] ** 2 < 4:
        return bad
    x, y, low = np.zeros(steps), np.zeros(steps), 1e9
    for k in range(steps):
        p = pose(g, 2 * np.pi * k / steps, crank, bends)
        if p[10] < 0.15 or g[9] < 3 or g[10] < 5 or links_pass(g, p) < 0.999:
            return bad
        x[k], y[k] = p[8], p[9]
        low = min(low, p[1], p[3], p[5], p[7])
    floor = y.min()
    if min(low, g[1], g[3], -crank) - floor < 1.2:  # other joints stay off the floor
        return bad
    # Two legs half a turn apart support the body, so stance is the half turn in
    # which this foot is lower than its partner.
    half = steps // 2
    support_low, support_high, travel, back, count = 1e9, -1e9, 0.0, 0.0, 0
    speed_low, speed_high = 1e9, -1e9
    lift = y.max() - floor
    for k in range(steps):
        other = y[(k + half) % steps]
        h = min(y[k], other)
        support_low, support_high = min(support_low, h), max(support_high, h)
        if y[k] <= other:
            v = x[(k + 1) % steps] - x[k - 1]
            speed_low, speed_high = min(speed_low, v), max(speed_high, v)
            if v > 0:
                travel += v / 2
            else:
                back -= v / 2
            count += 1
    stride = abs(travel - back)
    slip = min(travel, back)
    bounce = support_high - support_low
    # Clearance over the middle 60 percent of the swing. Stance must be one unbroken half turn.
    start, changes = 0, 0
    for k in range(steps):
        if y[k] > y[(k + half) % steps] and y[k - 1] <= y[(k - 1 + half) % steps]:
            start, changes = k, changes + 1
    if changes != 1:
        return bad
    clear = 1e9
    for n in range(steps // 10, half - steps // 10 + 1):
        k = (start + n) % steps
        clear = min(clear, y[k] - y[(k + half) % steps])
    mean = stride / max(count, 1) * 2
    uneven = (speed_high - speed_low) / max(mean, 1e-6)
    if stride < 3 or lift < 2:
        return bad
    flat = 0
    for k in range(steps):
        flat += y[k] - floor < 0.25
    value = min(stride, 9) + 0.5 * min(lift, 4) - 5 * bounce - 3 * slip - EVENNESS * uneven
    value -= 8 * max(CLEARANCE - clear, 0) + max(lift - 6, 0)
    value -= 0.04 * (g[4:8].sum() + g[9] + g[10]) + 0.05 * (abs(g[2]) + abs(g[3]))
    return np.array([value, flat / steps, stride, lift, bounce, uneven, clear])


@njit(parallel=True, cache=True)
def evaluate(designs, crank, bends, steps):
    out = np.zeros((len(designs), 7))
    for i in prange(len(designs)):
        out[i] = score(designs[i], crank, bends, steps)
    return out


def search(samples, seed, crank, keep=400):
    rng = np.random.default_rng(seed)
    best = np.zeros((0, 14), int)
    for _ in range(max(1, samples // 2_000_000)):
        g = rng.integers(LOW, HIGH + 1, size=(2_000_000, 14))
        s = evaluate(g, crank, BENDS, 24)[:, 0]
        order = np.argsort(-s)[:keep]
        best = np.vstack([best, g[order][s[order] > -1e8]])
    # Improve each survivor by small changes to one or two values at a time.
    for _ in range(40):
        trial = np.repeat(best, 300, axis=0)
        for _ in range(3):
            column = rng.integers(0, 14, len(trial))
            row = np.arange(len(trial))
            trial[row, column] += rng.integers(-1, 2, len(trial))
        trial = np.unique(np.vstack([best, np.clip(trial, LOW, HIGH)]), axis=0)
        s = evaluate(trial, crank, BENDS, 48)[:, 0]
        best = trial[np.argsort(-s)[:keep]]
    s = evaluate(best, crank, BENDS, 360)
    order = np.argsort(-s[:, 0])
    return best[order], s[order]


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--samples", type=int, default=40_000_000)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--crank", type=float, default=2.0)
    parser.add_argument("--straight-rod", action="store_true", help="only try straight rods")
    args = parser.parse_args()
    if args.straight_rod:
        HIGH[8] = 0
    designs, scores = search(args.samples, args.seed, args.crank)
    print("score  flat%  stride  lift  bounce  uneven  clear  design")
    for g, s in zip(designs[:15], scores[:15]):
        if s[0] > -1e8:
            print("{:5.2f}  {:4.0f}%  {:5.2f}  {:4.2f}  {:5.2f}  {:5.2f}  {:5.2f}   {}".format(
                s[0], 100 * s[1], s[2], s[3], s[4], s[5], s[6],
                " ".join("{}={}".format(n, v) for n, v in zip(NAMES, g))))


if __name__ == "__main__":
    main()
