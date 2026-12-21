"""Picture charts for identifying loose parts: differentials, treads, shock absorbers,
steering hubs, wishbones, round connectors, and curving pieces.

Every picture is drawn from the LDraw file named under it. Each row of a chart
shares one scale. Sizes are the bounding box of that geometry.

    python tools/ldraw/id_chart.py
"""
import argparse
from pathlib import Path

import numpy as np

import crab_walk_rig as rig

OUT = Path(__file__).resolve().parents[2] / "models" / "drivetrain"
EYE, TURN = np.eye(3), rig.frame((0, 0, 1), (-1, 0, 0))
DIFFERENTIALS = [  # letter, what to look for, [(file, color)]
    ("A", "Gear teeth on BOTH ends\n(16 and 24 teeth)", "6573", [("6573", 71, (0, 0, 0))]),
    ("B", "One big gear, older style\n(28 teeth)", "73071", [("4141", 71, (0, 0, 0)), ("4142", 71, (0, 0, 21.5))]),
    ("C", "One big gear, newer style\n(28 teeth), one piece", "62821", [("62821", 71, (0, 0, 0))]),
    ("D", "Two-piece shell with a\nseparate 28-tooth gear", "65414 + 65413",
     [("65414", 71, (0, 0, -20)), ("65413", 4, (0, 0, 20))]),
]
TREADS = [
    ("1", "Narrow plastic links", "3873", [("3873", 71, (0, 0, 0))]),
    ("2", "Wide plastic links", "57518", [("57518", 71, (0, 0, 0))]),
    ("3", "One-piece rubber band, 36 ridges", "53992", [("53992c01", 71, (0, 0, 0))]),
    ("4", "One-piece rubber band", "71372", [("71372c01", 71, (0, 0, 0))]),
]
SHOCKS = [
    ("S", "Short, 6.5 studs (52 mm) long", "73129", [("73129", 71, (0, 0, 0))]),
    ("M", "Medium, 9 studs (72 mm) long", "2909 + 2910", [("74741-f1", 71, (0, 0, 0))]),
    ("L", "Long, 11 studs (89 mm), setting ring", "48912", [("48912c01", 71, (0, 0, 0))]),
]

STEERING = [  # newest first
    ("A", "Hub with two ball arms (2015 on)", "11949", [("11949", 71, (0, 0, 0))]),
    ("B", "Portal hub frame + wheel hub", "92908 + 92909", [("92908", 71, (0, 0, 0)), ("92909", 0, (0, 20, 0))]),
    ("C", "Large steering arm, 2 balls", "41895", [("41895", 71, (0, 0, 0))]),
    ("D", "Steering arm, 3 ball joints", "32186", [("32186", 71, (0, 0, 0))]),
    ("E", "Steering arm with connectors (1990s)", "32069", [("32069", 71, (0, 0, 0))]),
    ("F", "Hub with brake disc", "35189", [("35189", 71, (0, 0, 0))]),
]

WISHBONES = [
    ("W1", "H-shaped arm with a ball socket", "39370", [("39370", 71, (0, 0, 0))]),
    ("W2", "Arm with a towball", "6572", [("6572", 71, (0, 0, 0))]),
    ("W3", "Straight arm, 1 x 5", "15459", [("15459", 71, (0, 0, 0))]),
    ("W4", "Bent arm, 2 x 6", "57515", [("57515", 71, (0, 0, 0))]),
]

CYLINDERS = [  # round parts that join on axles, for the skull grille
    ("A", "Ridged tube, axle hole through", "6538a", [("6538a", 71, (0, 0, 0))]),
    ("B", "Smooth tube, axle hole through", "59443", [("59443", 71, (0, 0, 0))]),
    ("C", "Ridged tube, axle hole off-centre", "6538b", [("6538b", 71, (0, 0, 0))]),
    ("D", "Round tube, pin holes", "75535", [("75535", 71, (0, 0, 0))]),
    ("E", "Round tube with a slot", "62462", [("62462", 71, (0, 0, 0))]),
    ("F", "Axle hole + bush, with a bar", "32039", [("32039", 71, (0, 0, 0))]),
    ("G", "Handle with a short axle", "6553", [("6553", 71, (0, 0, 0))]),
    ("H", "Is this the red 2L piece?", "32062", [("32062", 4, (0, 0, 0))]),
]

CURVES = [  # pieces that curve or bend, for exhaust headers
    ("A", "Ribbed hose (bends; fits on axles)", "71944", [("71944", 0, (0, 0, 0))]),
    ("B", "Flexible axle (bends)", "32199", [("32199", 0, (0, 0, 0))]),
    ("C", "Smooth flex hose (bends)", "71175", [("71175", 71, (0, 0, 0))]),
    ("D", "Exhaust pipe with pin", "40620", [("40620", 71, (0, 0, 0))]),
    ("E", "Twin-inlet exhaust pipe, 11L", "4466", [("4466", 71, (0, 0, 0))]),
    ("F", "Exhaust pipe with flat tip", "14682", [("14682", 71, (0, 0, 0))]),
    ("G", "Exhaust pipe", "71137", [("71137", 71, (0, 0, 0))]),
    ("H", "Curved round joiner with fin", "87745", [("87745", 71, (0, 0, 0))]),
]


def view(into):
    into = np.array(into, float) / np.linalg.norm(into)
    right = np.cross((0, 1, 0), into)
    right /= np.linalg.norm(right)
    return np.array([right, np.cross(into, right), into])


def draw(library, items, title, path, into, scales, matrix=EYE):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    rows = (len(items) + 1) // 2
    fig, axes = plt.subplots(rows, 2, figsize=(13, 6 * rows), dpi=100, facecolor="white")
    fig.suptitle(title, fontsize=20, fontweight="bold")
    look = view(into)
    for ax, (letter, hint, number, pieces), scale in zip(axes.flat, items, scales):
        model = rig.Model()
        corners = []
        for part, color, position in pieces:
            model.add(part, color, matrix @ np.array(position, float) / rig.L, matrix)
            corners.append(library.triangles(part + ".dat").reshape(-1, 3) + position)
        corners = np.concatenate(corners)
        size = np.ptp(corners, axis=0) * 0.4
        seen = corners @ matrix.T @ look.T
        center = (seen[:, :2].min(0) + seen[:, :2].max(0)) / 2
        ax.imshow(rig.rasterize(model, library, look, scale, (900, 640), center))
        ax.axis("off")
        ax.set_title(f"{letter}.  {hint}", fontsize=17, fontweight="bold")
        dims = " x ".join(f"{v:.0f}" for v in sorted(size, reverse=True))
        ax.text(0.5, -0.04, f"Part {number}      {dims} mm", transform=ax.transAxes,
                ha="center", fontsize=14)
        print(letter, number, dims)
    for ax in axes.flat[len(items):]:
        ax.axis("off")
    fig.tight_layout(rect=(0, 0.01, 1, 0.97), h_pad=3)
    fig.savefig(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ldraw", default="C:/Program Files/Studio 2.0/ldraw")
    library = rig.Library(parser.parse_args().ldraw)
    OUT.mkdir(parents=True, exist_ok=True)
    draw(library, DIFFERENTIALS, "Which differentials do you have?", OUT / "differentials.png",
         (0.5, 0.45, 0.74), [7] * 4, TURN)
    draw(library, TREADS, "Which treads do you have?", OUT / "treads.png",
         (0.5, 0.45, 0.74), [7, 7, 2, 2])
    draw(library, SHOCKS, "Which shock absorbers do you have?", OUT.parent / "chassis" / "shock_absorbers.png",
         (0.9, 0.2, 0.4), [2.4] * 3)
    draw(library, STEERING, "Which steering hubs do you have?", OUT.parent / "chassis" / "steering_hubs.png",
         (0.5, 0.45, 0.74), [4.5] * 6)
    draw(library, WISHBONES, "Which wishbones do you have?", OUT.parent / "chassis" / "wishbones.png",
         (0.5, 0.6, 0.6), [4.0] * 4)
    draw(library, CYLINDERS, "Which round pieces do you have?", OUT.parent / "chassis" / "round_connectors.png",
         (0.5, 0.45, 0.74), [9.0] * 8)
    draw(library, CURVES, "Which curving pieces do you have?", OUT.parent / "chassis" / "curving_pieces.png",
         (0.5, 0.45, 0.74), [3.0, 2.0, 2.0, 5.0, 2.5, 5.0, 4.0, 6.0])


if __name__ == "__main__":
    main()
