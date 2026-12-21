# Tools and environment

Windows 11, with Git Bash and PowerShell.

- **Python:** `~/anaconda3/python.exe` (3.13; NumPy, SciPy, Matplotlib, Numba, Pillow). It is not on PATH, so `python` fails. Use `-B` to avoid `__pycache__`.
- **LDraw library:** `C:/Program Files/Studio 2.0/ldraw`. Some parts are only under `UnOfficial/`. Collision boxes are in `collider/<part>.col`.
- **GitHub CLI:** `gh` is not installed. Plain `git` works.
- **EV3:** MicroPython v2.0 from a microSD card, run through the VS Code extension. Open the program's own folder, not the repository. Plug motors in before turning the brick on, or ports may miss them.

## Scripts

Run from the repository root.

| Script | Makes | Time |
| --- | --- | --- |
| `tools/ldraw/bench_legs.py` | Both leg pairs | About 3 min |
| `tools/ldraw/heavy_leg.py` | Large Jansen load-test leg | About 5 min |
| `tools/ldraw/folding_pair.py` | Folding pair and vehicle layout | Over 10 min; run in the background |
| `tools/kinematics/jansen_strength.py` | Link forces; large legs held at both ends (`--search`) | Seconds; minutes with `--search` |
| `tools/ldraw/shredder_slim.py`, `shredder.py` | Shredder ground drones | Under 2 min |
| `tools/ldraw/launch_rack.py` | Shredder launch rack | About 3 min |
| `tools/ldraw/gearboxes.py` | Both gearboxes; solves ratios from the placed gears | Under 2 min |
| `tools/ldraw/crab_walk_rig.py` | Outrigger rig. **Also the shared library** for placing, checking, and drawing parts | A few min |
| `tools/ldraw/war_walker.py` | War walker | About 20 min |
| `tools/kinematics/klann_search.py` | Klann legs that fit the LEGO grid (`--straight-rod` gives simpler ones) | 1 to 5 min |
| `tools/kinematics/jansen_search.py` | Jansen legs that fit the LEGO grid | About 1 min |

- Run anything over 10 minutes in the background. A foreground run of the walker was cut off partway.
- After changing `crab_walk_rig.py`, rerun the outrigger rig and compare its output. The other scripts depend on it.
- `war_walker.py` supplies beam-placing helpers to `bench_legs.py`.
