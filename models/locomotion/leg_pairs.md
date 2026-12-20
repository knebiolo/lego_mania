# Klann and Jansen leg pairs

| | |
| --- | --- |
| Revision | r01 (draft) |
| Validation level | CONCEPT |
| LDraw models | [klann_pair.ldr](klann/klann_pair.ldr), [jansen_pair.ldr](jansen/jansen_pair.ldr) |
| Bills of materials | [Klann](../../parts/bills_of_materials/locomotion_klann_pair.csv), [Jansen](../../parts/bills_of_materials/locomotion_jansen_pair.csv) |
| Test records | None yet |

![Both leg pairs turning](leg_pairs.gif)

Two bare bench rigs for proving a leg before building a walker. Each has one crankshaft with a leg at each end, half a turn apart. The red 24-tooth gear is a hand knob; it turns the crankshaft through an 8:40 gear pair, so five knob turns make one full step cycle. The red line is the path of the foot.

| Calculated, for one pair | Klann | Jansen |
| --- | --- | --- |
| Moving links per leg | 4 | 10 |
| Stride | 8.8L (70 mm) | 9.5L (76 mm) |
| Body rise and fall | 0.70L (5.6 mm) | 0.20L (1.6 mm) |
| Least foot clearance in mid-swing | 1.35L (10.8 mm) | 0.39L (3.1 mm) |
| Foot speed variation while planted | 71% | 55% |
| Parts in the rig | 92 | 91 |

Speed variation is (fastest - slowest) / average. The table assumes a flat floor, rigid parts, and that a foot is planted while it is lower than its partner.

**Which to use:** the Klann is simpler and steps over more, which suits rough ground. The Jansen walks more smoothly but has many more joints to loosen and could catch on small bumps.

## Dimensions

In studs. The crank radius is 2 and the crankshaft is at (0, 0); y is up.

- **Klann:** fixed pivots at (3, -1) and (5, 8). Lower rocker 3, upper rocker 6. Straight rod, 3 + 2. Leg 4 + 11, bent 90 degrees.
- **Jansen:** fixed pivot at (4, -1). In Jansen's letters: b 5, c 6, d 7, e 8, f 6, g 6, h 8, i 5, j 6, k 8. These are whole-number approximations of his proportions.

## Digital checks

`python tools/ldraw/bench_legs.py` regenerates everything. It checks for collisions every 3 degrees through a full turn and checks that friction pins are supported. The models have not been opened in Studio or built. Strength, joint friction, and play are not checked.

## Bench test

1. Turn the knob slowly both ways. It should not bind at any angle.
2. Compare the foot path with the red line, for example by holding a pencil at the foot.
3. Press up on a foot at mid-step and look for twisting in the crank and rod.
4. Record the result in `tests/mechanical/`, then choose a leg for the walker.

The rigs do not stand or walk by themselves: one pair has only two feet, in line. Hold the frame or clamp it to a table edge.

| Assumption | How it will be verified |
| --- | --- |
| UNVERIFIED: cranks made of two thin 1 x 3 liftarms are stiff enough | Bench test step 3 |
| UNVERIFIED: axles used as pivots in the Jansen leg stay in place | Run it for several minutes |
| UNVERIFIED: play in ten Jansen links leaves its 3 mm foot clearance usable | Bench test step 2 |
