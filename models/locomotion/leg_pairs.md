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

## Large Jansen leg

The small Jansen leg was judged too fragile and not menacing enough, so it is replaced by a larger one with a 3L crank. It is modelled as a [load-test rig](jansen/heavy_leg.ldr) with one leg ([parts list](../../parts/bills_of_materials/locomotion_jansen_heavy.csv), 87 parts).

![Large Jansen leg](jansen/heavy_leg.png)

![Large Jansen leg turning](jansen/heavy_leg.gif)

| Calculated | Small | Large |
| --- | --- | --- |
| Stride, legs in halves of a turn | 76 mm | 126 mm |
| Least foot clearance in mid-swing, halves | 3.1 mm | 9.1 mm |
| Body rise and fall, legs in thirds of a turn | 1.0 mm | 1.5 mm |
| Greatest link force, times the load on the foot | 2.1 | 1.0 |
| Crankpin force, times the load on the foot | 1.4 | 0.8 |
| Crank torque, times the load on the foot | 0.23L | 0.60L |
| Crank and fixed pivot held at | One end | Both ends |

Forces assume legs in thirds of a turn, rigid links, no friction, and no sideways load.

Example: 0.75 kg on a foot needs 0.75 kg x 9.81 x 0.60 x 0.8 cm = 3.5 N·cm at the crank for that leg, before friction.

**Dimensions:** fixed pivot at (7, -2). Links b 7, c 10, d 8, e 11, f 9, g 8, h 14, i 11, j 9, k 14. `tools/kinematics/jansen_strength.py` reports and searches for these legs; `tools/ldraw/heavy_leg.py` generates the rig and checks it every 3 degrees.

**Load test:** clamp the frame, stand the foot on a kitchen scale, and press down in steps of 250 g. At each step, turn the crank through the planted part of the stride. Record the load at which a joint opens, a beam twists, or the foot moves sideways. Use that result to choose the number of legs.

UNVERIFIED: the load the leg can carry. The calculation gives the forces, not the strength of LEGO parts.

## Folding pair and vehicle layout

Two large legs, half a turn apart, on one frame ([model](jansen/folding_pair.ldr), [parts list](../../parts/bills_of_materials/locomotion_jansen_folding_pair.csv), 135 parts). Each pair has its own motor. One foot of a pair is always down, so the four pairs do not need to stay in step with each other.

![Folding pair](jansen/folding_pair.png)

The drive shaft is also the hinge, so folding does not disconnect the drive. It turns each crank through an 8-tooth gear, a 24-tooth idler, and a 40-tooth gear, for a 5:1 reduction.

![Walking, then folding](jansen/folding_layout.gif)

![Walking and driving layouts](jansen/folding_layout.png)

The layout is a space study with four pairs, the three-speed gearbox, and fixed wheels under the hinges. The chassis, motors, steering, suspension, and locks are not modelled.

| Calculated | Value |
| --- | --- |
| Hinge spacing | 26L (208 mm) |
| Fold angle, with the first crank stopped at 54 degrees | 125 degrees |
| Width over tires | 28L (224 mm) |
| Width over folded legs | 51.7L (414 mm) |
| Width walking, at most | 82.8L (662 mm) |
| Height when driving | 44.9L (359 mm) |
| Hinge height when driving | 18.7L (150 mm) |
| Least gap between legs and tire | 0.48L (3.8 mm) |
| Tire clearance when walking, at least | 10 mm |
| Body rise and fall, for a pair | 0.66L (5.3 mm) |
| Greatest link force, times the load on the foot | 1.36 |
| Crank torque, times the load on the foot | 1.35L |
| Planted foot, outboard of the hinge | 3.3L to 18.9L |

Example: at 3 kg, with the weight shared by four feet, each foot carries 0.75 kg. One pair then needs 0.75 x 9.81 x 1.35 x 0.8 = 7.9 N·cm at the crank, or 1.6 N·cm at the drive shaft before friction. The weight pushes the legs toward folding with up to 0.75 x 9.81 x 18.9 x 0.8 = 111 N·cm, so walking needs a positive lock and not only a stop.

**Interface to the vehicle:** the 8L axles of the drive shaft extend 2.5L past the frame at one end and 3.5L at the other, for a hinge bracket and the motor.

| Assumption | How it will be verified |
| --- | --- |
| UNVERIFIED: 94.8 mm x 44 mm tire, a stand-in because no tire is chosen | Measure the chosen tire, then rerun the script |
| UNVERIFIED: 3 kg vehicle | Weigh it |
| UNVERIFIED: the hinge shaft and its brackets can carry the pair | Load test |
| UNVERIFIED: the medium and small motors can drive a loaded pair | Drive one pair under load |

`python tools/ldraw/folding_pair.py` regenerates this section. It checks the pair every 3 degrees, and the layout for collisions while walking, folding, and folded.

## Scout: eight legs (2026-12-20)

The small Jansen leg, eight times, as the mother ship's scout ([model](jansen/scout.ldr), [parts list](../../parts/bills_of_materials/locomotion_jansen_scout.csv), 230 parts). `python tools/ldraw/scout.py` regenerates it in about ten minutes.

![Scout](jansen/scout.png)

![Scout walking and turning](jansen/scout.gif)

- **Corners:** each side has a front crank with two forward-facing legs and a rear crank with two rear-facing legs. The two legs on a crank are on opposite faces of a double frame plate, half a turn apart, so every corner always has a foot down. Kevin chose this over four legs because it stands without tipping.
- **Drive:** between the two plate layers, a 40-tooth gear on each crank and a 40-tooth idler above them, 5L from both (a 3-4-5 triangle), turn both cranks the same way at the same speed.
- **Steering:** the sides have separate inputs. Run them opposite ways to turn on the spot.
- **Rear crank phase:** 18 degrees (two gear teeth), chosen so the front and rear feet stay level within 0.06L (0.5 mm).

| Calculated | Value |
| --- | --- |
| Size, long x wide x tall | 261 x 232 x 151 mm |
| Frame above the ground | About 10L (80 mm) |
| Body rise and fall | About 0.2L (1.5 mm) |
| Turns of the input per step cycle | 1 |

**Interface:** each side's input is the 9L axle of its idler, at x = 0, 4L above the cranks. It ends 0.5L from the centerline in a 3L-wide slot between the inner legs, which runs the full length and height of the scout. Above the frames, 6L over the cranks, nothing moves; that is the deck for the motors and battery. The two sides are joined only by two 16L axles at the top.

Load, assuming 0.6 kg with motors and battery and a quarter of it on one foot: 0.15 x 9.81 x 0.23 x 0.8 = 0.28 N·cm at the crank for that leg, about 0.6 N·cm per side. Friction in the 80 or so leg joints will probably need more than that.

The digital check found no collisions in 180 poses: a full turn every 6 degrees with the sides in step, a quarter turn apart, and half a turn apart.

| Assumption | How it will be verified |
| --- | --- |
| UNVERIFIED: two 16L axles hold the sides square | Twist by hand; add a deck |
| UNVERIFIED: the 0.6 kg weight and that the crane can lift it | Weigh it |
| UNVERIFIED: the feet grip enough to turn on the spot | Test on carpet and a hard floor |
| UNVERIFIED: the motors and battery box, not chosen | Kevin identifies the motors and battery box |

## Dimensions of the small legs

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
