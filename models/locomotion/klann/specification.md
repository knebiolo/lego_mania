# War walker specification

| | |
| --- | --- |
| Revision | r01 (draft) |
| Validation level | CONCEPT |
| Studio model | None yet; open the LDraw model in Studio and save it as `war_walker.io` |
| LDraw model | [war_walker.ldr](war_walker.ldr) |
| Bill of materials | [locomotion_klann.csv](../../../parts/bills_of_materials/locomotion_klann.csv) |
| Assembly instructions | None yet |
| Test records | None yet |

![War walker](war_walker.png)

[Walking animation](war_walker.gif)

> **On hold: the legs need replacing.** Each foot lands about 30 times faster than it moves later in the same step, so feet on the ground together would drag against each other. The [leg pair rigs](../leg_pairs.md) come first; the walker will be rebuilt around the leg that works.

## Purpose and scope

A post-apocalyptic machine that walks sideways on eight Klann legs. Looks come first, but it must walk. The scorpion tail takes the place of a crane and is decorative: it lifts nothing, and the walker does not stabilize a working crane. It stands alone, with no connection to the vehicle chassis yet.

## Walking mechanism

There are two identical drive modules, front and rear. Each has two crankshafts and four legs.

- **Leg:** found with an early version of `tools/kinematics/klann_search.py`, which only tries links and pivots that fit the LEGO hole grid. Dimensions are the constants at the top of `tools/ldraw/war_walker.py`.
- **Timing:** the front and rear legs of each module are half a turn apart. The left crankshaft is offset by 351 degrees, a whole number of gear teeth, so that the feet do not bunch under the body.
- **Gearing:** an 8-tooth gear drives a 40-tooth gear on each crankshaft, 5:1. One axle along the center joins both modules and keeps all eight legs in step. Reversing it reverses the walk.

| Calculated result | Value |
| --- | --- |
| Travel per crank turn | 18.7L, measured at the lowest foot; not reliable, because the feet drag |
| Feet on the ground | At least 4 of 8 |
| Smallest distance from balance point to the edge of the support area | 2.6L |
| Body rise and fall | 0.17L |

Inputs: a flat floor, rigid parts, no foot slip, and feet counted as down within 0.3L of the lowest. The balance point is estimated by using each part's surface area in place of its mass, without a motor or battery.

## Motor

**No motor is modelled.** The center axle ends at the rear of the walker, where a motor or hand crank would attach. Its end stands only 0.5L clear of the last leg, so it needs an axle connector or a longer axle.

## Digital checks

Parts were checked for collisions every 3 degrees through a full crank turn, and friction pins were checked for support along their length. The check uses Studio's collision boxes, plus simple shapes for gears, bushes, pins, and cross blocks. It does not test strength, friction, gear tooth contact, or assembly order. The model has not been checked in Studio, so the level stays `CONCEPT`.

To regenerate everything, run `python tools/ldraw/war_walker.py` from the repository root. It takes about twenty minutes.

## Unverified assumptions

| Assumption | How it will be verified |
| --- | --- |
| UNVERIFIED: the legs carry the weight of the body without twisting | Build one module, then load it |
| UNVERIFIED: one EV3 Large Motor can drive all eight legs | Measure stall torque on one module |
| UNVERIFIED: feet grip well enough not to slip; bare liftarm ends are smooth | Walk it on the intended floor |
| UNVERIFIED: the balance point stays within the support area with a motor and battery added | Weigh and balance the finished model |
| UNVERIFIED: every part is available, and in the colors shown | Check the parts list before ordering |
| UNVERIFIED: the model can be assembled in practice | Build it |

## Revision history

| Revision | Date | Change | Validation level |
| --- | --- | --- | --- |
| r01 | 2026-12-19 | First walking design and bodywork | CONCEPT |
