# Outrigger and crab-walk specification

| | |
| --- | --- |
| Revision | r02 (draft) |
| Validation level | CONCEPT |
| Studio model | None yet; open the LDraw model in Studio and save it as `crab_walk_rig.io` |
| LDraw model | [crab_walk_rig.ldr](crab_walk_rig.ldr), test rig only |
| Bill of materials | [outriggers.csv](../../parts/bills_of_materials/outriggers.csv), test rig only |
| Assembly instructions | None yet |
| Test records | None yet |

## Purpose and scope

Moves the vehicle sideways by lifting it off its wheels and stepping, and supports it on wide feet while the crane works. Excludes the crane and the leg linkages under `models/locomotion/`.

## Requirements

| ID | Requirement | Target | Verified by |
| --- | --- | --- | --- |
| R1 | Crab walking | Moves left and right on a flat floor, with all wheels clear during the step | Physical test |
| R2 | Stabilizing | Holds the vehicle off its wheels without motor power | Physical test |
| R3 | Stability | The centre of mass stays between the feet throughout the step | Calculation, then physical test |
| R4 | Driving clearance | Feet stay clear of the ground while driving | Studio model, then physical test |
| R5 | Mass and actuators | As low as practical; one motor preferred | Weighing |

## Candidate concepts

| | A. Walking beams on cranks | B. Lift and slide | C. Walking legs |
| --- | --- | --- | --- |
| Principle | Cranks carry two transverse beams in a circle | Jacks lift the vehicle, then it slides along a beam | Klann or Jansen legs facing sideways |
| Motors | 1 | 2 | 1 or more |
| Step length | Set by the crank | Long and adjustable | Set by the linkage |
| Works as a stabilizer | Yes, stopped at the bottom | Yes | Poorly |
| Main weakness | Fixed step and stance; lifts the full weight every step | More parts, mass, and sequencing | Many moving parts |

**Leading candidate: A.** It needs one motor, reverses by reversing that motor, and uses the same feet for walking and stabilizing.

## Candidate A design

- Two shafts run along the vehicle, one on each side, geared to turn in the same direction at the same speed.
- Each shaft has a crank at the front and one at the rear, all of equal radius and in phase.
- One beam crosses the vehicle at the front and one at the rear. Each is carried by a left and a right crank, which forms a parallelogram and keeps the beam level.
- The beams extend past the wheels, with a foot at each end: four feet in total.

Both shafts must be driven. With only one driven, the parallelogram can flip when the cranks line up with the beam.

One turn of the cranks:

1. **Top:** the feet are raised and the vehicle stands on its wheels. This is the driving position.
2. **Down:** the feet reach the floor on one side of centre.
3. **Through the bottom:** the vehicle lifts and moves sideways over the feet.
4. **Up:** the wheels return to the floor and the feet lift off.

Stopping at the bottom gives the stabilizing position.

### Calculations

Inputs: crank radius `r`, and `h`, the height of the feet above the wheels' ground plane when the cranks are horizontal. Assumes a flat floor, rigid parts, and feet that do not slip.

```text
step length       = 2 * sqrt(r^2 - h^2)
maximum lift      = r - h
driving clearance = r + h
peak crank torque = m * g * sqrt(r^2 - h^2)    total for both shafts, no friction
```

| r | h | Step | Lift | Driving clearance | Peak torque per kg of vehicle |
| --- | --- | --- | --- | --- | --- |
| 2L | 0.5L | 3.87L (31.0 mm) | 1.5L | 2.5L | 15.2 N·cm |
| **2L** | **1L** | **3.46L (27.7 mm)** | **1L** | **3L** | **13.6 N·cm** |
| 2L | 1.5L | 2.65L (21.2 mm) | 0.5L | 3.5L | 10.4 N·cm |

Starting point for the test rig: `r = 2L`, `h = 1L`. This is not a fixed vehicle dimension.

Example: a 2 kg vehicle needs 27.2 N·cm at the cranks. A 5:1 reduction (8-tooth driving 40-tooth) needs 5.4 N·cm at the motor before friction.

### Stability

The vehicle moves half a step either side of the centre of its feet. Sideways, it stays upright only if:

```text
half the foot spacing > step / 2 + sideways offset of the centre of mass + margin
```

For the starting point, `step / 2` is 1.73L. The crane adds an overturning moment, so its payload and reach will set the final foot spacing.

### Drive

The test rig is independent of the transmission. It is turned by hand first, then by one EV3 Large Motor. In the vehicle, all four EV3 motor ports are already assigned, so the choices are:

- the transmission's power take-off, with a clutch so that the beams do not move while driving; or
- a dedicated motor on a second controller.

R2 needs a drive that does not turn backward under load, such as a worm gear, or a lock. At exact bottom centre the load produces no crank torque, but that position is unstable and is not sufficient alone.

## Interfaces

None are registered yet. Expected: structural mounting to the chassis, rotary power from the power take-off, and an envelope shared with the wheels and steering. Their dimensions wait for the transmission and chassis.

## Safety limits

- Walk only with the drive motor stopped and the transmission in neutral.
- Drive only with the feet at the top position, confirmed by a sensor.
- Operate the crane only with the beams locked at the bottom.

## Unverified assumptions

| Assumption | How it will be verified |
| --- | --- |
| UNVERIFIED: two stacked thin 1 x 3 liftarms per crank are strong enough. Their axle holes give the 2L radius | Load test |
| UNVERIFIED: the rig can be assembled in practice and turns freely | Build it |
| UNVERIFIED: 1.6 mm between the hand knob and the top of the walking beam is enough | Build it |
| UNVERIFIED: beams pass under the chassis without hitting the wheels, steering, or driveline | Studio model |
| UNVERIFIED: feet grip well enough not to slip | Test rig |
| UNVERIFIED: beams and cranks stay level enough to lift all wheels clear | Test rig under load |
| UNVERIFIED: vehicle mass; 2 kg is an example only | Weighing |

## First test rig

![Test rig and walking cycle](crab_walk_rig.png)

The rig has a frame, four cranks, and two walking beams. Fixed legs take the place of wheels. It is turned by hand at first, so that the mechanism can be proved before a motor is mounted.

- **Gearing:** the knob turns a 24-tooth gear driving a 40-tooth gear, then an 8-tooth gear drives a 40-tooth gear on each crankshaft. The overall reduction is (40/24) x (40/8) = 8.33:1. The shared 8-tooth gear keeps both crankshafts in step.
- **Torque:** for the 2 kg example, the knob needs 27.2 / 8.33 = 3.3 N·cm before friction.
- **Motor:** not modelled. It would replace the knob.
- **Holding:** the rig has no worm gear or lock, so it does not meet R2 yet.

**Digital checks:** parts were checked for collisions every 3 degrees through a full crank turn, and every pin was checked for support along its length. The check uses Studio's collision boxes, plus simple cylinders for gears, bushes, and pins. It ignores gear tooth contact and overlaps under about 1 LDU (0.4 mm), and does not test strength, friction, or assembly order. The model has not been checked in Studio, so the level stays `CONCEPT`.

**To regenerate** the model, parts list, and image, run `python tools/ldraw/crab_walk_rig.py` from the repository root.

**To test,** add weight in steps and record step length, lift, foot slip, stalling, and whether it holds position when released.

## Revision history

| Revision | Date | Change | Validation level |
| --- | --- | --- | --- |
| r01 | 2026-12-19 | Requirements, candidate concepts, and crank calculations | CONCEPT |
| r02 | 2026-12-19 | Added the hand-cranked test rig model, parts list, and collision checks | CONCEPT |
