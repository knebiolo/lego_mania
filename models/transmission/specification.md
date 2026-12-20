# Transmission specification

| | |
| --- | --- |
| Revision | r03 (draft) |
| Validation level | CONCEPT |
| Studio model | None yet |
| LDraw export | None yet |
| Bill of materials | None yet; ordered parts are in [procurement.csv](../../parts/procurement.csv) |
| Assembly instructions | None yet |
| Test records | None yet |

## Purpose and scope

Provides remotely selected forward speeds, neutral, and reverse between the drive motor and the drivetrain. Excludes the drive motor, transfer case, differentials, and final drive.

## Requirements

| ID | Requirement | Target | Verified by |
| --- | --- | --- | --- |
| R1 | Forward speeds | 4 preferred, 3 minimum | State table, then physical test |
| R2 | Reverse | Mechanical preferred; motor reversal acceptable | Physical test |
| R3 | Mass | As low as practical, so the vehicle can crab walk; no numeric limit yet | Weighing |
| R4 | Top gear | Vehicle moves under its own power in top gear; stretch goal, no speed target | Physical test |
| R5 | Parts | Genuine LEGO preferred; metal axles allowed where a plastic axle is inadequate | BOM review |
| R6 | Selection | No reachable state engages two ratios at once | State table, then physical test |
| R7 | Shifting | Sequential, motorized, and remotely commanded, with selector position feedback | Physical test |
| R8 | Shift under load | Not required; the controller reduces drive power during a shift | Physical test |
| R9 | Remote operation | Drive, gear selection, and reverse all work remotely, and the drive stops on loss of signal | Physical test |
| R10 | Gear type | Constant mesh | Model review |
| R11 | Envelope | Target 9L wide × 15L long × 7L high; not yet a fixed interface | Studio model |
| R12 | Modularity | Removable as a unit, with provision for a later transfer case, power take-off, and crab-walking system | Interface review |

Cost is not a constraint.

## Selector parts

| BrickLink ID | Part | Use |
| --- | --- | --- |
| 18947 | Driving ring, 3L | Slides to lock a clutch gear to the shaft |
| 18948 | Axle joiner, 3L, with ridges | Carries the driving ring on the shaft |
| 18946 | 16-tooth gear, clutch on both sides | Spins freely until engaged |
| 35185 | 20-tooth double bevel gear, clutch on both sides | Spins freely until engaged |
| 35188 | Changeover rotary catch | Moves a driving ring as it rotates |
| 35186 | Driving ring extension, 8 teeth | Optional; not used in the current layout |

The order has no separate shift fork. The rotary catch is expected to move the ring directly.

## Candidate layouts

At 2L shaft spacing, meshing gears must total 32 teeth. The clutch gears have 16 or 20 teeth, so the available pairs are 16:16 and 12:20, with the 20-tooth gear as the clutch gear.

| | A. Three-speed, single stage | B. Four-speed, two stages |
| --- | --- | --- |
| Ratios | 1.667, 1.000, 0.600 | 2.778, 1.667, 1.000, 0.600 |
| Driving rings | 2 | 3 |
| Loaded meshes in each gear | 1 | 2 |
| Shift motors | 1 expected | 2 expected |
| Interlock needed | Between the two rings | Between the two stage 2 rings |
| Main weakness | Misses the four-speed preference | Larger and heavier, with more friction |

Sliding-gear layouts are excluded by R10.

**Leading candidate: B**, because it meets the four-speed preference. Candidate A is the fallback if B exceeds the envelope, mass, or friction that the vehicle can accept.

### Candidate B ratios

Ratio is input speed divided by output speed, or driven teeth divided by driver teeth.

| Stage | Position | Driver | Driven | Ratio | Clutch gear |
| --- | --- | --- | --- | --- | --- |
| 1 | Low | 12 | 20 | 1.667 | Driven, 35185 |
| 1 | High | 16 | 16 | 1.000 | Driven, 18946 |
| 2 | Low | 12 | 20 | 1.667 | Driven, 35185 |
| 2 | High | 20 | 12 | 0.600 | Driver, 35185 |

Both stage 1 clutch gears are on the same shaft, so one ring between them serves both. The stage 2 clutch gears are on different shafts, so each needs its own ring.

| Gear | Stage 1 | Stage 2 | Overall ratio | Output speed relative to 1st |
| --- | --- | --- | --- | --- |
| 1st | Low | Low | 2.778 | 1.00 |
| 2nd | High | Low | 1.667 | 1.67 |
| 3rd | Low | High | 1.000 | 2.78 |
| 4th | High | High | 0.600 | 4.63 |
| Neutral | Either stage disengaged | | None | 0 |

Every step is a factor of 1.667. Fourth has 4.63 times less ideal output torque than first, so reaching it under power (R4) depends on low friction and the final drive ratio. With two external meshes, the output turns in the same direction as the input in every gear.

**Invalid state:** engaging both stage 2 rings locks the gearbox. Their selectors must be mechanically linked so that engaging one withdraws the other; software alone is not sufficient for R6.

### Selector part count for candidate B

| BrickLink ID | Needed | Ordered |
| --- | --- | --- |
| 18947 | 3 | 8 |
| 18948 | 3 | 8 |
| 35188 | 3 | 8 |
| 18946 | 1 | 12 |
| 35185 | 3 | 12 |
| 32270 (12-tooth) | 3 | 10 |
| 94925 (16-tooth) | 1 | 10 |

This excludes reverse, selector gearing, axles, and structure. The order covers the count with spares.

### Shift actuation

Use one motor for stage 1 and one for the linked stage 2 selectors. Software commands the sequence 1-2-3-4; moving between 2nd and 3rd changes both stages.

A single motor is less suitable for candidate B. Stage 1 changes at every shift, while stage 2 must stay engaged across two gears, so one motor would need an additional cam or intermittent mechanism.

The rotary catch can turn continuously, so the controller needs a homing procedure at power-up. See [Motors and control](#motors-and-control).

### Reverse

Motor reversal is recommended for the first build. The mechanical alternative is a module ahead of the gearbox in which a driving ring selects a direct path or one with an additional mesh. It gives a reverse for every gear but adds mass and probably a third shift motor.

### Provision for later systems

- **Transfer case:** keep the output shaft accessible at the housing boundary.
- **Power take-off:** keep the input shaft accessible ahead of stage 1, so accessories can run in neutral.
- **Crab walking:** the drive connection is undefined until the walking mechanism is selected.

## Motors and control

The prototype uses the owner's LEGO MINDSTORMS EV3 kits. This choice applies to the prototype only; the robotics layer stays hardware-agnostic.

| Function | Planned hardware |
| --- | --- |
| Drive | 1 EV3 Large Motor |
| Stage 1 shift | 1 EV3 Medium Motor |
| Stage 2 shift | 1 EV3 Medium Motor, or a Large Motor if only one kit is available |
| Steering, later | 1 EV3 Large Motor |
| Controller | 1 EV3 brick, with 4 motor ports |

**Homing:** EV3 motors measure relative rotation, not absolute position. At power-up, with the drive motor stopped, each shift motor must find a known reference using a touch sensor or physical stop before any gear is engaged.

**Mass:** the EV3 brick and motors are heavy for a crab-walking vehicle (R3). Weigh them, and reconsider the hardware before the walking phase.

**Open:** number, version, and condition of the kits; remote-control method; programming environment.

## Unverified assumptions

| Assumption | How it will be verified |
| --- | --- |
| UNVERIFIED: the rotary catch moves the 3L ring fully between engaged and neutral, at known angles | Bench test when parts arrive |
| UNVERIFIED: two rotary catches can be linked to interlock the stage 2 rings | Studio model, then bench test |
| UNVERIFIED: 12-tooth and 20-tooth gears mesh reliably in parallel at 2L under load | Bench test |
| UNVERIFIED: candidate B fits 9L × 15L × 7L with adequate axle support | Studio model |
| UNVERIFIED: two loaded meshes leave enough torque to move the vehicle in 4th | Measure losses and motor torque |
| UNVERIFIED: plastic axles and the 18948 joiners carry the 1st gear output torque | Twist test; consider metal axles if they fail |
| UNVERIFIED: the EV3 hardware works and the kits supply enough motors | Inventory and power-on test |
| UNVERIFIED: EV3 motors can home and position the selectors reliably | Bench test |

## Revision history

| Revision | Date | Change | Validation level |
| --- | --- | --- | --- |
| r01 | 2026-12-19 | Requirements and candidate layouts | CONCEPT |
| r02 | 2026-12-19 | Added ordered parts, envelope, and provisions. Corrected candidate B from two driving rings to three: the stage 2 clutch gears are on different shafts | CONCEPT |
| r03 | 2026-12-19 | Selected EV3 hardware for the prototype; added homing | CONCEPT |
