# Transmission specification

| | |
| --- | --- |
| Revision | r05 (draft) |
| Validation level | CONCEPT |
| Studio model | None yet |
| LDraw models | [three_speed.ldr](three_speed.ldr), [four_speed.ldr](four_speed.ldr) |
| Bills of materials | [Three-speed](../../parts/bills_of_materials/transmission_three_speed.csv), [four-speed](../../parts/bills_of_materials/transmission_four_speed.csv). Ordered parts are in [procurement.csv](../../parts/procurement.csv) |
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

## Modelled designs

Two gearboxes have been modelled, both with mechanical reverse. They replace the candidate layouts further down, which are kept for their reasoning.

| | Three-speed | Four-speed |
| --- | --- | --- |
| Forward ratios | 2.778, 1.667, 1.000 | 3.472, 2.083, 1.250, 0.750 |
| Reverse ratios | 2.604 | The same four |
| Step between forward gears | 1.667 | 1.667 |
| Shift motors | 1 | 2: one for gears, one for direction |
| Driving rings | 2 | 3 |
| Loaded meshes, forward | 2 | 3 |
| Loaded meshes, reverse | 3 | 4 |
| Size, without shaft ends | 9L x 20L x about 6L | 9L x 21L x about 6L |
| Parts | 91 | 100 |

Ratio is input speed divided by output speed. In the four-speed, the output turns against the input when going forward.

**Recommendation:** build the three-speed first. It has fewer meshes and needs one shift motor, which leaves an EV3 motor free for steering.

![Three-speed gearbox](three_speed.png)

![Four-speed gearbox](four_speed.png)

### How they work

The input drives two side shafts, one slow (12 to 20 teeth) and one fast (20 to 12). Clutch gears on the output shaft mesh with both, and a driving ring locks one of them to the output.

**Gear selection.** Two rotary catches share one axle, a quarter turn apart. Each quarter turn puts one ring in gear and the other in neutral:

| Selector angle | Three-speed | Four-speed |
| --- | --- | --- |
| 0 degrees | Reverse | 1st |
| 90 | 1st | 2nd |
| 180 | 2nd | 3rd |
| 270 | 3rd | 4th |

**Reverse.** In the three-speed, an extra idler shaft drives its own clutch gear. In the four-speed, a third ring on the input shaft chooses a direct mesh or one through an idler shaft.

**Limits that need care:**

- **No wraparound.** A further quarter turn past the last gear goes straight to the first position. On the three-speed that is 3rd to reverse. Software must prevent it, and a mechanical stop is still to be designed.
- **Cut drive power during every shift.** At rest, each position engages exactly one gear. Partway through a shift, play in the library geometry allows both rings to touch their gears briefly, so R6 is not yet proved.
- **No true neutral.** Every rest position is in gear, except that the four-speed can rest its direction ring in the middle.
- **Length.** Both exceed the 15L target in R11.

### Checks

`python tools/ldraw/gearboxes.py` regenerates the models, parts lists, and pictures. For every selector position it solves the speeds from the gears as placed, confirms that one path drives the output without locking, and checks for collisions and loose pins. It does not test strength, friction, or tooth contact. The models have not been opened in Studio, so the level stays `CONCEPT`.

The selector angles and the 0.5L ring movement come from the shape of part 35188 in the LDraw library, not from a physical part.

## Earlier candidate layouts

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

Superseded by the [modelled designs](#modelled-designs). The four-speed there gives the same steps as candidate B but selects all four gears with one motor.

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

Motor reversal was recommended for the first build until mechanical reverse was modelled. The alternative considered was a module ahead of the gearbox in which a driving ring selects a direct path or one with an additional mesh. It gives a reverse for every gear but adds mass and probably a third shift motor.

### Provision for later systems

- **Transfer case:** keep the output shaft accessible at the housing boundary.
- **Power take-off:** keep the input shaft accessible ahead of stage 1, so accessories can run in neutral.
- **Crab walking:** the drive connection is undefined until the walking mechanism is selected.

## Motors and control

The prototype uses the owner's LEGO MINDSTORMS Education EV3 core set (45544) and expansion set. This choice applies to the prototype only; the robotics layer stays hardware-agnostic.

| Function | Hardware | Owned |
| --- | --- | --- |
| Drive | EV3 Large Motor | Yes |
| Stage 1 shift | EV3 Medium Motor | Yes |
| Stage 2 shift | EV3 Large Motor | Yes |
| Steering, later | Fourth EV3 motor | No |
| Homing | 2 touch sensors, one per shift stage | Yes |
| Controller | EV3 brick, with 4 motor ports and 4 sensor ports | Yes |

The shift rows above match candidate B. The three-speed needs only one shift motor; the four-speed needs one for gears and one for direction. The current [shift controller](../../robotics/firmware/ev3_shift_controller/README.md) is written for candidate B and does not suit either modelled design yet.

Three motors are enough for the transmission test rig. Steering needs a fourth, preferably a Medium Motor: it would take over stage 2 and release the Large Motor for steering. That fills all four motor ports, so the crane and outriggers need a second controller.

**Homing:** EV3 motors measure relative rotation, not absolute position. At power-up, with the drive motor stopped, each shift motor must find a known reference using its touch sensor before any gear is engaged.

**Third-party motors:** the owner also has nonprogrammable third-party motors of several sizes. They are not used for shifting because they give the EV3 no position feedback. Using one for drive would leave the controller unable to reduce power during a shift (R8) or stop on loss of signal (R9), unless an interface is added. They remain useful for bench tests.

**Mass:** the EV3 brick and motors are heavy for a crab-walking vehicle (R3). Weigh them, and reconsider the hardware before the walking phase.

**Software:** EV3 MicroPython v2.0, run from a microSD card through the VS Code extension. The first program is the [hardware check](../../robotics/firmware/ev3_hardware_check/README.md), which also defines the motor ports.

**Remote control:** undecided. The options are a Bluetooth gamepad, or an infrared remote with one of the owned infrared sensors. Both are UNVERIFIED for this vehicle until tested, including how loss of signal is detected (R9).

**Open:** battery condition; sensor operation; type of the four sensors reported as infrared.

## Unverified assumptions

| Assumption | How it will be verified |
| --- | --- |
| UNVERIFIED: the rotary catch moves the 3L ring fully between engaged and neutral, at known angles | Bench test when parts arrive |
| UNVERIFIED: two catches on one axle never hold two gears at once during a shift | Turn the selector slowly by hand and feel for binding |
| UNVERIFIED: 16-tooth and 20-tooth gears run well at the diagonal spacing of 1L by 2L used for reverse (2.236L, against 2.25L ideal) | Bench test |
| UNVERIFIED: a housing of cross beams on long axles is stiff enough | Load test |
| UNVERIFIED: 12-tooth and 20-tooth gears mesh reliably in parallel at 2L under load | Bench test |
| UNVERIFIED: three loaded meshes leave enough torque to move the vehicle in 4th | Measure losses and motor torque |
| UNVERIFIED: plastic axles and the 18948 joiners carry the 1st gear output torque | Twist test; consider metal axles if they fail |
| UNVERIFIED: the EV3 battery and sensors work (the brick and motors have passed) | Hardware check |
| UNVERIFIED: EV3 motors can home and position the selectors reliably (bare motors passed; not tested with selector parts) | Bench test |

## Revision history

| Revision | Date | Change | Validation level |
| --- | --- | --- | --- |
| r01 | 2026-12-19 | Requirements and candidate layouts | CONCEPT |
| r02 | 2026-12-19 | Added ordered parts, envelope, and provisions. Corrected candidate B from two driving rings to three: the stage 2 clutch gears are on different shafts | CONCEPT |
| r03 | 2026-12-19 | Selected EV3 hardware for the prototype; added homing | CONCEPT |
| r04 | 2026-12-19 | Assigned owned EV3 hardware to functions, identified the missing steering motor, and selected EV3 MicroPython | CONCEPT |
| r05 | 2026-12-19 | Modelled three-speed and four-speed gearboxes with mechanical reverse | CONCEPT |
