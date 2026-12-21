# Tractor front axle

| | |
| --- | --- |
| Revision | r02 (draft) |
| Validation level | CONCEPT |
| LDraw model | [front_axle.ldr](front_axle.ldr) |
| Bill of materials | [steering_front_axle.csv](../../parts/bills_of_materials/steering_front_axle.csv), 84 parts |
| Test records | None yet |

![Front axle](front_axle.png)

The war rig tractor's steered, driven, independently sprung front axle: two [front corners](specification.md) (r03), one turned a half turn for the left side. `python tools/ldraw/front_axle.py` regenerates it and the [animation](front_axle.gif) of steering and suspension articulation.

- **Drive:** a differential 62821 (Kevin's) on the centreline, driven from the rear by a 12T bevel pinion on a 4L axle. That axle is the interface to the tractor's driveline. A 3L axle each side runs from the differential's side gear into the corner's universal joint.
- **Wishbone hinges:** 5L axles along x through the fork of each suspension arm, at y = ±2 on the stud grid, in two 9L cross beams per height (one ahead of the forks and one behind). Half bushes hold the axles. Both sides share the beams. On the [tractor](../chassis/specification.md) the frame rods replace the 5L axles.
- **Steering slide:** a U that slides sideways ahead of the differential.
  - Two 3L arms carry towball pins 6628 for the inner ends of the 6L steering links. The balls sit in the plane of the wishbone hinges and at hub height, so each link is parallel to its wishbones and the same length. That keeps toe and bump steer at zero.
  - The arms are pinned under a 9L cross beam 4L ahead of the differential.
  - A gear rack 18942 is pinned on top of the cross beam, teeth forward.
  - A 12T double-bevel gear 32270 on a vertical 4L axle in front of the rack drives it. The top of that axle is the steering input.
  - A 5L beam over the rack carries the input axle and holds the rack down. A 5L guide behind the cross beam stops the slide moving back. A 3L pin and a 1L spacer join the two.
- **Springs:** each corner's shock rides behind its lower arm. Its top is pinned to an L-shaped liftarm 32526 whose corner sits on the upper hinge line, so the frame's rods carry it.

The first draft put a plain rack ahead of the axle with the steering links angled in to it. It was rejected for three reasons:
- the steering was reverse Ackermann (16.9 degrees inner, 22 outer);
- bump steer was 3.4 to 4.8 degrees;
- the rack's ends hit the links.

The slide keeps the corner's zero-bump-steer geometry and still clears the differential.

## Results (digital)

| Calculated | Value |
| --- | --- |
| Toe at rest | 0.0 degrees |
| Steering lock | 17 degrees each way, set by the corner's lock at full droop. The lock at rest is 22 degrees |
| Steering geometry | Parallel: both wheels turn the same angle, with no Ackermann. Five other wheels will scrub on a 6x6 anyway |
| Slide travel | ±0.58L at the lock, 0.12 turns of the input axle each way |
| Bump steer | 0.0 degrees at both ends of travel |
| Wheel travel, for an assumed 1L shock stroke | 1.11L (9 mm) up and 1.39L (11 mm) down |
| Track at the kingpins | 18L (144 mm) |
| Overall width over the tires | 31.6L (253 mm) |

No collisions in 11 poses: centred and at both locks, combined with both wheels up, both down, and one up with one down. No loose pins except the corners' known cases: the rim pins cross the 1L gap between hub and rim, and the shock-top pins sit half in the shock's eye.

## Interfaces

Origin: the centre of the differential, at hub height with the wishbones level. x forward, y down, z to the left, in studs.

The axle's beams are not yet tied to each other or to a chassis. The positions below are what the chassis must hold. AGENTS.md defers mounting patterns until the vehicle architecture is final, so they are not fixed here.

| Interface | Position |
| --- | --- |
| Drive input, 4L axle along x | Behind the differential, ending at x = -5.5. The 12T bevel pinion turns 28/12 times per wheel turn |
| Wishbone hinge cross beams, 9L, holes along x | x = ±1.5, y = ±2, from z = -4 to 4 |
| Differential bearings, 3L beams standing up, holes along z | (0, 0, ±2) |
| Drive pinion bearing, 3L beam standing up, holes along x | (-3, 0, 0) |
| Steering input, 4L axle along y | (6, -4, 0), top end at y = -6. 0.12 turns of the axle each way give full lock |
| Steering bearing and guide, two 5L beams | Bearing along x at y = -3.5, x = 3 to 7; guide along z at (3, -1.5, 0) |
| Shock towers, L-shaped liftarms 32526 at x = -3, holes along x | Corner at (-3, -3, ±4) on the upper hinge line, short leg out to the shock top at (-3, -3, ±6), long leg down to y = 1 |

## Assumptions

| Assumption | How it will be verified |
| --- | --- |
| Everything in the [corner's assumptions](specification.md) | As listed there |
| UNVERIFIED: Kevin has gear rack 18942 and 12T double bevel 32270. Neither is in his confirmed parts | Ask Kevin; buy if not |
| UNVERIFIED: 32270 meshes with 18942 with its axle 2L from the rack's holes. Inferred from the rack's tooth geometry (pitch line 25 LDU from the holes) | Assemble and turn the input axle |
| UNVERIFIED: the slide stays up and in mesh. It hangs from the steering links' balls, and nothing supports it from below | Assemble and steer with the wheels loaded |
| UNVERIFIED: the towball pins 6628 hang from the slide's arms and the steering links 2739a snap onto them | Assemble |
| UNVERIFIED: a 3L axle from the differential's side gear reaches 1L into the universal joint | Assemble |
| UNVERIFIED: the steering motor can turn 0.12 turns precisely enough. Lock to lock is only 0.23 turns of the input, so the motor will probably need a reduction gear | Decide with the steering motor |
