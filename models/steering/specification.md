# Tractor front corner

| | |
| --- | --- |
| Revision | r03 (draft) |
| Validation level | CONCEPT |
| LDraw model | [front_corner.ldr](front_corner.ldr) |
| Bill of materials | [steering_front_corner.csv](../../parts/bills_of_materials/steering_front_corner.csv), one corner |
| Test records | None yet |

![Front corner](front_corner.png)

One steered, driven, sprung front corner of the war rig's tractor. `python tools/ldraw/front_corner.py` regenerates it and the [animation](front_corner.gif) of steering and suspension travel.

- **Hub:** steering hub 11949 with a towball pin 6628 in its top and bottom pin holes. The balls snap into the sockets of the wishbones, so each is a ball joint that allows both steering and suspension movement. The brake-disc hub 35189 turns inside 11949 and drives the wheel through three 3L pins. The disc is wider than the inside of the rim, so the rim stands 1L off the hub.
- **Wishbones:** suspension arms 57515 (Kevin's), 5L from the hinge hole to the ball socket, one above and one below the hub, 4L apart. The lower arm is turned over so its socket opens upward. Each socket sits 3 LDU off its arm's center plane, so with the hinges on the stud grid each arm is tilted 1.7 degrees to bring its socket to its ball. The lines from hinge to socket are equal and parallel, so the wheel stays upright as it moves. (r02 put the hinges 0.15L off the grid and had the socket offset the wrong way round: each socket missed its ball by 0.3L.)
- **Steering:** a 6L steering link from the hub's front ball to the steering slide. Its 5L ball spacing equals the wishbone span, so the suspension does not steer the wheel.
- **Drive:** a CV cup on the ball of 35189, a 4L axle, and a 3L universal joint, also 5L from the hub, so the shaft does not change length as the wheel moves.
- **Spring:** a 6.5L shock absorber on a 4L axle through the axle holes in the lower arm's fork, 2L from its hinge, so the wheel moves about 2.5 times as far as the shock. It rides 2L behind the arm, clear of the driveshaft and of the steering slide ahead of it.
- **One steering link per wheel:** 11949 has a ball on each side so the same part works on the left and right. The unused rear ball is free for a second steered axle or a steering damper.

## Results (digital)

| Calculated | Value |
| --- | --- |
| Tire, rim | 18450 (83.4 x 44.4 mm measured in LDraw), 56908 |
| Wheel travel, for an assumed 1L shock stroke | 1.11L (9 mm) up and 1.39L (11 mm) down |
| Steering lock | 22 degrees each way at rest; 18 at full bump, 16 at full droop |
| What limits the lock | The CV cup touches the inside of hub 11949 |
| Bump steer | 0.0 degrees at both ends of travel |
| Slide travel for 30 degrees of steering | 1.01L |
| Ground clearance under the wishbones | 2.57L (21 mm) at rest, 1.66L (13 mm) at full bump |
| Wheel center outboard of the kingpin | 4.05L |

No collisions at rest, at both ends of travel, or up to the steering lock.

## Interfaces

Origin: the kingpin axis at hub height, with the wishbones level. x forward, y down, z inboard, in studs.

| Interface | Position |
| --- | --- |
| Wishbone hinges, along x | (0, -2, 5) and (0, 2, 5), on the stud grid. Standalone, 2L pins in 2L liftarm blocks between the fork prongs; on the [front axle](front_axle.md), 5L axles in cross beams; on the [tractor](../chassis/specification.md), the frame rods |
| Shock top, pin along x | (-2.5, -3, 3), in a 2L liftarm block at x = -3 (on the axle, an L-shaped liftarm) |
| Steering slide ball | (2, 0, 5) at straight ahead |
| Drive | 3L universal joint centered at (0, 0, 5) |

The blocks stand in for the chassis, which is not designed. `build(side=-1)` swaps front and rear, so the corner can be turned a half turn about y for the other side.

| Assumption | How it will be verified |
| --- | --- |
| UNVERIFIED: 35189 sits in 11949 with its ball on the kingpin axis, and the CV cup 92906 fits that ball | Assemble one hub |
| UNVERIFIED: the rim holds on three 3L pins with a 1L gap | Assemble and push the tire sideways |
| UNVERIFIED: the shock's stroke is 1L | Measure one shock |
| UNVERIFIED: the steering link 2739a fits the balls of 11949 | Assemble |
| UNVERIFIED: the towball pins 6628 snap into the sockets of 57515, from the side the model shows | Assemble |
