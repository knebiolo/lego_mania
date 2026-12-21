# War rig tractor: rolling chassis

| | |
| --- | --- |
| Revision | r01 (draft) |
| Validation level | CONCEPT |
| LDraw model | [tractor.ldr](tractor.ldr) |
| Bill of materials | [chassis_tractor.csv](../../parts/bills_of_materials/chassis_tractor.csv), 450 parts (the shocks counted once each) |
| Test records | None yet |

![Tractor](tractor.png)

![Skull grille](tractor_skull.png)

The war rig's 6x6 tractor without cab, body, engine, motors, or weapons. `python tools/ldraw/tractor.py` regenerates it. The ID charts in this folder ([steering hubs](steering_hubs.png), [wishbones](wishbones.png), [shocks](shock_absorbers.png), [round connectors](round_connectors.png)) are how Kevin's parts were identified.

## Layout

- **Frame:** four rods along the tractor (axles joined end to end with axle connectors), at y = ±2 and z = ±4. Every cross member is threaded on them, as in the gearbox housing. They are also the hinge axles of all six pairs of wishbones, so the arms hang straight on the frame.
- **Front axle:** the steered, driven [front axle](../steering/front_axle.md) at x = 0.
- **Rear axles:** two copies of the front axle at x = -34 and -46. They are unsteered: each steering link runs to a towball pin in a standing 5L liftarm on the frame rods. They are turned a half turn, so their pinions face forward and their shocks sit ahead of the wheels.
- **Gearbox:** the [three-speed](../transmission/specification.md), with its lower housing rods replaced by the frame's upper rods. Its main shafts are at y = -4, from x = -27 to -5.5, with the output forward. Its last output axle is 8L instead of 5L.
- **Driveline:**
  - Three 16T gears drop the gearbox output 4L to a shaft along the centreline at hub height. That shaft runs forward to the front pinion and back to the first rear pinion.
  - The second rear axle is driven over the first by two pairs of 24T gears: up to a shaft at y = -3, then down again. Each pair reverses the direction, so together they cancel.
  - Every axle gets the same ratio from the gearbox. The front, middle, and rear wheels turn at the same speed in a straight line.
- **Skull grille:** a wire outline of tube bars ahead of the steering.
  - **Tube bars:** axle connectors 59443 joined end to end by red 2L axles. A bar between two angle-connector hubs is 3 + 2n studs long for n tubes.
  - **Cranium:** an octagon with eight 135 degree connectors and a 180 degree connector at the top centre.
  - **Eyes and nose:** square eye sockets and a diamond nose, each with four 90 degree connectors.
  - **Jaw:** the bottom bar holds three cross blocks. An axle pin and a tube hang from each as a fang.
  - **End fangs (Kevin):** one more outside each cheek, so the five fangs are 3L apart. An axle pin in the jaw corner connector's free pin hole carries a cross block in front, and its fang hangs 1L outside the cheek.
  - **Mounting:** hubs that fall on the stud grid are pinned to three rows of liftarms on three 13L uprights, which stand on the lower frame rods. The 45 degree corners fall off the grid, so they are held only by the bars.
  - **Eyes' glow:** red 3L liftarms behind the eye sockets.

## Results (digital)

| Calculated | Value |
| --- | --- |
| Wheelbase | 34L (272 mm) to the first rear axle, 12L (96 mm) between the rear axles |
| Track | 18L (144 mm) at the kingpins, every axle |
| Length over the frame and grille | About 63L (503 mm), from the fangs to the rear rods |
| Width over the tires | 31.6L (253 mm) |
| Skull | 15.2L (122 mm) wide, from 10.5L above hub height to 3.7L below it at the fang tips |
| Lowest point at the front | The fang tips, 1.5L (12 mm) above the ground at rest |
| Wheel travel, for an assumed 1L shock stroke | 1.11L (9 mm) up and 1.39L (11 mm) down, every wheel |
| Steering lock | 17 degrees, from the front axle |

No collisions in 5 poses:
- at rest;
- steered to the slide's full travel both ways, with every axle's suspension crossed (one wheel up, the other down);
- all six wheels at full bump;
- all six wheels at full droop.

The box check skips contacts inside the gearbox, which `gearboxes.py` checks. It also skips contacts that are joints or fits: an axle in its hole, gears in mesh, a pin in its liftarm. There are no loose pins except the corners' known cases, listed in the [front axle specification](../steering/front_axle.md).

## Interfaces

Origin: the centre of the front differential, at hub height with the suspension at rest. x forward, y down, z to the left, in studs.

| Interface | Position |
| --- | --- |
| Drive motor | Drives the gearbox input at (-27, -4, 0) from behind. Not modelled: the knock-off motor's size is unknown. The space below y = -4.6 behind x = -27 holds the first bypass gears |
| Steering motor | The front axle's steering input, top end at (6, -6, 0). 0.12 turns each way give full lock |
| Shift motor | The gearbox's selector, as in the transmission specification |
| Body and cab mounts | The upper rods (y = -2) run from x = 2 to -50; the lower rods (y = 2) from 8.5 to -51.5. Free stretches of rod take more cross beams |
| Fifth wheel | Not designed. Over the rear axles |

AGENTS.md defers mounting patterns until the vehicle architecture is final. The rod positions are therefore provisional, even though the axles hang from them.

## Assumptions

| Assumption | How it will be verified |
| --- | --- |
| Everything in the [front axle's assumptions](../steering/front_axle.md#assumptions) | As listed there |
| UNVERIFIED: the wishbones turn freely on the frame rods, and the rods turn freely in the cross members' round holes | Assemble one axle on its rods |
| UNVERIFIED: the frame is stiff enough. Four rods, 50L long and joined with axle connectors, carry the whole tractor, with cross members only where the axles, gearbox, and bearings put them | Assemble and lift by the ends. Add cross beams on the free stretches, and diagonal bracing if it twists |
| UNVERIFIED: the gearbox's housing holds on the frame rods as it did on its own | Assemble |
| UNVERIFIED: the skull's off-grid corners keep their shape with the outline pinned only at its top, eyes, and nose | Assemble and push on it |
| UNVERIFIED: the angle connectors' arms take a red 2L axle 1L deep, as their LDraw geometry shows | Assemble one corner |
| UNVERIFIED: Kevin's tubes are bone-coloured. The model draws them white; they have not said what colour theirs are | Ask Kevin |
| UNVERIFIED: a 3L axle passes through cross block 6536 into the tubes on either side | Assemble the jaw bar |
| UNVERIFIED: an end fang, held only by one axle pin in a corner connector's pin hole, does not spin around that pin | Assemble and knock it |
| The collision check gives the angle connectors a hub box only. Their arms hold an axle or a tube, which are checked on their own | Studio's collision check |
