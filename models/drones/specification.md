# Shredder ground drones

| | |
| --- | --- |
| Revision | r04 (draft) |
| Validation level | CONCEPT |
| LDraw models | [shredder_slim.ldr](shredder_slim.ldr) (preferred), [shredder.ldr](shredder.ldr) (wide), [launch_rack.ldr](launch_rack.ldr) |
| Bills of materials, for one drone | [Slim](../../parts/bills_of_materials/drones_shredder_slim.csv), [wide](../../parts/bills_of_materials/drones_shredder.csv) |
| Test records | None yet |

![Slim shredder](shredder_slim.gif)

Wind-up drones that the mother ship releases onto the floor, inspired by the rolling drones in the film Battleship. Each uses one pullback motor (BrickLink 12787c01), wound by pulling the drone backward. The motor case trails behind and stops the motor from spinning in place.

| | Slim | Wide |
| --- | --- | --- |
| Wheels | 40-tooth gears, no tires | 56 x 28 mm tires, scarce rims |
| Blades per wheel | 4, fixed in the gear's cross holes | 6, on friction pins |
| Width | 56 mm | 96 mm |
| Parts | 25 | 42 |
| Blade tips | 0.3 mm past the gear teeth | 0.8 mm short of the floor |

The slim drone is 77 mm long and 48 mm tall. The wide one is kept as an alternative in case the gears slip.

## Chaos version

![Chaos shredder](shredder_chaos.gif)

The slim drone with a rubber hoof on each gear ([model](shredder_chaos.ldr), [parts](../../parts/bills_of_materials/drones_shredder_chaos.csv), 25 parts). Each hoof is two rubber axle joiners that reach 0.37L (3 mm) past the teeth. The left and right hooves are half a turn apart, so the drone lurches from side to side. Two claws per gear fill the other holes. The gear holes allow many other layouts; this one is a starting point.

UNVERIFIED: the motor can lift the drone over the hooves, and the hooves make it swerve. Run it.

## Launch rack

![Launch rack](launch_rack.gif)

![Loaded rack](launch_rack.png)

A rack for three drones in single file ([model](launch_rack.ldr), loaded; [parts](../../parts/bills_of_materials/drones_launch_rack.csv) for the empty rack, 69 parts). `python tools/ldraw/launch_rack.py` regenerates it.

- **Lock:** a red 5L axle slides through a pin hole in the drone's right-hand gear. The gear cannot turn, so the motor stays wound.
- **Release:** one camshaft has three arms a quarter turn apart. Turned a quarter turn at a time, it draws the pins 1.95L (15.6 mm) and launches the front, middle, and rear drone. A fourth quarter turn returns it to rest. The blue gear is the input for a motor or a hand.
- **Loading:** wind a drone, hold its gears, set it in place, and push its pin in by hand. Load from the rear forward.
- **Swing (proposed):** the rack stands upright behind the cab and swings out sideways on its rear cross axle. A worm on the truck drives the 40-tooth gear pinned to the rack, a 40:1 reduction that should hold its position without power.

| Calculated | Value |
| --- | --- |
| Loaded size, across x high x long | 16L x 9.9L x 28.6L (128 x 79 x 229 mm) |
| Lowered angle, with the hinge 9L (72 mm) above the ground | 13 degrees below level |
| Drop from the end of the deck to the ground at that angle | About 4L (32 mm) |

A drone with four claws per gear touches the lock pin by 0.4 mm. Leave one claw off its right-hand gear.

Swing load, assuming 0.4 kg centered 11L from the hinge: 0.4 x 9.81 x 0.088 = 0.35 N·m when level. With a 40:1 worm at an assumed 25% efficiency, the motor supplies about 3.5 N·cm. The tooth load is about 0.35 / 0.020 = 17 N.

| Assumption | How it will be verified |
| --- | --- |
| UNVERIFIED: the pin slides out against the pull of a wound motor | Test one station by hand |
| UNVERIFIED: drones stay seated when the rack is upright or bounced | Load the rack and tip it |
| UNVERIFIED: the weight, worm efficiency, and gear tooth strength | Weigh the loaded rack; test the swing with a hand crank |
| UNVERIFIED: the 9L hinge height | Set when the truck is designed |
| UNVERIFIED: a drone survives the drop and lands upright | Launch one |

The truck side of the hinge, the worm, and both motors are not modelled, because the chassis is not designed.

## Checks

`python tools/ldraw/shredder_slim.py` and `tools/ldraw/shredder.py` regenerate the models and check for collisions every 3 degrees of wheel turn. Neither has been opened in Studio or built.

| Assumption | How it will be verified |
| --- | --- |
| UNVERIFIED: gear teeth grip the floor well enough to drive | Run it on carpet and on a hard floor |
| UNVERIFIED: the motor turns these wheels with the blades fitted | Measure run distance and time |
| UNVERIFIED: the motor case can slide on the floor without harm | Inspect it after a few runs |
