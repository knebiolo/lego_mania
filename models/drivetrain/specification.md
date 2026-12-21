# Tread drive

| | |
| --- | --- |
| Revision | r01 (draft) |
| Validation level | CONCEPT |
| LDraw model | [tread_drive.ldr](tread_drive.ldr) |
| Bill of materials | [drivetrain_tread_drive.csv](../../parts/bills_of_materials/drivetrain_tread_drive.csv) |
| Test records | None yet |

![Tread drive](tread_drive.png)

The tracked front half of the articulated war rig. Two differentials mix one drive motor and one steering motor, so the three-speed gearbox can power both treads. `python tools/ldraw/tread_drive.py` regenerates everything and takes about five minutes. [Animation](tread_drive.gif).

## How it steers

- **Red differential:** driven by the gearbox from the rear. Its outputs turn the two rear sprockets.
- **Yellow differential:** driven by the steering motor from the front.
- **Left side:** three 24-tooth gears link the outputs so they turn the same way.
- **Right side:** four 16-tooth gears link the outputs so they turn opposite ways.

With D and S the speeds of the red and yellow cages, a differential's cage turns at the mean of its outputs: `left + right = 2D` and `left - right = 2S`. So `left = D + S` and `right = D - S`. With the steering motor held still the rig drives straight. With the drive held still it spins on the spot. Each input is a 12-tooth gear on a 28-tooth cage, a 2.33:1 reduction.

## Interfaces and dimensions

| Item | Value |
| --- | --- |
| Overall size, long x wide x high | 164 x 150 x 50 mm |
| Wheelbase / distance between tread centers | 12L / 14L |
| Links | 26 a side, 52 in total; link pitch 1.5L, measured from the LDraw part |
| Ground clearance under the side walls | 13 mm |
| Drive input | 4L axle at the rear, on the centerline, at sprocket height |
| Steering input | 4L axle at the front, same height |

The digital check found no collisions in 20 poses. It does not judge gear meshes, contact inside the differentials, or links against sprockets.

## Not designed

Motors, worm for the steering input, gearbox mount, cab, ball joint, support wheels between the sprockets, and rubber feet for the links.

| Assumption | How it will be verified |
| --- | --- |
| UNVERIFIED: 26 links fit with no slack, or 27 are needed | Assemble one side |
| UNVERIFIED: the steering motor holds still while driving. If it slips, the rig wanders | Feed it through a worm gear and drive a straight line |
| UNVERIFIED: the side walls stay parallel under load, with only two cross axles between them | Twist the frame by hand; add bracing with the cab |
| UNVERIFIED: the 12-tooth bevel gears do not skip with the rig's full weight and trailer | Push the treads against a load by hand |
| UNVERIFIED: the treads grip a hard floor | Drag test, with and without rubber feet |
