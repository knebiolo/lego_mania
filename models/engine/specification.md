# War rig W16 engine

| | |
| --- | --- |
| Revision | r01 (draft) |
| Validation level | CONCEPT |
| LDraw model | [w16.ldr](w16.ldr); on the tractor: [tractor_w16.ldr](tractor_w16.ldr) |
| Bill of materials | [engine_w16.csv](../../parts/bills_of_materials/engine_w16.csv), 156 parts (one V8: 67) |
| Test records | None yet |

![W16 on the tractor](tractor_w16.png)

![W16](w16.png)

![W16 from the front](w16_front.png)

![One V8](v8.png)

The war rig's fake piston engine: two V8s side by side, each hanging on its own crank and leaning far out, away from the other, onto a stop, so the two middle rows of cylinders stand nearly upright side by side. It is for show. A motor will turn it; it drives nothing. `python tools/ldraw/w16.py` regenerates the model, the renders, the bill of materials and the [animation](w16.gif).

## Layout

### One V8

- **Crank:** along x, built from the classic engine parts: a crankshaft end 2853 at each end and three crankshaft centres 2854 between, with 2L axles as the middle crank pins.
  - Four pins, 2L apart, alternating half a turn: a flat-plane V8.
  - Main shafts: 5L at each end.
- **Banks:** 53.13 degrees either side of the V8's centre line, a wide 106 degree V. At that angle (the 3-4-5 triangle) the inner bank axles and the end frame land on the stud grid.
- **Cylinders:** two rods share each pin, back to back, one per bank, as in a real V8. Each bank is a solid row of four cylinders 2850b.
  - The two cylinders on a pin clear each other by 5 LDU (`pair_gap()` in the script).
  - Rejected layouts:
    - a 90 degree V: the base lugs of two cylinders on one pin overlap, and nothing lands on the grid;
    - a 74 degree V: each bank's inner axle cuts about 3 LDU into the other bank's base lugs.
- **Bank mounting:** each bank's cylinders are threaded on two 10L axles through their base holes.
- **End frames (Kevin's trapezoids):** at each end, just outside the cylinders, a trapezoid liftarm 6614 ("Liftarm, Modified Trapezoid Thick 3 x 5" in Studio's library).
  - The crank's main shaft turns in its bottom bar's centre hole.
  - Its top corner holes take the inner bank axles. Its bottom corner axle holes take the outer ones.
  - Its legs lie on the 3-4-5 line, so it sets the banks at exactly the 106 degree V the model already used.
- **Trumpets (Kevin's design):** at the rear of the V8, mouths forward, 4L above the crank.
  - Three red 2x2x2 cones 3942b sit in holes 1, 3 and 5 of a red 5L bar, each on the bar of a half pin with bar 61184.
  - A red 2x2 round brick 3941 on each cone's mouth extends it forward.
  - Blue 3L pins in holes 2 and 4 run back through a 3L bar into the crossbar of a T-shaped liftarm 60484. A 2L pin joins the 3L bar's centre hole to the T.
  - The T's stem tip is pinned to the rear end frame's top bar by a blue 3L pin. That pin also goes through a 5L bar standing on the main shaft behind the T, and a second pin joins the T's stem to that bar, which holds the T square. The whole thing reads as one bar coming down to the engine.
- **Headers:** one per cylinder: a 45 degree curved pipe 7324 pressed straight onto one of the four hollow studs on top of the cylinder, raked back. Each end of a 7324 has a round recess the size of a stud (4.8 mm, 5 LDU deep) before its axle hole.

### The W

- **Spacing:** the two V8s' cranks are 4L apart, at z = ±2, y = -8. That is as close as the leaning V8s allow (at 3L the cylinders hit).
- **Engine frame:** four 7L legs 32524 stand on the tractor's upper frame rods at z = ±4, two at each end, at x = -12.5 and 2.5. The rear legs share a layer with the trumpet stalks, outboard of them. The engine sits as far forward as the frame rods allow (they end at x = 2), which leaves the most room for the cab. A W20 (a fifth pin per side) was tried and dropped: it pushed the engine 2L back into the cab space.
  - A 9L crossbar 40490 is pinned across the tops of each pair: behind the rear legs, inside the front ones. Each crank's main shafts turn in its holes at z = ±2, so each V8 is free to swing about its crank (Kevin's choice).
  - A second 9L crossbar at y = -6 squares each pair of legs. At the rear it shares the top crossbar's layer, clear of the gearbox below.
- **Lean (Kevin's choice):** each V8 leans far out, so its middle bank stands about 7 degrees off vertical and the trumpets lean out with it ("stupid and horrifying").
  - Stop: at each end and on each side, a stub axle at y = -6, z = ±4 runs through the lower crossbar's end hole and the leg, and reaches in under the end frame (4L at the rear, 5L at the front). The stubs also serve as the lower crossbars' pins. One long axle would need a joint, and every place for one is in the way of a cylinder or a frame.
  - The end frames land on it at 46.5 degrees by the box check (`rest_angle()`). The model shows 46.
  - The two V8s hit each other below 37.5 degrees (`clear_angle()`), so each V8 has a working range of 37.5 to 46.5 degrees.
- **Centre headers:** the banks facing each other use offset studs: the left V8's on the front studs and the right V8's on the rear studs, so the two rows interleave.
- **Sync (Kevin: inside, not hanging out front):** a 16T gear on each front main shaft, with a 16T idler between them, in the 2L slot between the front end frames and the front crossbar. The idler's 3L axle turns in the crossbar's centre hole. Three 16T gears span the 4L exactly, and the two cranks turn the same way. Nothing on the engine sticks out ahead of the front legs.

## Results (digital)

| Calculated | Value |
| --- | --- |
| Piston crown travel | 46 to 66 LDU from the crank axis; bore top at 66 (one stroke, 1L) |
| Gap between the two cylinders on a pin | 5.0 LDU |
| Lean at which a V8 lands on its stop | 46.5 degrees (box check, 0.5 degree steps); modelled at 46 |
| Lowest lean at which the two V8s clear each other | 37.5 degrees |
| Legs | At x = -14.5 and 2.5, on free stretches of the frame's upper rods; nothing on the tractor is removed |

**Collision check (box check, as in the other subsystems):**
- The W16 alone: no collisions at 24 crank angles, every 15 degrees.
- On the tractor: no collisions in 4 poses:
  - at rest;
  - steered to full lock both ways, with every axle's suspension crossed;
  - all six wheels at full bump.
- No loose pins.

The check is strict about axles: an axle may overlap a part only along one of that part's holes (`HOLES` in the script). It skips joints and fits:
- a pin in its hole;
- the rods on their pins and in their pistons;
- a piston in its cylinder;
- the bar pins in the 5L bar and in the cones;
- the round bricks on the cones;
- the trumpets' touching sides;
- each curved pipe on its stud.

## Interfaces

Origin and axes are the tractor's (see the [chassis specification](../chassis/specification.md)): x forward, y down, z to the left, in studs.

| Interface | Position |
| --- | --- |
| Tractor frame | Four legs, at x = -12.5 and 2.5 and z = ±4, pinned on the upper frame rods (y = -2) |
| Engine motor | None for now (Kevin, 2026-12-21: steering comes first; the W16 may stay unpowered). A 16T chain sprocket on the right crank's front main shaft, at (3.5, -8, -2), waits for a chain from a motor later; the planned spot is a PF M motor in a right front fender "air cleaner" |
| Sync gears | Three 16T at x = 0.5, z = -2, 0, 2 |

AGENTS.md defers mounting patterns until the vehicle architecture is final, so these positions are provisional.

## Assumptions

| Assumption | How it will be verified |
| --- | --- |
| UNVERIFIED: Kevin has, or buys, the classic engine parts modelled here: cylinder 2850b, piston 2851, rod 2852, crankshaft end 2853 and crankshaft centre 2854. Other engine sets differ in every dimension | Ask Kevin |
| UNVERIFIED: each V8 rests on its stop. At 46 degrees its weight hangs well outboard of its crank, so it should stay there. If it swings back, the other V8 catches it from about 37.5 degrees | Assemble and let go |
| UNVERIFIED: the lean the V8s actually settle at. The 46.5 degrees comes from the box check; the real end frames may land earlier or later | Assemble and measure |
| UNVERIFIED: the stop stubs, each held in two holes and reaching 3L to 4L in under an end frame, carry the V8s' weight without bending | Assemble and load |
| UNVERIFIED: a leg pinned once at its top to a crossbar, and held by the stop axle, stays square on its frame rod | Assemble and push sideways |
| UNVERIFIED: two rod big ends fit side by side on one crank pin between two crank webs (each ring is 0.5L thick, the pin 1L long) | Assemble one pin |
| UNVERIFIED: an axle turns freely in the cylinder's base holes and holds the cylinder square | Assemble one bank |
| UNVERIFIED: the crank turns eight rods without binding, supported only at its ends | Assemble and turn by hand |
| UNVERIFIED: the trapezoid end frame is part 6614 as modelled, and Kevin's matches it: crank hole in the bottom bar's centre, bank axles at the corners. Identified from Studio's library and Kevin's description only. No catalog or BrickLink number was checked | Compare with Kevin's part, or a photo of it |
| UNVERIFIED: a cylinder's hollow top stud fits the stud-sized recess in a 7324's end and holds it firmly. The recess is only 5 LDU (2 mm) deep, and each pipe is held at one stud only | Test fit and shake |
| UNVERIFIED: a cone 3942b grips the bar of a 61184 in its hollow stud firmly enough to stay on through vibration | Test fit |
| UNVERIFIED: the trumpet stalk is stiff enough not to wobble | Assemble and shake |
| UNVERIFIED: colours. The model draws the trumpets and their bar red and the pipes rust | Kevin's choice |

## Revision history

| Revision | Change |
| --- | --- |
| r01 | First draft. Kevin's changes before release: lean out onto a stop instead of in onto each other; one round brick per trumpet; curved pipes straight on the studs, no straight pipes; trapezoid end frames instead of T-liftarms and built-up end frames, with the trumpets 1L lower and 1L further forward; a 46 degree lean with the cranks 4L apart, on crossbars, synced by gears; stop stubs at each end; the sync gears moved inside the front crossbar; the engine moved 2L forward. A W20 was tried and dropped. Replaces unreleased layouts Kevin rejected: a cage with no blowers; ribbed blowers; funny-car hats. Built as one V8 first, then paired |
