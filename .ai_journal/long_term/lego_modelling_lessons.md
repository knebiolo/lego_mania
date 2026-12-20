# LEGO modelling lessons

## Conventions

- 1 L (stud) = 20 LDU = 8 mm. In LDraw, y points **down**. The scripts use y up and flip it when placing parts.
- Liftarm: length along local z, holes along y. Axles and pins: along x. Gears and bushes: axis z.
- Parts 35185 and 35188 do not have their origin on the axis of rotation. See `ORIGIN` in `gearboxes.py`.

## Gears

- Spacing in L = total teeth / 16. At 2L, pairs must total 32 teeth.
- A diagonal of 1L by 2L (2.236L) nearly fits 36 teeth (2.25L). Both reverse gears rely on this; it is not bench tested.
- Gears at the same position in line always keep the same direction. Reverse needs a triangle of shafts, which is what that diagonal provides.

## Gear selector, measured from library geometry

- The rotary catch (35188) sits 2L from the ring's shaft. Each 90 degrees moves the ring left, neutral, right, neutral, by 0.5L.
- Two catches on one axle, a quarter turn apart, select four gears with one motor.
- At rest one gear is engaged. During a shift, play may let two engage briefly, so cut drive power.

## Parts that misled me

- Cross block 32184: the axle holes are in its **ends**, along its length, not across it.
- 40620 exhaust: its pin is at the origin and the pipe is offset from it.
- One beam hole holds one pin. Two 2L pins meeting in the same 1L beam collide; use a 3L pin through all the layers.

## Checking

- Studio's collision boxes are missing or too small for bushes, pins, driving rings, joiners, 8-tooth gears, and cross blocks. The scripts substitute simple shapes. Look for missing boxes whenever a new part is used.
- Check every part of a full turn. One clash appeared at 45 degrees but not in a check every 10 degrees.
- When two calculations disagree, find out why before trusting either. That is how the scuffing foot was found.

## Walking legs

A foot path that looks flat is not enough. Judge a leg by all of these, for two legs half a turn apart:

1. **Even foot speed while planted.** The first Klann leg varied about 30 to 1, so planted feet would have dragged.
2. **Clearance in mid-swing.** The second attempt nearly touched the floor as it swung forward.
3. **Links that can physically pass.** The third had links running through each other.
4. Then stride, lift, and body bounce.

Both search scripts score the first two. Only the Klann search tests the third; the Jansen layers were solved separately and are recorded in `LINKS` in `bench_legs.py`.
