# Design standards

## Units

| Quantity | Unit |
| --- | --- |
| Length in models | LDraw unit (LDU) |
| Length in specifications | Stud (L), with mm where useful |
| Angle | Degrees in documents, radians in code |
| Rotational speed | rpm in documents, rad/s in code |
| Torque | N·m or N·cm, always stated |
| Mass | g |

Nominal conversions:

| Dimension | L | mm | LDU |
| --- | --- | --- | --- |
| Technic hole spacing (stud pitch) | 1 | 8 | 20 |
| Brick height | 1.2 | 9.6 | 24 |
| Plate height | 0.4 | 3.2 | 8 |
| One LDU | 0.05 | 0.4 | 1 |

These are nominal grid dimensions. Real parts are slightly smaller to provide clearance. Brick height is not a whole multiple of hole spacing, so stacked bricks and studless beams do not align automatically.

Axle lengths are given in LEGO units: a 5L axle is nominally 40 mm. Give beam lengths as a number of holes.

## Coordinate systems

### Vehicle frame

Right-handed, in mm or L:

| Axis | Direction | Positive | Positive rotation (right-hand rule) |
| --- | --- | --- | --- |
| X | Longitudinal | Forward | Roll: right side down |
| Y | Lateral | Left | Pitch: nose down |
| Z | Vertical | Up | Yaw: turn left |

Each subsystem specification defines its own origin, normally at a hole centre on its mounting interface. The vehicle origin stays undefined until the transmission architecture is final.

### LDraw frame

LDraw is right-handed with **−Y up**. Models here face LDraw −Z, which gives:

| Vehicle axis | LDraw axis |
| --- | --- |
| +X forward | −Z |
| +Y left | +X |
| +Z up | −Y |

With vehicle coordinates in mm, LDraw coordinates in LDU, and a shared origin:

```text
x_vehicle = -0.4 * z_ldraw
y_vehicle =  0.4 * x_ldraw
z_vehicle = -0.4 * y_ldraw
```

Apart from the 0.4 scale, this is a pure rotation (determinant +1), so it does not mirror parts.

An LDraw part reference has the form:

```text
1 <colour> x y z a b c d e f g h i <file>
```

It places a part-local point `(u, v, w)` at:

```text
x' = a*u + b*v + c*w + x
y' = d*u + e*v + f*w + y
z' = g*u + h*v + i*w + z
```

## Gears and rotation

**Ratio.** The ratio of a gear train is input speed divided by output speed:

```text
i = n_in / n_out = product(driven teeth) / product(driver teeth)
```

`i > 1` is a reduction: slower output with higher torque. Example: an 8-tooth gear driving a 24-tooth gear gives `i = 3`, written 3:1. Count an idler as both driven and driver; it changes direction but not magnitude. Analyze differentials and planetary sets separately, because this formula does not apply to them.

**Direction.** State rotation as clockwise (CW) or counterclockwise (CCW) seen from the input end looking toward the output. For parallel shafts, each external mesh reverses direction. For non-parallel shafts, state each shaft's direction about a named axis.

**Torque.** `T_out = T_in * i * efficiency`. State the efficiency used and mark it `UNVERIFIED:` until it is measured.

**Centre distance.** For standard LEGO spur gears on parallel shafts, nominally:

```text
centre distance in L = (z1 + z2) / 16
```

Example: 8 and 24 teeth give 2 L. If the result does not match an available hole position, document how the spacing is achieved.

**Transmission states.** Tabulate every selector combination, including neutral and invalid ones. Give the engaged gear path, ratio, and output direction. Show that no reachable state engages two ratios at once.

## Degrees of freedom

For each mechanism, state the intended degrees of freedom and the actuator or constraint controlling each one. For planar linkages, check the mobility:

```text
M = 3 * (N - 1) - 2 * J1 - J2
```

`N` is the number of links including ground, `J1` the number of one-degree-of-freedom joints, and `J2` the number of two-degree-of-freedom joints. Count a joint connecting `k` links as `k - 1` joints. The formula can be wrong for special geometries, so confirm with a model or build.

## Clearance

- **Static clearance:** the gap between parts in one fixed position.
- **Dynamic clearance:** the minimum gap over the full range of motion, including gear selection, steering, suspension, and deployment.

Report both for moving subsystems, with the position at which the minimum occurs. Check swept volumes rather than end positions alone. Allow for axle flex, backlash, and joint play, which Studio does not model. No minimum values are set yet; derive them from transmission tests.

## Structure and load paths

- Show how each significant load (motor reaction torque, gear separation, weight, crane loads) travels to the chassis or ground.
- Support shafts on both sides of a loaded gear where possible. Justify cantilevered gears.
- Brace gear housings against separation, which causes teeth to skip.
- Do not rely on friction alone to carry a primary load.
- Identify the expected failure mode: skipped tooth, twisted axle, separated connection, or motor stall.

## Validation levels

Every specification states one level, and every performance claim is limited by it.

| Level | Meaning |
| --- | --- |
| `CONCEPT` | Idea or sketch; buildability unknown |
| `DIGITALLY_VALIDATED` | Modelled with real parts; connections and collisions checked; calculations recorded |
| `PHYSICALLY_TESTED` | Built and tested, with a record in `tests/mechanical/` |

A level applies to one revision. A mechanical change returns the design to the level that has been re-established for the new revision.

## Naming and revisions

- Use lowercase `snake_case` for files and directories.
- Keep the same base name for a model's `.io`, LDraw, and PDF files.
- Use revisions `r01`, `r02`, and so on. Record the revision in the specification and test records, not the filename; Git keeps the earlier files.
