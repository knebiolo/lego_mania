# Interface standards

An interface is any place where two subsystems exchange force, motion, power, or data, or share space. This document defines how to describe one. **It does not yet fix any dimension or mounting pattern**; those wait for the transmission architecture.

## Describing an interface

Give each interface an ID of the form `<SUBSYSTEM>-<TYPE>-<NN>`, for example `TRANSMISSION-ROT-01`. The subsystem providing the interface owns the definition; other subsystems refer to it by ID.

Types: `STR` structural, `MOT` motor mount, `ROT` rotary power, `ENV` envelope, `ELE` electrical or data.

Positions use the axes in [design_standards.md](design_standards.md#coordinate-systems).

### Structural mounting (`STR`)

- Hole positions and hole axis direction, in L from the subsystem origin
- Connector type (pin, axle, or pin with friction) and quantity
- Loads and moments carried, and their direction
- Assembly and removal access

### Motor mounting (`MOT`)

- Motor model, verified against the physical motor
- Mounting hole positions and output shaft position
- How reaction torque is carried; the output axle must not be the only restraint
- Cable exit and clearance
- Whether the motor can be replaced without dismantling the subsystem

### Rotary power (`ROT`)

- Shaft position, axis, and engagement length in L
- Connection type
- Direction of rotation and speed range
- Expected and maximum torque, with validation level
- Permitted axial movement and misalignment

### Envelope (`ENV`)

- Bounding box in L, stationary and over the full range of motion
- Keep-out zones for moving parts, cables, and hands
- Minimum static and dynamic clearance to neighbours

### Electrical and data (`ELE`)

- Connector and cable length
- Signals, described independently of protocol until hardware is selected
- Behaviour when the connection is lost

## Changing an interface

1. Update the owning specification and its revision.
2. List the affected subsystems.
3. Obtain authorization before modifying those subsystems.
4. Repeat any digital or physical validation that relied on the old interface.

## Register

No interfaces are defined yet.

| ID | Owner | Used by | Level | Specification |
| --- | --- | --- | --- | --- |

## Open until the transmission architecture is final

- Vehicle origin, wheelbase, track width, and overall envelope
- Transmission housing envelope and structural mounting pattern
- Input and output shaft positions
- Motor type, quantity, and mounting pattern
- Accessory mounting pattern
- Minimum clearance values
