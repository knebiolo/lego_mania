# Tractor electronics: layout study r00

| Item | Value |
| --- | --- |
| Status | Layout study: no mounts, no shift motor, no cables as parts |
| Validation | Digital only: no collisions in four poses (straight, full lock both ways, full bump) |
| LDraw model | [tractor_electronics.ldr](tractor_electronics.ldr), the tractor, the W16 and the electronics |
| Script | `python tools/ldraw/electronics.py` |

This is where the motors, the EV3 brick, the receiver and the battery box fit on the tractor with the W16. It is not a design yet, and it has no bill of materials.

## Choices (Kevin, 2026-12-20 and 21)

- **EV3 brick:** lies flat and screen-up across the cab, under a lift-off roof, so the buttons can be reached. It runs only the shifting: an EV3 Medium Motor and a touch sensor (not yet placed).
- **Remote control:** Power Functions, with one IR receiver on a rechargeable battery box behind the cab. The receiver runs two things:
  - **Drive:** a PF XL motor. Kevin's is a clone and is on/off only. It drives the gearbox input through a 40T and a 24T, so the input turns 1.67 times faster than the motor.
  - **Steering:** a PF M motor and a worm, which drives a 24T clutch gear on a vertical axle into the steering input. That is 24 to 1. The worm holds the wheels when the motor stops; the clutch gear slips at full lock.
- **W16:** not powered for now, because steering comes first. A chain sprocket on the right crank is ready for a motor later.
- **Cables:** they leave the cab by the windows. They are not modelled as parts; the script estimates each one's length along a route:

| Cable | Estimate | Needs |
| --- | --- | --- |
| Drive motor to receiver | 12 cm | its own lead |
| Steering motor to receiver | 42 cm | its lead and a 50 cm extension (8871) |

## Unverified

- UNVERIFIED: a PF motor's own lead is about 20 cm. Verify by measuring Kevin's M motor and XL clone.
- UNVERIFIED: the worm and the 24T clutch gear mesh at 2L between their axles. Verify by building them.
- UNVERIFIED: 24 to 1 steers fast enough. The [front axle](../steering/front_axle.md) needs 0.12 input turns each way, so the motor turns about 3 times from straight to full lock (0.12 x 24). Verify on the remote.
- UNVERIFIED: Kevin's XL clone is the size of the genuine 58121. Verify by measuring it.
