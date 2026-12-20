# EV3 shift controller

Homes the two gear selectors, then shifts sequentially through N-1-2-3-4 from the brick's buttons. Remote control is not included yet.

**Status:** bench prototype. Homing and shifting up and down worked on bare motors on 2026-12-19, as reported by the owner. The selector angles in `main.py` are UNVERIFIED. Do not connect a gearbox until they have been measured with the real rotary catch, driving ring, and clutch gears.

## Wiring

Connect everything before turning the brick on.

| Port | Device |
| --- | --- |
| A | Large Motor: drive |
| B | Medium Motor: stage 1 selector |
| C | Large Motor: stage 2 selector |
| S1 | Touch sensor: stage 1 home |
| S2 | Touch sensor: stage 2 home |

## Bare-motor test

1. Open this folder by itself in VS Code and press F5.
2. The stage 1 motor turns slowly. Within 6 seconds, press the S1 touch sensor to simulate the home switch, then release it.
3. Do the same for stage 2 with S2. The brick beeps when homing is complete.
4. Press up and down to shift, and center to start or stop the drive motor. The back button ends the program.

## Behaviour

- The drive motor stays off during homing and slows during each shift.
- Between 2nd and 3rd, stage 1 goes to neutral while stage 2 changes.
- If a selector does not home or reach its position in time, all motors stop and the light turns red.

Software does not replace the mechanical interlock required between the stage 2 rings.
