# Project state

Last updated 2026-12-19.

**Nothing modelled has been built, and none of the models has been confirmed as checked in Studio by an AI.** Every design is at level `CONCEPT`. Only the EV3 motors have been tested physically.

| Area | State | Where |
| --- | --- | --- |
| Klann and Jansen leg pairs | **Current focus.** Modelled; ready to build and bench test | [leg_pairs.md](../../models/locomotion/leg_pairs.md) |
| Three-speed and four-speed gearboxes, mechanical reverse | Modelled; parts on order | [transmission specification](../../models/transmission/specification.md) |
| War walker (eight legs, scorpion tail) | **On hold.** Looks approved, legs flawed | [walker specification](../../models/locomotion/klann/specification.md) |
| Outrigger crab-walk rig | Modelled; set aside in favor of walking legs | [outrigger specification](../../models/outriggers/specification.md) |
| EV3 hardware check | Run; all motors work | [ev3_hardware_check](../../robotics/firmware/ev3_hardware_check/README.md) |
| EV3 shift controller | Homing and shifting worked on bare motors. **Written for an older gearbox layout** | [ev3_shift_controller](../../robotics/firmware/ev3_shift_controller/README.md) |

## Next steps

1. Kevin opens the leg pairs in Studio, then builds and bench tests one. The Klann was recommended first.
2. Rebuild the war walker around the leg that works, keeping its style.
3. When the BrickLink order arrives (expected late December 2026), bench test the driving ring and rotary catch, above all whether two gears can engage at once during a shift.
4. Design a mechanical stop for the gear selector. On the three-speed, one step past 3rd is reverse.
5. Rewrite the shift controller for the chosen gearbox. The three-speed was recommended first.

## Open questions

- Infrared remote or Bluetooth gamepad. Kevin would need to buy a gamepad.
- Whether the four sensors reported as infrared are really ultrasonic.
- Motor for the walker: none is modelled, and whether one EV3 Large Motor can drive eight legs is unknown.
- Which gearbox and which leg to build: recommendations were given, but Kevin has not chosen.
