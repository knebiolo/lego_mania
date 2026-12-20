# Roadmap

Phases are ordered by dependency and have no dates. Phases 5 to 7 may be reordered.

| Phase | Scope | Complete when |
| --- | --- | --- |
| 0. Initialization | Structure, standards, templates, schemas | Merged to `main` |
| 1. Inventory and requirements | Record parts and motors owned; set transmission requirements | Gears, axles, and motors are inventoried, and the transmission specification has agreed requirements |
| 2. Transmission | Compare architectures, calculate ratios and states, model, build, test | One design is `PHYSICALLY_TESTED` and its interfaces are registered |
| 3. Chassis and drivetrain | Fix vehicle dimensions, mounting patterns, differentials, and final drive | A rolling chassis runs under power through the transmission |
| 4. Steering and basic control | Steering; controller selection; remote control and safety limits | The vehicle drives, steers, and stops safely on loss of signal |
| 5. Crane and outriggers | Articulated and telescoping assemblies, stability analysis, and [crab walking on the outriggers](../models/outriggers/specification.md) | A rated load is lifted on outriggers without tipping |
| 6. Walking locomotion | Klann and Jansen linkages, starting with bare [leg pairs](../models/locomotion/leg_pairs.md), then the [war walker](../models/locomotion/klann/specification.md) | Measured foot paths are compared with calculations, and a test rig walks |
| 7. Accessories and integration | Interchangeable accessories, coordinated movement | Accessories can be exchanged without changing the chassis |

Engineering tools are built when a phase needs them: gear ratios and state enumeration, LDraw parsing, and bill of materials extraction in phase 2; linkage kinematics and stability in phases 5 and 6.

## Open questions

### Needed before transmission design

Speeds, reverse, shifting, mass, speed, parts, and budget are answered in the [transmission specification](../models/transmission/specification.md#requirements). Still open:

1. Do the selector parts work as the [specification](../models/transmission/specification.md#unverified-assumptions) assumes? Bench test them when the BrickLink order arrives, expected in late December 2026.
2. Do the EV3 sensors work, and are the four reported infrared sensors that type? The motors passed the [hardware check](../robotics/firmware/ev3_hardware_check/README.md).
3. Will remote control use a Bluetooth gamepad or an infrared remote?

### Can wait

4. Will wheels and walking linkages be interchangeable on one chassis, or separate vehicles?
5. What crane payload and reach are required?
6. When should Git LFS be enabled? See the [triggers](architecture.md#git-lfs-recommendation).
