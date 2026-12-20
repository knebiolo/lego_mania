# Roadmap

Phases are ordered by dependency and have no dates. Phases 5 to 7 may be reordered.

| Phase | Scope | Complete when |
| --- | --- | --- |
| 0. Initialization | Structure, standards, templates, schemas | Merged to `main` |
| 1. Inventory and requirements | Record parts and motors owned; set transmission requirements | Gears, axles, and motors are inventoried, and the transmission specification has agreed requirements |
| 2. Transmission | Compare architectures, calculate ratios and states, model, build, test | One design is `PHYSICALLY_TESTED` and its interfaces are registered |
| 3. Chassis and drivetrain | Fix vehicle dimensions, mounting patterns, differentials, and final drive | A rolling chassis runs under power through the transmission |
| 4. Steering and basic control | Steering; controller selection; remote control and safety limits | The vehicle drives, steers, and stops safely on loss of signal |
| 5. Crane and outriggers | Articulated and telescoping assemblies, stability analysis | A rated load is lifted on outriggers without tipping |
| 6. Walking locomotion | Klann and Jansen linkages, then crab walking | Measured foot paths are compared with calculations, and a test rig walks |
| 7. Accessories and integration | Interchangeable accessories, coordinated movement | Accessories can be exchanged without changing the chassis |

Engineering tools are built when a phase needs them: gear ratios and state enumeration, LDraw parsing, and bill of materials extraction in phase 2; linkage kinematics and stability in phases 5 and 6.

## Open questions

### Needed before transmission design

1. Which gears, axles, clutch and selector parts, and motors are available?
2. How many forward speeds are needed, and is reverse mechanical or by motor reversal?
3. Is shifting manual, motorized, or both? Must it shift under load?
4. What are the target vehicle mass and speed?
5. Are only genuine LEGO parts permitted, or also compatible and custom parts?
6. What is the parts budget?

### Can wait

7. Will wheels and walking linkages be interchangeable on one chassis, or separate vehicles?
8. Which hub or microcontroller, and which programming environment?
9. What crane payload and reach are required?
10. When should Git LFS be enabled? See the [triggers](architecture.md#git-lfs-recommendation).
