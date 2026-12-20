# lego_mania
Repo of Stud.io files and Lego Robotics Experiments

The long-term goal is a modular, motorized LEGO Technic vehicle with increasingly complex mechanical and robotic subsystems. The **transmission** is the first development priority; see the [roadmap](docs/roadmap.md).

**Status:** repository initialized; transmission requirements drafted; EV3 motors tested and a bench shift controller drafted. Digital models exist, none built yet: [three-speed and four-speed gearboxes](models/transmission/specification.md#modelled-designs), a crab-walk test rig, [Klann and Jansen leg pairs](models/locomotion/leg_pairs.md), and an eight-legged [war walker](models/locomotion/klann/specification.md) that is on hold.

## Layout

| Path | Contents |
| --- | --- |
| [docs/](docs/) | Architecture, standards, and roadmap |
| [models/](models/) | One directory per mechanical subsystem, plus `integrated_vehicle` |
| [parts/](parts/README.md) | Parts inventory, procurement list, and bills of materials |
| [robotics/](robotics/) | Firmware, controllers, sensors, actuators, communications, simulations |
| [tools/](tools/) | Python engineering tools: LDraw, kinematics, inventory |
| [tests/](tests/) | Mechanical test records and robotics tests |
| [templates/](templates/) | Subsystem specification, mechanical test, and bill of materials |

Empty directories hold a `.gitkeep`; delete it when adding the first real file.

## Documentation

- [Architecture](docs/architecture.md): subsystems, robotics layers, file formats, Git LFS recommendation
- [Design standards](docs/design_standards.md): units, axes, gear and linkage conventions, validation levels
- [Interface standards](docs/interface_standards.md): how subsystems connect, and which dimensions are still open
- [Roadmap](docs/roadmap.md): phases, exit criteria, open questions
- [AGENTS.md](AGENTS.md): development rules for AI agents and human contributors

## Starting a subsystem

1. Copy [templates/subsystem_specification.md](templates/subsystem_specification.md) to `models/<subsystem>/specification.md` and fill it in.
2. Build the model in BrickLink Studio. Save the `.io` file and an LDraw export (`.ldr` or `.mpd`) with the same base name.
3. Copy [templates/bill_of_materials.csv](templates/bill_of_materials.csv) to `parts/bills_of_materials/<subsystem>.csv`.
4. Record each physical test in `tests/mechanical/` using [templates/mechanical_test.md](templates/mechanical_test.md).
