# Tendra Hand

**An open-source, tendon-driven, 3D-printed robotic hand, built to match the dexterity of a human hand.**

**The ultimate goal:** a robot that can do what humans do (cook, do chores, use tools) just as well as a person. Not only picking things up, but understanding a task and carrying it out. The hand is the focus, because almost everything useful people do goes through their hands, and it is the hardest part to get right.

Tendra Hand starts there: a hardware + software project to build a humanoid robotic hand with the same degrees of freedom as a human hand, then the senses and AI to use it for real tasks, and to share *everything* openly: CAD files, printable parts, firmware, control software, simulation, AI models and research notes.

| The hand that is built | The hand being designed |
|---|---|
| ![The whole thumb and index prototype from above, from fingertips to the motor column and its cables.](media/photos/2026-09-29-v0-prototype-full-length.jpg) | ![The white five-finger Tendra Hand V1 in simulation, palm forward, fingers slightly curled and the thumb swung out.](media/screenshots/2026-10-19-v1-hand-render.png) |
| **V0**, on the bench: thumb, index, tendons and the stepper column. | **V1** in simulation: five fingers, 20 joints, motors in the forearm. |

> **Status (December 2026)**  
> - **V0** (thumb + index, 8 stepper joints): prototype built; focus is smooth motion and digital twin.  
> - **V1** (full 5-finger hand, 20 joints / 16 smart servos): **designed and simulated**. Physical build is in progress.  
> - Full build guide, BOM, and ready-to-print package will be published after the first successful V1 assembly and basic characterisation.  
> See the [roadmap](docs/roadmap.md) for phases and “done when” criteria.

## How it works

```
┌──────────────────────────┐   USB-C (serial)   ┌───────────────────────┐        ┌──────────────┐
│ PC (Python)              │ ─────────────────▶ │ ESP32-S3              │ ─────▶ │ Motors       │
│ • high-level control     │    joint targets   │ • low-level motor     │        │ → tendons    │
│ • AI / learning          │ ◀───────────────── │   control (firmware)  │        │ → joints     │
│ • MuJoCo digital twin    │    joint states    │ • hardware abstraction│        └──────────────┘
└──────────────────────────┘                    └───────────────────────┘
```

- **Mechanics:** PLA/PETG printed skeleton (TPU fingertip pads planned). Each joint is pulled both ways by a tendon loop on its own motor.
- **Actuators:** 28BYJ-48 steppers + ULN2003 drivers (V0). The simulated V1 model uses Feetech **SCS0009** servos. The forearm now being printed uses Feetech **HLS3606M** servos (16 in the hand, 2 in the wrist), which add current sensing.
- **Controller:** ESP32-S3, firmware built with PlatformIO.
- **Simulation:** [MuJoCo](https://mujoco.org/), with a digital twin that mirrors and can drive the real hand.

### Current prototype: 8 DOF (V0)

| Finger | Joints |
|---|---|
| Index | MCP side-to-side, MCP bend, PIP, DIP |
| Thumb | base rotation, CMC bend, MCP, IP |

V1 adds the remaining three fingers and uses 16 smart servos (DIPs are mechanically coupled to the PIPs).

## Servo partner: Feetech

<img src="media/photos/2026-12-14-feetech-hls3606m-servo.jpg" width="320" alt="A black and red Feetech HLS3606M servo with its output shaft on top and a thin cable.">

Tendra Hand V1 is built around the **[Feetech HLS3606M](https://www.feetechrc.com/720955)**, and Feetech is sponsoring the servos for the full hand. Thank you, Feetech!

It is an amazing motor for a tendon-driven hand. It is small enough that 16 of them fit in a forearm, and its **constant-current (force) mode** lets a finger grip with a set force instead of only going to a position, so it can hold an egg as well as a tool. A magnetic encoder gives a precise position, and every servo reports its position, load, current and temperature over one shared data cable. That is exactly what a hand that has to learn to feel what it holds needs.

Want to build your own? Get the servos from [Feetech](https://www.feetechrc.com/720955) (single-shaft HL-3606-C001); the full parts list is in [`hardware/BOM.md`](hardware/BOM.md).

<sub>Product photo: Feetech. It is not covered by the project's CC BY 4.0 media licence.</sub>

## Repository layout

| Folder | Contents |
|---|---|
| [`hardware/`](hardware/) | CAD (Fusion 360 + STEP), print files, electronics, robot description (URDF) |
| [`firmware/`](firmware/) | ESP32-S3 firmware (PlatformIO) |
| [`sim/`](sim/) | MuJoCo models, model converter, digital twin |
| [`software/`](software/) | PC-side Python: hand API, control, calibration, AI |
| [`docs/`](docs/) | Roadmap, guides and a [summary of the research](docs/research.md) |
| [`website/`](website/) | Project website source |
| [`media/`](media/) | Photos, videos, screenshots and diagrams of the project, with a catalog |

## Getting started

The simulation and digital-twin software are the most mature parts today:

```bash
uv sync
uv run python sim/view.py --v1          # full V1 hand in MuJoCo
uv run python sim/twin.py --fake        # digital twin (software ESP32)
```

- Robot model: [`hardware/robot_description/`](hardware/robot_description/)
- Plan: [`docs/roadmap.md`](docs/roadmap.md)
- Key decisions and lessons: [`docs/research.md`](docs/research.md)
- Illustrated design notes: [how the hand works](docs/design/how-the-hand-works.md), [what we chose](docs/design/what-we-chose.md), [technical note](docs/design/technical-note.md)

**Physical build:** V1 assembly is in progress. A complete build guide, bill of materials, and print package will be added once the first hand is successfully assembled and characterised. Until then, the CAD and simulation are the primary references.

## Branches

- **`main`** (this branch): the clean, public project: hardware, firmware, software, simulation, docs and the website.
- **[`dev`](https://github.com/Danielloka/tendra-hand/tree/dev/)**: the working branch with everything, including the full [research log](https://github.com/Danielloka/tendra-hand/blob/dev/research/log.md), experiments, AI research notes, cloud design studies (`cloud-claude/`) and internal tools. New work happens there and is copied to `main` when it's ready.

## Contributing

The project is in an early stage. Ideas, issues and questions are welcome — open an issue on GitHub. A fuller contribution guide will appear together with the V1 build documentation.

## License

Tendra Hand is open source, with a license suited to each kind of work:

| What | License | File |
|---|---|---|
| Software: firmware, Python, simulation, AI code and models | [Apache-2.0](https://www.apache.org/licenses/LICENSE-2.0) | [`LICENSE`](LICENSE) |
| Hardware: CAD, print files, electronics, robot description (`hardware/`) | [CERN-OHL-S-2.0](https://ohwr.org/cern_ohl_s_v1.txt) | [`hardware/LICENSE`](hardware/LICENSE) |
| Documentation and research (`docs/`, `research/` on `dev`, website content) | [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) | [`docs/LICENSE`](docs/LICENSE) |

In short: you may use, build, modify and sell Tendra Hand. If you distribute a modified *hardware* design, you must share its design files under the same license. Please credit the project.
