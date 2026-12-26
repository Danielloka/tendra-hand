# Tendra Hand

**Cook a meal. Fold the laundry. Pick up a tool and use it.**

**The goal is a robot that can do what people do, just as well.** Not only pick things up, but understand a task and carry it out. Tendra Hand is the first step, and it starts with the hardest part: the hand.

![Tendra Hand lying across the picture in a dark studio, seen from the back: white forearm, the white cover on the back of the hand and black fingertips.](media/screenshots/2026-12-26-tendra-hand-studio-main.jpg)

[**tendrahand.com**](https://tendrahand.com) · [Docs](https://docs.tendrahand.com) · [Waitlist](https://tendrahand.com/waitlist) · [Run it in simulation](#move-it-yourself-in-two-minutes)

## Why start with the hand?

Almost everything useful we do goes through our hands. Cracking an egg, turning a key, holding a knife. Kitchens, tools and doors are all shaped for them. Most robots today do one job over and over in a factory; a home is a little new every time, and a simple two-claw gripper can't handle it.

So we build a hand like ours first, then give it senses, then teach it. And we share *everything*: the 3D design, the code, the simulation, and the ideas that didn't work.

## The road from a hand to a helper

1. **A hand as capable as ours.** *We are here.*
2. **Senses.** Touch in the fingertips and eyes on the world.
3. **Learned skills.** From practice and from people: pouring, cutting, folding, using tools.
4. **Understanding tasks.** Ask in plain words, and it plans the steps.
5. **At work in a real home.** Two arms and two hands, helping safely around people.

Every step takes many versions: build, test, learn, build a better one. The detailed plan is in the [roadmap](docs/roadmap.md).

## The hand today

| Shell turned to glass | Taken apart |
|---|---|
| ![Tendra Hand with a see-through shell: black motors in the forearm and a bundle of blue tendons in clear tubes running through the wrist to the fingers.](media/screenshots/2026-12-26-tendra-hand-studio-glass.jpg) | ![Tendra Hand taken apart in a dark studio, seen from the back: finger segments, palm with its cover lifted off, wrist and forearm with the motors beside it, held together by blue tendons.](media/screenshots/2026-12-26-tendra-hand-studio-apart.jpg) |

| | |
|---|---|
| **20 joints** | Four in each finger, and four in a thumb that swings across the palm |
| **16 smart motors** | All in the forearm, where your muscles are too. None in the fingers |
| **32 tendons** | Two per motor, each in its own low-friction tube: one closes, one opens |
| **94 N** | Peak pull on a single tendon, like lifting 9 kg (calculated) |
| **0.2 s** | For a finger joint to close all the way (calculated, no load) |
| **0 motors in the fingers** | They stay slim and light |
| **45 cm** | From fingertip to elbow, about the size of a person's arm |
| **3D-printed** | Designed for an ordinary 3D printer |

> **Status (December 2026):** a first prototype (thumb and index finger) is built. The full hand above is designed and moves in simulation, but is **not built yet**; that comes next, together with new firmware. It is the current version, not the final one.

## How it works

![Close-up of the see-through forearm: two columns of motors with spools, and tendons gathering into one bundle towards the wrist.](media/screenshots/2026-12-26-tendra-hand-studio-forearm.jpg)

- **Tendons.** Each motor winds one closed loop of cord. Turn one way and the joint bends; turn the other way and it straightens.
- **Fingers.** Knuckle sideways, knuckle, middle joint and fingertip. The fingertip follows the middle joint, much like yours does.
- **Motors.** Feetech HLS3606M servos that report their position, load, current and temperature.
- **Brain.** A PC does the thinking (Python, simulation, AI). An ESP32-S3 moves the motors.

```
PC (Python, MuJoCo, AI)  ──USB-C──▶  ESP32-S3  ──▶  16 servos  ──▶  tendons  ──▶  20 joints
```

All the numbers: [specifications](https://docs.tendrahand.com/specs).

## Move it yourself, in two minutes

No hardware and no graphics card needed. With [uv](https://docs.astral.sh/uv/) installed:

```bash
git clone https://github.com/Danielloka/tendra-hand.git
cd tendra-hand
uv sync
uv run python sim/view.py      # the full hand, one slider per motor
uv run python sim/teleop.py    # hold your hand up to a webcam, and it copies you
```

## Servo partner: Feetech

<img src="media/photos/2026-12-14-feetech-hls3606m-servo.jpg" width="320" alt="A black and red Feetech HLS3606M servo with its output shaft on top and a thin cable.">

Tendra Hand is built around the **[Feetech HLS3606M](https://www.feetechrc.com/720955)**, and Feetech is sponsoring the servos for the full hand. Thank you, Feetech!

It is small enough that 16 fit in a forearm, and its **constant-current (force) mode** lets a finger grip with a set force instead of only going to a position. That is what you want when the next thing to hold might be an egg or a hammer.

The full parts list is in [`hardware/BOM.md`](hardware/BOM.md).

<sub>Product photo: Feetech. It is not covered by the project's CC BY 4.0 media licence.</sub>

## What's in here

| Folder | Contents |
|---|---|
| [`hardware/`](hardware/) | The complete hand in 3D, CAD, print files, electronics and the parts list |
| [`firmware/`](firmware/) | ESP32-S3 firmware (PlatformIO): servo bench test and fingertip sensors |
| [`sim/`](sim/) | MuJoCo simulation of the full hand, left and right, and webcam control |
| [`software/`](software/) | PC-side Python: hand API, control, calibration, AI |
| [`docs/`](docs/) | Roadmap, guides and a [summary of the research](docs/research.md) |
| [`website/`](website/) | Project website source |
| [`archive/`](archive/) | The first prototype and older code, kept for reference |
| [`media/`](media/) | Photos, videos, screenshots and diagrams of the project, with a catalog |

- The complete hand as 3D files: [`hardware/robot_description/v1_export/`](hardware/robot_description/v1_export/)
- Decisions and lessons: [`docs/research.md`](docs/research.md)

A complete print package and assembly guide come after the first hand is built and tested, so you get instructions that work.

## Join in

Ideas, questions and sharp criticism are all welcome: open an issue. Want a hand of your own, as parts or ready-built? [Get on the waitlist](https://tendrahand.com/waitlist).

## License

Tendra Hand is open source, with a license suited to each kind of work:

| What | License | File |
|---|---|---|
| Software: firmware, Python, simulation, AI code and models | [Apache-2.0](https://www.apache.org/licenses/LICENSE-2.0) | [`LICENSE`](LICENSE) |
| Hardware: CAD, print files, electronics, robot description (`hardware/`) | [CERN-OHL-S-2.0](https://ohwr.org/cern_ohl_s_v1.txt) | [`hardware/LICENSE`](hardware/LICENSE) |
| Documentation and research (`docs/`, `research/` on `dev`, website content) | [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) | [`docs/LICENSE`](docs/LICENSE) |

In short: you may use, build, modify and sell Tendra Hand. If you distribute a modified *hardware* design, you must share its design files under the same license. Please credit the project.
