# Research summary

The short version of what we've learned building Tendra Hand: the big decisions, why we made them, and the lessons worth passing on. The full lab notebook, with every measurement, experiment script and dead end, is the [research log](https://github.com/Danielloka/tendra-hand/blob/dev/research/log.md) on the `dev` branch.

Illustrated pages, written to go on the website: [How the hand works](design/how-the-hand-works.md), [What we chose](design/what-we-chose.md), [Technical note](design/technical-note.md).

## Key decisions

| Decision | Why |
|---|---|
| **Tendon drive with the motors in the forearm** | Keeps the fingers light and slim, like a human hand. The same layout is used by 1X NEO, Tesla's hand and the Shadow Hand. |
| **One motor per joint, pulling both ways** (an antagonistic tendon loop on one spool) | One motor both bends and straightens its joint, so there are no springs to fight and no slack to manage. |
| **Tendons cross each joint exactly on its axis** | If a tendon passes beside a joint, its length changes as the joint bends, so moving one joint drags the next one (coupling). Each 1 mm off the axis costs ~1.7 mm of tendon over a full bend. On the axis, the length stays constant. |
| **Smart servos for V1** (Feetech SCS0009 on one serial bus) | The V0 steppers can't sense their position, so the hand had to be straightened by hand before every start. Servos report where they are, and one cable replaces 32 motor wires. |
| **HLS3606M on the printed forearm** (16 hand + 2 wrist; owner, 2026-12-07) | The SCS0009 cannot measure current, and its fingertip force stays a few newtons. The HLS3606M adds current sensing and several times the torque in a similar body. The simulated V1 model still uses the SCS0009. |
| **Hand firmware 0.5.0 for the HLS3606M** (2026-12-15) | One ramped goal for every servo every 10 ms; calibration in the ESP32's flash; if the PC goes quiet, the hand holds, then relaxes. A joint only takes angle commands once its zero and direction are calibrated, and goals never leave the joint's range. A safety review showed this matters: without it, a wrong direction or a changed speed limit could bend a finger far past its range. |
| **16 servos for 20 joints**: each finger's fingertip joint (DIP) follows its middle joint (PIP) at 0.75× | Real fingers move these two together, and so do Shadow, ORCA, LEAP and Tesla. It saves four motors, their power and forearm space. |
| **A rigid bar, not a tendon, couples the fingertip** | A coupling tendon stretches and goes slack, and the fingertip has no motor of its own to take the slack up. The bar stays within 0.6° of the target ratio over the whole range. |
| **5 mm spools, 6 mm drums** (the first V1 design had 7 mm on the knuckles) | A small spool gives more pull per motor. Fingertip force is the biggest gap to the best hands (~4.7 N for V1 vs 45 N for 1X NEO), so every millimetre of lever counts. |
| **Simulation first** (MuJoCo digital twin of every hand) | Designs, tendon lengths and AI training are checked in the sim before anything is printed. The real hand and the sim share the same joint names, signs and limits. |
| **Train the hand on a simulated arm** (OpenArm's shoulder and elbow) | A hand learns to grasp best with realistic wrist motion. The arm is a stand-in, so the training code doesn't depend on which arm the hand ends up on. |
| **Train on cloud GPUs** (MuJoCo Warp + Brax on Colab) | ~25× faster than the laptop: the first GPU run reached 77 % grasp success in 49 minutes, where the laptop had 7 % after hours. |

## Lessons

- **Count the power and the space before you count the joints.** One motor per joint meant 21 motors, a huge power supply and no room in the forearm for the tendons.
- **A motor that knows where it is is worth paying for.** Open-loop steppers need manual homing and can't tell when something is stuck.
- **When nothing can take up slack, use something stiff.** That's why the fingertip coupling is a bar, not a tendon.
- **Check what your reward really pays for, not what you meant it to.** An early grasp policy learned to hover just below the "success" height, because success ended the episode and with it the points for holding.
- **Smooth control has to be trained in, not filtered out.** A policy that lifts objects but shakes doesn't get calm from a filter on its commands. It needs rewards for being still, penalties on jerky actions and a well-damped arm during training.
- **Export CAD with every joint at zero, and script against the live design.** A posed export made a correct CAD change look wrong.
- **Check that every chip can still be bought, and that a sealed part can still be updated.** Our fingertip's magnetic sensor was discontinued before the first board was ordered, and an interrupted update could have locked a glued fingertip for good. Both were found on paper.
- **A small offset is a big error.** A tendon 1 mm off a joint axis makes ~20° of unwanted motion at a joint with a 5 mm lever.

## How we compare

The full V1 layout (forearm motors, one antagonistic loop per joint, tendons on the joint axes) matches the leading tendon hands. Where we're behind:

| | Tendra V1 (designed) | Aero Hand Open | 1X NEO | Human |
|---|---|---|---|---|
| Fingertip force | ~4.7 N | ~12 N | 45 N | ~80 N |

The forearm now being printed uses Feetech HLS3606M servos on every joint. The September 2026 lever study put that near 13 N stall with a 5 mm spool and a 7.5 mm knuckle drum — still far below 1X. The ~4.7 N in the table is the round number for the earlier SCS0009 design; the same study gives about 3.4 N stall with a 6 mm spool and drum, and about 5.1 N with a 5 mm spool and a 7.5 mm drum. Still to do: braided tendons that stretch far less than fishing line, and soft fingertip pads, which cut the force a grip needs by about 3×.

## Where to read more

- [Roadmap](roadmap.md): where the project is going
- [Research log](https://github.com/Danielloka/tendra-hand/blob/dev/research/log.md): dated notes on every experiment and decision (`dev` branch)
- [AI research](https://github.com/Danielloka/tendra-hand/tree/dev/research/ai): the plan from grasping to understanding tasks (`dev` branch)
- [State-of-the-art hands](https://github.com/Danielloka/tendra-hand/tree/dev/research/references/hands): how 1X, Tesla, Shadow, ORCA, LEAP and others build their hands (`dev` branch)
