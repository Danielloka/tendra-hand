# Research summary

The short version of what we've learned building Tendra Hand: the big decisions, why we made them, and the lessons worth passing on. The full lab notebook, with every measurement, experiment script and dead end, is the [research log](https://github.com/Danielloka/tendra-hand/blob/dev/research/log.md) on the `dev` branch.

## Key decisions

| Decision | Why |
|---|---|
| **Tendon drive with the motors in the forearm** | Keeps the fingers light and slim, like a human hand. The same layout is used by 1X NEO, Tesla's hand and the Shadow Hand. |
| **One motor per joint, pulling both ways** (an antagonistic tendon loop on one spool) | One motor both bends and straightens its joint, so there are no springs to fight and no slack to manage. |
| **Tendons cross each joint exactly on its axis** | If a tendon passes beside a joint, its length changes as the joint bends, so moving one joint drags the next one (coupling). Each 1 mm off the axis costs ~1.7 mm of tendon over a full bend. On the axis, the length stays constant. |
| **Smart servos for V1** (Feetech SCS0009 on one serial bus) | The V0 steppers can't sense their position, so the hand had to be straightened by hand before every start. Servos report where they are, and one cable replaces 32 motor wires. |
| **16 servos for 20 joints**: each finger's fingertip joint (DIP) follows its middle joint (PIP) at 0.75× | Real fingers move these two together, and so do Shadow, ORCA, LEAP and Tesla. It saves four motors, their power and forearm space. |
| **A rigid bar, not a tendon, couples the fingertip** | A coupling tendon stretches and goes slack, and the fingertip has no motor of its own to take the slack up. The bar stays within 0.6° of the target ratio over the whole range. |
| **5 mm spools, 7 mm knuckle drums** | Doubles the pull per motor. Fingertip force is the biggest gap to the best hands (~4.7 N for V1 vs 45 N for 1X NEO), so every millimetre of lever counts. |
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
- **A small offset is a big error.** A tendon 1 mm off a joint axis makes ~20° of unwanted motion at a joint with a 5 mm lever.

## How we compare

The full V1 layout (forearm motors, one antagonistic loop per joint, tendons on the joint axes) matches the leading tendon hands. Where we're behind:

| | Tendra V1 (designed) | Aero Hand Open | 1X NEO | Human |
|---|---|---|---|---|
| Fingertip force | ~4.7 N | ~12 N | 45 N | ~80 N |

Next steps to close the gap: stronger servos with current sensing (Feetech HLS3606M) for the knuckles and thumb, braided tendons that stretch far less than fishing line, and soft fingertip pads, which cut the force a grip needs by about 3×.

## Where to read more

- [Roadmap](roadmap.md): where the project is going
- [Research log](https://github.com/Danielloka/tendra-hand/blob/dev/research/log.md): dated notes on every experiment and decision (`dev` branch)
- [AI research](https://github.com/Danielloka/tendra-hand/tree/dev/research/ai): the plan from grasping to understanding tasks (`dev` branch)
- [State-of-the-art hands](https://github.com/Danielloka/tendra-hand/tree/dev/research/references/hands): how 1X, Tesla, Shadow, ORCA, LEAP and others build their hands (`dev` branch)
