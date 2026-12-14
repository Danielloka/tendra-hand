# What we chose

*December 2026. The technologies we treat as the best in each job, and the ones Tendra is actually built around. “Best” here means best for a human-level hand, from the survey in the research log, not a claim that every lab agrees.*

The hand we can build this year and the hand we think is the long-term best are not the same machine. This page keeps them apart.

## The short list

| Job | What we treat as best | What Tendra uses now | Why this, for now |
|---|---|---|---|
| Where the motors sit | In the forearm, cords to the fingers | Forearm servos, cords through the wrist | Same layout as 1X, Tesla and Shadow. Fingers stay slim. |
| How a joint is driven | One motor, a cord each way, cord on the joint pin | That scheme, on every powered joint | Can close and open. No spring to fight. Joints stay independent if the cord hits the pin. |
| The motor itself | A low-ratio motor you can push back, with current sensing (1X uses about 5:1 to 15:1) | Feetech **HLS3606M** on all 16 hand joints and both wrist joints | It reports position and current, fits a small bay, and Aero Hand Open has already run it on tendons. A true low-ratio joint is a later experiment, on one knuckle. |
| Fingertip joint | Coupled to the joint behind it | A rigid bar, tip ≈ 0.75 × middle joint. Thumb tip stays independent. | Saves four motors, their heat and their forearm slots. The bar does not go slack. |
| Opening the joint | An opposing cord on the same spool | Opposing cord | Tesla’s hand uses a spring to reopen. A cord can push the joint back open under load. |
| Cord material | Braided UHMWPE (Spectra / Dyneema), in a slippery sheath | PTFE tubes in the CAD. V0 still has 0.4 mm nylon. Braided line is the cord we will fit. | Nylon stretches several percent. Braid at a modest load stretches about 1%. |
| Joint bearings | Steel pin or a small bearing. Rolling-contact joints were tried elsewhere and set aside. | Pin joints. Bearings where the load is high (thumb base, wrist). | A rolling joint can walk out of place. A pin stays put. |
| Keeping cords tight | A ratchet spool you can click by hand | Ratchet spool on each hand servo (ORCA’s idea). Screw sliders on the four wrist cords. | A ratchet on the wrist spool would have needed a larger drum and would have given away torque. |
| Wrist | Small, hollow, cords through the middle | 2 degrees of freedom, cable drive, 2:1 tackles, both motors in the servo bay | The geared wrist was too bulky to work around. This one is sized to sit close to the palm. |
| Touch | A fingertip sensor on every finger, then a camera in the palm | Five magnetic taxels per fingertip, designed: MLX90393 chips under magnets in silicone | Flagship hands all have touch. Magnetic skin is small enough to print into the tip we already have. |
| Learning | Teleoperation data, then policies (ACT, diffusion, later a vision-language-action model) | Grasp practice in MuJoCo first, on a stand-in arm, trained on a cloud GPU | The hand is not built, so the first skill has to be learned in simulation. The real-hand data pipeline comes when there is a real hand. |
| What the computer commands | Joint angles, not motor steps | Radians on the PC, steps and servo ticks only inside the ESP32 | The same names, signs and limits in simulation and on the robot. |

The earlier V1 model in simulation still uses Feetech SCS0009 servos. That was the right motor when the goal was “a servo that knows its angle, on one cable.” It cannot measure current, and the fingertip force it can make is a few newtons. The forearm we are printing replaces all of them with the HLS3606M.

## Strength is the gap

Smoothness and sensing have a path we can walk with firmware, braid and a printed fingertip. Strength does not. A human tip pinch is about 50–80 N. 1X NEO is published around 45 N. Our calculated stall force for the SCS0009 design is about 3.4 N. The same lever study, with an HLS3606M, a 5 mm spool and a 7.5 mm knuckle drum, comes out around 13 N. Aero Hand Open, an open tendon hand on similar servos, is around 12 N.

![Fingertip force of a human hand, 1X NEO, Sharpa, Aero and two Tendra estimates](../../media/diagrams/2026-12-13-force-gap.svg)

Thirteen newtons is a real step up from three, and it is still a long way from a jar lid. Soft pads help: they cut the pinch force a grip needs by something like 3×, which is the cheapest strength we can add. The rest is motor torque, lever length, and cord that does not stretch the force away. At full HLS stall the cord tension is high enough that the design caps torque at about 75% while the line is 0.4 mm.

These Tendra figures are arithmetic from torque and lever arms, checked against datasheets in September 2026. They are not a measurement of a built finger.

## What we tried and left behind

- **A fifth thumb joint.** Added, then removed. Four thumb joints already cover rotation, base bend, middle bend and tip.
- **A coupling cord for the fingertip.** It stretches, and nothing retensions it. The bar replaced it.
- **Return springs** to open the fingers. They steal force from the closing stroke.
- **A geared wrist** in the joint itself. It worked on paper and made the forearm top about 80 × 87 mm. Too wide to reach past. The cable wrist replaced it in December 2026.
- **Open-loop steppers as the V1 motor.** The V0 hand uses 28BYJ-48 steppers. They are cheap and they cannot tell you where they are, or when a finger is stuck. Every session started by straightening the joints by hand. That lesson is why V1 is servos.
- **One motor per joint with no coupling**, including four fingertip servos. Twenty-one motors did not fit, and the power supply became the project.

## Lessons worth keeping

**Count the power and the space before you count the joints.** A degree of freedom is cheap in a kinematic sketch and expensive in the forearm.

**A motor that knows its angle is worth paying for.** Position feedback removed a ritual (straighten the hand, then power it) and made stall detection possible.

**If nothing can take up slack, use something stiff.** That is the fingertip bar.

**A small miss at the pin is a large miss at the finger.** Route cords on the axis, or budget the coupling as a real error.

**Read the reward the learner actually gets.** An early grasp policy learned to hover just under the height that counted as success, because success ended the episode and ended the points for holding on.

**Smooth motion has to be trained.** Filtering a shaky policy’s commands did not make it calm. The training had to pay it for being still.

**Export the CAD with every joint at zero.** A posed export made a correct change look wrong.

## What is still a choice

The HLS forearm, the cable wrist and the magnetic fingertip are chosen and drawn. They are not proven on a running hand. The open mechanical questions are practical ones: measure the real HLS mounting holes before trusting the drawing, print the fan of sheaths and see which tubes touch, and put a torque limit in firmware for the two wrist servos (the design assumes about 55% there, and about 75% on a hand joint with 0.4 mm line).

The longer bet, a backdrivable motor you can push with a finger the way you can push against 1X’s tendons, stays a single test joint. We want to feel that on one knuckle before redesigning the bay around it.

More of the mechanism is in [How the hand works](how-the-hand-works.md). The same material as a short paper is the [technical note](technical-note.md).
