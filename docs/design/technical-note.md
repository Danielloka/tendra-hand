# Tendra Hand: a tendon-driven open hand with forearm actuators

**Project note, 13 December 2026.**  
This is a design note in the shape of a short paper, written so it can sit on the project website. It is not peer-reviewed. Force figures for Tendra are calculated. The full hand has not been assembled or bench-tested. Sources for other hands are the project’s September 2026 survey unless a later entry says otherwise.

## Abstract

We describe Tendra Hand, an open-source robotic hand with 20 joints, matching the usual count for a human hand, driven by tendons from servos in the forearm. Sixteen hand servos and two wrist servos are specified as Feetech HLS3606M units. Each powered finger joint is an antagonistic pair on one spool, routed across the joint axis so that joint motion does not couple into tendon length. The distal joint of each finger is coupled to the proximal interphalangeal joint by a rigid bar at a ratio of about 0.75. The wrist is a 2-degree-of-freedom cable differential with a 2:1 tackle. A five-taxel magnetic fingertip is designed and not yet built. In simulation, a grasp policy trained on a cloud GPU reached 77% success in 49 minutes, against 7% after hours on a laptop. The dominant gap to leading humanoid hands is fingertip force: a few newtons in the earlier servo design, on the order of 13 N in the HLS lever study, against about 45 N for 1X NEO and about 50–80 N for a human tip pinch.

## 1. Why the hand

Everyday work goes through the hand: tools, cloth, food, doors. A robot that does those jobs as well as a person needs a hand with human degrees of freedom, enough force to hold, enough compliance to avoid breaking what it holds, and a sense of touch. Tendra starts with the hand, on a fixed two-arm station, and treats the arm and the body as later problems. Everything needed to build and study the hand is released under open licenses (Apache-2.0 for code, CERN-OHL-S-2.0 for hardware, CC BY 4.0 for this text).

## 2. Related hands

Three families matter for this design.

**Forearm tendons, high force.** The Shadow Dexterous Hand uses 20 motors in the forearm and 40 Spectra tendons, one agonist–antagonist pair per joint. 1X NEO (2026) uses forearm motors, low gear ratios (about 5:1 to 15:1), current-based force control and tactile skin, with published fingertip force around 45 N. Tesla’s Optimus hand and Xiaomi’s hand use the same broad layout: motors off the finger, cords through the wrist. A Halodi patent (WO2018149499A1) already shows two opposite-wound cables per joint on one motor.

**Open tendon hands we can read.** ORCA (ETH, 2025, arXiv:2504.04259) is the closest published design: tendons, a coupled fingertip, ratchet spools, cords that touch only metal and PTFE, and a reported life above 10,000 cycles. Its line is 0.4 mm braided nylon. Aero Hand Open shows that the HLS-class Feetech servo can drive a tendon finger, with fingertip force around 12 N. RUKA’s measured pinch is about 2.7 N. LEAP Hand (CMU) puts Dynamixel servos in the joints instead, which makes position sensing trivial and the finger bulky. LEAP’s later versions couple the fingertip.

**What we do not copy.** Rolling-contact finger joints promise low friction and then have to be kept from walking apart. A Tesla patent path explored them and they were dropped. We keep pin joints. Return springs, used to reopen some Optimus joints, consume closing force. We keep a second tendon strand.

## 3. Mechanical design

### 3.1 Joints

Four fingers have metacarpophalangeal abduction and flexion, a proximal interphalangeal joint, and a distal joint. The thumb has carpometacarpal rotation and flexion, metacarpophalangeal flexion, and an independent interphalangeal joint. Positive angles close the hand. Zero is the straight pose.

The distal finger joint has no servo. A bar on the side of the finger, with pins about 3.5 mm and 4.5 mm from the two axes, makes the tip bend about 0.75 times the middle joint, within 0.6° from −5° to 95° in the linkage model. The thumb interphalangeal joint remains independently actuated, because thumb opposition is where independent tip motion earns its motor.

### 3.2 Tendons

Each servo joint is one antagonistic loop on a drum on the child link and a spool of 5 mm radius on the servo. Knuckle drums are 7 mm (7.5 mm on thumb rotation in the earlier model); other drums are 6 mm. The ratio of drum radius to spool radius is the transmission gain, so a larger knuckle drum is free fingertip force until the cord or the printed drum fails.

Pass-through strands cross each joint on its axis. Off-axis error of 1 mm costs about 1.7 mm of tendon length over a full bend. Sheaths are PTFE, bend radius at least 15 mm, one sheath per strand, stopped under the knuckle so the free cord inside the finger is short.

Hand spools are an ORCA-style ratchet (30 teeth, about 4° per click) so pretension is a manual click, not a floating idler. The wrist uses plain drums and screw sliders: a ratchet there forced a larger radius and about 30% less wrist torque.

### 3.3 Wrist

The wrist is a hollow cardan. Finger sheaths cross as a flat 9×4 bundle so wrist flexion changes their length as little as a flat ribbon allows. Two HLS3606M servos in the hand bay (addresses 17 and 18) each drive a diagonal pair. Each strand is a 2:1 tackle around a 3 mm pin on the palm lug. Same-direction winding is flexion; opposite winding is deviation. Design targets after sheath friction, the cosine loss near the stops, and two extra bearings where the strands cross to the servos: about 1.74 N·m continuous and 3.83 N·m peak in straight flexion, at least 1.33 / 2.94 N·m in the everyday window (±30° flexion, −15° to +10° deviation), around 78°/s. A superellipse in firmware keeps cords off the ring; the hard stops stay rectangular.

### 3.4 Actuators

V0, which is built, uses eight 28BYJ-48 steppers and ULN2003 drivers. They are open loop. Homing is manual.

The simulated V1 model still lists sixteen Feetech SCS0009 servos (0.226 N·m at 6 V, position feedback, no current). The CAD we are printing specifies eighteen HLS3606M servos: 0.59 N·m class, current feedback, constant-current mode, same 23×12 mm family as the SCS0009 but taller, with a 25-tooth spline. Current is what turns a position servo into a rough force sensor. The low-ratio, backdrivable motor used by 1X remains the actuator we consider best for force control. It is scheduled as one instrumented test joint, not as the motor of this hand.

At a 5 mm spool the HLS stall tension is about 118 N. With 0.4 mm line the design caps hand-joint torque near 75% of stall. Wrist servos are capped near 55% in the torque budget above. An 80 lb braid is the safer cord if those caps are ever lifted; 50 lb braid has little margin at full stall.

## 4. Sensing and computation

Commands are joint-space radians. Firmware on an ESP32-S3 is the only code that touches the bus. Motor outputs are held inactive until a command; this is a safety rule, not a feature.

The fingertip design (not built) puts five MLX90393 magnetometers under a two-layer silicone cap, four on the pad and one on the tip, with small N52 magnets in the skin. Deformation moves the magnets and the field. It is the AnySkin / ReSkin idea, sized to this finger. A palm camera is stage two. Wrist angle is designed to be read by an MT6701 magnetic encoder on each pin, so tendon stretch can later be inferred from spool angle minus joint angle.

Learning so far is reinforcement learning in MuJoCo. The hand is mounted on a model of the OpenArm shoulder and elbow so grasp training sees a moving wrist, without tying the policy to a particular commercial arm. On a cloud GPU (MuJoCo Warp and Brax) the first run reached 77% grasp success in 49 minutes. The laptop run was at 7% after hours, about a 25× gap. An early reward bug is worth recording: success terminated the episode, so the policy learned to hover just below the success height and keep collecting the holding bonus. A second lesson: a shaky successful policy did not become smooth when its actions were filtered. Stillness had to be in the reward.

## 5. Comparison

| | Tendra, SCS model | Tendra, HLS study | Aero Hand Open | 1X NEO | Human tip pinch |
|---|---|---|---|---|---|
| Hand joints / actuators | 20 / 16 | 20 / 16, plus 2 wrist | 16 joints on 7 motors | 22 (+3 wrist) | ~21 |
| Fingertip force | ~3.4 N stall | ~13 N stall | ~12 N | 45 N | ~50–80 N |
| Force signal | PWM “load” | Motor current | Current | Current + skin | Skin and muscle |
| Fingertip joint | Bar-coupled | Bar-coupled | — | Unpublished | Mostly coupled |
| Status | Simulated | CAD, printing started | Built, open | Product | — |

The HLS 13 N figure assumes a 5 mm spool and a 7.5 mm knuckle drum at stall, from the September 2026 lever study. The printed knuckle drum is 7 mm, so the built finger will land a little lower until that drum grows. Nobody has squeezed a Tendra fingertip on a scale.

## 6. What the design is betting

1. **Axis routing plus an antagonistic pair** is enough to keep joints independent without a tensioner on every pass-through.
2. **A bar beats a coupling tendon** when the distal joint has no actuator to retension it.
3. **Current-sensing hobby servos** are the right middle step between open-loop steppers and low-ratio quasi-direct drive.
4. **Simulation with the real joint names** is worth more, at this stage, than a fully built weak hand. The transfer will still need an actuator model: latency, deadband, backlash, the proportional-gain spring and the torque limit. Hands that crossed from sim to hardware had that model.

## 7. Limits

No cycle life, no measured friction, no measured tip force, no tactile calibration. Sheath friction is estimated. The HLS drawing’s mounting holes still need to be checked against a real servo before a full print run. Firmware and the Python joint table still describe the SCS0009 bus; the HLS memory map is a different driver. Adduction of neighbouring fingers is only about 4–5° before they meet. The thumb’s route through the palm is the tightest part of the tendon map.

## 8. Conclusion

Tendra follows the forearm-tendon layout of the leading hands, with an explicit antagonistic pair, on-axis routing, a rigid fingertip coupling, and a cable wrist thin enough to work around. The actuator is an honest step down from the low-ratio motors we think are best, chosen because it gives position, current and a printable forearm now. The number that decides whether the hand can do useful work is still fingertip force, and it is still a calculation.

## References

1. Shadow Robot Company. Shadow Dexterous Hand. <https://www.shadowrobot.com/dexterous-hand-series/>
2. Halodi Robotics. Patent WO2018149499A1. Tendon transmission with opposite-wound cables. <https://patents.google.com/patent/WO2018149499A1/en>
3. ORCA Hand. arXiv:2504.04259. <https://arxiv.org/abs/2504.04259>
4. Project survey of 1X NEO, Aero, Sharpa, LEAP and the lever-arm study: `research/references/hands/` on the `dev` branch (30 September 2026, with later notes on the wrist and the HLS forearm).
5. Roadmap and the public decision summary: [roadmap](../roadmap.md), [research summary](../research.md).

Companion pages: [How the hand works](how-the-hand-works.md), [What we chose](what-we-chose.md).
