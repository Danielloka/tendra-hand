# Hyperhands F1 (and L1) and its teleoperation gear

Research pass of 2026-12-11, two days after the F1's launch at GITEX Global, Dubai (2026-12-09). **All numbers are manufacturer claims.** The most detailed source (Humanoids Daily) is marked "Paid Partnership" with Hyperhands. Nothing here has been independently tested yet.

## Company

- **Hyperhands** (Chinese name 中科慧思), founded July 2026. Background in the Chinese Academy of Sciences (CAS Institute of Automation is a shareholder). The other shareholders are Lens Technology, which also manufactures the hands, and Hunan Investment Group.
- They say the team comes from MIT, CMU, Stanford, Google DeepMind and the RAI Institute.
- Strategy: "dexterous hands + data + platform". They make hands, teleoperation tools, a real-world data pipeline and skill models, and plan to license factory interaction data.
- Partners: UAE University, Lumos Robotics (China, multimodal data-collection hardware), Zense More (Thailand, education and training) and Lens Technology. They plan to show at CES in January 2027.

## F1 hand (flagship)

| Item | Claim | Source |
|---|---|---|
| DOF | 37 total, **19 active**. Passive joints follow the driven ones, like human DIP/PIP coupling | hyperhands.cn/f1, Humanoids Daily |
| Drive | **Hybrid**: forearm actuators pull the finger tendons. **MCP joints and wrist are driven directly by motors**. Back-drivable throughout its range | Humanoids Daily, RobotToday |
| Joints | "Pin-free bionic flexible joint": joint surfaces **roll against each other** with no shaft. Claimed to self-centre and absorb impacts. A "cross-joint elastic design" keeps the fingers from interfering with each other | PR Newswire, Humanoids Daily |
| Tendons | Their own tendon and channel materials, made to cut friction and creep. Orange tendons run in "modular composite channels" (low-friction sheaths that resist crushing). **Material not named.** One tendon can be swapped in about **3 min** | Humanoids Daily, PRN |
| Fingertip force | **35 N** (four fingers), **40 N** (thumb), **60 N** max pinch. A headline tile on the site says "20 N", which doesn't match | hyperhands.cn/f1 |
| Grasp payload | 20 kg | several |
| Mass / size | Hand **< 300 g**. **1.3 kg** with the forearm (other articles say < 1 kg with the wrist). 210 × 79 × 40 mm | hyperhands.cn/f1 |
| Speed / precision | Opens and closes in 0.15 s. Repeatability 0.2 mm. Force control resolution 0.05 N. Joint response "millisecond-level" | site, AGI Hunt |
| Durability | 1 million cycles, MTBF ≥ 5000 h. Active cooling in the forearm, **48 h+** at full load (another source says > 12 h) | site, IE, CompleteAITraining |
| Sensing | Tactile: a 10-point array per finger, plus fingertip and palm sensors (type not stated). Some say vision in the wrist. "Force transparency": force at the motor tracks force at the fingertip | Humanoids Daily, Geekiki |
| Joint angles | **Estimated from tendon length.** They say "optimization algorithms" correct the error this causes in teleop and training. No joint encoders are mentioned | CompleteAITraining |
| Electrical | DC 24–60 V, CAN FD / EtherCAT / RS-485 | site |
| Claimed tasks | Scissors, chopsticks, unscrewing bottle caps, fine pinch | Humanoids Daily |
| Price | Not given | – |

## L1 hand (cheap one)

Linkage-driven (no tendons), 11 DOF with 6 active, 610 g, 25 kg+ payload, about 10 N fingertip force, 0.1 mm repeatability. Open/close time is 0.2 s (other sources say < 0.6 s). Position, force and teleop modes. "Several thousand RMB" per hand (≈ USD 400–800, not confirmed). Launched August 2026.

## The gloves: what they actually use

**No public source names a glove.** The company site, the press release and six articles never mention a data glove, a haptic glove or an exoskeleton glove. They also never mention Manus, Rokoko, SenseGlove, StretchSense, Udexreal or any other brand. What *is* known:

- **L1 demo at GITEX: webcam hand tracking, no glove.** "Software on the laptop tracks the joints of the person's hand in the webcam image, and the robot hand follows" (Humanoids Daily).
- **A "teleoperation arm"** stood at the booth, with no details. They also sell an **S1 6-DOF desktop arm** (3 kg payload, 6 kg, 0.1 mm), "designed using data collected from real-world human manipulation movements". It isn't clear whether the S1 *is* the teleop device or the robot arm that carries the hand.
- **The data-collection hardware probably comes from partner Lumos Robotics**, which makes "multimodal data-collection systems". Hyperhands' site says its "dexterous data" combines vision, touch and force, but names no device.
- **"Force transparency" is for recording, not for the operator.** The F1 logs contact forces through its tendons and tactile sensors. Nothing suggests the operator feels force feedback.

To find the glove, check: GITEX demo videos, Hyperhands' WeChat, Bilibili and Xiaohongshu accounts, Lumos Robotics' product pages, and CES 2027 coverage.

## What this means for Tendra

1. **Their layout matches ours: forearm actuators plus tendons.** The difference is that they **drive the MCP joints directly** with motors in the hand. MCP is the joint that needs the most torque, and our force gap starts there (README §2). Worth a look as a V2 option: tendons for PIP/DIP, a small direct motor at MCP.
2. **35–40 N fingertip force from a 300 g hand.** That puts them near 1X NEO (45 N). Tendra V1 on HLS3606M is about 13 N. It's another sign that 30–40 N is the 2026 flagship level.
3. **Rolling, pin-free joints are back.** Tesla dropped them ("didn't actually work"), so we kept pins (README §3). Hyperhands says theirs work because of their own tendon and sheath materials. Don't switch until someone tests them independently.
4. **Joint angle from tendon length plus a correction model.** That is our V0/V1 setup too (no joint encoders). They say openly that it needs software correction for tendon stretch and slack, which matches our 2026-12-09 hand-pull finding (`research/log.md`).
5. **Tendon swap in 3 minutes as a design goal.** Modular sheath channels and a quick-release anchor would help our build and test cycle. Worth copying in the forearm and ratchet spool design.
6. **Teleop without a glove.** Their cheap demo uses webcam hand tracking. That's the lowest-cost route for our first teleop data. MediaPipe-style tracking is already planned in `actuators-and-control.md`. A glove only adds value with haptics or better joint precision.

## Sources

- PR Newswire release, 2026-12-09: https://www.prnewswire.com/news-releases/hyperhands-debuts-world-first-pin-free-tendon-driven-f1-dexterous-hand-at-gitex-global-2026-bringing-commercial-orders-and-global-ambitions-to-dubai-302962120.html
- Hyperhands site (F1 and L1 spec pages): https://www.hyperhands.cn
- Humanoids Daily (paid partnership): https://humanoidsdaily.com/features/hyperhands-f1-tendon-driven-dexterous-hand-gitex-dubai
- Robotics & Automation News: https://roboticsandautomationnews.com/2026/12/09/hyperhands-unveils-worlds-first-pin-free-bionic-dexterous-robotic-hand/107744/
- Interesting Engineering: https://interestingengineering.com/ai-robotics/hyperhands-brings-new-robotic-hand-dubai
- AGI Hunt (Chinese summary of a Qubit article): https://agihunt.info/p/1a25a373f7ac1e551a33755b6af
- RobotToday: https://robottoday.com/industry-briefing/hyperhands-officially-launches-its-37-dof-tendon-driven-f1-hand-at-gitex-global/20120
- CompleteAITraining: https://completeaitraining.com/news/hyperhands-debuts-pin-free-tendon-driven-bionic-hand-at/
- Geekiki: https://geekiki.com/blog/hyperhands-f1-mao-robotica-37-graus-de-liberdade-gitex-2026?lang=en
- TBreak: https://tbreak.com/hyperhands-f1-robotic-hand-gitex-dubai/
- Pandaily (body text couldn't be fetched): https://pandaily.com/hyperhands-pin-free-tendon-driven-hands-last-centimeter-embodied-ai
