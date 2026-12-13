# How the hand works

*December 2026. A design note for the website. The full five-finger hand is designed and partly printed. It has not been assembled or measured yet.*

Tendra Hand is a tendon-driven, 3D-printed hand with the same joints as a human one. The motors sit in the forearm, the way the muscles that bend your fingers sit in yours. Cords run through the wrist and pull on the bones.

That layout is what the strongest humanoid hands use: 1X NEO, Tesla’s Optimus hand, and the Shadow Dexterous Hand. A motor in every knuckle makes a finger thick. A motor in the forearm leaves the finger slim enough to reach into a pocket or around a tool.

![From a joint angle on the computer to a pull on a tendon](../../media/diagrams/2026-12-13-control-stack.svg)

The computer never talks to pins. It sends joint angles in radians. The ESP32-S3 turns those angles into servo commands. Torque stays off until a command arrives, so the hand does not twitch when it powers up.

## One motor, both directions

Each powered joint has one cord loop. One strand bends the joint. The other straightens it. Both strands wind the same spool, in opposite directions. Turn the spool and one side shortens while the other pays out.

There is no return spring to fight, and no second motor just to open the finger. Shadow uses the same idea: one agonist–antagonist pair per spool. So does an early Halodi patent that 1X’s tendon scheme descends from (WO2018149499A1).

![One motor bends and straightens one joint, with the cord crossing the joint pin](../../media/diagrams/2026-12-13-tendon-loop.svg)

The cord for a joint crosses that joint **on its pin**, not beside it. A cord that misses the pin changes length as the joint bends, so moving one joint drags the next. In our numbers, 1 mm off the axis is about 1.7 mm of cord over a full bend, and on a 5 mm lever that is on the order of 20° of motion you did not ask for.

Passages through the palm use PTFE tubes, with bends no tighter than about 15 mm, so the cord rubs on plastic instead of on a printed corner.

## The fingertip has no motor of its own

A human fingertip mostly follows the joint behind it. Shadow, ORCA, LEAP and Tesla couple those two joints and spend the saved motor somewhere more useful.

Tendra does the same on the four fingers. A rigid bar, pinned on the back of the middle joint and on the palm side of the tip, makes the tip bend about three quarters as much as the middle joint. Across the whole range the linkage stays within 0.6° of that ratio. A coupling cord would stretch and go slack, and the tip has no motor to take the slack up. The bar does not.

The thumb tip keeps its own motor. Opposition needs that extra freedom.

![A rigid bar couples the fingertip to the middle joint](../../media/diagrams/2026-12-13-dip-bar.svg)

Count: 4 joints on each of 4 fingers, plus 4 in the thumb, is 20 joints. Sixteen of them have a hand servo. Two more servos drive the wrist.

## The wrist is four cords

The wrist is a hollow universal joint: it can nod (flexion, ±50°) and swing sideways (about −30° to +20°). Finger cords pass through the middle, so the wrist can move without winding them up. The routes are kept on the wrist axes for the same reason the finger cords sit on the finger pins.

Two servos in the forearm each pull a diagonal pair of corners. Wind them the same way and the wrist nods. Wind them opposite ways and it swings sideways. Each cord runs up around a polished pin and back down — a 2:1 tackle — because a single straight pull was not strong enough once sheath friction was included.

![Two servos pull opposite corners of the wrist](../../media/diagrams/2026-12-13-wrist-cables.svg)

On paper, with the tackle and the crossings that bring each cord to its servo, flexion is about 1.7 N·m continuous and 3.8 N·m peak when the wrist is straight, and lower as it nears the stops. Those are design calculations. The printed wrist has not been loaded yet.

The firmware has to keep the pose inside a smooth envelope. At the sharp corners of the rectangular range, a cord would cross the joint ring.

## What “positive” means

Positive closes the hand. Zero is every joint straight, the pose you put the hand in by hand before the first run of a joint that cannot see itself. Thumb rotation, positive, swings the thumb across the palm.

## Where this sits in the project

| | What exists today |
|---|---|
| V0 | Thumb and index, 8 stepper joints, built. Open loop: you straighten it before power-up. |
| V1 model | Full hand in MuJoCo, tendons and the fingertip bars included. The committed model still uses the earlier SCS0009 servo. |
| Current CAD | Palm, forearm and wrist redrawn around Feetech HLS3606M servos, ratchet spools and the cable wrist. Parts are being printed. The hand is not assembled. |
| Touch | A five-point magnetic fingertip is designed (chips under a silicone skin). It is not built. |

The choices behind this layout, and the ideas we looked at and left, are in [What we chose](what-we-chose.md). The short research-style write-up is the [technical note](technical-note.md).
