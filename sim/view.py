"""Open the Tendra Hand model in the interactive MuJoCo viewer.

    uv run python sim/view.py               # the hand: 20 joints, tendon-driven
    uv run python sim/view.py --left        # the mirrored left hand
    uv run python sim/view.py --file PATH   # any MJCF/URDF; a URDF gets a motor slider per joint

Move the joints with the sliders in the right-hand panel under "Control" (one per motor/servo, in
ID order). Each slider is a servo angle (rad); the servo pulls the joint's tendon loop.
Mouse: left-drag rotates the view, right-drag moves it, scroll zooms. Double-click a part to
select it, then Ctrl + right-drag pushes it.

Tendons are drawn red (flex) and blue (ext). Press 3 to toggle the joint drums
(geom group 3); keyframes "open" and "fist" are under Simulation > Key.
"""

import argparse
from pathlib import Path

import mujoco
import mujoco.viewer

MODELS = Path(__file__).resolve().parent / "models"
MODEL_PATH = MODELS / "tendra_hand_v1.xml"


def load_with_motors(path: Path, kp: float = 10.0) -> mujoco.MjModel:
    """Load a model; if it has no actuators (e.g. a URDF), add a stiff position motor per joint.

    Each motor holds its joint at the slider's angle, so the model stays still until moved.
    Collisions are switched off too: MuJoCo collides meshes as convex hulls, and a palm's hull
    swallows the finger bases, which would jam the joints.
    Joints that copy another joint (URDF "mimic", a joint equality) get no motor of their own.
    """
    spec = mujoco.MjSpec.from_file(str(path))
    if not spec.actuators:
        spec.option.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
        spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST  # stable stiff motors
        followers = {eq.name1 for eq in spec.equalities if eq.type == mujoco.mjtEq.mjEQ_JOINT}
        movable = (mujoco.mjtJoint.mjJNT_HINGE, mujoco.mjtJoint.mjJNT_SLIDE)
        for joint in spec.joints:
            if joint.type not in movable or joint.name in followers:
                continue
            motor = spec.add_actuator(name=joint.name, target=joint.name)
            motor.trntype = mujoco.mjtTrn.mjTRN_JOINT
            motor.set_to_position(kp=kp, kv=0.1 * kp)
            if joint.range[0] < joint.range[1]:
                motor.ctrlrange = joint.range
                motor.ctrllimited = mujoco.mjtLimited.mjLIMITED_TRUE
    return spec.compile()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--file", type=Path, help="open any MJCF (.xml) or URDF file")
    parser.add_argument("--left", action="store_true", help="the left hand")
    parser.add_argument("--v1", action="store_true", help=argparse.SUPPRESS)  # old habit: same as no flag
    args = parser.parse_args()
    if args.file:
        path = args.file.expanduser().resolve()
        if not path.is_file():
            parser.error(f"file not found: {path}")
        name, model = path.name, load_with_motors(path)
    else:
        path = MODEL_PATH.with_name("tendra_hand_v1_left.xml") if args.left else MODEL_PATH
        name, model = path.name, mujoco.MjModel.from_xml_path(str(path))
    extra = f", {model.ntendon} tendon strands" if model.ntendon else ""
    print(f"Loaded {name}: {model.nu} actuators{extra}, {model.body_mass.sum() * 1000:.0f} g")
    print("Use the sliders under 'Control' (right panel) to move the joints.")
    mujoco.viewer.launch(model)


if __name__ == "__main__":
    main()
