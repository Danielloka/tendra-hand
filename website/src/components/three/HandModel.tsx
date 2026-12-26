"use client";

import { useFrame } from "@react-three/fiber";
import { lazy, useEffect, useMemo, useRef } from "react";
import { type Group, MathUtils, type PerspectiveCamera, Quaternion } from "three";
import { JOINT_IDS, type HandState } from "@/lib/handState";
import type { HandMaterials } from "./materials";
import { HAND_MODEL_URL } from "./model";
import { buildPlaceholderHand } from "./placeholderHand";
import { JOINT_RANGE, type Rig } from "./rig";
import { Tendons } from "./tendons";

export type ModelProps = { state: HandState; mats: HandMaterials; animated: boolean };

// The glTF loaders live in their own chunk, fetched only once a real model is set.
const GltfHand = lazy(() => import("./GltfHand"));

/** The hand: the real GLB when HAND_MODEL_URL is set, else the procedural placeholder. */
export function HandModel(props: ModelProps) {
  return HAND_MODEL_URL ? <GltfHand url={HAND_MODEL_URL} {...props} /> : <PlaceholderHand {...props} />;
}

function PlaceholderHand(props: ModelProps) {
  const rig = useMemo(() => buildPlaceholderHand(props.mats), [props.mats]);
  useEffect(() => rig.dispose, [rig]);
  return <RigView rig={rig} {...props} />;
}


const FOV_TAN = Math.tan(MathUtils.degToRad(30) / 2);
/** How much taller the exploded arm is, in scaled metres (the `explode` offsets in scripts/hand-to-glb.py added up). */
const EXPLODED_EXTRA = 0.15;
const clamp01 = (v: number) => MathUtils.clamp(v, 0, 1);
const q = new Quaternion();

/**
 * Applies HandState to a rig every frame (no React re-renders): pose,
 * explode, rim, wireframe, tendons and camera framing.
 */
export function RigView({ rig, state, mats, animated }: ModelProps & { rig: Rig }) {
  const turntable = useRef<Group>(null);
  const tendons = useMemo(() => new Tendons(rig.tendons, mats), [rig, mats]);
  useEffect(() => () => tendons.dispose(), [tendons]);
  // The line drawing is prepared in the background. Restarts with the component (React may unmount and mount it again).
  useEffect(() => rig.lines.start(), [rig]);

  useFrame(({ camera, size, clock }) => {
    const hand = turntable.current;
    if (!hand) return;
    const t = clock.elapsedTime;
    const idle = animated ? clamp01(state.idle) : 0;

    // Whole-model rotation + idle sway and "breathing".
    hand.rotation.set(
      state.rotation.x + idle * 0.05 * Math.sin(t * 0.45),
      state.rotation.y + idle * 0.42 * Math.sin(t * 0.22),
      state.rotation.z + idle * 0.02 * Math.sin(t * 0.31),
    );
    hand.position.y = idle * 0.003 * Math.sin(t * 0.9);

    // Joints: rest orientation × (axis, fraction of range). Idle adds a tiny, always-closing flutter.
    JOINT_IDS.forEach((id, i) => {
      const j = rig.joints[id];
      if (!j) return;
      const micro = idle * 0.045 * (0.5 + 0.5 * Math.sin(t * 0.8 - i * 0.55));
      q.setFromAxisAngle(j.axis, (MathUtils.clamp(state.joints[id], id === "thumb_cmc_rot" ? -2.5 : id.endsWith("_abd") ? -1 : 0, 1) + (id.endsWith("_abd") ? 0 : micro)) * JOINT_RANGE[id]);
      j.node.quaternion.copy(j.rest).multiply(q);
    });

    const explode = clamp01(state.explode);
    for (const p of rig.explode) p.node.position.copy(p.rest).addScaledVector(p.offset, explode);

    mats.setRim(clamp01(state.rim));
    mats.setXray(clamp01(state.xray));
    // Never show half a drawing: until every part has its lines, the hand stays solid.
    const drawing = clamp01(state.wireframe);
    mats.setWireframe(drawing > 0 && !rig.lines.finish(12) ? 0 : drawing);

    // Frame the whole hand for the canvas aspect; explode needs more room.
    const cam = camera as PerspectiveCamera;
    const aspect = size.width / Math.max(size.height, 1);
    // `reveal` pulls back from the hand to the whole arm.
    const reveal = rig.arm ? clamp01(state.reveal) : 0;
    const spread = rig.arm ? explode * EXPLODED_EXTRA : 0; // the parts move up out of the forearm
    const height = MathUtils.lerp(rig.size.y, rig.arm?.height ?? 0, reveal) + spread;
    const fitH = (height * (1.12 + 0.08 * reveal)) / (2 * FOV_TAN);
    const fitW = (rig.size.x * 1.35) / (2 * FOV_TAN * aspect);
    const dist = (Math.max(fitH, fitW) * (rig.arm ? 1 : 1 + 0.3 * explode)) / Math.max(state.zoom, 0.1);
    // shiftY: aim the camera higher, so the hand sits lower in the frame.
    const lift = state.shiftY * 2 * dist * FOV_TAN + (rig.arm?.centreY ?? 0) * reveal + spread / 2;
    cam.position.set(0, lift, dist);
    cam.lookAt(0, lift, 0);

    tendons.update(hand, clamp01(state.tendons));
  });

  return (
    <group ref={turntable}>
      <primitive object={rig.root} />
      {tendons.group.map((m) => (
        <primitive key={m.uuid} object={m} />
      ))}
    </group>
  );
}
