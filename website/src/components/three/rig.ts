import type { BufferGeometry, Object3D, Quaternion, Vector3 } from "three";
import { EdgesGeometry, LineSegments, MathUtils, Mesh } from "three";
import { JOINT_IDS, type JointId } from "@/lib/handState";
import type { HandMaterials } from "./materials";
import { onIdle } from "./idle";

const deg = MathUtils.degToRad;

/**
 * How far each joint turns at `handState.joints[id] = 1`: the closing limits in
 * software/tendra/joints.py. Positive = closing the hand.
 */
export const JOINT_RANGE: Record<JointId, number> = Object.fromEntries(
  JOINT_IDS.map((id) => {
    if (id === "thumb_cmc_rot") return [id, deg(40)];
    if (id === "little_mcp_abd") return [id, deg(20)];
    if (id.endsWith("_abd")) return [id, deg(15)];
    if (id.endsWith("_dip")) return [id, deg(67.5)]; // follows the middle joint at 0.75
    return [id, deg(90)];
  }),
) as Record<JointId, number>;

export type RigJoint = {
  node: Object3D;
  /** Rest orientation; the joint angle is applied on top of it. */
  rest: Quaternion;
  /** Unit rotation axis in the node's local space (positive = closing). */
  axis: Vector3;
};

/** A point fixed to a node, e.g. the back of a finger segment. */
export type Anchor = { node: Object3D; offset: Vector3 };

/** The line drawing's overlays: made a little at a time, because finding the edges is slow. */
export type LineWork = {
  /** Works in idle time. Returns a function that pauses it; start() again carries on where it stopped. */
  start: () => () => void;
  /** Works for at most `ms` now. True once every part has its lines. */
  finish: (ms: number) => boolean;
  dispose: () => void;
};

/** Everything the scene needs to animate a hand model, procedural or GLB. */
export type Rig = {
  /** Model root, already offset so the hand's centre is at the origin. */
  root: Object3D;
  /** Bounding-box size of the hand itself (for camera framing); its centre is the origin. */
  size: Vector3;
  /** The whole arm: its height and how far its centre sits above the hand's (negative = below). */
  arm?: { height: number; centreY: number };
  joints: Partial<Record<JointId, RigJoint>>;
  /** Exploded view: position = rest + explode * offset. */
  explode: { node: Object3D; rest: Vector3; offset: Vector3 }[];
  /** One anchor chain per tendon, motor → joint. */
  tendons: Anchor[][];
  lines: LineWork;
  dispose: () => void;
};

/**
 * Wireframe-view overlays for each mesh (hidden until wireframe > 0): an
 * outline shell for the silhouette plus sharp feature edges.
 */
export function lineOverlays(meshes: Mesh[], mats: HandMaterials, thresholdDeg = 40): LineWork {
  const cache = new Map<BufferGeometry, EdgesGeometry>();
  const queue = [...meshes];
  const addLines = (mesh: Mesh) => {
    let edges = cache.get(mesh.geometry);
    if (!edges) {
      edges = new EdgesGeometry(mesh.geometry, thresholdDeg);
      cache.set(mesh.geometry, edges);
    }
    const lines = new LineSegments(edges, mats.line);
    const shell = new Mesh(mesh.geometry, mats.outline);
    for (const o of [lines, shell]) {
      o.renderOrder = 1; // after the (depth-writing) solids
      o.raycast = () => {};
      mesh.add(o);
    }
  };
  const finish = (ms: number) => {
    const until = performance.now() + ms;
    while (queue.length && performance.now() < until) addLines(queue.shift()!);
    return queue.length === 0;
  };
  return {
    start: () => {
      let cancel = () => {};
      const work = () => {
        if (!finish(8)) cancel = onIdle(work, 120);
      };
      cancel = onIdle(work, 2000);
      return () => cancel();
    },
    finish,
    dispose: () => cache.forEach((g) => g.dispose()), // only frees GPU memory; three uploads it again if the hand comes back
  };
}
