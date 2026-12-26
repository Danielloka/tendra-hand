import { Box3, Group, type Material, Mesh, type Object3D, Vector3 } from "three";
import { JOINT_IDS, type JointId } from "@/lib/handState";
import type { HandMaterials } from "./materials";
import { type Anchor, type Rig, lineOverlays } from "./rig";

/** The GLB is scaled so the hand is this tall (same framing as the placeholder). */
const TARGET_HEIGHT = 0.248;
/** How far a cord runs beside a joint's axis, in the model's own metres: on its drum, or just passing a joint. */
const DRUM = 0.006;
const PASSING = 0.0022;
/** The parts that turn to glass (`xray`); the fingers stay solid. */
const GLASS = new Set(["forearm", "wrist_link", "palm", "palm_cover"]);

/** One of the 32 tendons, as written by scripts/hand-to-glb.py: motor, end of the forearm, wrist, palm, end of its tube. */
type Strand = { joint: string; side: "flex" | "ext"; points: [number, number, number][] };
const STRAND_PARTS = ["arm", "arm", "wrist_link", "hand", "hand"];

/** Joint chains from wrist to tip; a `<finger>_tip` node (optional) ends the chain. */
const CHAINS: { finger: string; joints: JointId[] }[] = [
  { finger: "thumb", joints: ["thumb_cmc_rot", "thumb_cmc_flex", "thumb_mcp", "thumb_ip"] },
  { finger: "index", joints: ["index_mcp_abd", "index_mcp_flex", "index_pip", "index_dip"] },
  { finger: "middle", joints: ["middle_mcp_abd", "middle_mcp_flex", "middle_pip", "middle_dip"] },
  { finger: "ring", joints: ["ring_mcp_abd", "ring_mcp_flex", "ring_pip", "ring_dip"] },
  { finger: "little", joints: ["little_mcp_abd", "little_mcp_flex", "little_pip", "little_dip"] },
];

/**
 * Builds a Rig from a loaded glTF scene (see public/models/README.md for the
 * naming convention). Nodes named after a JointId rotate about their local X
 * axis. Without such nodes the model still shows, lights, glows and turns;
 * only the per-joint effects (bending, tendons, explode) are skipped.
 */
export function rigFromGltf(source: Object3D, mats: HandMaterials): Rig {
  const model = source.clone(true);

  // Own copies of the materials, so rim glow / wireframe fade don't leak into the loader cache.
  const cloned = new Map<string, Material>();
  const meshes: Mesh[] = [];
  model.traverse((o) => {
    if (!(o instanceof Mesh)) return;
    meshes.push(o);
    const glass = GLASS.has(o.name);
    const swap = (m: Material) => {
      const key = `${m.uuid}${glass ? "-glass" : ""}`;
      let c = cloned.get(key);
      if (!c) {
        c = mats.addSolid(m.clone(), glass);
        cloned.set(key, c);
      }
      return c;
    };
    o.material = Array.isArray(o.material) ? o.material.map(swap) : swap(o.material);
  });
  const lines = lineOverlays(meshes, mats);

  // Normalise: the hand itself (node "hand") gets the target height and sits on the origin; the
  // forearm hangs below it. Sideways the origin stays on the arm's axis, so it turns like an arm.
  const root = new Group();
  root.name = "gltf_hand";
  root.add(model);
  root.updateWorldMatrix(true, true);
  const all = new Box3().setFromObject(model);
  const hand = model.getObjectByName("hand");
  const box = hand ? new Box3().setFromObject(hand) : all;
  const size = box.getSize(new Vector3());
  const scale = size.y > 0 ? TARGET_HEIGHT / size.y : 1;
  const centre = box.getCenter(new Vector3());
  model.scale.multiplyScalar(scale);
  size.multiplyScalar(scale);
  if (hand) model.position.y = -centre.y * scale;
  else model.position.copy(centre).multiplyScalar(-scale);
  root.updateWorldMatrix(true, true);
  const arm = hand && {
    height: (all.max.y - all.min.y) * scale,
    centreY: ((all.max.y + all.min.y) / 2 - centre.y) * scale,
  };

  const joints: Rig["joints"] = {};
  for (const id of JOINT_IDS) {
    const node = model.getObjectByName(id);
    if (node) joints[id] = { node, rest: node.quaternion.clone(), axis: new Vector3(1, 0, 0) };
  }
  // Exploded view: nodes carry their own offset (`extras.explode`, written by scripts/hand-to-glb.py).
  const explode: Rig["explode"] = [];
  model.traverse((node) => {
    const offset = node.userData.explode as number[] | undefined;
    if (offset) explode.push({ node, rest: node.position.clone(), offset: new Vector3().fromArray(offset) });
  });

  const tendons: Anchor[][] = [];
  // Every tendon from its motor, through the wrist, past the joints on the way, onto the drum of its own joint.
  for (const s of (model.getObjectByName("arm")?.userData.strands ?? []) as Strand[]) {
    const own = s.joint.replace("thumb_mcp_flex", "thumb_mcp") as JointId;
    const chain = CHAINS.find((c) => own.startsWith(c.finger));
    const path: Anchor[] = [];
    s.points.forEach((p, i) => {
      const node = model.getObjectByName(STRAND_PARTS[i]);
      if (node) path.push({ node, offset: new Vector3(...p) });
    });
    const sign = s.side === "flex" ? 1 : -1;
    const slim = chain?.finger === "thumb" ? 0.45 : 1; // the thumb is slim: keep its cords inside
    for (const id of chain?.joints.slice(0, chain.joints.indexOf(own) + 1) ?? []) {
      const node = joints[id]?.node;
      if (node) path.push({ node, offset: new Vector3(0, 0, sign * slim * (id === own ? DRUM : PASSING)) });
    }
    if (path.length >= 2) tendons.push(path);
  }

  return {
    root,
    size,
    arm,
    joints,
    explode,
    tendons,
    lines,
    dispose: () => {
      cloned.forEach((m) => m.dispose());
      lines.dispose();
    },
  };
}

