/**
 * The contract between the scroll timeline and the 3D hand.
 *
 * The GSAP timeline (Scroll Animation Agent) WRITES these numbers as you
 * scroll; the R3F scene (3D Agent) READS them every frame in useFrame. It's a
 * plain mutable object, not React state, so scrolling never re-renders React.
 *
 * All values are plain numbers so GSAP can tween them directly, e.g.
 *   tl.to(handState, { explode: 1 })
 *   tl.to(handState.rotation, { y: Math.PI })
 *   tl.to(handState.joints, { index_pip: 1 })
 *
 * Owned by the lead: change it only through PLAN.md.
 */

/** The 20 joints of Tendra Hand (hardware/robot_description/v1_export). */
export const JOINT_IDS = [
  "thumb_cmc_rot",
  "thumb_cmc_flex",
  "thumb_mcp",
  "thumb_ip",
  "index_mcp_abd",
  "index_mcp_flex",
  "index_pip",
  "index_dip",
  "middle_mcp_abd",
  "middle_mcp_flex",
  "middle_pip",
  "middle_dip",
  "ring_mcp_abd",
  "ring_mcp_flex",
  "ring_pip",
  "ring_dip",
  "little_mcp_abd",
  "little_mcp_flex",
  "little_pip",
  "little_dip",
] as const;

export type JointId = (typeof JOINT_IDS)[number];

export type HandState = {
  /** Whole-model rotation in radians (applied on top of the idle spin). */
  rotation: { x: number; y: number; z: number };
  /** 0..1 — how much of the slow idle rotation/breathing is applied (1 in the hero). */
  idle: number;
  /** 0..1 — accent rim light strength (1 = dramatic hero lighting). */
  rim: number;
  /** 0..1 — tendon paths visible and glowing. */
  tendons: number;
  /** Per joint — fraction of its closing range (0 = straight, 1 = fully bent); the sideways joints and the thumb's base also go below 0. */
  joints: Record<JointId, number>;
  /** 0..1 — exploded view: parts move apart along their axes. */
  explode: number;
  /** 0..1 — camera: 0 = the hand fills the frame, 1 = the whole arm with its motors. */
  reveal: number;
  /** 0..1 — the arm's shell turns to glass: motors, tubes and tendons show. */
  xray: number;
  /** 0..1 — solid → wireframe crossfade. */
  wireframe: number;
  /** Camera zoom multiplier (1 = default framing). */
  zoom: number;
  /** Moves the hand down in its canvas, as a fraction of the canvas height (0 = centred). */
  shiftY: number;
};

/** A hand at rest: every finger a little bent, more toward the little finger, like your own. */
export const RELAXED: Partial<Record<JointId, number>> = {
  thumb_cmc_rot: -2.1, thumb_cmc_flex: 0.13, thumb_mcp: 0.17, thumb_ip: 0.17,
  index_mcp_flex: 0.1, index_pip: 0.16, index_dip: 0.16,
  middle_mcp_flex: 0.14, middle_pip: 0.2, middle_dip: 0.2,
  ring_mcp_flex: 0.18, ring_pip: 0.24, ring_dip: 0.24,
  little_mcp_flex: 0.22, little_pip: 0.28, little_dip: 0.28,
};

function initialJoints(): Record<JointId, number> {
  return Object.fromEntries(JOINT_IDS.map((id) => [id, RELAXED[id] ?? 0])) as Record<JointId, number>;
}

export function createHandState(): HandState {
  return {
    rotation: { x: 0, y: 0, z: 0 },
    idle: 1,
    rim: 1,
    tendons: 0,
    joints: initialJoints(),
    explode: 0,
    reveal: 0,
    xray: 0,
    wireframe: 0,
    zoom: 1,
    shiftY: 0,
  };
}

/** The single shared instance used by the homepage. */
export const handState: HandState = createHandState();
