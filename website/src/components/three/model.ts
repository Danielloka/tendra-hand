/**
 * Which 3D model the site shows. This is the one line to change when the real
 * hand is exported: see public/models/README.md for the node-naming rules.
 * `null` = the procedural placeholder hand (placeholderHand.ts).
 */
export const HAND_MODEL_URL: string | null = `/models/hand.glb?v=${process.env.NEXT_PUBLIC_HAND_VERSION}`; // the version changes with the file, so no browser keeps an old hand; made by scripts/hand-to-glb.py
