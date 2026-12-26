import type { gsap as GsapType } from "gsap";
import { type HandState, JOINT_IDS, type JointId, RELAXED, createHandState } from "@/lib/handState";

type Gsap = typeof GsapType;

/*
 * The homepage scroll story as ONE paused GSAP timeline.
 *
 * Timeline time is measured in "sections": time i..i+1 is the stretch of
 * scrolling that belongs to section i (0 = hero, 1 = intro, 2 = tendons,
 * 3 = joints, 4 = exploded, 5 = electronics; 6 = the end). ScrollStory maps
 * the scroll position onto this scale piecewise, from each section's measured
 * ScrollTrigger range, so tall and short sections both get the whole segment
 * and nothing has to be rebuilt when the text reflows.
 *
 * Only plain numbers are tweened (handState, the chapter indicator and, on
 * desktop, one canvas transform),
 * so scrolling never touches React state.
 */

export const STORY_IDS = ["intro", "tendons", "joints", "exploded", "electronics"] as const;
export type StoryId = (typeof STORY_IDS)[number];
export const STORY_LENGTH = STORY_IDS.length + 1; // + the hero segment

export type StoryLayout = "desktop" | "compact";

const TAU = Math.PI * 2;

/** The first view: the back of the hand with its cover, a little from the side. */
const BACK = Math.PI + 0.45;

/** Scroll-driven spin: [timeline time, angle]. 0 = palm toward you, a little negative = from the thumb side. */
const VIEWS: [number, number][] = [
  [0, BACK],
  [1.75, TAU - 0.55],
  [2.8, TAU + 0.45],
  [3.95, TAU - 0.5],
  [STORY_LENGTH - 1, 2 * TAU - 0.5],
];

/**
 * Where the canvas sits for the chapters (translated right, percent of its
 * width): the right-hand column. Translate only: resizing would make R3F
 * re-measure the WebGL canvas every frame.
 */
const CANVAS_STORY_X = 23;

/** A little idle sway in the hero only; it fades out as the scroll takes over the rotation. */
const HERO_IDLE = 0.25;

/**
 * Desktop hero: the hand starts smaller and lower, below the centred headline
 * and to the side of the centred text, then grows and glides into the right
 * column during the first scroll. See HandState.zoom / shiftY.
 */
function heroFit(headline: number) {
  const HAND = 0.89; // share of the canvas height the hand fills at zoom 1 (1 / 1.12, HandModel framing)
  const top = headline + 0.04; // a little air under the headline
  const bottom = 0.91; // the bottom of the canvas fades out (home.css mask): keep the name on the cover clear of it
  const zoom = Math.min(0.75, Math.max(0.35, (bottom - top) / HAND));
  return { zoom, shiftY: top + (zoom * HAND) / 2 - 0.5 };
}

/** One finger after the other, thumb last: how a hand closes. */
const FINGERS = ["index", "middle", "ring", "little", "thumb"] as const;
const FIST: Record<string, number> = { mcp_flex: 0.89, pip: 1, dip: 1 }; // the simulation's "fist" keyframe
const THUMB_FIST: Partial<Record<JointId, number>> = { thumb_cmc_rot: -2, thumb_cmc_flex: 0, thumb_mcp: 0.22, thumb_ip: 0.55 };

/** Joint values of one finger, bent (1) or somewhere on the way there. */
const bend = (finger: string, amount = 1) =>
  Object.fromEntries(
    JOINT_IDS.filter((id) => id.startsWith(finger) && !id.endsWith("_abd")).map((id) => {
      const rest = RELAXED[id] ?? 0;
      const full = finger === "thumb" ? (THUMB_FIST[id] ?? 0) : FIST[id.slice(finger.length + 1)];
      return [id, rest + (full - rest) * amount];
    }),
  );
const relaxed = () => Object.fromEntries(JOINT_IDS.map((id) => [id, RELAXED[id] ?? 0]));
/** Fingers straight and spread, like a hand held up. */
const OPEN = {
  ...Object.fromEntries(JOINT_IDS.map((id) => [id, 0])),
  thumb_cmc_rot: -2.5, thumb_cmc_flex: 0.05, index_mcp_abd: 0.7, ring_mcp_abd: -0.5, little_mcp_abd: -0.9,
};

/** Copies every number of `from` into `state` (the shared object must keep its identity). */
export function applyHandState(state: HandState, from: HandState) {
  Object.assign(state, { ...from, rotation: state.rotation, joints: state.joints });
  Object.assign(state.rotation, from.rotation);
  Object.assign(state.joints, from.joints);
}

/** The single pose shown with reduced motion: the whole arm, three-quarter view, standing still. */
export function staticPose(): HandState {
  return { ...createHandState(), idle: 0, rim: 0.6, reveal: 0, rotation: { x: 0, y: BACK, z: 0 } };
}

type Options = {
  state: HandState;
  layout: StoryLayout;
  /** Section-name indicator; fades in once the story starts. */
  indicator?: HTMLElement | null;
  /**
   * Desktop hero, measured by ScrollStory: how far down the canvas (0..1) the
   * headline reaches (the hand starts below it), and how far right (percent of
   * its width) the canvas moves so the hand sits beside the centred text.
   */
  hero?: { headline: number; xPercent: number };
  /** Desktop: the element that carries the canvas from the hero spot to the right column. */
  canvas?: HTMLElement | null;
};

export function buildStoryTimeline(gsap: Gsap, { state, layout, indicator, hero, canvas }: Options) {
  const desktop = layout === "desktop";
  applyHandState(state, { ...createHandState(), idle: HERO_IDLE, ...(desktop && heroFit(hero?.headline ?? 0)) });

  const tl = gsap.timeline({ paused: true, defaults: { ease: "power1.inOut" } });
  const r = state.rotation;

  // 0 → 1 · Hero → Meet the hand: the camera pulls back and the whole arm comes into view.
  tl.to(state, { idle: 0, rim: 0.6, duration: 1 }, 0);
  tl.to(state, { reveal: 1, duration: 0.75, ease: "power2.inOut" }, 0.35);
  if (desktop) {
    tl.to(state, { zoom: 1, shiftY: 0, duration: 1, ease: "power2.inOut" }, 0);
    if (canvas) {
      const from = hero?.xPercent ?? CANVAS_STORY_X;
      // x: 0 drops the first-paint translateX from home.css (GSAP would read it as pixels and add it).
      tl.fromTo(canvas, { x: 0, xPercent: from }, { x: 0, xPercent: CANVAS_STORY_X, duration: 1, ease: "power2.inOut" }, 0);
    }
  }

  // The hand turns with the scroll (and back when scrolling up): from its back cover round to the palm, slow and
  // facing you while the cords pull and the fist closes, then another turn while it comes apart.
  let from = VIEWS[0][1];
  let at = 0;
  for (const [time, angle] of VIEWS.slice(1)) {
    tl.fromTo(r, { y: from }, { y: angle, duration: time - at, ease: "sine.inOut", immediateRender: at === 0 }, at);
    [from, at] = [angle, time];
  }
  if (indicator) tl.fromTo(indicator, { autoAlpha: 0 }, { autoAlpha: 1, duration: 0.3 }, 0.7);

  // 1.75 → 2.9 · Tendons: the cords light up from the motors to the fingertips, then pull the hand closed.
  tl.to(state, { rim: 0.3, duration: 0.4 }, 1.75)
    .to(state, { xray: 1, duration: 0.35 }, 1.7)
    .to(state, { tendons: 1, duration: 0.45, ease: "power2.out" }, 1.95);
  FINGERS.forEach((f, i) => tl.to(state.joints, { ...bend(f, 0.6), duration: 0.16, ease: "power2.inOut" }, 2.36 + i * 0.04));
  tl.to(state.joints, { ...relaxed(), duration: 0.2 }, 2.72);

  // 2.75 → 3.95 · Joints: close in on the hand; finger after finger closes to a fist, then opens wide.
  tl.to(state, { tendons: 0, xray: 0, duration: 0.25 }, 2.8)
    .to(state, { reveal: 0, duration: 0.4, ease: "power2.inOut" }, 2.75)
    .to(r, { x: 0.15, duration: 0.4 }, 2.75);
  FINGERS.forEach((f, i) => tl.to(state.joints, { ...bend(f), duration: 0.14, ease: "power2.inOut" }, 3.12 + i * 0.085));
  tl.to(state.joints, { ...OPEN, duration: 0.2, ease: "back.out(1.4)" }, 3.68).to(state.joints, { ...relaxed(), duration: 0.12 }, 3.92);

  // 3.95 → 4.85 · Exploded view: pull back, all sixteen motors slide out of the forearm, hold, back together.
  tl.to(state, { reveal: 1, duration: 0.25, ease: "power2.inOut" }, 3.95)
    .to(r, { x: 0.12, duration: 0.25 }, 4.0)
    .to(state, { explode: 1, duration: 0.3, ease: "power2.inOut" }, 4.12)
    .to(state, { tendons: 1, duration: 0.25 }, 4.2)
    .to(state, { tendons: 0, duration: 0.2 }, 4.6)
    .to(state, { explode: 0, duration: 0.25, ease: "power2.inOut" }, 4.62);

  // 4.85 → 5.2 · Intelligence: a drawing of the hand, pulled in a little for the diagram.
  tl.to(state, { wireframe: 1, reveal: 0.35, zoom: 0.9, rim: 0.45, duration: 0.35 }, 4.85).to(r, { x: 0, duration: 0.35 }, 4.9);

  tl.set({}, {}, STORY_LENGTH); // the timeline always spans the whole story
  return tl;
}

/**
 * Scroll position → timeline time. `bounds` are the scroll positions where
 * each segment starts, plus the end of the last one (STORY_LENGTH + 1 values).
 */
export function scrollToStoryTime(scroll: number, bounds: number[]): number {
  if (scroll <= bounds[0]) return 0;
  for (let i = 0; i < bounds.length - 1; i++) {
    if (scroll < bounds[i + 1]) return i + (scroll - bounds[i]) / Math.max(1, bounds[i + 1] - bounds[i]);
  }
  return bounds.length - 1;
}
