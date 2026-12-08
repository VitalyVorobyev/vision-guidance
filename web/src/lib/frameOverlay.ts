/**
 * What to draw over a camera frame, and which camera leads in a scenario. Pure; shared by the
 * main camera stage and the picture-in-picture inset.
 */

import type { FrameResponse, PoseReachInfo, PreviewSceneResponse, RunResponse } from "../types/api";

export type CameraId = "eih" | "ext";
export type InsetCorner = "top-left" | "top-right" | "bottom-left" | "bottom-right";

/** The overlay families a viewer can switch on and off. */
export type OverlayLayer = "prior" | "refined" | "offset" | "uncertainty" | "stations";
export type OverlayVisibility = Record<OverlayLayer, boolean>;
export const ALL_LAYERS: OverlayVisibility = {
  prior: true,
  refined: true,
  offset: true,
  uncertainty: true,
  stations: true,
};

export const LAYER_COLOUR: Record<OverlayLayer, string> = {
  prior: "#f59e0b",
  refined: "#22d3ee",
  offset: "#10b981",
  uncertainty: "#f43f5e",
  stations: "#84cc16",
};

const PRIOR_LABELS = new Set(["semantic_prior", "prior_arc", "raw_mask", "registered_model"]);
/**
 * G7: the fitted 3D model's edges projected into the image, one two-point segment per
 * polyline. In the "refined" layer: the same cyan as the estimated-pose ghost in the 3D view.
 */
export const MODEL_FIT_LABEL = "model_fit";
const OFFSET_LABELS = new Set(["offset_contour", "target", "goal_features"]);

/** Which overlay family a server polyline label belongs to. */
export function layerOf(label: string): OverlayLayer {
  if (PRIOR_LABELS.has(label)) return "prior";
  if (OFFSET_LABELS.has(label)) return "offset";
  if (label === "uncertainty_2sigma") return "uncertainty";
  return "refined";
}

export interface OverlayPolyline {
  id: string;
  /** Flat `[u0, v0, u1, v1, ...]` in image pixels; closed loops repeat the first point. */
  points: number[];
  stroke: string;
  dash?: number[];
}

export interface OverlayPoint {
  id: string;
  x: number;
  y: number;
  valid: boolean;
}

/**
 * Polylines to draw over `frame`: the server's overlay filtered by `visible`, plus (pose reach)
 * a short error line from each current feature to its goal pixel.
 */
export function overlayPolylines(
  frame: FrameResponse,
  visible: OverlayVisibility,
  pose?: PoseReachInfo | undefined,
): OverlayPolyline[] {
  const items: OverlayPolyline[] = [];
  // Ids are React keys: a label repeated over many polylines (G7's model segments) gets a suffix.
  const seen = new Map<string, number>();
  for (const pl of frame.overlay.polylines) {
    const layer = layerOf(pl.label);
    if (!visible[layer]) continue;
    const flat: number[] = [];
    for (const [u, v] of pl.points) flat.push(u, v);
    if (pl.closed && pl.points.length > 0) flat.push(pl.points[0]![0], pl.points[0]![1]);
    const n = seen.get(pl.label) ?? 0;
    seen.set(pl.label, n + 1);
    items.push({
      id: n === 0 ? pl.label : `${pl.label}#${n}`,
      points: flat,
      stroke: LAYER_COLOUR[layer],
      ...(layer === "prior" ? { dash: [5, 4] } : {}),
    });
  }
  // Pose-reach goal pixels belong to the eye-in-hand camera (including its left stereo channel).
  const camTag = frame.camera as string;
  if (pose && visible.stations && (camTag === "eih" || camTag === "eih_left")) {
    const pts = frame.overlay.points;
    if (pts.length === pose.goal_pixels.length) {
      pts.forEach((pt, i) => {
        const g = pose.goal_pixels[i]!;
        items.push({ id: `err_${i}`, points: [pt.u, pt.v, g[0], g[1]], stroke: "#ef4444" });
      });
    }
  }
  return items;
}

export function overlayPoints(frame: FrameResponse, visible: OverlayVisibility): OverlayPoint[] {
  if (!visible.stations) return [];
  return frame.overlay.points.map((pt, i) => ({ id: `st_${i}`, x: pt.u, y: pt.v, valid: pt.valid }));
}

/**
 * The camera whose image drives perception in a scenario, shown large by default: the
 * overhead camera when the server tags the scenario "external camera" (one external image
 * drives an open-loop path: E1, E2), the wrist camera otherwise. Older servers send no tags:
 * then E1 and E2 by slug.
 */
export function primaryCamera(scenarioSlug: string, tags?: readonly string[]): CameraId {
  if (tags) return tags.includes("external camera") ? "ext" : "eih";
  return /^e[12]_/.test(scenarioSlug) ? "ext" : "eih";
}

export function otherCamera(c: CameraId): CameraId {
  return c === "eih" ? "ext" : "eih";
}

/** True when `run` (or `preview`) carries an active calibrated stereo pair for `cam`. */
export function hasStereoPairForCamera(
  run: Pick<RunResponse | PreviewSceneResponse, "stereo_rig"> | null | undefined,
  cam: CameraId,
): boolean {
  const rig = run?.stereo_rig;
  if (!rig) return false;
  return cam === "eih"
    ? rig.eih_left_in_cam != null && rig.eih_right_in_cam != null
    : rig.ext_left_world != null && rig.ext_right_world != null;
}

/** Physical stereo baseline in millimetres for `cam` when its stereo rig is active. */
export function stereoBaselineMm(
  run: Pick<RunResponse | PreviewSceneResponse, "stereo_rig"> | null | undefined,
  cam: CameraId,
): number | null {
  if (!hasStereoPairForCamera(run, cam)) return null;
  const rig = run?.stereo_rig;
  if (!rig) return null;
  return cam === "eih" ? rig.eih_baseline_mm : rig.ext_baseline_mm;
}

const CORNERS: InsetCorner[] = ["top-right", "bottom-right", "bottom-left", "top-left"];

/** The next corner clockwise, for the inset's "move" button. */
export function nextCorner(c: InsetCorner): InsetCorner {
  return CORNERS[(CORNERS.indexOf(c) + 1) % CORNERS.length]!;
}
