/**
 * Picture-in-picture of the second camera over the main camera stage: the image at the
 * playhead with its own overlay. Click it (or the swap button) to make it the main view; fold
 * it to a tab; move it to another corner. No zoom here: swap to zoom.
 */

import { useMemo } from "react";
import { ArrowLeftRight, ChevronDown, Move } from "lucide-react";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { useViewStore } from "../store/useViewStore";
import {
  ALL_LAYERS,
  LAYER_COLOUR,
  frameScene,
  maskedSamples,
  nextCorner,
  otherCamera,
  overlayPoints,
  overlayPolylines,
  sceneMarks,
  type InsetCorner,
} from "../lib/frameOverlay";
import { isStaticCamera } from "../lib/objectFollow";
import { ImageText } from "./CandidateLabels";
import type { FrameResponse, ObjectDetectEvidence, PoseReachInfo, SceneUnderstandingRecord } from "../types/api";
import { frameSrc } from "../lib/demo";

const CAMERA_LABEL = { eih: "Eye-in-hand", ext: "External" } as const;
/** G8: the external camera is the static camera that guides the tool. */
const STATIC_CAMERA_LABEL = { eih: "Wrist", ext: "Static" } as const;

/** Bottom corners sit above the stage toolbar and readout. */
const CORNER_CLASS: Record<InsetCorner, string> = {
  "top-left": "top-2 left-2",
  "top-right": "top-2 right-2",
  "bottom-left": "bottom-14 left-2",
  "bottom-right": "bottom-14 right-2",
};

function pathOf(points: number[]): string {
  let d = "";
  for (let i = 0; i + 1 < points.length; i += 2) d += `${i === 0 ? "M" : "L"}${points[i]},${points[i + 1]}`;
  return d;
}

/**
 * A camera frame with its full overlay, filling its (positioned) parent: an `<img>` and an SVG
 * in image pixel coordinates. No zoom or pan.
 */
/** `detect`: G7 evidence of a detection on this frame, to draw its candidates' outlines; `scene`: of a survey frame, its proposals. */
export function FrameView({
  frame,
  pose,
  detect,
  scene,
}: {
  frame: FrameResponse;
  pose?: PoseReachInfo | undefined;
  detect?: ObjectDetectEvidence | null | undefined;
  scene?: SceneUnderstandingRecord | undefined;
}) {
  const marks = useMemo(() => (scene ? sceneMarks(scene, frame) : []), [scene, frame]);
  const lines = useMemo(
    () => [...overlayPolylines(frame, ALL_LAYERS, pose, detect), ...marks.map((m) => m.polyline)],
    [frame, pose, detect, marks],
  );
  const points = useMemo(() => overlayPoints(frame, ALL_LAYERS), [frame]);
  const masked = useMemo(() => maskedSamples(frame, ALL_LAYERS), [frame]);
  // Dense edge matches (G7: a few hundred per frame) get smaller dots than sparse calipers.
  const r = Math.max(1.5, (frame.width / 110) * (points.length > 60 || masked.length > 0 ? 0.55 : 1));
  return (
    <>
      <img
        src={frameSrc(frame)}
        alt=""
        className="absolute inset-0 h-full w-full"
        style={{ imageRendering: "pixelated" }}
        draggable={false}
      />
      <svg viewBox={`0 0 ${frame.width} ${frame.height}`} className="absolute inset-0 h-full w-full" aria-hidden>
        {lines.map((l) => (
          <path
            key={l.id}
            d={pathOf(l.points)}
            fill="none"
            stroke={l.stroke}
            strokeWidth={1.5}
            vectorEffect="non-scaling-stroke"
            {...(l.dash ? { strokeDasharray: l.dash.join(" ") } : {})}
          />
        ))}
        {/* G8: samples masked behind the predicted robot, hollow */}
        {masked.map((p) => (
          <circle
            key={p.id}
            cx={p.x}
            cy={p.y}
            r={r}
            fill="none"
            stroke={LAYER_COLOUR.robot}
            strokeWidth={1}
            vectorEffect="non-scaling-stroke"
          />
        ))}
        {points.map((p) => (
          <circle key={p.id} cx={p.x} cy={p.y} r={r} fill={p.valid ? LAYER_COLOUR.stations : "#ef4444"} />
        ))}
        {marks.map((m) => (
          <ImageText key={m.polyline.id} x={m.x} y={m.y} size={frame.width / 45} colour={m.colour}>
            {m.text}
          </ImageText>
        ))}
      </svg>
    </>
  );
}

export function CameraInset() {
  const activeCamera = useGuidanceStore((s) => s.activeCamera);
  const frame = useGuidanceStore((s) => s.insetFrame);
  const run = useGuidanceStore((s) => s.runData);
  const pose = run?.pose_reach;
  const swapCameras = useGuidanceStore((s) => s.swapCameras);
  const folded = useViewStore((s) => s.insetFolded);
  const setFolded = useViewStore((s) => s.setInsetFolded);
  const corner = useViewStore((s) => s.insetCorner);
  const setCorner = useViewStore((s) => s.setInsetCorner);

  const camera = otherCamera(activeCamera);
  const label = (isStaticCamera(run) ? STATIC_CAMERA_LABEL : CAMERA_LABEL)[camera];
  // Only ever this camera's frame: during a swap the store may briefly hold the old one.
  const shown = frame && frame.camera === camera ? frame : null;

  const place = `pointer-events-auto absolute z-10 ${CORNER_CLASS[corner]}`;

  if (folded) {
    return (
      <button
        type="button"
        onClick={() => setFolded(false)}
        className={`${place} rounded-control border border-line bg-surface/90 px-2 py-1 text-[11px] font-medium text-fg shadow-sm backdrop-blur-xs hover:bg-surface`}
        title={`Show the ${label.toLowerCase()} camera in a corner`}
      >
        {label} ▸
      </button>
    );
  }

  const w = shown?.width ?? 4;
  const h = shown?.height ?? 3;
  const iconButton =
    "grid size-5 place-items-center rounded text-fg-muted hover:bg-line/60 hover:text-fg focus-visible:outline-2 focus-visible:outline-signal";

  return (
    <figure
      className={`${place} w-[30%] max-w-[300px] min-w-[150px] overflow-hidden rounded-control border border-line bg-surface shadow-md`}
      aria-label={`${label} camera inset`}
    >
      <figcaption className="flex h-6 items-center gap-1 border-b border-line px-1.5 text-[11px]">
        <span className="min-w-0 flex-1 truncate font-medium text-fg">{label}</span>
        <button type="button" className={iconButton} onClick={swapCameras} aria-label={`Make ${label} the main view`} title="Swap with the main view">
          <ArrowLeftRight className="size-3.5" />
        </button>
        <button type="button" className={iconButton} onClick={() => setCorner(nextCorner(corner))} aria-label="Move to the next corner" title="Move to the next corner">
          <Move className="size-3.5" />
        </button>
        <button type="button" className={iconButton} onClick={() => setFolded(true)} aria-label="Fold the inset" title="Fold">
          <ChevronDown className="size-3.5" />
        </button>
      </figcaption>
      <button
        type="button"
        onClick={swapCameras}
        className="relative block w-full bg-ground"
        style={{ aspectRatio: `${w} / ${h}` }}
        title="Swap with the main view"
        aria-label={`${label} camera at the playhead; click to make it the main view`}
      >
        {shown ? (
          <FrameView frame={shown} pose={pose} scene={frameScene(run, shown)} />
        ) : (
          <span className="absolute inset-0 grid place-items-center text-[11px] text-fg-muted">Loading…</span>
        )}
      </button>
    </figure>
  );
}
