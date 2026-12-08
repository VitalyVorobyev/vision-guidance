/**
 * G7: text written over the wrist image (place inside an `ImageStage`): the fit of each
 * detection hypothesis at the top of its outline (unambiguous: the winner says "best" in the
 * track colour; ambiguous: every hypothesis in violet, none called best), and the survey's
 * proposals with their verdicts.
 */

import type { ReactNode } from "react";
import { imageViewBox, useScreenPx, useStage } from "@vitavision/stage2d";
import { CANDIDATE_COLOUR, candidateAnchors, spreadLabels, type SceneMark } from "../lib/frameOverlay";
import { TRACK_PHASE_COLOUR } from "../lib/objectFollow";
import type { FrameResponse, ObjectDetectEvidence } from "../types/api";

/** Outlined text in image coordinates, legible over any frame. */
export function ImageText({
  x,
  y,
  size,
  colour,
  anchor = "start",
  children,
}: {
  x: number;
  y: number;
  size: number;
  colour: string;
  anchor?: "start" | "middle";
  children: ReactNode;
}) {
  return (
    <text
      x={x}
      y={y}
      fill={colour}
      stroke="rgba(0,0,0,0.75)"
      strokeWidth={size * 0.27}
      style={{ paintOrder: "stroke" }}
      fontSize={size}
      fontFamily="IBM Plex Mono, monospace"
      textAnchor={anchor}
    >
      {children}
    </text>
  );
}

export function CandidateLabels({ frame, detect }: { frame: FrameResponse; detect: ObjectDetectEvidence }) {
  const { image } = useStage();
  const px = useScreenPx();
  const anchors = spreadLabels(candidateAnchors(frame), px(120), px(14));
  return (
    <svg className="pointer-events-none absolute inset-0 h-full w-full" viewBox={imageViewBox(image)} aria-hidden>
      {anchors.map(({ rank, x, y }) => {
        const c = detect.candidates[rank];
        if (!c) return null;
        const winner = !detect.ambiguous && rank === 0;
        const colour = detect.ambiguous ? TRACK_PHASE_COLOUR.ambiguous : winner ? TRACK_PHASE_COLOUR.tracked : CANDIDATE_COLOUR;
        return (
          <ImageText key={rank} x={x} y={y - px(6)} size={px(11)} colour={colour} anchor="middle">
            {`${winner ? "best" : `#${rank + 1}`} · fit ${(c.inlier_ratio * 100).toFixed(0)} %`}
          </ImageText>
        );
      })}
    </svg>
  );
}

/** The survey frame's proposal labels (see `sceneMarks`). */
export function SceneLabels({ marks }: { marks: readonly SceneMark[] }) {
  const { image } = useStage();
  const px = useScreenPx();
  return (
    <svg className="pointer-events-none absolute inset-0 h-full w-full" viewBox={imageViewBox(image)} aria-hidden>
      {marks.map((m) => (
        <ImageText key={m.polyline.id} x={m.x} y={m.y} size={px(11)} colour={m.colour}>
          {m.text}
        </ImageText>
      ))}
    </svg>
  );
}
