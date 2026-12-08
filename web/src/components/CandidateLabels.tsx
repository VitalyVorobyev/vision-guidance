/**
 * G7: the fit of each detection hypothesis, written over the wrist image at the top of its
 * outline (place inside an `ImageStage`). Unambiguous: the winner says "best" in the track
 * colour; ambiguous: every hypothesis in violet, none called best.
 */

import { imageViewBox, useScreenPx, useStage } from "@vitavision/stage2d";
import { CANDIDATE_COLOUR, candidateAnchors, spreadLabels } from "../lib/frameOverlay";
import { TRACK_PHASE_COLOUR } from "../lib/objectFollow";
import type { FrameResponse, ObjectDetectEvidence } from "../types/api";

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
        const text = `${winner ? "best" : `#${rank + 1}`} · fit ${(c.inlier_ratio * 100).toFixed(0)} %`;
        return (
          <text
            key={rank}
            x={x}
            y={y - px(6)}
            fill={colour}
            stroke="rgba(0,0,0,0.75)"
            strokeWidth={px(3)}
            style={{ paintOrder: "stroke" }}
            fontSize={px(11)}
            fontFamily="IBM Plex Mono, monospace"
            textAnchor="middle"
          >
            {text}
          </text>
        );
      })}
    </svg>
  );
}
