/**
 * G7 at the playhead in one line: Detect · Track · Follow, the current phase highlighted, one
 * key number per phase (candidates and margin · inliers and σ · follow error at the part).
 */

import { useMemo } from "react";
import { latestDetection, stripReadout, type StoryPhase } from "../lib/g7Story";
import { useGuidanceStore } from "../store/useGuidanceStore";
import type { RunResponse } from "../types/api";

const PHASES: { id: StoryPhase; label: string; hint: string }[] = [
  {
    id: "detect",
    label: "Detect",
    hint: "Cold-start detection: hypotheses refined and verified. The best must leave fewer model edges unexplained than the runner-up by the margin shown, or it is ambiguous.",
  },
  {
    id: "track",
    label: "Track",
    hint: "Edge tracker: share of edge samples that are inliers, and the filter's 1σ position (root sum of squares). Coast: time since the last fused measurement.",
  },
  {
    id: "follow",
    label: "Follow",
    hint: "Follow error at the part: where the part appears to the camera versus where it would to the goal camera (truth, for scoring only).",
  },
];

/** `studio`: on the 3D view in theme tokens; `present`: on the dark presentation caption. */
export function G7StatusStrip({ run, variant = "studio" }: { run: RunResponse; variant?: "studio" | "present" }) {
  const stepIndex = useGuidanceStore((s) => s.stepIndex);
  const latest = useMemo(() => latestDetection(run.log.steps), [run]);
  const k = Math.min(stepIndex, run.log.steps.length - 1);
  const r = stripReadout(run, latest, k);
  const present = variant === "present";
  return (
    <div
      role="status"
      aria-label="Detect, track, follow"
      data-testid="g7-status-strip"
      className={`flex items-stretch gap-px overflow-hidden rounded-control text-[11px] ${
        present ? "bg-white/10" : "border border-line bg-line"
      }`}
    >
      {PHASES.map(({ id, label, hint }) => {
        const cell = r[id];
        const on = r.phase === id;
        return (
          <div
            key={id}
            aria-current={on ? "step" : undefined}
            title={hint}
            className={`flex min-w-0 items-center gap-1 px-1.5 py-1 transition-colors ${
              present
                ? on
                  ? "bg-black/70 text-white"
                  : "bg-black/45 text-white/55"
                : on
                  ? "bg-surface text-fg"
                  : "bg-surface/85 text-fg-muted"
            }`}
            style={on ? { boxShadow: `inset 0 -2px 0 ${cell.colour}` } : undefined}
          >
            <span
              className={`inline-block size-2 shrink-0 rounded-full ${on ? "" : "opacity-50"}`}
              style={{ backgroundColor: cell.colour }}
            />
            <span className="font-semibold">{label}</span>
            <span className="truncate font-mono text-[10px] tabular-nums">{cell.value}</span>
          </div>
        );
      })}
    </div>
  );
}
