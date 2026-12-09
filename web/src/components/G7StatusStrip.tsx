/**
 * G7 at the playhead in one line: [Understand ·] Detect · Track · Follow, the current phase
 * highlighted, one key number per phase (source and latency · candidates and margin · inliers
 * and σ · follow error at the part). Cluttered scenes add the Understand cell and, at the end,
 * the run's verdict: right part or wrong part. A static-camera run (G8) reads Detect · Track ·
 * Guide; while the robot hides the part from the camera, the Track cell carries the reason
 * ("occluded by robot") as a tag and says how long the filter has coasted.
 */

import { useMemo } from "react";
import { latestDetection, stripReadout, type StoryPhase, type StripCell } from "../lib/g7Story";
import { useGuidanceStore } from "../store/useGuidanceStore";
import type { RunResponse } from "../types/api";

const PHASES: { id: StoryPhase; label: string; hint: string }[] = [
  {
    id: "understand",
    label: "Understand",
    hint: "Which part is the target, and where, from a survey image before any metric tracking: the source of the regions, the modelled latency, and the hypotheses searched.",
  },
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

/** G8: a static camera guides the tool to a pose relative to the part (ADR 0018). */
const GUIDE_PHASE = {
  id: "follow" as const,
  label: "Guide",
  hint: "Tool error to its goal above the part (truth, for scoring only). While the robot hides the part from the static camera, the tool is guided on the held estimate.",
};

/** `studio`: on the 3D view in theme tokens; `present`: on the dark presentation caption. */
export function G7StatusStrip({ run, variant = "studio" }: { run: RunResponse; variant?: "studio" | "present" }) {
  const stepIndex = useGuidanceStore((s) => s.stepIndex);
  const latest = useMemo(() => latestDetection(run.log.steps), [run]);
  const k = Math.min(stepIndex, run.log.steps.length - 1);
  const r = stripReadout(run, latest, k);
  const present = variant === "present";
  const phases = PHASES.filter((p) => p.id !== "understand" || r.understand).map((p) =>
    p.id === "follow" && r.staticCamera ? GUIDE_PHASE : p,
  );
  const last = r.staticCamera ? "guide" : "follow";
  return (
    <div
      role="status"
      aria-label={r.understand ? `Understand, detect, track, ${last}` : `Detect, track, ${last}`}
      data-testid="g7-status-strip"
      className={`flex items-stretch gap-px overflow-hidden rounded-control text-[11px] ${
        r.understand ? "flex-wrap" : ""
      } ${present ? "bg-white/10" : "border border-line bg-line"}`}
    >
      {phases.map(({ id, label, hint }) => {
        const cell = (r[id] ?? r.detect) as StripCell;
        const on = r.phase === id;
        return (
          <div
            key={id}
            aria-current={on ? "step" : undefined}
            title={cell.title ?? hint}
            className={`flex min-w-0 items-center gap-1 px-1.5 py-1 transition-colors ${
              r.understand ? "grow" : ""
            } ${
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
            {cell.badge && (
              <span className="shrink-0 rounded-sm border border-current px-1 text-[9px] leading-tight opacity-80">
                {cell.badge}
              </span>
            )}
            {/* G8: the robot hides the part; next to the label, so a narrow strip never cuts it off. */}
            {id === "track" && r.hidden && (
              <span
                data-testid="g8-hidden-by-robot"
                title={r.hidden.title}
                className="shrink-0 rounded-sm px-1 text-[10px] leading-tight font-semibold whitespace-nowrap text-white"
                style={{ backgroundColor: r.hidden.colour }}
              >
                {r.hidden.value}
              </span>
            )}
            {/* The Understand value (source, model and version) wraps rather than being cut off. */}
            <span
              className={`${id === "understand" ? "break-all" : "truncate"} font-mono text-[10px] tabular-nums`}
            >
              {cell.value}
            </span>
          </div>
        );
      })}
      {r.score && (
        <div
          data-testid="g7-scene-score"
          title={r.score.title}
          className="flex shrink-0 grow items-center justify-center px-2 py-1 font-semibold text-white"
          style={{ backgroundColor: r.score.colour }}
        >
          {r.score.value}
        </div>
      )}
    </div>
  );
}
