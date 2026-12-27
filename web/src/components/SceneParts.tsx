/** Small shared pieces of the 3D views: the playhead source, a progressive polyline, legend rows. */

import { useLayoutEffect, useRef } from "react";
import { useThree } from "@react-three/fiber";
import { Line } from "@react-three/drei";
import type { PlayheadSource } from "@vitavision/three-react";
import { useGuidanceStore } from "../store/useGuidanceStore";

/**
 * The playback position, read by `FrameTree` (and per-step layers) once per rendered frame,
 * so what they pose moves without a React render.
 */
export const PLAYHEAD: PlayheadSource = { get: () => useGuidanceStore.getState().stepIndex };

/** Step at the playhead, clamped to `[0, n - 1]`. */
export function playheadStep(n: number): number {
  return Math.max(0, Math.min(n - 1, Math.round(PLAYHEAD.get())));
}

/**
 * A path drawn up to point `upTo`. The whole polyline is uploaded once; playback only moves
 * the draw range, instead of rebuilding a growing line geometry on every step.
 */
export function ProgressiveLine({
  points,
  upTo,
  color,
  lineWidth = 1.8,
  dashed = false,
}: {
  points: [number, number, number][];
  upTo: number;
  color: string;
  lineWidth?: number;
  dashed?: boolean;
}) {
  const ref = useRef<{ geometry: { instanceCount: number } } | null>(null);
  const invalidate = useThree((s) => s.invalidate);
  useLayoutEffect(() => {
    if (ref.current) ref.current.geometry.instanceCount = Math.max(0, upTo);
    invalidate();
  }, [upTo, points, invalidate]);
  if (points.length < 2) return null;
  return (
    <Line
      ref={ref as never}
      points={points}
      color={color}
      lineWidth={lineWidth}
      {...(dashed ? { dashed: true, dashSize: 0.004, gapSize: 0.003 } : {})}
    />
  );
}

export function LegendRow({ color, label, dot }: { color: string; label: string; dot?: boolean }) {
  return (
    <div className="flex items-center gap-1.5">
      <span
        className={`inline-block shrink-0 ${dot ? "size-2 rounded-full" : "h-0.5 w-3 rounded"}`}
        style={{ backgroundColor: color }}
      />
      <span className="min-w-0 wrap-anywhere">{label}</span>
    </div>
  );
}
