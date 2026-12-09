import { useMemo } from "react";
import type { Band, Marker } from "@vitavision/charts";
import type { StepRecord } from "../types/api";
import { groupTotals, stackedSeries } from "../lib/stageTiming";
import { ChartCard } from "./ChartCard";

/** Props every timeline chart shares (see the `common` object of the dock's plots). */
export interface TimelineCommon {
  xEnd: number;
  overlays: { bands: Band[]; markers: Marker[] };
  cursor: number;
  onHover: (t: number | null) => void;
  onPick: (t: number) => void;
  hovering: boolean;
}

/** Whether any step of the run carries stage timing (absent on wasm runs and older logs). */
export const hasStageTiming = (steps: readonly StepRecord[]): boolean =>
  steps.some((s) => s.stage_wall_ms != null);

/** Wall time of each pipeline stage per step, stacked, on the dock's time axis. */
export function StageTimeCard({
  steps,
  idx,
  common,
}: {
  steps: readonly StepRecord[];
  idx: number;
  common: TimelineCommon;
}) {
  const series = useMemo(() => stackedSeries(steps), [steps]);
  const step = steps[idx];
  const readout = step
    ? groupTotals(step)
        .filter((g) => g.ms > 0)
        .map((g) => ({ label: g.name, text: `${g.name.split(" ")[0]} ${g.ms.toFixed(1)}` }))
    : [];
  return (
    <ChartCard
      title="Stage wall time"
      unit="ms per step"
      caption="Host wall time spent in each pipeline stage of a step, stacked, measured on the machine that computed the run (not simulated time). Perception: understand + detect + track. Render is simulator cost that a deployed pipeline does not pay. Steps without a camera frame only run control. Other scenario families report render and perception together as one unsplit capture block."
      series={series}
      refs={[]}
      readout={readout}
      {...common}
    />
  );
}
