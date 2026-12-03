import { useMemo } from "react";
import { LineChart, type Marker, type Series } from "@vitavision/charts";
import { Badge, ReadoutStrip } from "@vitavision/ui";
import { useGuidanceStore } from "../store/useGuidanceStore";

export function TelemetryPanel() {
  const runData = useGuidanceStore((s) => s.runData);
  const stepIndex = useGuidanceStore((s) => s.stepIndex);
  const setStepIndex = useGuidanceStore((s) => s.setStepIndex);
  const setPlaying = useGuidanceStore((s) => s.setPlaying);

  const steps = runData?.log.steps ?? [];
  const summary = runData?.log.summary;
  const current = steps[stepIndex];

  const hasUncertainty = useMemo(
    () => steps.some((s) => s.observation.sigma_lat_mm != null),
    [steps],
  );

  const errorSeries: Series[] = useMemo(() => {
    const out: Series[] = [
      {
        name: "Cross-Track (mm)",
        points: steps.map((s) => ({ x: s.sim_time_s, y: s.error.cross_track_mm })),
      },
      {
        name: "Yaw (°)",
        points: steps.map((s) => ({ x: s.sim_time_s, y: s.error.yaw_deg })),
      },
    ];
    if (hasUncertainty) {
      out.push(
        {
          name: "+2σ Lat (mm)",
          points: steps.map((s) => ({
            x: s.sim_time_s,
            y: 2 * (s.observation.sigma_lat_mm ?? 0),
          })),
        },
        {
          name: "-2σ Lat (mm)",
          points: steps.map((s) => ({
            x: s.sim_time_s,
            y: -2 * (s.observation.sigma_lat_mm ?? 0),
          })),
        },
      );
    }
    return out;
  }, [steps, hasUncertainty]);

  const kinSeries: Series[] = useMemo(
    () => [
      {
        name: "Manipulability ×100",
        points: steps.map((s) => ({ x: s.sim_time_s, y: s.manipulability * 100 })),
      },
      {
        name: "Obs Age (ms / 10)",
        points: steps.map((s) => ({ x: s.sim_time_s, y: s.observation.age_ms / 10 })),
      },
    ],
    [steps],
  );

  const markers: Marker[] = useMemo(() => {
    if (!current) return [];
    return [
      {
        position: current.sim_time_s,
        tone: "signal",
        label: `${current.sim_time_s.toFixed(2)}s`,
      },
    ];
  }, [current]);

  if (!summary || !current) {
    return (
      <div className="grid h-full place-items-center p-4 text-xs text-fg-muted">
        Run a simulation to inspect telemetry…
      </div>
    );
  }

  const pickTime = (x: number) => {
    if (steps.length === 0) return;
    setPlaying(false);
    let best = 0;
    let bestDist = Math.abs(steps[0]!.sim_time_s - x);
    for (let i = 1; i < steps.length; i++) {
      const d = Math.abs(steps[i]!.sim_time_s - x);
      if (d < bestDist) {
        bestDist = d;
        best = i;
      }
    }
    setStepIndex(best);
  };

  return (
    <div className="flex h-full flex-col gap-2.5 overflow-y-auto bg-surface p-2.5">
      <div className="flex items-center justify-between">
        <span className="text-xs font-semibold text-fg">Run Metrics & Telemetry</span>
        <Badge tone={summary.success ? "normal" : "defect"}>
          {summary.success ? "Gate Passed" : "Gate Failed"}
        </Badge>
      </div>

      <ReadoutStrip
        items={[
          { label: "CT RMS", value: `${summary.cross_track_rms_mm.toFixed(3)} mm` },
          { label: "CT Max", value: `${summary.cross_track_max_mm.toFixed(3)} mm` },
          { label: "Yaw RMS", value: `${summary.yaw_rms_deg.toFixed(2)}°` },
          { label: "Coverage", value: `${summary.tracking_coverage_pct.toFixed(1)}%` },
          {
            label: "NEES Mean",
            value: summary.nees_mean != null ? summary.nees_mean.toFixed(2) : "—",
          },
          {
            label: "95% Unc Cov",
            value:
              summary.uncertainty_coverage_95_pct != null
                ? `${summary.uncertainty_coverage_95_pct.toFixed(0)}%`
                : "—",
          },
        ]}
      />

      <div className="rounded-panel border border-line bg-ground/40 p-2">
        <LineChart
          series={errorSeries}
          label="Task Tracking Error (click to scrub)"
          xLabel="Simulated time (s)"
          yLabel="mm / deg"
          markers={markers}
          onPick={pickTime}
          height={195}
        />
      </div>

      <div className="rounded-panel border border-line bg-ground/40 p-2">
        <LineChart
          series={kinSeries}
          label="Manipulability & Observation Age"
          xLabel="Simulated time (s)"
          yLabel="scaled"
          markers={markers}
          onPick={pickTime}
          height={175}
        />
      </div>

      <div className="rounded-panel border border-line bg-ground/40 p-2 text-[11px] text-fg-muted">
        <div className="mb-1 flex items-center justify-between font-medium text-fg">
          <span>Step {current.step} Diagnostics</span>
          <span className="font-mono">{current.assumed_calibration_version}</span>
        </div>
        <div className="grid grid-cols-2 gap-x-3 gap-y-1 font-mono">
          <span>cross_track: {current.error.cross_track_mm.toFixed(3)} mm</span>
          <span>yaw_err: {current.error.yaw_deg.toFixed(3)}°</span>
          <span>standoff_err: {current.error.standoff_mm.toFixed(3)} mm</span>
          <span>progress: {(current.error.progress_frac * 100).toFixed(1)}%</span>
          <span>obs_age: {current.observation.age_ms.toFixed(1)} ms</span>
          <span>wall_step: {current.wall_step_ms.toFixed(3)} ms</span>
        </div>
        {current.command.reason && (
          <p className="mt-1.5 text-amber-500">reason: {current.command.reason}</p>
        )}
      </div>
    </div>
  );
}
