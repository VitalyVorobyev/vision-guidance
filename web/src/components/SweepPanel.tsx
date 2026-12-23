import { useMemo } from "react";
import { LineChart, type Series } from "@vitavision/charts";
import { Badge, Button, Table, type Column } from "@vitavision/ui";
import { Activity, RefreshCw } from "lucide-react";
import { verdictText } from "../lib/runModel";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { BuiltInOnly, useOtherCell } from "./CellMenu";
import { ErrorCallout } from "./ErrorCallout";
import { familyFlags, runFamily, scenarioFamily } from "../lib/runFamily";
import type { StepRecord, SweepPoint } from "../types/api";

export function SweepPanel() {
  const activeScenario = useGuidanceStore((s) => s.activeScenario);
  const sweepData = useGuidanceStore((s) => s.sweepData);
  const sweepScenario = useGuidanceStore((s) => s.sweepScenario);
  const loadingSweep = useGuidanceStore((s) => s.loadingSweep);
  const sweepError = useGuidanceStore((s) => s.sweepError);
  const runLatencySweep = useGuidanceStore((s) => s.runLatencySweep);
  const runData = useGuidanceStore((s) => s.runData);
  const otherCell = useOtherCell();
  const otherChanges = useGuidanceStore((s) => Object.keys(s.changes).some((k) => k !== "seed"));
  const scenarios = useGuidanceStore((s) => s.scenarios);
  const sweptMeta = scenarios.find((d) => d.slug === sweepScenario);
  // These runs guide to a pose and follow no contour, so they have no contour errors.
  const sweepsPose = familyFlags(scenarioFamily(sweepScenario ?? "", sweptMeta)).cameraPath;
  const showsPose = familyFlags(runFamily(runData)).cameraPath;
  const setStepIndex = useGuidanceStore((s) => s.setStepIndex);

  const sweepSeries: Series[] = useMemo(() => {
    if (sweepData.length === 0) return [];
    return [
      {
        name: "Cross-Track RMS (mm)",
        points: sweepData.map((p) => ({ x: p.param_value, y: p.cross_track_rms_mm ?? NaN })),
      },
      {
        name: "Yaw RMS (deg)",
        points: sweepData.map((p) => ({ x: p.param_value, y: p.yaw_rms_deg ?? NaN })),
      },
    ];
  }, [sweepData]);

  const sweepColumns: Column<SweepPoint>[] = useMemo(
    () => [
      { key: "delay", header: "Delay (ms)", numeric: true, cell: (r) => r.param_value.toFixed(0) },
      ...(sweepsPose
        ? []
        : ([
            {
              key: "ct",
              header: "CT RMS (mm)",
              numeric: true,
              cell: (r) => r.cross_track_rms_mm?.toFixed(3) ?? "—",
            },
            {
              key: "max",
              header: "CT Max (mm)",
              numeric: true,
              cell: (r) => r.cross_track_max_mm?.toFixed(3) ?? "—",
            },
            { key: "yaw", header: "Yaw RMS (°)", numeric: true, cell: (r) => r.yaw_rms_deg?.toFixed(3) ?? "—" },
          ] satisfies Column<SweepPoint>[])),
      {
        key: "gate",
        header: "Gate",
        cell: (r) => (
          <Badge tone={r.success ? "normal" : "defect"}>
            <span title={r.stop_not_judged}>{verdictText(r)}</span>
          </Badge>
        ),
      },
    ],
    [sweepsPose],
  );

  const stepRows = useMemo(() => {
    const steps = runData?.log.steps ?? [];
    // Sample every 10th step (10 Hz summary) for crisp readable log inspection.
    return steps.filter((_, idx) => idx % 10 === 0);
  }, [runData]);

  const stepColumns: Column<StepRecord>[] = useMemo(
    () => [
      { key: "step", header: "Step", numeric: true, cell: (r) => String(r.step) },
      { key: "t", header: "t_sim (s)", numeric: true, cell: (r) => r.sim_time_s.toFixed(2) },
      {
        key: "obs",
        header: "Obs",
        cell: (r) => (
          <Badge tone={r.observation.status === "valid" || r.observation.status === "delayed" ? "normal" : "defect"}>
            {r.observation.status}
          </Badge>
        ),
      },
      {
        key: "ctrl",
        header: "Ctrl",
        cell: (r) => <Badge tone={r.command.status === "stopped" ? "defect" : "info"}>{r.command.status}</Badge>,
      },
      ...(showsPose
        ? ([
            {
              key: "pos",
              header: "Error to goal (mm)",
              numeric: true,
              cell: (r) => r.error.pose_pos_mm?.toFixed(3) ?? "—",
            },
            {
              key: "rot",
              header: "Error to goal (°)",
              numeric: true,
              cell: (r) => r.error.pose_rot_deg?.toFixed(3) ?? "—",
            },
          ] satisfies Column<StepRecord>[])
        : ([
            {
              key: "ct",
              header: "True CT (mm)",
              numeric: true,
              cell: (r) => r.error.cross_track_mm?.toFixed(3) ?? "—",
            },
            {
              key: "obs_lat",
              header: "Obs Lat (mm)",
              numeric: true,
              cell: (r) =>
                r.observation.observed_lateral_mm !== null
                  ? r.observation.observed_lateral_mm.toFixed(3)
                  : "—",
            },
          ] satisfies Column<StepRecord>[])),
      {
        key: "inspect",
        header: "Jump",
        cell: (r) => (
          <Button size="sm" variant="secondary" onClick={() => setStepIndex(r.step)}>
            Inspect
          </Button>
        ),
      },
    ],
    [setStepIndex, showsPose],
  );

  return (
    <div className="flex h-full flex-col gap-3 overflow-y-auto bg-ground p-3">
      <div className="flex items-center justify-between rounded-panel border border-line bg-surface p-2.5">
        <div className="flex items-center gap-2 text-xs font-medium text-fg">
          <Activity className="size-4 text-signal" />
          <span>Latency Sweep ({activeScenario})</span>
        </div>
        <Button size="sm" onClick={() => void runLatencySweep()} disabled={loadingSweep || otherCell}>
          <RefreshCw className={`size-3.5 ${loadingSweep ? "animate-spin" : ""}`} />
          Run 0–120 ms Sweep
        </Button>
      </div>

      {otherChanges && (
        <p className="text-xs text-fg">
          A sweep uses the scenario with its own settings and, if you have changed it, your seed. Your other changes
          have no effect on it.
        </p>
      )}
      <BuiltInOnly what="A sweep" />
      {sweepError && <ErrorCallout title={`The sweep of ${sweepScenario} failed`} messages={sweepError} />}

      {sweepData.length > 0 && (
        <p className={`text-xs ${sweepScenario === activeScenario ? "text-fg-muted" : "text-amber-500"}`}>
          Result for {sweepScenario}
          {sweepScenario !== activeScenario && ". Another scenario is chosen now."}
        </p>
      )}
      {sweepData.length > 0 && (
        <div className="grid grid-cols-1 gap-3 lg:grid-cols-2">
          {sweepsPose ? (
            <p className="rounded-panel border border-line bg-surface p-2.5 text-xs text-fg-muted">
              This scenario follows no contour, so a sweep has no error to plot, only the verdict for each delay.
            </p>
          ) : (
            <div className="rounded-panel border border-line bg-surface p-2.5">
              <LineChart
                series={sweepSeries}
                label="Error vs Observation Transport Delay"
                xLabel="Delay (ms)"
                yLabel="RMS error"
                variant="fluid"
                height={210}
              />
            </div>
          )}
          <div className="rounded-panel border border-line bg-surface">
            <Table
              columns={sweepColumns}
              rows={sweepData}
              rowKey={(r) => String(r.param_value)}
              caption="Latency sweep points"
            />
          </div>
        </div>
      )}

      <div className="rounded-panel border border-line bg-surface">
        <Table
          columns={stepColumns}
          rows={stepRows}
          rowKey={(r) => String(r.step)}
          caption="Sampled ExperimentLog (truth vs assumed observation)"
        />
      </div>
    </div>
  );
}
