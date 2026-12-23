import { verdictText } from "../lib/runModel";
import { useMemo } from "react";
import { LineChart, type Series } from "@vitavision/charts";
import { Badge, Button, ReadoutStrip, Table, type Column } from "@vitavision/ui";
import { GitCompare, RefreshCw } from "lucide-react";
import { notesOfRuns } from "../lib/cells";
import { useGuidanceStore, type ComparePresetId } from "../store/useGuidanceStore";
import { ChoiceGroup, type ChoiceOption } from "./ChoiceGroup";
import type { RunSummary } from "../types/api";
import { CellNotesCallout } from "./CellMenu";
import { ErrorCallout } from "./ErrorCallout";

const COMPARE_PRESETS: ChoiceOption<ComparePresetId>[] = [
  {
    value: "e4_feedback_vs_open",
    label: "E4: Closed-Loop vs Open-Loop",
    tooltip: "Compare image-driven eye-in-hand feedback against open-loop under step disturbance",
  },
  {
    value: "e3_ekf_vs_no_ekf",
    label: "E3: Delayed vs Delay Filter",
    tooltip: "Compare uncompensated 40 ms delayed feedback against linear edge filter velocity feedforward on a moving part",
  },
  {
    value: "e2_coarse_vs_hybrid",
    label: "E2: Coarse Prior vs Subpixel-Refined",
    tooltip: "Compare a raw simulated coarse prior (perturbed ground truth, no learned model) against two-pass EdgeTracker subpixel refinement",
  },
  {
    value: "e5_nominal_vs_calib_mismatch",
    label: "E5: Laser Calib Mismatch vs Nominal",
    tooltip: "Compare calibrated 3D laser-stripe surface following against unmodeled laser-plane tilt/offset",
  },
  {
    value: "contour_bound_mpc",
    label: "E4: BoundMPC vs Plain Follower",
    tooltip: "Compare the plain contour follower against the corridor-bounded predictive speed governor (BoundMPC) at 65 mm/s",
  },
  {
    value: "stereo_vs_mono_pose_reach",
    label: "G1: Wrist Stereo vs Mono (Elevated 6-DOF)",
    tooltip: "Compare 6-DOF calibrated wrist stereo against monocular planar PBVS on a +60 mm elevated, [6°, −4°] tilted bracket",
  },
  {
    value: "stereo_vs_mono_glare",
    label: "G2: Passive Wrist Stereo vs Mono (Glare)",
    tooltip: "Compare passive wrist stereo binocular/clean-eye fallback against monocular fixed view under specular glare",
  },
  {
    value: "e0_pbvs_vs_ibvs",
    label: "E0: PBVS vs IBVS",
    tooltip: "Compare 6-DOF position-based vs image-based visual servoing",
  },
  {
    value: "e0_calib_mismatch",
    label: "E0: Calib Mismatch vs Nominal",
    tooltip: "Compare unmodeled 3 mm / 1.5 deg hand-eye offset against nominal calibration",
  },
];

/** Change of an error and whether it is an improvement; a dash if one run did not measure it. */
function change(delta: number | undefined): Pick<DeltaRow, "delta" | "improved"> {
  if (delta == null) return { delta: "—", improved: null };
  return {
    delta: `${delta >= 0 ? "+" : ""}${delta.toFixed(3)}`,
    improved: Math.abs(delta) > 1e-4 ? delta < 0 : null,
  };
}

/** Mean NEES with the mean a right covariance would give, and the joint coverage of its 95 % region. */
function uncertaintyText(s: RunSummary): string {
  if (s.nees_mean == null) return "—";
  const expected = s.nees_scale === "chi2_dof6" ? 6 : 1;
  const coverage =
    s.joint_coverage_95_pct != null ? `${s.joint_coverage_95_pct.toFixed(1)}%` : "—";
  return `${s.nees_mean.toFixed(2)} (ideal ${expected}) / ${coverage}`;
}

interface DeltaRow {
  key: string;
  metric: string;
  baseline: string;
  candidate: string;
  delta: string;
  improved: boolean | null;
}

export function ComparePanel() {
  const comparePreset = useGuidanceStore((s) => s.comparePreset);
  const compareData = useGuidanceStore((s) => s.compareData);
  const loadingCompare = useGuidanceStore((s) => s.loadingCompare);
  const compareError = useGuidanceStore((s) => s.compareError);
  const runCompare = useGuidanceStore((s) => s.runCompare);

  const errorSeries: Series[] = useMemo(() => {
    if (!compareData) return [];
    return [
      {
        name: `Baseline (${compareData.baseline.log.scenario_id})`,
        points: compareData.baseline.log.steps.map((s) => ({
          x: s.sim_time_s,
          y: Math.abs(s.error.cross_track_mm ?? NaN),
        })),
      },
      {
        name: `Candidate (${compareData.candidate.log.scenario_id})`,
        points: compareData.candidate.log.steps.map((s) => ({
          x: s.sim_time_s,
          y: Math.abs(s.error.cross_track_mm ?? NaN),
        })),
      },
    ];
  }, [compareData]);

  const rows: DeltaRow[] = useMemo(() => {
    if (!compareData) return [];
    const a = compareData.baseline.log.summary;
    const b = compareData.candidate.log.summary;
    const d = compareData.comparison;
    const dYaw = d.delta_yaw_rms_deg;
    // Only a laser run measures the angle to the surface normal.
    const laser = a.normal_rms_deg != null || b.normal_rms_deg != null;
    const dNormal =
      a.normal_rms_deg != null && b.normal_rms_deg != null ? b.normal_rms_deg - a.normal_rms_deg : null;
    const dJerk =
      a.control_jerk_rms_rad_s3 != null && b.control_jerk_rms_rad_s3 != null
        ? b.control_jerk_rms_rad_s3 - a.control_jerk_rms_rad_s3
        : null;
    return [
      {
        key: "ct_rms",
        metric: "Cross-Track RMS (mm)",
        baseline: a.cross_track_rms_mm?.toFixed(3) ?? "—",
        candidate: b.cross_track_rms_mm?.toFixed(3) ?? "—",
        ...change(d.delta_cross_track_rms_mm),
      },
      {
        key: "ct_max",
        metric: "Cross-Track Max (mm)",
        baseline: a.cross_track_max_mm?.toFixed(3) ?? "—",
        candidate: b.cross_track_max_mm?.toFixed(3) ?? "—",
        ...change(d.delta_cross_track_max_mm),
      },
      {
        key: "yaw_rms",
        metric: laser ? "Rotation About the Normal RMS (deg)" : "Yaw RMS (deg)",
        baseline: a.yaw_rms_deg?.toFixed(3) ?? "—",
        candidate: b.yaw_rms_deg?.toFixed(3) ?? "—",
        delta: dYaw != null ? `${dYaw >= 0 ? "+" : ""}${dYaw.toFixed(3)}` : "—",
        improved:
          dYaw == null ? null : dYaw < -1e-4 ? true : dYaw > 1e-4 ? false : null,
      },
      ...(laser
        ? [
            {
              key: "normal_rms",
              metric: "Normal Error RMS (deg)",
              baseline: a.normal_rms_deg?.toFixed(3) ?? "—",
              candidate: b.normal_rms_deg?.toFixed(3) ?? "—",
              delta: dNormal != null ? `${dNormal >= 0 ? "+" : ""}${dNormal.toFixed(3)}` : "—",
              improved:
                dNormal == null ? null : dNormal < -1e-4 ? true : dNormal > 1e-4 ? false : null,
            },
          ]
        : []),
      {
        key: "cov",
        metric: "Tracking Coverage (%)",
        baseline: a.tracking_coverage_pct.toFixed(1),
        candidate: b.tracking_coverage_pct.toFixed(1),
        delta: `${(b.tracking_coverage_pct - a.tracking_coverage_pct).toFixed(1)}%`,
        improved: null,
      },
      {
        key: "jerk",
        metric: "Joint Jerk RMS (rad/s³)",
        baseline: a.control_jerk_rms_rad_s3?.toFixed(1) ?? "—",
        candidate: b.control_jerk_rms_rad_s3?.toFixed(1) ?? "—",
        delta: dJerk?.toFixed(1) ?? "—",
        improved: dJerk != null && dJerk < -5 ? true : null,
      },
      {
        key: "nees",
        metric: "Mean NEES / Joint 95% Coverage",
        baseline: uncertaintyText(a),
        candidate: uncertaintyText(b),
        delta: "—",
        improved: null,
      },
    ];
  }, [compareData]);

  const columns: Column<DeltaRow>[] = useMemo(
    () => [
      { key: "metric", header: "Metric", cell: (r) => <span className="text-xs font-medium">{r.metric}</span> },
      { key: "base", header: "Baseline", numeric: true, cell: (r) => r.baseline },
      { key: "cand", header: "Candidate", numeric: true, cell: (r) => r.candidate },
      {
        key: "delta",
        header: "Delta",
        numeric: true,
        cell: (r) => (
          <Badge
            tone={r.improved === true ? "normal" : r.improved === false ? "defect" : "info"}
          >
            {r.delta}
          </Badge>
        ),
      },
    ],
    [],
  );

  return (
    <div className="flex h-full flex-col gap-3 overflow-y-auto bg-ground p-3">
      <div className="flex flex-wrap items-center justify-between gap-2 rounded-panel border border-line bg-surface p-2.5">
        <div className="flex items-center gap-2">
          <GitCompare className="size-4 text-signal" />
          <ChoiceGroup
            ariaLabel="Comparison preset"
            activation="manual"
            value={comparePreset}
            options={COMPARE_PRESETS}
            onValueChange={(p) => void runCompare(p)}
          />
        </div>
        <Button size="sm" variant="secondary" onClick={() => void runCompare()} disabled={loadingCompare}>
          <RefreshCw className={`size-3.5 ${loadingCompare ? "animate-spin" : ""}`} />
          Re-run Comparison
        </Button>
      </div>

      {compareError && <ErrorCallout title="The comparison failed" messages={compareError} />}

      {compareData ? (
        <>
          <CellNotesCallout
            name={compareData.baseline.log.cell?.name}
            notes={notesOfRuns([
              { name: "Baseline", notes: compareData.baseline.cell_notes },
              { name: "Candidate", notes: compareData.candidate.cell_notes },
            ])}
            runs="one or both of these runs"
          />
          <ReadoutStrip
            items={[
              {
                label: "Improvement",
                value: `${compareData.comparison.cross_track_improvement_factor?.toFixed(2) ?? "—"}×`,
              },
              {
                label: "Baseline Verdict",
                value: verdictText(compareData.baseline.log.summary),
              },
              {
                label: "Candidate Verdict",
                value: verdictText(compareData.candidate.log.summary),
              },
              {
                label: "Wall Time",
                value: `${(
                  compareData.baseline.log.summary.total_wall_time_ms +
                  compareData.candidate.log.summary.total_wall_time_ms
                ).toFixed(0)} ms`,
              },
            ]}
          />

          <div className="rounded-panel border border-line bg-surface p-2.5">
            <LineChart
              series={errorSeries}
              label="Absolute Cross-Track Error Over Simulated Time"
              xLabel="Simulated time (s)"
              yLabel="|cross_track| (mm)"
              height={240}
            />
          </div>

          <div className="rounded-panel border border-line bg-surface">
            <Table
              columns={columns}
              rows={rows}
              rowKey={(r) => r.key}
              caption="Side-by-side deterministic comparison"
            />
          </div>
        </>
      ) : (
        <div className="grid flex-1 place-items-center text-xs text-fg-muted">
          {loadingCompare ? "Running paired experiment comparison…" : "No comparison to show. Pick one above."}
        </div>
      )}
    </div>
  );
}
