/**
 * G7 timeline plots: the follow error at the workpiece and the estimate error over time (from
 * the run's report), the filter's own σ next to its real error, and the edge-fit quality, with
 * the track state as bands and as a strip above. Truth-based curves are for scoring: the
 * tracker and the controller never see them. A static-camera run (G8) plots the tool's error
 * to its goal instead of the follow error, and how much of the model the robot left visible.
 */

import { useMemo, useState } from "react";
import { seriesColour, type Band, type Marker, type Series } from "@vitavision/charts";
import { Tooltip } from "@vitavision/ui";
import { Info } from "lucide-react";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { stepAtTime } from "../lib/runModel";
import { runConfig, taskOf } from "../lib/runFamily";
import { hiddenSpans, shownStaticView } from "../lib/g7Story";
import {
  ROBOT_MASK_COLOUR,
  TRACK_PHASES,
  TRACK_PHASE_COLOUR,
  TRACK_PHASE_LABEL,
  detectionTimes,
  followSeries,
  objectFollowGates,
  occluderWindow,
  phaseBands,
  phaseSpans,
  sigmaNorms,
  type PhaseSpan,
} from "../lib/objectFollow";
import type { ShownRun } from "../types/api";
import { ChartCard, type RefLine, type VRule } from "./ChartCard";
import { StageTimeCard, hasStageTiming } from "./StageTimeCard";

/** Log plots need a floor: errors of exactly zero (or sub-µm) sit on it. */
const FLOOR = 1e-3;

const pts = (t: readonly number[], v: readonly number[], floor = false) =>
  t.map((x, i) => {
    const y = v[i] ?? NaN;
    return { x, y: floor && Number.isFinite(y) ? Math.max(FLOOR, y) : y };
  });

/** The track state over the whole run as a coloured strip, with the playhead; click to seek. */
function TrackStateStrip({
  spans,
  endT,
  playT,
  occluder,
  hidden,
  onPick,
}: {
  spans: PhaseSpan[];
  endT: number;
  playT: number;
  occluder: [number, number] | null;
  /** G8: spans in which the robot hides the part from the static camera. */
  hidden: [number, number][];
  onPick: (t: number) => void;
}) {
  const used = new Set(spans.map((s) => s.phase));
  const x = (t: number) => `${(100 * t) / Math.max(endT, 1e-9)}%`;
  const w = (a: number, b: number) => `${(100 * Math.max(0, b - a)) / Math.max(endT, 1e-9)}%`;
  return (
    <div className="flex items-center gap-2 px-2 pt-2 text-[11px] text-fg-muted">
      <span className="flex shrink-0 items-center gap-1 font-semibold text-fg">
        Track state
        <Tooltip content="What the edge tracker reported for the latest measurement: detecting (cold-start search), tracked, degraded (few inliers or a high residual: used with inflated covariance), lost, or ambiguous (detection could not tell symmetric poses apart). Grey: no measurement yet.">
          <button type="button" className="text-fg-muted hover:text-fg" aria-label="About track state">
            <Info className="size-3" />
          </button>
        </Tooltip>
      </span>
      <svg
        className="h-3.5 min-w-0 flex-1 cursor-pointer rounded-sm"
        role="img"
        aria-label="Track state over time; click to jump"
        onClick={(e) => {
          const r = e.currentTarget.getBoundingClientRect();
          onPick(((e.clientX - r.left) / Math.max(1, r.width)) * endT);
        }}
      >
        {spans.map((s) => (
          <rect key={s.from} x={x(s.t0)} width={w(s.t0, s.t1 > s.t0 ? s.t1 : s.t0 + 0.01)} y={0} height="100%" fill={TRACK_PHASE_COLOUR[s.phase]} opacity={s.phase === "tracked" ? 0.55 : 0.95}>
            <title>{`${TRACK_PHASE_LABEL[s.phase]} ${s.t0.toFixed(2)}–${s.t1.toFixed(2)} s`}</title>
          </rect>
        ))}
        {occluder && (
          <rect x={x(occluder[0])} width={w(occluder[0], occluder[1])} y={0} height="100%" fill="none" stroke="currentColor" strokeDasharray="3 2" className="text-fg">
            <title>{`occluder ${occluder[0].toFixed(2)}–${occluder[1].toFixed(2)} s`}</title>
          </rect>
        )}
        {hidden.map(([t0, t1]) => (
          <rect key={t0} x={x(t0)} width={w(t0, t1)} y={0} height="100%" fill={ROBOT_MASK_COLOUR}>
            <title>{`hidden by robot ${t0.toFixed(2)}–${t1.toFixed(2)} s`}</title>
          </rect>
        ))}
        <line x1={x(playT)} x2={x(playT)} y1={0} y2="100%" stroke="currentColor" strokeWidth={2} className="text-fg" />
      </svg>
      <span className="flex shrink-0 items-center gap-2">
        {TRACK_PHASES.filter((p) => used.has(p)).map((p) => (
          <span key={p} className="flex items-center gap-1">
            <span className="inline-block size-2 rounded-sm" style={{ backgroundColor: TRACK_PHASE_COLOUR[p] }} />
            {TRACK_PHASE_LABEL[p]}
          </span>
        ))}
        {occluder && (
          <span className="flex items-center gap-1">
            <span className="inline-block size-2 rounded-sm border border-dashed border-fg" />
            occluder
          </span>
        )}
        {hidden.length > 0 && (
          <span className="flex items-center gap-1">
            <span className="inline-block size-2 rounded-sm" style={{ backgroundColor: ROBOT_MASK_COLOUR }} />
            hidden by robot
          </span>
        )}
      </span>
    </div>
  );
}

export function TrackingErrorPlot({ run }: { run: ShownRun }) {
  const stepIndex = useGuidanceStore((s) => s.stepIndex);
  const setStepIndex = useGuidanceStore((s) => s.setStepIndex);
  const setPlaying = useGuidanceStore((s) => s.setPlaying);
  const [hoverT, setHoverT] = useState<number | null>(null);
  const rep = run.object_follow!;
  const steps = run.log.steps;

  const model = useMemo(() => {
    const s = followSeries(rep);
    const sigma = sigmaNorms(steps);
    const spans = phaseSpans(steps);
    const occluder = occluderWindow(run);
    const bands: Band[] = [
      ...(occluder ? [{ from: occluder[0], to: occluder[1], tone: "warn" as const }] : []),
      ...phaseBands(spans),
    ];
    const markers: Marker[] = detectionTimes(steps).map((t) => ({
      position: t,
      tone: "signal" as const,
      label: `cold-start detection (${t.toFixed(2)} s)`,
    }));
    const inliers = steps.map((st) => {
      const r = st.object_pose?.inlier_ratio;
      return r != null && st.object_pose?.track_state ? 100 * r : NaN;
    });
    // G8: what the robot left visible of the model on the capture that holds at each step.
    const hidden = rep.static_guide ? hiddenSpans(steps) : [];
    const visible = rep.static_guide
      ? steps.map((_, k) => {
          const v = shownStaticView(steps, k)?.visible_fraction;
          return v != null ? 100 * v : NaN;
        })
      : null;
    return { s, sigma, spans, occluder, overlays: { bands, markers }, inliers, hidden, visible };
  }, [rep, steps, run]);

  const gates = useMemo(() => objectFollowGates(run), [run]);
  const staticCam = taskOf(runConfig(run), "part_following")?.static_camera;
  const sg = rep.static_guide;
  const endT = rep.time_s[rep.time_s.length - 1] ?? steps[steps.length - 1]?.sim_time_s ?? 1;
  const idx = hoverT != null ? stepAtTime(run, hoverT) : stepIndex;
  const playT = steps[stepIndex]?.sim_time_s ?? 0;
  const pick = (t: number) => {
    setPlaying(false);
    setStepIndex(stepAtTime(run, t));
  };
  const fmt = (v: number | undefined, d: number) => (v != null && Number.isFinite(v) ? v.toFixed(d) : "—");
  const vRules: VRule[] = rep.steady_from_s != null ? [{ x: rep.steady_from_s, label: "steady →" }] : [];
  const common = {
    xEnd: endT,
    overlays: model.overlays,
    vRules,
    cursor: playT,
    onHover: setHoverT,
    onPick: pick,
    hovering: hoverT != null,
  };
  const { s, sigma } = model;
  const c0 = seriesColour(0);
  const c1 = seriesColour(1);
  const c2 = seriesColour(2);
  // G8: the final tool error is gated, not a steady-state follow RMS.
  const sgates = staticCam?.gates;
  const posRefs: RefLine[] = sg
    ? sgates?.max_final_tool_mm != null
      ? [{ value: sgates.max_final_tool_mm, label: `final limit ${sgates.max_final_tool_mm} mm` }]
      : []
    : gates.max_follow_rms_mm != null
      ? [{ value: gates.max_follow_rms_mm, label: `RMS limit ${gates.max_follow_rms_mm} mm` }]
      : [];
  const rotRefs: RefLine[] = sg
    ? sgates?.max_final_tool_deg != null
      ? [{ value: sgates.max_final_tool_deg, label: `final limit ${sgates.max_final_tool_deg}°` }]
      : []
    : gates.max_follow_rms_deg != null
      ? [{ value: gates.max_follow_rms_deg, label: `RMS limit ${gates.max_follow_rms_deg}°` }]
      : [];
  const toolGoal =
    sgates?.max_final_tool_mm != null
      ? "Good: the tool error falls under the dashed final limit by the end."
      : sgates?.max_tool_without_joint_error_mm != null
        ? "No limit is drawn: this is the full error, and the run limits only what is left of it without the effect of the joint error (Live tab)."
        : "This run does not limit the tool error.";
  const errName = sg ? "Tool error to the goal" : "Follow error";
  const errTag = sg ? "tool" : "follow";

  const posSeries: Series[] = [
    { name: sg ? errName : "Follow error at the workpiece", colour: c0, points: pts(s.t, s.followMm, true) },
    { name: "Estimate error", colour: c1, points: pts(s.t, s.estMm, true) },
  ];
  const rotSeries: Series[] = [
    { name: errName, colour: c0, points: pts(s.t, s.followDeg, true) },
    { name: "Estimate error", colour: c1, points: pts(s.t, s.estDeg, true) },
  ];
  const sigmaSeries: Series[] = [
    { name: "Estimate error (truth)", colour: c1, points: pts(s.t, s.estMm, true) },
    { name: "Filter σ (its own claim)", colour: c2, points: pts(steps.map((st) => st.sim_time_s), sigma.posMm, true) },
  ];
  const tAxis = steps.map((st) => st.sim_time_s);
  const fitSeries: Series[] = [
    { name: "Inlier ratio", colour: c0, points: pts(tAxis, model.inliers) },
    ...(model.visible ? [{ name: "Model visible (not masked by the robot)", colour: ROBOT_MASK_COLOUR, points: pts(tAxis, model.visible) }] : []),
  ];
  const minVisible = staticCam?.mask.min_visible_fraction;
  const fitRefs: RefLine[] = minVisible != null ? [{ value: 100 * minVisible, label: `blind below ${(100 * minVisible).toFixed(0)} %` }] : [];

  return (
    <>
      <TrackStateStrip spans={model.spans} endT={endT} playT={playT} occluder={model.occluder} hidden={model.hidden} onPick={pick} />
      <div className="grid grid-cols-2 gap-2 p-2 @3xl:grid-cols-4">
        <ChartCard
          title={sg ? "Tool error to the goal" : "Follow error at the workpiece"}
          unit="mm, log scale"
          caption={
            sg
              ? `Tool: the true tool frame versus its true goal above the part, from the simulator's ground truth. Estimate: filter estimate versus the true object pose; it holds while the robot hides the part. ${toolGoal} Shaded: track-state trouble; ticks: cold-start detections.`
              : "Follow: where the part appears to the true camera versus where it would appear to the true goal camera, from the simulator's ground truth. Estimate: filter estimate versus the true object pose. Good: both fall within a second of lock-on and stay under the dashed limit. Shaded: track-state trouble and the occluder; ticks: cold-start detections."
          }
          series={posSeries}
          refs={posRefs}
          readout={[
            { label: errTag, text: `${errTag} ${fmt(s.followMm[idx], 2)}`, colour: c0 },
            { label: "est", text: `est ${fmt(s.estMm[idx], 2)}`, colour: c1 },
          ]}
          logY
          {...common}
        />
        <ChartCard
          title={sg ? "Tool error, rotation" : "Follow error, rotation"}
          unit="°, log scale"
          caption={
            sg
              ? "Rotation between the true tool frame and its true goal (tool), and between the estimated and the true object (estimate), modulo the model's symmetry."
              : "Rotation between the true camera and the true goal camera (follow), and between the estimated and the true object (estimate), modulo the model's symmetry."
          }
          series={rotSeries}
          refs={rotRefs}
          readout={[
            { label: errTag, text: `${errTag} ${fmt(s.followDeg[idx], 2)}`, colour: c0 },
            { label: "est", text: `est ${fmt(s.estDeg[idx], 2)}`, colour: c1 },
          ]}
          logY
          {...common}
        />
        <ChartCard
          title="Estimate error vs filter σ"
          unit="mm, log scale"
          caption="The filter's real position error (from truth) next to the error it claims, the root sum of squares of its per-axis 1σ. A consistent filter's error wanders around its σ line; an error far above it is overconfidence (see NEES and 95 % coverage in the Live tab)."
          series={sigmaSeries}
          refs={[]}
          readout={[
            { label: "est", text: `err ${fmt(s.estMm[idx], 2)}`, colour: c1 },
            { label: "sigma", text: `σ ${fmt(sigma.posMm[idx], 2)}`, colour: c2 },
          ]}
          logY
          {...common}
        />
        <ChartCard
          title="Edge fit"
          unit="% inliers"
          caption={
            model.visible
              ? "Inliers: share of the model's edge samples matched to an image edge in the latest measurement. Visible: share of the model's edge samples the predicted robot did not mask on the latest capture; below the dashed line the capture is blind (hidden by robot) and the filter coasts."
              : "Share of the model's edge samples matched to an image edge in the latest measurement. It falls when the object is occluded or moves fast; tracking turns degraded or lost when it is too low."
          }
          series={fitSeries}
          refs={fitRefs}
          readout={[
            { label: "inliers", text: `${fmt(model.inliers[idx], 0)} %`, colour: c0 },
            ...(model.visible ? [{ label: "visible", text: `vis. ${fmt(model.visible[idx], 0)} %`, colour: ROBOT_MASK_COLOUR }] : []),
          ]}
          {...common}
        />
        {hasStageTiming(steps) && <StageTimeCard steps={steps} idx={idx} common={common} />}
      </div>
    </>
  );
}
