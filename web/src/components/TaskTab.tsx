import { Badge, Section, Tooltip } from "@vitavision/ui";
import { ArrowDown, Check, Info, Minus, X } from "lucide-react";
import { useCellStore, useRobotInfo } from "../store/useCellStore";
import { useGuidanceStore, useStaleReason } from "../store/useGuidanceStore";
import { STALE_TEXT, failureText, savedRunNotes } from "../lib/stale";
import { runName } from "../lib/runName";
import { gatesOf, heightIsDeclared, isReplay, jointMargin, runPassed, scenarioMeta, trackingCoverage } from "../lib/runModel";
import { familyFlags, runConfig, runFamily, taskOf } from "../lib/runFamily";
import { STAGE_LABEL, rateText, summariseTiming } from "../lib/stageTiming";
import {
  TRACK_PHASE_COLOUR,
  TRACK_PHASE_LABEL,
  feedforwardCounterpart,
  finiteOrNaN,
  followSwitches,
  measuredStats,
  hiddenAtEnd as hiddenAtEndOf,
  objectFollowGates,
  trackPhase,
} from "../lib/objectFollow";
import { cameraGoalText } from "../lib/poseReach";
import { stageLabel } from "../lib/robotScene";
import { shownStaticView } from "../lib/g7Story";
import { PITCH_CHECK_TEXT, pitchCheckText } from "../lib/stereoPitch";
import { hasNotes, ranInChosenCell } from "../lib/cells";
import { CellNotesList } from "./CellMenu";
import { CopyMessages, Message } from "./ErrorCallout";
import type {
  ControllerStatus,
  ObservationStatus,
  PipelineStageId,
  PipelineStageMeta,
  ShownRun,
  StepRecord,
} from "../types/api";

type Tone = "normal" | "info" | "warning" | "defect";

function ctrlTone(status: ControllerStatus): Tone {
  if (status === "converged" || status === "tracking") return "normal";
  if (status === "searching" || status === "approaching") return "info";
  if (status === "hold" || status === "limit_saturated" || status === "singularity_guard")
    return "warning";
  return "defect";
}

function obsTone(status: ObservationStatus): Tone {
  if (status === "valid") return "normal";
  if (status === "delayed") return "info";
  if (status === "stale" || status === "ambiguous") return "warning";
  return "defect";
}

const GENERIC_LABEL: Record<PipelineStageId, string> = {
  camera: "Camera",
  perception: "Perception",
  estimator: "Estimator",
  controller: "Controller",
  robot: "Robot",
};

function fallbackPipeline(step: StepRecord | undefined): PipelineStageMeta[] {
  const stages: PipelineStageId[] = ["camera", "perception"];
  if (step?.observation.sigma_lat_mm != null) stages.push("estimator");
  stages.push("controller", "robot");
  return stages.map((stage) => ({ stage, label: GENERIC_LABEL[stage], detail: "" }));
}

function LiveValue({
  stage,
  step,
  pose,
  laser,
  follow,
  margin,
}: {
  stage: PipelineStageId;
  step: StepRecord;
  /** Distance of the joints to their limits (rad). */
  margin: number | undefined;
  pose: boolean;
  laser: boolean;
  /** G7: the step's follow error at the workpiece from the report, [mm, deg]. */
  follow?: [number, number] | undefined;
}) {
  const o = step.observation;
  const mono = "font-mono text-[11px] text-fg";
  if (step.object_pose && follow) return <ObjectFollowLiveValue stage={stage} step={step} follow={follow} />;
  switch (stage) {
    case "camera":
      return (
        <span className={mono}>
          {o.seq != null ? `frame #${o.seq}` : "no image yet"}
        </span>
      );
    case "perception":
      return (
        <span className="flex flex-wrap items-center gap-1.5">
          <Badge tone={obsTone(o.status)}>{o.status}</Badge>
          <span className={mono}>
            {o.status === "lost"
              ? "no measurement"
              : `age ${o.age_ms.toFixed(0)} ms · q ${o.quality.toFixed(2)}`}
            {laser && step.groove_area_mm2 != null && ` · A ${step.groove_area_mm2.toFixed(1)} mm²`}
            {laser && step.cross_sensor_residual_px != null && ` · wd ${step.cross_sensor_residual_px.toFixed(2)} px`}
            {laser && step.cross_sensor_unevaluated && " · wd sees no stripe"}
            {step.stereo_pitch_check && ` · pitch ${PITCH_CHECK_TEXT[step.stereo_pitch_check]}`}
          </span>
        </span>
      );
    case "estimator":
      return (
        <span className="flex flex-wrap items-center gap-1.5">
          {o.is_predicted && <Badge tone="info">predicted</Badge>}
          <span className={mono}>
            {o.sigma_lat_mm != null ? `σ lat ${o.sigma_lat_mm.toFixed(2)} mm` : "σ n/a"}
            {o.sigma_yaw_deg != null && ` · σ yaw ${o.sigma_yaw_deg.toFixed(1)}°`}
            {o.tip_sigma_lat_mm != null && ` · at the tip ${o.tip_sigma_lat_mm.toFixed(2)} mm`}
          </span>
        </span>
      );
    case "controller":
      return (
        <span className="flex flex-col gap-0.5">
          <span className="flex flex-wrap items-center gap-1.5">
            <Badge tone={ctrlTone(step.command.status)}>{step.command.status}</Badge>
            <span className={mono}>
              {pose
                ? `${fmtV(step.error.pose_pos_mm)} mm · ${fmtV(step.error.pose_rot_deg)}°`
                : laser
                  ? `ct ${fmtV(step.error.cross_track_mm)} · so ${fmtV(step.error.standoff_mm)} mm${step.commanded_feed_mm_s != null ? ` · v ${step.commanded_feed_mm_s.toFixed(1)} mm/s` : ""}`
                  : `ct ${fmtV(step.error.cross_track_mm)} mm`}
            </span>
          </span>
          {step.command.reason && (
            <span className="text-[11px] text-amber-500">reason: {step.command.reason}</span>
          )}
        </span>
      );
    case "robot":
      return (
        <span className="flex flex-wrap items-center gap-1.5">
          <span className={mono}>w {step.manipulability.toFixed(3)}</span>
          {margin != null && (
            <span className="font-mono text-[11px] text-fg-muted">margin {margin.toFixed(2)} rad</span>
          )}
          <JointLimitBadges step={step} />
        </span>
      );
  }
}

const fmtV = (v: number | null | undefined, d = 2) => (v != null && Number.isFinite(v) ? v.toFixed(d) : "—");

/**
 * G7 pipeline readouts: track state and fit quality, filter σ and coast, follow error. G8 adds
 * how much of the model the robot left visible, and reads the tool's error to its goal.
 */
function ObjectFollowLiveValue({
  stage,
  step,
  follow,
}: {
  stage: PipelineStageId;
  step: StepRecord;
  follow: [number, number];
}) {
  const op = step.object_pose!;
  // G8: the tool's error at this step, and the static capture that holds here (the latest).
  const sv = op.static_view;
  const steps = useGuidanceStore((s) => s.runData?.log.steps);
  const held = sv && steps ? shownStaticView(steps, Math.min(step.step, steps.length - 1)) : undefined;
  const mono = "font-mono text-[11px] text-fg";
  const phase = trackPhase(step);
  switch (stage) {
    case "camera":
      return (
        <span className={mono}>
          {step.observation.seq != null ? `frame #${step.observation.seq}` : "no image yet"}
          {!op.object_in_view && <span className="text-amber-500"> · object out of view</span>}
        </span>
      );
    case "perception":
      return (
        <span className="flex flex-wrap items-center gap-1.5">
          <span className="inline-flex items-center gap-1 rounded-control border border-line px-1.5 py-px text-[11px] text-fg">
            <span className="inline-block size-2 rounded-full" style={{ backgroundColor: TRACK_PHASE_COLOUR[phase] }} />
            {TRACK_PHASE_LABEL[phase]}
          </span>
          {op.detection && <Badge tone="info">detection</Badge>}
          {held?.blind && <Badge tone="warning">hidden by robot</Badge>}
          <span className={mono}>
            {op.inlier_ratio != null ? `inliers ${(op.inlier_ratio * 100).toFixed(0)} %` : "no fit"}
            {op.residual_px != null && ` · ${op.residual_px.toFixed(2)} px`}
          </span>
          {held?.visible_fraction != null && (
            <span className={mono} title={held.blind_reason ?? "Share of the model's edge samples the predicted robot left visible."}>
              visible {(held.visible_fraction * 100).toFixed(0)} %{held.n_masked != null && ` · ${held.n_masked} masked`}
            </span>
          )}
        </span>
      );
    case "estimator": {
      const sg = op.est_sigma_mm_deg;
      return (
        <span className="flex flex-wrap items-center gap-1.5">
          {op.update && <Badge tone={op.update === "rejected" ? "warning" : "normal"}>{op.update}</Badge>}
          <span className={mono}>
            {sg ? `σ ${Math.max(sg[0], sg[1], sg[2]).toFixed(2)} mm · ${Math.max(sg[3], sg[4], sg[5]).toFixed(2)}°` : "no estimate"}
            {op.coast_s > 0.001 && ` · coast ${op.coast_s.toFixed(2)} s`}
          </span>
        </span>
      );
    }
    case "controller":
      return (
        <span className="flex flex-col gap-0.5">
          <span className="flex flex-wrap items-center gap-1.5">
            <Badge tone={ctrlTone(step.command.status)}>{step.command.status}</Badge>
            <span className={mono}>
              {sv ? "tool to goal" : "at part"} {fmtV(sv?.tool_err_mm ?? follow[0])} mm · {fmtV(sv?.tool_err_deg ?? follow[1])}°
            </span>
          </span>
          {step.command.reason && <span className="text-[11px] text-amber-500">reason: {step.command.reason}</span>}
        </span>
      );
    case "robot":
      return (
        <span className="flex flex-wrap items-center gap-1.5">
          <span className={mono}>w {step.manipulability.toFixed(3)}</span>
          <JointLimitBadges step={step} />
        </span>
      );
  }
}

function PipelineStrip({
  step,
  pipeline,
  pose,
  laser,
  follow,
}: {
  step: StepRecord;
  pipeline?: PipelineStageMeta[] | undefined;
  pose: boolean;
  laser: boolean;
  follow?: [number, number] | undefined;
}) {
  const run = useGuidanceStore((s) => s.runData);
  const known = useRobotInfo(run?.cell?.id);
  // Without a cell that would be the built-in robot, which did not make this run.
  const robot = run?.no_scene === undefined ? known : null;
  const stages = pipeline && pipeline.length > 0 ? pipeline : fallbackPipeline(step);
  const margin = run ? jointMargin(run, step) : undefined;
  return (
    <ol className="flex flex-col" aria-label="Guidance pipeline">
      {stages.map((st, i) => (
        <li key={st.stage} className="flex flex-col">
          <div className="rounded-control border border-line bg-ground/50 px-2 py-1.5">
            <div className="flex items-center justify-between gap-2">
              <span className="flex min-w-0 items-center gap-1 text-xs font-semibold text-fg">
                <span className="truncate">{stageLabel(st, robot)}</span>
                {st.detail && (
                  <Tooltip content={st.detail}>
                    <button
                      type="button"
                      className="shrink-0 text-fg-muted hover:text-fg focus-visible:outline-2 focus-visible:outline-signal"
                      aria-label={`About ${st.label}`}
                    >
                      <Info className="size-3" />
                    </button>
                  </Tooltip>
                )}
              </span>
              <span className="shrink-0 font-mono text-[10px] tracking-wider text-fg-muted uppercase">
                {st.stage}
              </span>
            </div>
            <div className="mt-1">
              <LiveValue stage={st.stage} step={step} pose={pose} laser={laser} follow={follow} margin={margin} />
            </div>
          </div>
          {i < stages.length - 1 && (
            <ArrowDown className="mx-auto my-0.5 size-3 text-fg-muted" aria-hidden />
          )}
        </li>
      ))}
    </ol>
  );
}

/** Verdict of an upper limit: none without a limit, failed without a measured value. */
const within = (v: number | undefined, limit: number | null | undefined) =>
  limit == null ? null : v != null && v <= limit;

function GateRow({
  label,
  measured,
  limit,
  unit,
  pass,
  higherIsBetter,
  digits,
  hint,
}: {
  label: string;
  /** Absent when the run did not measure it. */
  measured: number | undefined;
  limit?: number | undefined;
  unit: string;
  pass: boolean | null;
  higherIsBetter?: boolean | undefined;
  /** Decimals of the measured value (default: 1 for %, 2 otherwise). */
  digits?: number | undefined;
  /** Tooltip on the label. */
  hint?: string | undefined;
}) {
  const frac = measured != null && limit != null && limit > 0 && !higherIsBetter ? Math.min(1, Math.abs(measured) / limit) : null;
  const barColor =
    pass === false
      ? "bg-rose-500"
      : frac != null && frac > 0.75
        ? "bg-amber-500"
        : "bg-emerald-500";

  return (
    <tr className="border-t border-line/60">
      <td className="py-1 pr-2 text-fg-muted">
        <div title={hint}>{label}</div>
        {frac != null && (
          <div className="mt-0.5 h-1 w-full overflow-hidden rounded-full bg-fg/10">
            <div className={`h-full rounded-full ${barColor}`} style={{ width: `${Math.round(frac * 100)}%` }} />
          </div>
        )}
      </td>
      <td className="py-1 pr-2 text-right font-mono text-fg">
        {measured == null
          ? limit != null && pass == null
            ? "not judged"
            : "not measured"
          : `${Number.isFinite(measured) ? measured.toFixed(digits ?? (unit === "%" ? 1 : 2)) : "—"} ${unit}`}
      </td>
      <td className="py-1 pr-2 text-right font-mono text-fg-muted">
        {limit != null ? `${higherIsBetter ? "≥" : "≤"} ${limit} ${unit}` : "—"}
      </td>
      <td className="w-5 py-1 text-right">
        {pass == null ? (
          // A limit that this run does not judge is neither kept nor exceeded.
          limit != null && <Minus className="inline size-3.5 text-fg-muted" aria-label="not judged" />
        ) : pass ? (
          <Check className="inline size-3.5 text-emerald-500" aria-label="pass" />
        ) : (
          <X className="inline size-3.5 text-rose-500" aria-label="fail" />
        )}
      </td>
    </tr>
  );
}

const fmtN = (v: number | null | undefined, d = 2) =>
  v != null && Number.isFinite(v) ? v.toFixed(d) : "—";

function CameraGoal({ run }: { run: ShownRun }) {
  const text = cameraGoalText(run.log.summary);
  return text ? <p className="text-[11px] text-fg-muted">{text}</p> : null;
}

function PoseReachResult({ run }: { run: ShownRun }) {
  const pr = run.pose_reach!;
  const m = pr.metrics;
  const tol = pr.tolerance;
  const det = pr.detection?.count ? pr.detection : undefined;
  return (
    <div className="flex flex-col gap-2">
      <div className="flex flex-wrap items-center gap-1.5 text-[11px] text-fg-muted">
        <span className="font-medium text-fg">{pr.law_label}</span>
        {pr.estimator_applied && <Badge tone="info">+ filter</Badge>}
        <span>
          · start Δ {fmtN(pr.draw.start_offset_pos_mm, 1)} mm / {fmtN(pr.draw.start_offset_rot_deg, 1)}°
        </span>
      </div>
      <table className="w-full text-[11px]">
        <tbody>
          <GateRow
            label="Final position"
            measured={m.final_pos_err_mm}
            limit={tol.pos_mm}
            unit="mm"
            pass={m.final_pos_err_mm <= tol.pos_mm}
          />
          <GateRow
            label="Final orientation"
            measured={m.final_rot_err_deg}
            limit={tol.rot_deg}
            unit="°"
            pass={m.final_rot_err_deg <= tol.rot_deg}
          />
          <tr className="border-t border-line/60">
            <td className="py-1 pr-2 text-fg-muted">Converged</td>
            <td colSpan={3} className="py-1 text-right font-mono text-fg">
              {m.time_to_converge_s != null ? `${m.time_to_converge_s.toFixed(2)} s` : "not settled"}
            </td>
          </tr>
          <tr className="border-t border-line/60">
            <td className="py-1 pr-2 text-fg-muted">Path / peak</td>
            <td colSpan={3} className="py-1 text-right font-mono text-fg">
              {fmtN(m.path_length_mm, 0)} mm · {fmtN(m.peak_speed_mm_s, 0)} mm/s
            </td>
          </tr>
        </tbody>
      </table>
      <CameraGoal run={run} />
      {m.failure_reasons.length > 0 && (
        <ul className="list-disc pl-4 text-[11px] text-rose-500">
          {m.failure_reasons.map((r) => (
            <li key={r}>{r}</li>
          ))}
        </ul>
      )}
      <div className="rounded-control border border-line bg-ground/50 px-2 py-1.5">
        <div className="flex items-center justify-between text-[11px]">
          <span className="font-semibold text-fg">Detection RMS ({det?.count ?? 0} frames)</span>
          <Tooltip content="Measured part pose vs. ground truth (scoring only; controller never sees truth).">
            <button type="button" className="text-fg-muted hover:text-fg" aria-label="About detection accuracy">
              <Info className="size-3" />
            </button>
          </Tooltip>
        </div>
        <div className="mt-1 font-mono text-[11px] text-fg-muted">
          {det ? (
            <>
              pos {fmtN(det.pos_err_rms_mm)} mm (max {fmtN(det.pos_err_max_mm)}) · yaw {fmtN(det.yaw_err_rms_deg)}°
              {det.tilt_err_rms_deg != null && <> · tilt {fmtN(det.tilt_err_rms_deg)}°</>}
            </>
          ) : (
            "not measured"
          )}
        </div>
      </div>
    </div>
  );
}

/** The joint limits that acted in a step; the log of an older version does not tell which. */
function JointLimitBadges({ step }: { step: StepRecord }) {
  if (!step.joint_limits) return step.actuator_saturated && <Badge tone="warning">motion limit</Badge>;
  const { at_position = [], speed, acceleration } = step.joint_limits;
  return (
    <>
      {at_position.length > 0 && <Badge tone="defect">{jointNames(at_position)} at the position limit</Badge>}
      {speed && <Badge tone="warning">speed limit</Badge>}
      {acceleration && <Badge tone="warning">acceleration limit</Badge>}
    </>
  );
}

const jointNames = (joints: number[]) => `joint${joints.length > 1 ? "s" : ""} ${joints.join(", ")}`;

/** How close the joints came to their limits. A replay moves none. */
function JointLimitsBlock({ run }: { run: ShownRun }) {
  const { joint_limits: limits, saturation_fraction } = run.log.summary;
  const margin = jointMargin(run, run.log.summary);
  if (run.log.steps.length === 0) return null;
  const percent = (share: number) => `${(share * 100).toFixed(1)} %`;
  return (
    <Section title="Joint limits">
      <table className="w-full text-[11px]">
        <tbody>
          <InfoRow
            label="Smallest distance to a limit of the robot"
            value={margin == null ? "not measured" : `${((margin * 180) / Math.PI).toFixed(1)}°`}
            hint="To the position limits in the description of the robot. The simulator stops a joint a little earlier. A replay of recorded images moves no joint."
          />
          {isReplay(run) ? null : limits ? (
            <>
              <InfoRow
                label="Held at the position limit"
                value={limits.at_position.map((j) => `joint ${j.joint}: ${j.time_s.toFixed(2)} s`).join(", ") || "never"}
                hint="The simulator holds a joint there, so the motion is not the commanded one, and the run fails."
              />
              <InfoRow label="Steps at the speed limit" value={percent(limits.steps_at_speed_limit_frac)} />
              <InfoRow
                label="Steps at the acceleration limit"
                value={percent(limits.steps_at_acceleration_limit_frac)}
                hint="Normal, also when it is large, and no reason to fail: some contour runs reach it in half of their steps."
              />
            </>
          ) : (
            <InfoRow label="Steps at any limit of the motion" value={percent(saturation_fraction)} hint="This log does not tell which limit it was." />
          )}
        </tbody>
      </table>
    </Section>
  );
}

function InfoRow({ label, value, hint, testId }: { label: string; value: string; hint?: string; testId?: string }) {
  return (
    <tr className="border-t border-line/60" data-testid={testId}>
      <td className="py-1 pr-2 text-fg-muted" title={hint}>
        {label}
      </td>
      <td colSpan={3} className="py-1 text-right font-mono text-fg">
        {value}
      </td>
    </tr>
  );
}

/**
 * G8: what a static camera measured and where it guided the tool, from the run's report:
 * the object pose error at the last visible frame with its claimed σ and NEES, how often the
 * robot hid the part, and the final tool error to the goal (ADR 0018).
 */
function StaticGuideResult({ run }: { run: ShownRun }) {
  const rep = run.object_follow!;
  const sg = rep.static_guide!;
  const left = sg.tool_without_joint_error;
  const g = taskOf(runConfig(run), "part_following")?.static_camera?.gates ?? {};
  const lockGate = objectFollowGates(run).max_lock_time_s;
  const m = sg.measured;
  const cs = sg.cold_start;
  const fr = rep.frames;
  const le = (v: number, lim: number | null | undefined) => (lim != null ? v <= lim : null);
  const sigma = m?.sigma_pos_mm ? `± ${m.sigma_pos_mm.map((v) => fmtN(v)).join(" / ")} mm` : m ? "not known" : "—";
  // Logs from before ADR 0018's amendment carry only the tracker's own verdict.
  const { hidden: hiddenAtEnd, onTruth, label: hiddenAtEndLabel } = hiddenAtEndOf(sg);
  return (
    <div className="flex flex-col gap-2">
      <div className="flex flex-wrap items-center gap-1.5 text-[11px] text-fg-muted">
        <span className="font-medium text-fg capitalize">{run.object_asset?.title ?? rep.asset.replace(/_/g, " ")}</span>
        <Badge tone="info">static camera</Badge>
        <Badge tone={sg.guide ? "info" : "warning"}>{sg.guide ? "guides the tool" : "measure only"}</Badge>
        {sg.plate_half_extents_mm && <Badge tone="info">holds a plate</Badge>}
        <Tooltip
          content={`Tier B: the static camera's images (${sg.resolution[0]} × ${sg.resolution[1]}, ${fmtN(sg.px_per_mm)} px/mm at the part, ${fmtN(sg.range_m)} m away at ${fmtN(sg.elevation_deg, 0)}° elevation) are rendered from the CAD mesh with the arm and its plate, not taken by a real camera. Errors are scored against the simulator's ground truth, which the tracker and controller never see.`}
        >
          <span className="inline-flex cursor-help">
            <Badge tone="info">Tier B simulation</Badge>
          </span>
        </Tooltip>
      </div>
      <p className="text-[11px] text-fg-muted">
        {m
          ? `Object pose as measured at the last visible frame (t = ${fmtN(m.t_s)} s), in the object frame. The robot hid the part on ${sg.blind_after_lock} of ${sg.captures_after_lock} captures after lock-on; the filter coasted through them.`
          : "No fused measurement: the static camera never measured the part."}
      </p>
      <table className="w-full text-[11px]">
        <tbody>
          <GateRow
            label="Object position (measured)"
            measured={m?.pos_mm ?? NaN}
            limit={g.max_object_pos_mm ?? undefined}
            unit="mm"
            pass={m ? le(m.pos_mm, g.max_object_pos_mm) : g.max_object_pos_mm != null ? false : null}
            hint="Estimated vs true object origin at the last fused frame, modulo the model's symmetry."
          />
          <GateRow
            label="Object rotation (measured)"
            measured={m?.rot_deg ?? NaN}
            limit={g.max_object_rot_deg ?? undefined}
            unit="°"
            pass={m ? le(m.rot_deg, g.max_object_rot_deg) : g.max_object_rot_deg != null ? false : null}
            hint={m ? `Tilt of the object +Z ${fmtN(m.tilt_deg, 3)}°, yaw about it ${fmtN(m.yaw_deg, 3)}°.` : undefined}
          />
          <InfoRow label="Tilt · yaw" value={m ? `${fmtN(m.tilt_deg, 3)}° · ${fmtN(m.yaw_deg, 3)}°` : "—"} hint="Angle between the true and the estimated object +Z, then the rotation about +Z (signed)." />
          <InfoRow label="Claimed 1σ (x / y / z)" value={sigma} hint="Reported 1σ of the position per world axis: the filter's plus the declared eye-to-hand calibration uncertainty, which repeated frames cannot average out." />
          <InfoRow
            label="NEES with declared calibration"
            value={
              !m ? "—" : m.sigma_pos_mm ? `${fmtN(m.nees_pos_with_calibration)} (3 DoF) · ${fmtN(m.nees_6_with_calibration)} (6 DoF)` : "not known"
            }
            hint="Normalised estimation error squared at the last visible frame. The covariance is the filter's plus the declared calibration uncertainty. Over many scenes the mean is about 3 (or 6) when it is right; one run does not show that."
          />
          {m && !m.sigma_pos_mm && (
            <tr>
              <td colSpan={4} className="pb-1.5 text-fg">
                Not known, because the cell does not state how large an error of the camera can be. The notes under
                “Cell” name what is missing.
              </td>
            </tr>
          )}
          <InfoRow
            label="NEES of the filter alone"
            value={`${fmtN(rep.nees_mean)} (6 DoF) · 95 % coverage ${fmtN(rep.coverage_95_pct, 0)} %`}
            hint="Mean over the steady camera frames, without the declared calibration uncertainty: large when the camera is off its calibration."
          />
          {sg.guide && (
            <>
              <GateRow label="Final tool position" measured={sg.final_tool_mm} limit={g.max_final_tool_mm ?? undefined} unit="mm" pass={le(sg.final_tool_mm, g.max_final_tool_mm)} hint="True tool frame vs the true goal above the part at the end of the run." />
              <GateRow label="Final tool rotation" measured={sg.final_tool_deg} limit={g.max_final_tool_deg ?? undefined} unit="°" pass={le(sg.final_tool_deg, g.max_final_tool_deg)} />
              {left && (
                <>
                  <GateRow label="Without the joint error" measured={left.pos_mm} limit={g.max_tool_without_joint_error_mm} unit="mm" pass={le(left.pos_mm, g.max_tool_without_joint_error_mm)} hint="Final tool error after the effect of the declared joint error is taken out. The camera does not see the tool, so it cannot correct that part." />
                  <GateRow label="Without the joint error" measured={left.rot_deg} limit={g.max_tool_without_joint_error_deg} unit="°" pass={le(left.rot_deg, g.max_tool_without_joint_error_deg)} />
                  <p className="mt-1 text-[11px] text-fg-muted">
                    The joint error moves the tool by {fmtN(left.effect_mm)} mm and {fmtN(left.effect_deg)}°. A robot with this joint error is
                    really off by the full {fmtN(sg.final_tool_mm)} mm and {fmtN(sg.final_tool_deg)}°.
                  </p>
                </>
              )}
            </>
          )}
          <GateRow
            label="Lock-on"
            measured={rep.lock_time_s ?? undefined}
            limit={lockGate ?? undefined}
            unit="s"
            pass={rep.lock_time_s == null ? false : le(rep.lock_time_s, lockGate)}
            hint="Time of the first fused measurement."
          />
          <InfoRow
            label="Hidden by robot"
            value={`${sg.blind_fraction != null ? `${(sg.blind_fraction * 100).toFixed(0)} %` : "—"} of captures (${sg.blind_after_lock}/${sg.captures_after_lock})${
              sg.true_blind_fraction != null ? ` · truth ${(sg.true_blind_fraction * 100).toFixed(0)} %` : ""
            }`}
            hint="Captures after lock-on on which the predicted robot masked so much of the model that there was no measurement; truth: on which the robot at its true joints hid as much of the true part."
          />
          {sg.mask_recall != null && (
            <InfoRow
              label="Mask recall (truth)"
              value={`${(sg.mask_recall * 100).toFixed(1)} %`}
              hint="Scoring only, over the tracked captures after lock-on: of the true part's edge samples that the robot at its true joints hid from the true camera, the share the predicted mask removed. Below 100 % the tracker could match the robot's edges."
              testId="g8-mask-recall"
            />
          )}
          {sg.mask_false_fraction != null && (
            <InfoRow
              label="Over-masked (truth)"
              value={`${(sg.mask_false_fraction * 100).toFixed(1)} %`}
              hint="Scoring only, over the tracked captures after lock-on: of the samples the predicted mask removed (grown by its metric and angular margins), the share the true robot did not hide: visible edges given up for safety."
              testId="g8-over-masked"
            />
          )}
          <tr className="border-t border-line/60" data-testid="g8-hidden-at-end">
            <td
              className="py-1 pr-2 text-fg-muted"
              title={
                onTruth
                  ? "Scored on truth: at the last capture the robot at its true joints hid more than 60 % of the true part's edge samples from the true camera."
                  : "This log has no truth-scored occlusion (recorded before ADR 0018's amendment): the tracker's own verdict from the predicted mask is shown."
              }
            >
              {hiddenAtEndLabel}
            </td>
            <td colSpan={2} className="py-1 pr-2 text-right font-mono text-fg">
              {hiddenAtEnd ? "yes" : "no"}
              {sg.last_visible_s != null && ` · last seen ${fmtN(sg.last_visible_s)} s`}
            </td>
            <td className="w-5 py-1 text-right">
              {g.require_hidden_at_end ? (
                hiddenAtEnd ? (
                  <Check className="inline size-3.5 text-emerald-500" aria-label="pass" />
                ) : (
                  <X className="inline size-3.5 text-rose-500" aria-label="fail" />
                )
              ) : null}
            </td>
          </tr>
          <InfoRow
            label="Cold start"
            value={cs ? (cs.ambiguous ? "ambiguous" : `${fmtN(cs.pos_mm)} mm · ${fmtN(cs.rot_deg)}°`) : "—"}
            hint="Error of the first cold-start detection's best hypothesis (truth, for scoring)."
          />
          <InfoRow
            label="Frames"
            value={`${fr.tracked} tracked · ${fr.degraded} degr. · ${fr.lost} lost · ${fr.ambiguous} amb. / ${fr.total}`}
            hint={`${fr.detections} cold-start detections; captures hidden by the robot count as lost.`}
          />
        </tbody>
      </table>
      {rep.failure_reasons.length > 0 && (
        <ul className="list-disc pl-4 text-[11px] text-rose-500">
          {rep.failure_reasons.map((r) => (
            <li key={r}>{r}</li>
          ))}
        </ul>
      )}
    </div>
  );
}

/** G7: steady-state follow, estimate and consistency statistics from the run's report. */
function ObjectFollowResult({ run }: { run: ShownRun }) {
  const rep = run.object_follow!;
  const g = objectFollowGates(run);
  const sw = followSwitches(run);
  const history = useGuidanceStore((s) => s.followHistory);
  const other = feedforwardCounterpart(history, run);
  const f = measuredStats(rep.follow);
  const e = measuredStats(rep.estimate);
  // Without a lock-on nothing was followed, so there was nothing to count.
  const locked = rep.lock_time_s != null;
  const flips = locked ? rep.symmetry_flips : undefined;
  const exits = locked ? rep.fov_exit_steps : undefined;
  const fr = rep.frames;
  const before = measuredStats(other?.follow);
  const ratio = before && f && f.rms_mm > 0 ? before.rms_mm / f.rms_mm : null;
  return (
    <div className="flex flex-col gap-2">
      <div className="flex flex-wrap items-center gap-1.5 text-[11px] text-fg-muted">
        <span className="font-medium text-fg capitalize">{run.object_asset?.title ?? rep.asset.replace(/_/g, " ")}</span>
        <Badge tone={sw.feedforward ? "info" : "warning"}>feedforward {sw.feedforward ? "on" : "off"}</Badge>
        <Badge tone="info">FOV governor {sw.fovGovernor ? "on" : "off"}</Badge>
        <Tooltip content="Tier B: the wrist camera images are rendered from the CAD mesh (640 × 480, lit, noisy), not taken by a real camera. Errors are scored against the simulator's ground truth, which the tracker and controller never see.">
          <span className="inline-flex cursor-help">
            <Badge tone="info">Tier B simulation</Badge>
          </span>
        </Tooltip>
      </div>
      <p className="text-[11px] text-fg-muted">
        {f
          ? `Steady state from t = ${fmtN(rep.steady_from_s)} s (${f.n} steps). Follow error is measured at the workpiece: where the part appears to the camera versus where it would to the goal camera.`
          : locked
            ? "No steady-state window: the object was not tracked long enough after lock-on."
            : "The part was never found, so there is no error to show."}
      </p>
      <table className="w-full text-[11px]">
        <tbody>
          <GateRow label="Follow RMS, position" measured={f?.rms_mm} limit={g.max_follow_rms_mm ?? undefined} unit="mm" pass={within(f?.rms_mm, g.max_follow_rms_mm)} />
          <GateRow label="Follow RMS, rotation" measured={f?.rms_deg} limit={g.max_follow_rms_deg ?? undefined} unit="°" pass={within(f?.rms_deg, g.max_follow_rms_deg)} />
          <GateRow label="Follow p95" measured={f?.p95_mm} limit={g.max_follow_p95_mm ?? undefined} unit="mm" pass={within(f?.p95_mm, g.max_follow_p95_mm)} hint={f && `p95 rotation ${fmtN(f.p95_deg)}°, max ${fmtN(f.max_mm)} mm / ${fmtN(f.max_deg)}°`} />
          <GateRow label="Estimate RMS, position" measured={e?.rms_mm} limit={g.max_est_rms_mm ?? undefined} unit="mm" pass={within(e?.rms_mm, g.max_est_rms_mm)} hint="Filter estimate vs the true object pose, modulo the model's symmetry." />
          <GateRow label="Estimate RMS, rotation" measured={e?.rms_deg} limit={g.max_est_rms_deg ?? undefined} unit="°" pass={within(e?.rms_deg, g.max_est_rms_deg)} />
          <GateRow
            label="Lock-on"
            measured={rep.lock_time_s ?? undefined}
            limit={g.max_lock_time_s ?? undefined}
            unit="s"
            pass={locked ? within(rep.lock_time_s ?? undefined, g.max_lock_time_s) : false}
            hint="Time of the first fused measurement."
          />
          {(rep.reacquire_s != null || g.max_reacquire_s != null) && (
            <GateRow label="Re-acquisition" measured={rep.reacquire_s ?? undefined} limit={g.max_reacquire_s ?? undefined} unit="s" pass={within(rep.reacquire_s ?? undefined, g.max_reacquire_s)} hint="From the occluder leaving to the next fused measurement." />
          )}
          <GateRow label="Symmetry flips" measured={flips} limit={g.max_symmetry_flips ?? undefined} unit="" digits={0} pass={within(flips, g.max_symmetry_flips)} hint="Changes of the estimate's symmetric copy after lock-on." />
          <GateRow label="FOV exits" measured={exits} limit={g.max_fov_exit_steps ?? undefined} unit="steps" digits={0} pass={within(exits, g.max_fov_exit_steps)} hint="Steps with the object out of the true view while the controller was tracking." />
          {(rep.coverage_95_pct != null || g.min_coverage_95_pct != null) && (
            <GateRow
              label="95 % coverage"
              measured={rep.coverage_95_pct ?? undefined}
              limit={g.min_coverage_95_pct ?? undefined}
              unit="%"
              higherIsBetter
              pass={g.min_coverage_95_pct != null ? (rep.coverage_95_pct ?? -Infinity) >= g.min_coverage_95_pct : null}
              hint="Share of steady camera frames whose 6-DoF NEES is under the χ²₆ 95 % quantile: does the filter's covariance cover its real error?"
            />
          )}
          <InfoRow label="NEES mean" value={fmtN(rep.nees_mean)} hint="Mean 6-DoF normalised estimation error squared over the steady camera frames; 6 when the covariance is right." />
          <InfoRow label="Follow at camera" value={f && rep.follow_camera ? `${fmtN(rep.follow_camera.rms_mm)} mm RMS` : "not measured"} hint="True camera position vs the true goal camera position. Usually larger than at the workpiece: the camera sits about 0.3 m from the part, so a small rotation offset moves it further than it moves the part in its view." />
          <InfoRow label="Longest coast" value={locked && rep.max_coast_s != null ? `${fmtN(rep.max_coast_s)} s` : "not measured"} hint="Longest stretch without a fused measurement after lock-on." />
          <InfoRow
            label="Frames"
            value={`${fr.tracked} tracked · ${fr.degraded} degr. · ${fr.lost} lost · ${fr.ambiguous} amb. / ${fr.total}`}
            hint={`${fr.detections} cold-start detections; ${fr.lost_after_lock} lost or ambiguous of ${fr.after_lock} frames after lock-on.`}
          />
          {g.forbid_stop && <InfoRow label="Latched Stop" value={rep.stopped ? "yes (gate forbids it)" : "never"} />}
        </tbody>
      </table>
      {rep.failure_reasons.length > 0 && (
        <ul className="list-disc pl-4 text-[11px] text-rose-500">
          {rep.failure_reasons.map((r) => (
            <li key={r}>{r}</li>
          ))}
        </ul>
      )}
      {before && ratio != null && (
        <div className="rounded-control border border-line bg-ground/50 px-2 py-1.5 text-[11px]">
          <div className="font-semibold text-fg">Feedforward {sw.feedforward ? "on" : "off"} vs {sw.feedforward ? "off" : "on"} (same seed)</div>
          <div className="mt-0.5 font-mono text-fg-muted">
            {sw.feedforward ? "off" : "on"}: {fmtN(before.rms_mm)} mm · {fmtN(before.rms_deg)}° RMS
            {" → "}this run {ratio >= 1 ? `${ratio.toFixed(ratio >= 10 ? 0 : 1)}× lower` : `${(1 / ratio).toFixed(1)}× higher`}
          </div>
        </div>
      )}
    </div>
  );
}

function GoalCard({ run }: { run: ShownRun }) {
  const scenarios = useGuidanceStore((s) => s.scenarios);
  const activeScenario = useGuidanceStore((s) => s.activeScenario);
  const stale = useStaleReason();
  // A streaming run has only a placeholder summary: the verdict comes when it ends.
  const streaming = useGuidanceStore((s) => s.live != null && s.live.status !== "done");
  const saved = useGuidanceStore((s) => s.savedRunId === run.run_id);
  // The reasons for a failure are known of the cell only that the scenario names.
  const itsCell = useCellStore((s) => ranInChosenCell(run.cell?.id ?? run.log.cell, null, s.list, runConfig(run)?.cell));
  const meta = scenarioMeta(scenarios, run, activeScenario);
  const sum = run.log.summary;
  const pose = run.pose_reach;
  const { laser, cameraPath, poseReach, objectFollow } = familyFlags(runFamily(run));
  const ok = runPassed(run);
  // Limits of `gate` that the report of the task knows nothing of, as after a change of the task.
  const report = pose?.metrics ?? run.object_follow;
  const unreported = report ? sum.failure_reasons.filter((r) => !report.failure_reasons.includes(r)) : [];
  const gates = gatesOf(run);
  // A stereo run that had to stop, and did so on its way to the height, passes without one.
  const heightJudged = !(gates.finalStandoffMm != null && sum.height_approach_s == null && sum.success);
  const lastStep = run.log.steps[run.log.steps.length - 1];

  const { name, from } = runName(run, meta?.title ?? run.log.scenario_id);
  const goalTip = [
    from ? name : null,
    meta && from ? `About the scenario "${meta.title}" as it is:` : null,
    meta && !from && run.changes?.length ? "About the scenario as it is:" : null,
    meta?.goal ?? meta?.description,
    meta?.success_criteria?.length ? `Pass: ${meta.success_criteria.join(" · ")}` : null,
  ]
    .filter(Boolean)
    .join("\n\n");

  return (
    <Section title="Outcome">
      <div className="flex flex-col gap-2">
        <div className="flex items-center justify-between gap-2">
          <div className="flex min-w-0 items-center gap-1.5">
            <h2 className="truncate text-xs font-semibold text-fg" title={from && name}>
              {name}
            </h2>
            {goalTip && (
              <Tooltip content={goalTip}>
                <button
                  type="button"
                  className="shrink-0 text-fg-muted hover:text-fg focus-visible:outline-2 focus-visible:outline-signal"
                  aria-label="Scenario goal and criteria"
                >
                  <Info className="size-3.5" />
                </button>
              </Tooltip>
            )}
          </div>
          {streaming ? (
            <Badge tone="info">Live</Badge>
          ) : (
            <Badge tone={ok ? "normal" : "defect"}>{ok ? "Pass" : "Fail"}</Badge>
          )}
        </div>
        {from && <p className="-mt-1.5 text-[11px] text-fg-muted wrap-anywhere">{from}</p>}

        {!streaming && !ok && meta?.known_failure && (
          <p className="border-l-2 border-line pl-2 text-[11px] text-fg">
            {failureText(meta.known_failure, { changed: !!run.changes?.length, saved, itsCell })}
          </p>
        )}
        {!!run.changes?.length && (
          <div className="border-l-2 border-amber-500 pl-2 text-[11px] text-fg">
            This run is not the scenario as it is. Changed:
            <ul className="list-disc pl-4">
              {run.changes.map((c) => (
                <li key={c}>{c}</li>
              ))}
            </ul>
          </div>
        )}

        {[...(run.left_out ?? []), ...(run.notes ?? [])].map((note) => (
          <p key={note} className="border-l-2 border-line pl-2 text-[11px] break-words text-fg-muted">{note}</p>
        ))}

        {!streaming && sum.stop_not_judged && (
          <p className="text-[11px] text-amber-500">
            {ok && "Passed, time of the stop not judged. "}
            {sum.stop_not_judged}
          </p>
        )}

        {stale && (
          <p className="text-[11px] text-amber-500">
            {STALE_TEXT[stale].long}
          </p>
        )}
        {stale === "saved" && (
          <div className="flex flex-col items-start gap-1.5">
            <ul className="flex list-disc flex-col gap-1 pl-4 text-[11px] text-fg-muted">
              {savedRunNotes(run).map((note) => (
                <li key={note}>
                  <Message text={note} />
                </li>
              ))}
            </ul>
            <CopyMessages messages={savedRunNotes(run)} />
          </div>
        )}
        {run.program_note && (
          <p className="border-l-2 border-line pl-2 text-[11px] break-words text-fg-muted">{run.program_note}</p>
        )}

        {!streaming && unreported.length > 0 && (
          <ul className="list-disc pl-4 text-[11px] text-rose-500">
            {unreported.map((r) => (
              <li key={r}>{r}</li>
            ))}
          </ul>
        )}

        {streaming ? (
          <p className="text-[11px] text-fg-muted">The verdict follows when the run ends.</p>
        ) : run.object_follow?.static_guide ? (
          <StaticGuideResult run={run} />
        ) : run.object_follow ? (
          <ObjectFollowResult run={run} />
        ) : pose ? (
          <PoseReachResult run={run} />
        ) : (
          <div>
            {(poseReach || objectFollow) && (
              <p className="mb-1 text-[11px] text-fg-muted">
                A saved log holds no report of the pose errors, only those of each step. Only a new run gives the
                report.
              </p>
            )}
            <CameraGoal run={run} />
            <table className="w-full text-[11px]">
              <tbody>
                {cameraPath ? (
                  <>
                    {gates.finalPosMm == null && (
                      <GateRow
                        label="Position error at the end"
                        measured={lastStep?.error.pose_pos_mm}
                        unit="mm"
                        pass={null}
                      />
                    )}
                    <GateRow
                      label="Rotation error at the end"
                      measured={lastStep?.error.pose_rot_deg}
                      unit="°"
                      pass={null}
                    />
                  </>
                ) : (
                  <>
                    <GateRow
                      label="Cross-track RMS"
                      measured={sum.cross_track_rms_mm}
                      limit={gates.crossTrackRmsMm}
                      unit="mm"
                      pass={within(sum.cross_track_rms_mm, gates.crossTrackRmsMm)}
                    />
                    {(sum.standoff_rms_mm != null || gates.standoffRmsMm != null) && (
                      <GateRow
                        label="Standoff RMS"
                        measured={sum.standoff_rms_mm}
                        limit={gates.standoffRmsMm}
                        unit="mm"
                        pass={heightJudged ? within(sum.standoff_rms_mm, gates.standoffRmsMm) : null}
                      />
                    )}
                    {gates.finalStandoffMm != null && (
                      <GateRow
                        label="Final standoff"
                        measured={sum.final_standoff_mm}
                        limit={gates.finalStandoffMm}
                        unit="mm"
                        pass={
                          heightJudged
                            ? within(
                                sum.final_standoff_mm != null ? Math.abs(sum.final_standoff_mm) : undefined,
                                gates.finalStandoffMm,
                              )
                            : null
                        }
                      />
                    )}
                    {!heightJudged && (
                      <tr>
                        <td colSpan={4} className="py-0.5 text-fg-muted">
                          The run stopped as intended before the tool was at height, so the height is not judged.
                        </td>
                      </tr>
                    )}
                    {sum.height_approach_mm != null && sum.height_approach_s != null && (
                      <tr>
                        <td colSpan={4} className="py-0.5 text-fg-muted">
                          At height after {sum.height_approach_mm.toFixed(1)} mm of the path and{" "}
                          {sum.height_approach_s.toFixed(2)} s; the standoff RMS counts from there.
                        </td>
                      </tr>
                    )}
                    {(sum.normal_rms_deg != null || gates.normalRmsDeg != null) && (
                      <GateRow
                        label="Normal error RMS"
                        measured={sum.normal_rms_deg}
                        limit={gates.normalRmsDeg}
                        unit="°"
                        pass={within(sum.normal_rms_deg, gates.normalRmsDeg)}
                      />
                    )}
                    {(sum.yaw_rms_deg != null || gates.yawRmsDeg != null) && (
                      <GateRow
                        label={laser ? "Rotation about normal RMS" : "Yaw RMS"}
                        measured={sum.yaw_rms_deg}
                        limit={gates.yawRmsDeg}
                        unit="°"
                        pass={within(sum.yaw_rms_deg, gates.yawRmsDeg)}
                      />
                    )}
                  </>
                )}
                {sum.tilt_rms_deg != null && (
                    <GateRow
                      label="Tilt RMS"
                      measured={sum.tilt_rms_deg}
                      limit={gates.tiltRmsDeg}
                      unit="°"
                      pass={within(sum.tilt_rms_deg, gates.tiltRmsDeg)}
                      hint={`Angle between the tool axis and the normal of the part, at most ${fmtN(sum.tilt_max_deg)}°. Along the path ${fmtN(sum.tilt_along_rms_deg)}°, at the end ${fmtN(sum.final_tilt_along_deg)}°; across it ${fmtN(sum.tilt_across_rms_deg)}°, at the end ${fmtN(sum.final_tilt_across_deg)}°.`}
                    />
                )}
                {gates.finalPosMm != null && (
                  <GateRow
                    label="Final position"
                    measured={lastStep?.error.pose_pos_mm}
                    limit={gates.finalPosMm}
                    unit="mm"
                    pass={within(lastStep?.error.pose_pos_mm, gates.finalPosMm)}
                  />
                )}
                {gates.crossTrackBeforeEventMm != null && (
                  <GateRow
                    label="Cross-track before the loss"
                    measured={sum.cross_track_before_event_mm}
                    limit={gates.crossTrackBeforeEventMm}
                    unit="mm"
                    pass={sum.stop_not_judged ? null : within(sum.cross_track_before_event_mm, gates.crossTrackBeforeEventMm)}
                  />
                )}
                {gates.yawBeforeEventDeg != null && (
                  <GateRow
                    label="Yaw before the loss"
                    measured={sum.yaw_before_event_deg}
                    limit={gates.yawBeforeEventDeg}
                    unit="°"
                    pass={sum.stop_not_judged ? null : within(sum.yaw_before_event_deg, gates.yawBeforeEventDeg)}
                  />
                )}
                {sum.stop_travel_mm != null && (
                  <GateRow
                    label="Way after the loss"
                    measured={sum.stop_travel_mm}
                    unit="mm"
                    pass={null}
                    hint="On a part that stands still, the run fails if the tool moves farther than it can until the robot knows of the loss and has braked."
                  />
                )}
                <GateRow
                  label="Coverage"
                  measured={trackingCoverage(run)}
                  unit="%"
                  pass={null}
                  hint="Share of the steps with a usable observation. An open-loop run uses none, so it has no coverage."
                />
                {laser && sum.lock_time_s != null && (
                  <tr className="border-t border-line/60">
                    <td className="py-1 pr-2 text-fg-muted">Seam lock time</td>
                    <td colSpan={3} className="py-1 text-right font-mono text-fg">
                      {sum.lock_time_s.toFixed(2)} s
                    </td>
                  </tr>
                )}
                {laser && sum.cross_sensor_residual_px != null && (
                  <tr className="border-t border-line/60">
                    <td className="py-1 pr-2 text-fg-muted">Watchdog residual</td>
                    <td colSpan={3} className="py-1 text-right font-mono text-fg">
                      {sum.cross_sensor_residual_px.toFixed(2)} px
                    </td>
                  </tr>
                )}
                {sum.stereo_pitch_check && (
                  <tr className="border-t border-line/60">
                    <td className="py-1 pr-2 text-fg-muted">Stereo pitch check</td>
                    <td colSpan={3} className="py-1 text-right font-mono text-fg">
                      {pitchCheckText(sum)}
                    </td>
                  </tr>
                )}
                {laser && sum.cross_sensor_evaluated_frac != null && (
                  <tr className="border-t border-line/60">
                    <td className="py-1 pr-2 text-fg-muted">Watchdog readings judged</td>
                    <td colSpan={3} className="py-1 text-right font-mono text-fg">
                      {(100 * sum.cross_sensor_evaluated_frac).toFixed(0)} %
                    </td>
                  </tr>
                )}
              </tbody>
            </table>
            {heightIsDeclared(run) && (
              <p className="mt-1 text-[11px] text-fg-muted">
                The height of the tool follows the declared height of the table and is not measured
                during the run.
              </p>
            )}
            {gates.expectStopped && (
              <p className="mt-1 text-[11px] text-fg-muted">
                Safety gate: expects latched <span className="font-mono text-fg">Stopped</span> because
                of {gates.expectStopped}.
              </p>
            )}
            {sum.failure_reasons.length > 0 && (
              <ul className="mt-1 list-disc pl-4 text-[11px] text-rose-500">
                {sum.failure_reasons.map((r) => (
                  <li key={r}>{r}</li>
                ))}
              </ul>
            )}
          </div>
        )}
      </div>
    </Section>
  );
}

/** Per-stage wall time of the run: p50 / p95 per stage and the rate perception + control would allow. */
function TimingBlock({ run }: { run: ShownRun }) {
  const t = summariseTiming(run.log.steps, runConfig(run).timing?.camera_fps);
  if (!t) return null;
  const rate = rateText(t);
  return (
    <Section title="Timing" hint="wall time, ms">
      <table className="w-full text-[11px]">
        <thead>
          <tr className="text-left text-fg-muted">
            <th className="pb-1 font-normal">Stage</th>
            <th className="pb-1 text-right font-normal">p50</th>
            <th className="pb-1 text-right font-normal">p95</th>
          </tr>
        </thead>
        <tbody>
          {t.stages.map((s) => (
            <tr key={s.stage} className="border-t border-line/60">
              <td className="py-1 pr-2 text-fg-muted" title={`${s.n} steps ran this stage`}>
                {STAGE_LABEL[s.stage]}
                {s.stage === "render" && " (simulator)"}
              </td>
              <td className="py-1 text-right font-mono text-fg">{s.p50.toFixed(2)}</td>
              <td className="py-1 text-right font-mono text-fg">{s.p95.toFixed(2)}</td>
            </tr>
          ))}
        </tbody>
      </table>
      {rate ? (
        <p className="mt-1.5 font-mono text-[11px] text-fg" title="Perception (understand + detect + track) plus control, per camera frame">
          Perception + control: {rate}
        </p>
      ) : (
        <p className="mt-1.5 text-[11px] text-fg-muted">
          This runner reports render and perception together, so no pipeline rate is derived.
        </p>
      )}
      <p className="mt-1 text-[10px] text-fg-muted">
        Measured on the host that computed this run. Render is simulator cost, not part of a deployed pipeline.
      </p>
    </Section>
  );
}

export function TaskTab() {
  const runData = useGuidanceStore((s) => s.runData);
  const stepIndex = useGuidanceStore((s) => s.stepIndex);

  if (!runData) {
    return <p className="text-xs text-fg-muted">Run a simulation to inspect telemetry.</p>;
  }
  const step = runData.log.steps[stepIndex];
  const { laser, cameraPath } = familyFlags(runFamily(runData));
  const of = runData.object_follow;
  const follow: [number, number] | undefined = of
    ? [finiteOrNaN(of.follow_pos_mm[stepIndex]), finiteOrNaN(of.follow_rot_deg[stepIndex])]
    : undefined;

  return (
    <div className="flex flex-col gap-3">
      <GoalCard run={runData} />
      {runData.cell_notes && hasNotes(runData.cell_notes) && (
        <Section title="Cell" hint={runData.log.cell?.name}>
          <CellNotesList notes={runData.cell_notes} />
        </Section>
      )}
      {step && (
        <Section
          title="Pipeline"
          hint={`t = ${step.sim_time_s.toFixed(2)} s`}
        >
          <PipelineStrip
            step={step}
            pipeline={runData.description?.pipeline}
            pose={cameraPath}
            laser={laser}
            follow={follow}
          />
        </Section>
      )}
      <JointLimitsBlock run={runData} />
      <TimingBlock run={runData} />
    </div>
  );
}
