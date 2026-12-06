import { Badge, Section, Tooltip } from "@vitavision/ui";
import { ArrowDown, Check, Info, X } from "lucide-react";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { gatesOf, isLaserRun, scenarioMeta } from "../lib/runModel";
import type {
  ControllerStatus,
  ObservationStatus,
  PipelineStageId,
  PipelineStageMeta,
  RunResponse,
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
}: {
  stage: PipelineStageId;
  step: StepRecord;
  pose: boolean;
  laser: boolean;
}) {
  const o = step.observation;
  const mono = "font-mono text-[11px] text-fg";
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
                ? `${step.error.pose_pos_mm.toFixed(2)} mm · ${step.error.pose_rot_deg.toFixed(2)}°`
                : laser
                  ? `ct ${step.error.cross_track_mm.toFixed(2)} · so ${step.error.standoff_mm.toFixed(2)} mm${step.commanded_feed_mm_s != null ? ` · v ${step.commanded_feed_mm_s.toFixed(1)} mm/s` : ""}`
                  : `ct ${step.error.cross_track_mm.toFixed(2)} mm`}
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
          <span className="font-mono text-[11px] text-fg-muted">
            margin {step.min_joint_margin_rad.toFixed(2)} rad
          </span>
          {step.actuator_saturated && <Badge tone="warning">saturated</Badge>}
        </span>
      );
  }
}

function PipelineStrip({
  step,
  pipeline,
  pose,
  laser,
}: {
  step: StepRecord;
  pipeline?: PipelineStageMeta[] | undefined;
  pose: boolean;
  laser: boolean;
}) {
  const stages = pipeline && pipeline.length > 0 ? pipeline : fallbackPipeline(step);
  return (
    <ol className="flex flex-col" aria-label="Guidance pipeline">
      {stages.map((st, i) => (
        <li key={st.stage} className="flex flex-col">
          <div className="rounded-control border border-line bg-ground/50 px-2 py-1.5">
            <div className="flex items-center justify-between gap-2">
              <span className="flex min-w-0 items-center gap-1 text-xs font-semibold text-fg">
                <span className="truncate">{st.label}</span>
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
              <LiveValue stage={st.stage} step={step} pose={pose} laser={laser} />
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

function GateRow({
  label,
  measured,
  limit,
  unit,
  pass,
  higherIsBetter,
}: {
  label: string;
  measured: number;
  limit?: number | undefined;
  unit: string;
  pass: boolean | null;
  higherIsBetter?: boolean | undefined;
}) {
  const frac = limit != null && limit > 0 ? Math.min(1, Math.abs(measured) / limit) : null;
  const barColor =
    pass === false
      ? "bg-rose-500"
      : frac != null && frac > 0.75
        ? "bg-amber-500"
        : "bg-emerald-500";

  return (
    <tr className="border-t border-line/60">
      <td className="py-1 pr-2 text-fg-muted">
        <div>{label}</div>
        {frac != null && (
          <div className="mt-0.5 h-1 w-full overflow-hidden rounded-full bg-fg/10">
            <div className={`h-full rounded-full ${barColor}`} style={{ width: `${Math.round(frac * 100)}%` }} />
          </div>
        )}
      </td>
      <td className="py-1 pr-2 text-right font-mono text-fg">
        {measured.toFixed(unit === "%" ? 1 : 2)} {unit}
      </td>
      <td className="py-1 pr-2 text-right font-mono text-fg-muted">
        {limit != null ? `${higherIsBetter ? "≥" : "≤"} ${limit} ${unit}` : "—"}
      </td>
      <td className="w-5 py-1 text-right">
        {pass == null ? null : pass ? (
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

function PoseReachResult({ run }: { run: RunResponse }) {
  const pr = run.pose_reach!;
  const m = pr.metrics;
  const tol = pr.tolerance;
  const det = pr.detection;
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
      {m.failure_reasons.length > 0 && (
        <ul className="list-disc pl-4 text-[11px] text-rose-500">
          {m.failure_reasons.map((r) => (
            <li key={r}>{r}</li>
          ))}
        </ul>
      )}
      <div className="rounded-control border border-line bg-ground/50 px-2 py-1.5">
        <div className="flex items-center justify-between text-[11px]">
          <span className="font-semibold text-fg">Detection RMS ({det.count} frames)</span>
          <Tooltip content="Measured part pose vs. ground truth (scoring only; controller never sees truth).">
            <button type="button" className="text-fg-muted hover:text-fg" aria-label="About detection accuracy">
              <Info className="size-3" />
            </button>
          </Tooltip>
        </div>
        <div className="mt-1 font-mono text-[11px] text-fg-muted">
          pos {fmtN(det.pos_err_rms_mm)} mm (max {fmtN(det.pos_err_max_mm)}) · yaw {fmtN(det.yaw_err_rms_deg)}°
        </div>
      </div>
    </div>
  );
}

function GoalCard({ run }: { run: RunResponse }) {
  const scenarios = useGuidanceStore((s) => s.scenarios);
  const activeScenario = useGuidanceStore((s) => s.activeScenario);
  const dirty = useGuidanceStore((s) => s.paramsDirty);
  const meta = scenarioMeta(scenarios, run, activeScenario);
  const sum = run.log.summary;
  const pose = run.pose_reach;
  const laser = isLaserRun(run);
  const ok = pose ? pose.metrics.success : sum.success;
  const gates = gatesOf(run);
  const lastStep = run.log.steps[run.log.steps.length - 1];

  const goalTip = [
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
            <h2 className="truncate text-xs font-semibold text-fg">
              {meta?.title ?? run.log.scenario_id}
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
          <Badge tone={ok ? "normal" : "defect"}>{ok ? "Pass" : "Fail"}</Badge>
        </div>

        {dirty && (
          <p className="text-[11px] text-amber-500">
            Settings changed — showing previous run.
          </p>
        )}

        {pose ? (
          <PoseReachResult run={run} />
        ) : (
          <div>
            <table className="w-full text-[11px]">
              <tbody>
                <GateRow
                  label="Cross-track RMS"
                  measured={sum.cross_track_rms_mm}
                  limit={gates.crossTrackRmsMm}
                  unit="mm"
                  pass={
                    gates.crossTrackRmsMm != null
                      ? sum.cross_track_rms_mm <= gates.crossTrackRmsMm
                      : null
                  }
                />
                {laser && (
                  <GateRow
                    label="Standoff RMS"
                    measured={sum.standoff_rms_mm}
                    limit={gates.standoffRmsMm}
                    unit="mm"
                    pass={
                      gates.standoffRmsMm != null ? sum.standoff_rms_mm <= gates.standoffRmsMm : null
                    }
                  />
                )}
                <GateRow
                  label={laser ? "Normal error RMS" : "Yaw RMS"}
                  measured={sum.yaw_rms_deg}
                  limit={gates.yawRmsDeg}
                  unit="°"
                  pass={gates.yawRmsDeg != null ? sum.yaw_rms_deg <= gates.yawRmsDeg : null}
                />
                {gates.finalPosMm != null && lastStep && (
                  <GateRow
                    label="Final position"
                    measured={lastStep.error.pose_pos_mm}
                    limit={gates.finalPosMm}
                    unit="mm"
                    pass={lastStep.error.pose_pos_mm <= gates.finalPosMm}
                  />
                )}
                <GateRow
                  label="Coverage"
                  measured={sum.tracking_coverage_pct}
                  unit="%"
                  pass={null}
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
              </tbody>
            </table>
            {gates.expectStopped && (
              <p className="mt-1 text-[11px] text-fg-muted">
                Safety gate: expects latched <span className="font-mono text-fg">Stopped</span>.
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

export function TaskTab() {
  const runData = useGuidanceStore((s) => s.runData);
  const stepIndex = useGuidanceStore((s) => s.stepIndex);
  const scenarios = useGuidanceStore((s) => s.scenarios);
  const activeScenario = useGuidanceStore((s) => s.activeScenario);

  if (!runData) {
    return <p className="text-xs text-fg-muted">Run a simulation to inspect telemetry.</p>;
  }
  const step = runData.log.steps[stepIndex];
  const meta = scenarioMeta(scenarios, runData, activeScenario);
  const laser = isLaserRun(runData);

  return (
    <div className="flex flex-col gap-3">
      <GoalCard run={runData} />
      {step && (
        <Section
          title="Pipeline"
          hint={`t = ${step.sim_time_s.toFixed(2)} s`}
        >
          <PipelineStrip
            step={step}
            pipeline={meta?.pipeline}
            pose={!!runData.pose_reach}
            laser={laser}
          />
        </Section>
      )}
    </div>
  );
}
