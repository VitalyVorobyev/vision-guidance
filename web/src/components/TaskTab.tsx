import { Badge, Section } from "@vitavision/ui";
import { ArrowDown, Check, X } from "lucide-react";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { gatesOf, scenarioMeta } from "../lib/runModel";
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

/** Stage list when the server sent no `pipeline` metadata: only stages the step data can speak for. */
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
}: {
  stage: PipelineStageId;
  step: StepRecord;
  pose: boolean;
}) {
  const o = step.observation;
  const mono = "font-mono text-[11px] text-fg";
  switch (stage) {
    case "camera":
      return (
        <span className={mono}>
          {o.seq != null ? `image #${o.seq}` : "no image yet"}
        </span>
      );
    case "perception":
      return (
        <span className="flex flex-wrap items-center gap-1.5">
          <Badge tone={obsTone(o.status)}>{o.status}</Badge>
          <span className={mono}>
            {o.status === "lost"
              ? "no measurement"
              : `age ${o.age_ms.toFixed(0)} ms · quality ${o.quality.toFixed(2)}`}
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
                ? `to goal ${step.error.pose_pos_mm.toFixed(2)} mm · ${step.error.pose_rot_deg.toFixed(2)}°`
                : `cross-track ${step.error.cross_track_mm.toFixed(2)} mm`}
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
          <span className={mono}>manipulability {step.manipulability.toFixed(3)}</span>
          <span className="font-mono text-[11px] text-fg-muted">
            joint margin {step.min_joint_margin_rad.toFixed(2)} rad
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
}: {
  step: StepRecord;
  pipeline?: PipelineStageMeta[] | undefined;
  pose: boolean;
})  {
  const stages = pipeline && pipeline.length > 0 ? pipeline : fallbackPipeline(step);
  return (
    <ol className="flex flex-col" aria-label="Guidance pipeline">
      {stages.map((st, i) => (
        <li key={st.stage} className="flex flex-col">
          <div className="rounded-control border border-line bg-ground/50 px-2 py-1.5">
            <div className="flex items-baseline justify-between gap-2">
              <span className="text-xs font-semibold text-fg">{st.label}</span>
              <span className="font-mono text-[10px] tracking-wider text-fg-muted uppercase">
                {st.stage}
              </span>
            </div>
            {st.detail && (
              <p className="mt-0.5 text-[11px] leading-snug text-fg-muted">{st.detail}</p>
            )}
            <div className="mt-1 min-h-5 border-t border-line/60 pt-1">
              <LiveValue stage={st.stage} step={step} pose={pose} />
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
  return (
    <tr className="border-t border-line/60">
      <td className="py-1 pr-2 text-fg-muted">{label}</td>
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

const fmtN = (v: number | null | undefined, d = 2) => (v != null && Number.isFinite(v) ? v.toFixed(d) : "—");

/** Result of a pose-reach run in plain words, then the detection accuracy (scoring-only truth). */
function PoseReachResult({ run }: { run: RunResponse }) {
  const pr = run.pose_reach!;
  const m = pr.metrics;
  const tol = pr.tolerance;
  const det = pr.detection;
  return (
    <div className="flex flex-col gap-2">
      <p className="text-[11px] leading-snug text-fg-muted">
        Law: <span className="font-medium text-fg">{pr.law_label}</span>
        {pr.use_estimator &&
          (pr.estimator_applied ? " with target pose filter" : " (filter requested but not used by this law)")}
        . Started {fmtN(pr.draw.start_offset_pos_mm, 1)} mm and {fmtN(pr.draw.start_offset_rot_deg, 1)}° away from the goal.
      </p>
      <table className="w-full text-[11px]">
        <tbody>
          <GateRow label="Final position error" measured={m.final_pos_err_mm} limit={tol.pos_mm} unit="mm" pass={m.final_pos_err_mm <= tol.pos_mm} />
          <GateRow label="Final orientation error" measured={m.final_rot_err_deg} limit={tol.rot_deg} unit="°" pass={m.final_rot_err_deg <= tol.rot_deg} />
          <tr className="border-t border-line/60">
            <td className="py-1 pr-2 text-fg-muted">Time to converge</td>
            <td colSpan={3} className="py-1 text-right font-mono text-fg">
              {m.time_to_converge_s != null ? `${m.time_to_converge_s.toFixed(2)} s` : "never settled within tolerance"}
            </td>
          </tr>
          <tr className="border-t border-line/60">
            <td className="py-1 pr-2 text-fg-muted">Path / peak speed</td>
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
      <div className="rounded-control border border-line bg-ground/50 p-2">
        <div className="text-[11px] font-semibold text-fg">Part detection accuracy</div>
        <p className="mb-1 text-[10px] leading-snug text-fg-muted">
          How well the part pose was measured from the images. The true pose is shown for scoring
          only; the controller never sees it.
        </p>
        {det.last ? (
          <table className="w-full font-mono text-[11px]">
            <thead>
              <tr className="text-left text-[10px] text-fg-muted">
                <th className="font-normal" />
                <th className="font-normal">x (mm)</th>
                <th className="font-normal">y (mm)</th>
                <th className="font-normal">yaw (°)</th>
              </tr>
            </thead>
            <tbody>
              <tr>
                <td className="pr-2 font-sans text-fg-muted">measured</td>
                {det.last.detected_mm_deg.map((v, i) => (
                  <td key={i}>{v.toFixed(2)}</td>
                ))}
              </tr>
              <tr>
                <td className="pr-2 font-sans text-fg-muted">truth</td>
                {det.last.true_mm_deg.map((v, i) => (
                  <td key={i}>{v.toFixed(2)}</td>
                ))}
              </tr>
            </tbody>
          </table>
        ) : (
          <p className="text-[11px] text-fg-muted">No detection was recorded.</p>
        )}
        <p className="mt-1 text-[11px] text-fg-muted">
          Over {det.count} detections: position error RMS {fmtN(det.pos_err_rms_mm)} mm (max{" "}
          {fmtN(det.pos_err_max_mm)}), yaw error RMS {fmtN(det.yaw_err_rms_deg)}° (max{" "}
          {fmtN(det.yaw_err_max_deg)}).
        </p>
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
  const ok = pose ? pose.metrics.success : sum.success;
  const gates = gatesOf(run);
  const lastStep = run.log.steps[run.log.steps.length - 1];

  return (
    <Section title="Goal">
      <div className="flex flex-col gap-2">
        <div>
          <div className="flex items-start justify-between gap-2">
            <h2 className="text-sm leading-snug font-semibold text-fg">
              {meta?.title ?? run.log.scenario_id}
            </h2>
            <Badge tone={ok ? "normal" : "defect"}>{ok ? "Pass" : "Fail"}</Badge>
          </div>
          <p className="mt-1 text-xs leading-relaxed text-fg-muted">
            {meta?.goal ?? meta?.description ?? "No scenario description available."}
          </p>
          {dirty && (
            <p className="mt-1 text-[11px] text-amber-500">
              Settings changed since this run. The numbers below belong to the previous run.
            </p>
          )}
        </div>

        {meta?.success_criteria && meta.success_criteria.length > 0 && (
          <div>
            <div className="mb-0.5 text-[11px] font-semibold text-fg">Success means</div>
            <ul className="list-disc space-y-0.5 pl-4 text-[11px] leading-snug text-fg-muted">
              {meta.success_criteria.map((c) => (
                <li key={c}>{c}</li>
              ))}
            </ul>
          </div>
        )}

        {pose ? (
          <div>
            <div className="mb-0.5 text-[11px] font-semibold text-fg">Result</div>
            <PoseReachResult run={run} />
          </div>
        ) : (
        <div>
          <div className="mb-0.5 text-[11px] font-semibold text-fg">Measured vs. limit</div>
          <table className="w-full text-[11px]">
            <tbody>
              <GateRow
                label="Cross-track RMS"
                measured={sum.cross_track_rms_mm}
                limit={gates.crossTrackRmsMm}
                unit="mm"
                pass={gates.crossTrackRmsMm != null ? sum.cross_track_rms_mm <= gates.crossTrackRmsMm : null}
              />
              <GateRow
                label="Yaw RMS"
                measured={sum.yaw_rms_deg}
                limit={gates.yawRmsDeg}
                unit="°"
                pass={gates.yawRmsDeg != null ? sum.yaw_rms_deg <= gates.yawRmsDeg : null}
              />
              {gates.finalPosMm != null && lastStep && (
                <GateRow
                  label="Final position error"
                  measured={lastStep.error.pose_pos_mm}
                  limit={gates.finalPosMm}
                  unit="mm"
                  pass={lastStep.error.pose_pos_mm <= gates.finalPosMm}
                />
              )}
              <GateRow
                label="Tracking coverage"
                measured={sum.tracking_coverage_pct}
                unit="%"
                pass={null}
              />
            </tbody>
          </table>
          {gates.expectStopped && (
            <p className="mt-1 text-[11px] text-fg-muted">
              This scenario expects the controller to stop safely.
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

function HowSimulated({ note }: { note?: string | undefined }) {
  return (
    <Section title="How this is simulated">
      <div className="flex flex-col gap-2 text-[11px] leading-relaxed text-fg-muted">
        {note && <p className="text-fg">{note}</p>}
        <ul className="list-disc space-y-1 pl-4">
          <li>
            <span className="font-medium text-fg">Analytical:</span> the camera measurement is the
            exact projection of the known geometry into the image, with modelled noise. No image is
            drawn.
          </li>
          <li>
            <span className="font-medium text-fg">Synthetic image:</span> a grayscale image is
            rendered from the scene and processed by the real perception code. The images are
            synthetic, not from a physical camera.
          </li>
          <li>
            The whole run is computed on the server in one go; this page replays the recording.
            Playback never changes the result.
          </li>
          <li>
            The controller only sees the <span className="font-medium text-fg">assumed</span>{" "}
            calibration and what the camera measured. Ground truth is used only to score the error.
          </li>
        </ul>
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
    return <p className="text-xs text-fg-muted">Run a simulation to see the goal and results.</p>;
  }
  const step = runData.log.steps[stepIndex];
  const meta = scenarioMeta(scenarios, runData, activeScenario);

  return (
    <div className="flex flex-col gap-3">
      <GoalCard run={runData} />
      {step && (
        <Section title="Guidance loop">
          <p className="mb-1.5 text-[11px] leading-snug text-fg-muted">
            Each control step passes data down this chain. Values are live at t ={" "}
            {step.sim_time_s.toFixed(2)} s.
          </p>
          <PipelineStrip step={step} pipeline={meta?.pipeline} pose={!!runData.pose_reach} />
        </Section>
      )}
      <HowSimulated note={meta?.fidelity_note} />
    </div>
  );
}
