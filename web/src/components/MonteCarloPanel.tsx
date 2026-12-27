import { useEffect, useMemo, useState } from "react";
import { linearScale } from "@vitavision/charts";
import { Badge, Button, Callout, Field, NumberInput } from "@vitavision/ui";
import { Loader2, Play } from "lucide-react";
import { usePoseReachStore, type McEstimator } from "../store/usePoseReachStore";
import { basinPanels, expectedWaitS, failureModes, lawColour, trialLimit, type BasinPanel } from "../lib/poseReach";
import type { McResponse, McSummary } from "../types/api";
import { ChoiceGroup } from "./ChoiceGroup";
import { OwnCellOnly, useOtherCell } from "./CellMenu";
import { LawToggles, ScenarioSelect, usePoseScenarios } from "./PoseReachControls";

const W = 300;
const H = 210;
const M = { l: 40, r: 10, t: 10, b: 34 };

/** Start offset (position vs rotation) of every trial: filled circle = reached goal, cross = failed. */
function BasinScatter({
  panel,
  xMax,
  yMax,
  index,
}: {
  panel: BasinPanel;
  xMax: number;
  yMax: number;
  index: number;
}) {
  const xs = linearScale([0, xMax], M.l, W - M.r);
  const ys = linearScale([0, yMax], H - M.b, M.t);
  const n = panel.successes.length + panel.failures.length;
  return (
    <figure className="m-0 rounded-panel border border-line bg-surface p-2">
      <figcaption className="flex items-center justify-between gap-2 text-xs font-semibold text-fg">
        <span className="flex items-center gap-1.5">
          <span
            className="inline-block size-2.5 rounded-sm"
            style={{ backgroundColor: lawColour(panel.law, index) }}
          />
          {panel.label}
        </span>
        <span className="font-mono text-[11px] font-normal text-fg-muted">
          {panel.successes.length}/{n}
        </span>
      </figcaption>
      <svg
        viewBox={`0 0 ${W} ${H}`}
        role="img"
        aria-label={`${panel.label}: ${panel.successes.length} of ${n} starts reached the goal`}
        className="mt-1 w-full text-fg-muted"
      >
        {xs.ticks(4).map((t) => (
          <g key={`x${t.value}`}>
            <line x1={xs.project(t.value)} x2={xs.project(t.value)} y1={M.t} y2={H - M.b} stroke="currentColor" opacity={0.15} />
            <text x={xs.project(t.value)} y={H - M.b + 12} textAnchor="middle" fontSize={9} fill="currentColor">
              {t.label}
            </text>
          </g>
        ))}
        {ys.ticks(4).map((t) => (
          <g key={`y${t.value}`}>
            <line x1={M.l} x2={W - M.r} y1={ys.project(t.value)} y2={ys.project(t.value)} stroke="currentColor" opacity={0.15} />
            <text x={M.l - 4} y={ys.project(t.value) + 3} textAnchor="end" fontSize={9} fill="currentColor">
              {t.label}
            </text>
          </g>
        ))}
        <rect x={M.l} y={M.t} width={W - M.l - M.r} height={H - M.t - M.b} fill="none" stroke="currentColor" opacity={0.4} />
        <text x={(M.l + W - M.r) / 2} y={H - 4} textAnchor="middle" fontSize={9} fill="currentColor">
          start offset, position (mm)
        </text>
        <text
          transform={`translate(10 ${(M.t + H - M.b) / 2}) rotate(-90)`}
          textAnchor="middle"
          fontSize={9}
          fill="currentColor"
        >
          start offset, rotation (°)
        </text>
        {panel.successes.map((r) => (
          <circle
            key={`s${r.trial}`}
            cx={xs.project(r.start_offset_pos_mm)}
            cy={ys.project(r.start_offset_rot_deg)}
            r={2.6}
            className="fill-emerald-500"
            opacity={0.85}
          >
            <title>{`trial ${r.trial}: reached goal`}</title>
          </circle>
        ))}
        {panel.failures.map((r) => {
          const cx = xs.project(r.start_offset_pos_mm);
          const cy = ys.project(r.start_offset_rot_deg);
          return (
            <path
              key={`f${r.trial}`}
              d={`M${cx - 3.2} ${cy - 3.2} L${cx + 3.2} ${cy + 3.2} M${cx - 3.2} ${cy + 3.2} L${cx + 3.2} ${cy - 3.2}`}
              className="stroke-rose-500"
              strokeWidth={1.8}
              fill="none"
            >
              <title>{`trial ${r.trial}: ${r.failure ?? "failed"}`}</title>
            </path>
          );
        })}
      </svg>
    </figure>
  );
}

const q = (v: { p50: number; p95: number } | null | undefined, d = 2) =>
  v ? `${v.p50.toFixed(d)} / ${v.p95.toFixed(d)}` : "—";

function SummaryTable({ data }: { data: McResponse }) {
  const th = "px-2 py-1.5 text-right font-medium text-fg-muted";
  return (
    <div className="overflow-x-auto rounded-panel border border-line bg-surface">
      <table className="w-full min-w-[900px] border-collapse text-xs">
        <caption className="sr-only">Monte Carlo summary per guidance law</caption>
        <thead>
          <tr className="border-b border-line">
            <th className="px-2 py-1.5 text-left font-medium text-fg-muted">Law</th>
            <th className={`${th} text-left`}>Reached the goal</th>
            <th className={th}>
              Position error
              <br />
              <span className="font-normal">median / 95th, mm</span>
            </th>
            <th className={th}>
              Orientation error
              <br />
              <span className="font-normal">median / 95th, °</span>
            </th>
            <th className={th}>
              Time to converge
              <br />
              <span className="font-normal">median / 95th, s</span>
            </th>
            <th className={th}>
              Mean path
              <br />
              <span className="font-normal">mm</span>
            </th>
            <th className="px-2 py-1.5 text-left font-medium text-fg-muted">How failures happened (trials)</th>
          </tr>
        </thead>
        <tbody>
          {data.summary.map((s: McSummary, i) => {
            const pct = s.success_rate * 100;
            const chips: [string, number][] = [
              ["part left the image", s.fov_exit_trials],
              ["lost measurement", s.observation_loss_trials],
              ["a limit of the motion reached", s.saturation_trials],
              ["singularity guard", s.singularity_guard_trials],
              ["stopped", s.stopped_trials],
            ];
            const modes = failureModes(data.records, s.law, s.use_estimator);
            return (
              <tr key={`${s.law}${s.use_estimator}`} className="border-b border-line/60 align-top">
                <th scope="row" className="px-2 py-1.5 text-left font-semibold text-fg">
                  <span
                    className="mr-1.5 inline-block size-2.5 rounded-sm align-middle"
                    style={{ backgroundColor: lawColour(s.law, i) }}
                  />
                  {s.label}
                </th>
                <td className="px-2 py-1.5">
                  <div className="flex items-center gap-2">
                    <span className="w-14 shrink-0 font-mono font-semibold text-fg">
                      {s.successes}/{s.trials}
                    </span>
                    <div
                      className="h-2 w-28 overflow-hidden rounded-full bg-rose-500/30"
                      role="img"
                      aria-label={`${pct.toFixed(0)} percent reached the goal`}
                    >
                      <div className="h-full bg-emerald-500" style={{ width: `${pct}%` }} />
                    </div>
                    <span className="font-mono text-[11px] text-fg-muted">{pct.toFixed(0)}%</span>
                  </div>
                </td>
                <td className="px-2 py-1.5 text-right font-mono text-fg">{q(s.final_pos_err_mm, 3)}</td>
                <td className="px-2 py-1.5 text-right font-mono text-fg">{q(s.final_rot_err_deg, 3)}</td>
                <td className="px-2 py-1.5 text-right font-mono text-fg">{q(s.time_to_converge_s)}</td>
                <td className="px-2 py-1.5 text-right font-mono text-fg">{s.mean_path_length_mm.toFixed(0)}</td>
                <td className="px-2 py-1.5">
                  <div className="flex flex-wrap gap-1">
                    {chips
                      .filter(([, n]) => n > 0)
                      .map(([label, n]) => (
                        <Badge
                          key={label}
                          tone={label === "stopped" || label === "part left the image" ? "defect" : "warning"}
                        >
                          {label} {n}
                        </Badge>
                      ))}
                    {chips.every(([, n]) => n === 0) && <span className="text-fg-muted">none</span>}
                  </div>
                  {modes.length > 0 && (
                    <ul className="mt-1 list-none space-y-0.5 p-0 text-[11px] leading-snug text-rose-500">
                      {modes.slice(0, 3).map(([m, n]) => (
                        <li key={m}>
                          {n}× {m}
                        </li>
                      ))}
                    </ul>
                  )}
                </td>
              </tr>
            );
          })}
        </tbody>
      </table>
    </div>
  );
}

function ElapsedTimer({ since }: { since: number | null }) {
  const [now, setNow] = useState(Date.now());
  useEffect(() => {
    const t = window.setInterval(() => setNow(Date.now()), 250);
    return () => window.clearInterval(t);
  }, []);
  return <span className="font-mono">{since ? ((now - since) / 1000).toFixed(1) : "0.0"} s</span>;
}

export function MonteCarloPanel() {
  const st = usePoseReachStore();
  const scenarios = usePoseScenarios();
  const meta = scenarios.find((s) => s.slug === st.mcScenario) ?? scenarios[0];
  const otherCell = useOtherCell(meta?.cell);
  const laws = meta?.guidance_laws ?? [];
  const synthetic = meta?.fidelity === "synthetic_image";
  const limit = trialLimit(synthetic);
  const trials = Math.min(st.mcTrials, limit);
  const selected = laws.filter((l) => st.mcLaws.includes(l.id));
  const variants = selected.reduce(
    (n, l) => n + (st.mcEstimator === "both" && l.supports_estimator ? 2 : 1),
    0,
  );
  const wait = expectedWaitS(synthetic, trials, variants);
  const data = st.mcData;

  const panels = useMemo(() => (data ? basinPanels(data.summary, data.records) : []), [data]);
  const [xMax, yMax] = useMemo(() => {
    const rs = data?.records ?? [];
    return [
      Math.max(10, ...rs.map((r) => r.start_offset_pos_mm)) * 1.05,
      Math.max(5, ...rs.map((r) => r.start_offset_rot_deg)) * 1.05,
    ];
  }, [data]);

  return (
    <div className="flex h-full flex-col gap-3 overflow-y-auto bg-ground p-3 [&>*]:shrink-0">
      <div className="flex flex-col gap-2 rounded-panel border border-line bg-surface p-2.5">
        <p className="text-[11px] leading-snug text-fg-muted">
          Monte Carlo draws many random part poses and imperfect starts, runs every law from each, and counts
          how often it reaches the goal. It shows which law tolerates which starting error.
        </p>
        <div className="flex flex-wrap items-end gap-x-4 gap-y-2">
          <Field label="Scenario">
            <ScenarioSelect
              value={st.mcScenario}
              scenarios={scenarios}
              onChange={(v) => {
                const m = scenarios.find((s) => s.slug === v);
                st.setMc({
                  mcScenario: v,
                  mcTrials: Math.min(st.mcTrials, trialLimit(m?.fidelity === "synthetic_image")),
                });
              }}
            />
          </Field>
          <Field label={`Trials (1–${limit})`}>
            <NumberInput
              value={trials}
              step={10}
              min={1}
              max={limit}
              onValueChange={(v) => st.setMc({ mcTrials: Math.max(1, Math.min(limit, Math.round(v))) })}
              className="w-24"
            />
          </Field>
          <Field label="Base seed">
            <NumberInput
              value={st.mcBaseSeed}
              step={1}
              min={0}
              max={999999}
              onValueChange={(v) => st.setMc({ mcBaseSeed: Math.max(0, Math.round(v)) })}
              className="w-24"
            />
          </Field>
          <Field as="group" label="Target pose filter">
            <ChoiceGroup<McEstimator>
              ariaLabel="Target pose filter"
              value={st.mcEstimator}
              options={[
                { value: "off", label: "Off" },
                { value: "on", label: "On" },
                { value: "both", label: "Both" },
              ]}
              onValueChange={(v) => st.setMc({ mcEstimator: v })}
              className="flex-nowrap"
            />
          </Field>
        </div>
        <LawToggles laws={laws} selected={st.mcLaws} onChange={(v) => st.setMc({ mcLaws: v })} />
        <OwnCellOnly what="A Monte Carlo study" own={meta?.cell} />
        <div className="flex flex-wrap items-center gap-3">
          <Button size="sm" onClick={() => void st.runMc()} disabled={st.mcLoading || otherCell || st.mcLaws.length === 0}>
            {st.mcLoading ? <Loader2 className="size-3.5 animate-spin" /> : <Play className="size-3.5" />}
            {st.mcLoading ? "Running…" : "Run Monte Carlo"}
          </Button>
          <span className="text-[11px] text-fg-muted">
            {trials} trials × {variants} variant{variants === 1 ? "" : "s"}: expect about{" "}
            <span className="font-mono text-fg">{wait < 1 ? "under 1" : `~${wait.toFixed(0)}`} s</span>
            {synthetic ? " (images are rendered, so this is slower)" : ""}.
          </span>
          {st.mcLoading && (
            <span className="flex items-center gap-1.5 text-[11px] text-fg" role="status">
              <Loader2 className="size-3 animate-spin" /> running for <ElapsedTimer since={st.mcStartedAt} />
            </span>
          )}
        </div>
        {st.mcError && (
          <Callout tone="error" title="Monte Carlo failed">
            {st.mcError}
          </Callout>
        )}
      </div>

      {data ? (
        <>
          <div className="text-[11px] text-fg-muted">
            {data.trials} trials per variant, seeds from {data.base_seed}, simulated{" "}
            {data.sim_duration_s.toFixed(1)} s each, computed in{" "}
            <span className="font-mono text-fg">{(data.wall_time_ms / 1000).toFixed(1)} s</span>. Reaching the
            goal means ≤ {data.tolerance.pos_mm} mm and ≤ {data.tolerance.rot_deg}° at the end, with the part
            still measurable.
          </div>
          <SummaryTable data={data} />

          <section aria-label="Convergence basins">
            <h3 className="mb-1 text-xs font-semibold text-fg">Convergence basin</h3>
            <p className="mb-2 text-[11px] leading-snug text-fg-muted">
              Each mark is one trial, placed by how far its start was from the goal (position, rotation).
              <span className="mx-1 text-emerald-500">●</span> reached the goal,
              <span className="mx-1 font-bold text-rose-500">✕</span> failed. A good law has no ✕ marks, or
              only at the far top-right; a ragged boundary means the law is sensitive to the start. All panels
              share axes.
            </p>
            <div className="grid grid-cols-2 gap-2 xl:grid-cols-4">
              {panels.map((p, i) => (
                <BasinScatter key={p.key} panel={p} xMax={xMax} yMax={yMax} index={i} />
              ))}
            </div>
          </section>

          <section
            aria-label="What was randomised"
            className="rounded-panel border border-line bg-surface p-2.5 text-[11px] leading-relaxed text-fg-muted"
          >
            <h3 className="mb-1 text-xs font-semibold text-fg">What was randomised</h3>
            <ul className="list-disc space-y-0.5 pl-4">
              <li>
                Part pose on the table: ±{data.part_box.x_mm} mm in x, ±{data.part_box.y_mm} mm in y, ±
                {data.part_box.yaw_deg}° rotation.
              </li>
              <li>
                Start pose of the camera: ±{data.start_box.xy_mm} mm sideways, {data.start_box.z_mm[0]} to +
                {data.start_box.z_mm[1]} mm in stand-off, ±{data.start_box.yaw_deg}° about the viewing axis, up
                to {data.start_box.tilt_deg}° tilt (starts where the part is not in view are redrawn).
              </li>
              <li>Fixed in every trial: {data.perturbations}.</li>
            </ul>
          </section>
        </>
      ) : (
        <div className="grid flex-1 place-items-center text-xs text-fg-muted">
          {st.mcLoading ? "Running trials…" : "Set the options and press Run Monte Carlo."}
        </div>
      )}
    </div>
  );
}
