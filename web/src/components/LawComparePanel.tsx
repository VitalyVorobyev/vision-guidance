import { useEffect, useMemo, useRef, useState } from "react";
import { Line } from "@react-three/drei";
import { LineChart, type Series } from "@vitavision/charts";
import { Badge, Button, NumberInput, Switch } from "@vitavision/ui";
import { CameraFrustum, FrameAxes, SceneColorsProvider } from "@vitavision/three-react";
import { Check, Pause, Play, RefreshCw, X } from "lucide-react";
import { notesOfRuns } from "../lib/cells";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { CELL_CANVAS_PROPS, CellEnvironment, Workpiece } from "./cell/CellScene";
import { usePoseReachStore } from "../store/usePoseReachStore";
import { METRIC_ROWS, bestIndices, lawColour } from "../lib/poseReach";
import type { PoseCompareResponse } from "../types/api";
import { ChoiceGroup } from "./ChoiceGroup";
import { CellNotesCallout } from "./CellMenu";
import { ErrorCallout } from "./ErrorCallout";
import { LawToggles, ScenarioSelect, usePoseScenarios } from "./PoseReachControls";
import { Scene3D } from "./Scene3D";

const FLOOR = 1e-2;

/** Name shown for a column/curve: the law, marking when the pose filter was really applied. */
const rowName = (r: PoseCompareResponse["rows"][number]) =>
  r.law_label + (r.estimator_applied ? " + filter" : "");

function CurveChart({
  title,
  unit,
  caption,
  series,
  tol,
  tolLabel,
  xEnd,
  cursor,
  onPick,
}: {
  title: string;
  unit: string;
  caption: string;
  series: Series[];
  tol: number;
  tolLabel: string;
  xEnd: number;
  cursor: number;
  onPick: (t: number) => void;
}) {
  const [hover, setHover] = useState<number | null>(null);
  const yDomain = useMemo<[number, number]>(() => {
    const all = series.flatMap((s) => s.points.map((p) => p.y)).filter((v) => Number.isFinite(v) && v > 0);
    return [Math.min(...all, tol, 1) * 0.5, Math.max(...all, tol) * 1.4];
  }, [series, tol]);
  // Values of every law at the hovered time, in the header.
  const readout = useMemo(() => {
    if (hover == null) return null;
    return series.map((s) => {
      let best = s.points[0];
      for (const p of s.points) if (Math.abs(p.x - hover) < Math.abs((best?.x ?? 0) - hover)) best = p;
      return { name: s.name, colour: s.colour ?? "", y: best?.y ?? NaN };
    });
  }, [hover, series]);

  return (
    <figure className="m-0 min-w-0 rounded-panel border border-line bg-surface px-2 pt-1.5 pb-1">
      <figcaption className="text-xs font-semibold text-fg">
        {title} <span className="font-normal text-fg-muted">({unit})</span>
      </figcaption>
      <div className="flex h-4 items-center gap-2 overflow-hidden font-mono text-[11px] whitespace-nowrap text-signal">
        {readout?.map((r) => (
          <span key={r.name} className="flex items-center gap-1">
            <span className="inline-block h-0.5 w-3 rounded" style={{ backgroundColor: r.colour }} />
            {r.y.toFixed(2)}
          </span>
        ))}
      </div>
      <LineChart
        series={series}
        label={`${title} per guidance law over simulated time`}
        xLabel="time (s)"
        variant="fluid"
        height={140}
        logY
        xDomain={[0, xEnd]}
        yDomain={yDomain}
        showLegend={false}
        cursor={cursor}
        onHover={setHover}
        onPick={onPick}
        underlay={(x, y) => {
          const py = y.project(tol);
          return (
            <g pointerEvents="none">
              <line x1={x.project(x.domain[0])} x2={x.project(x.domain[1])} y1={py} y2={py} strokeDasharray="4 3" className="stroke-amber-500" />
              <text x={x.project(x.domain[1]) - 3} y={py - 3} textAnchor="end" fontSize={9} className="fill-amber-500">
                {tolLabel}
              </text>
            </g>
          );
        }}
      />
      <p className="mt-0.5 text-[11px] leading-snug text-fg-muted">{caption}</p>
    </figure>
  );
}

function LawScene({ data, idx }: { data: PoseCompareResponse; idx: number }) {
  const run0 = data.runs[0]!;
  const pose = run0.pose_reach!;
  const tc = run0.table_centre_world_m;
  const obj = run0.log.steps[0]!.true_world_se3_object;
  const start = run0.log.steps[0]!.true_world_se3_cam;

  const outline = useMemo<[number, number, number][]>(() => {
    const pts = run0.true_contour_obj_mm.map((p) => [p[0] / 1000, p[1] / 1000, 0.002] as [number, number, number]);
    if (pts.length) pts.push(pts[0]!);
    return pts;
  }, [run0]);
  const paths = useMemo(
    () => data.runs.map((r) => r.log.steps.map((s) => s.true_world_se3_cam.translation as [number, number, number])),
    [data],
  );

  return (
    <SceneColorsProvider colors={{}}>
      <div className="relative h-full w-full bg-ground">
        <Scene3D
          className="h-full w-full"
          up={[0, 0, 1]}
          eye={[tc[0] + 0.2, tc[1] - 0.26, tc[2] + 0.5]}
          target={[tc[0], tc[1], tc[2] + 0.2]}
          label="Camera trajectories of each guidance law"
          {...(run0.cell ? CELL_CANVAS_PROPS : { grid: 1.0 })}
        >
          {run0.cell ? (
            <CellEnvironment cell={run0.cell} externalCamera={run0.external_camera_pose} />
          ) : (
            <mesh position={[tc[0], tc[1], tc[2] - 0.012]}>
              <boxGeometry args={[0.42, 0.34, 0.024]} />
              <meshStandardMaterial color="#1e293b" metalness={0.15} roughness={0.8} />
            </mesh>
          )}
          <group position={obj.translation} quaternion={obj.rotation}>
            {run0.workpiece && run0.cell ? (
              <Workpiece workpiece={run0.workpiece} cell={run0.cell} />
            ) : (
              <Line points={outline} color="#22d3ee" lineWidth={2.8} />
            )}
          </group>
          <group position={pose.true_world_se3_cam_goal.translation} quaternion={pose.true_world_se3_cam_goal.rotation}>
            <FrameAxes size={0.05} />
            {run0.eih_border_rays_z1.length >= 12 && (
              <CameraFrustum borderRays={run0.eih_border_rays_z1} depth={0.3} active={false} onSelect={() => undefined} />
            )}
          </group>
          <group position={start.translation} quaternion={start.rotation}>
            <FrameAxes size={0.035} />
            <mesh>
              <sphereGeometry args={[0.008, 12, 12]} />
              <meshBasicMaterial color="#f43f5e" />
            </mesh>
          </group>
          {data.runs.map((r, i) => {
            const row = data.rows[i]!;
            const c = lawColour(row.law, i);
            const here = r.log.steps[Math.min(idx, r.log.steps.length - 1)]!.true_world_se3_cam.translation;
            return (
              <group key={row.run_id}>
                <Line points={paths[i]!} color={c} lineWidth={2.4} />
                <mesh position={here}>
                  <sphereGeometry args={[0.007, 14, 14]} />
                  <meshBasicMaterial color={c} />
                </mesh>
              </group>
            );
          })}
        </Scene3D>
        <div className="pointer-events-none absolute bottom-2 left-2 flex flex-col gap-1 rounded-control border border-line bg-surface/85 px-2 py-1.5 text-[11px] text-fg backdrop-blur-xs">
          {data.rows.map((r, i) => (
            <span key={r.run_id} className="flex items-center gap-1.5">
              <span className="inline-block h-0.5 w-3 rounded" style={{ backgroundColor: lawColour(r.law, i) }} />
              {rowName(r)}
            </span>
          ))}
          <span className="flex items-center gap-1.5 border-t border-line/60 pt-1">
            <span className="inline-block size-2 rounded-full bg-rose-500" />
            Start pose
            {!run0.workpiece && (
              <>
                <span className="ml-1 inline-block h-0.5 w-3 rounded bg-cyan-400" />
                Part
              </>
            )}
            <span className="ml-1 inline-block h-0.5 w-3 rounded bg-lime-400" />
            Goal pose
          </span>
        </div>
      </div>
    </SceneColorsProvider>
  );
}

function MetricsTable({ data }: { data: PoseCompareResponse }) {
  const { rows, tolerance } = data;
  const success = rows.map((r) => r.metrics.success);
  const cell = "px-2 py-1 text-right font-mono text-xs";
  const body = METRIC_ROWS.map((spec) => {
    const values = rows.map((r) => spec.value(r.metrics));
    const best = spec.better ? bestIndices(values, success, spec.better, spec.successOnly) : [];
    return { spec, values, best };
  });
  const fmt = (v: number | null, d = 2) => (v == null || !Number.isFinite(v) ? "—" : v.toFixed(d));
  const limit = (key: string, v: number | null) =>
    (key === "pos" && v != null && v > tolerance.pos_mm) || (key === "rot" && v != null && v > tolerance.rot_deg);

  return (
    <div className="overflow-x-auto rounded-panel border border-line bg-surface">
      <table className="w-full min-w-[640px] border-collapse text-xs">
        <caption className="sr-only">Guidance laws compared on the same start</caption>
        <thead>
          <tr className="border-b border-line">
            <th className="px-2 py-1.5 text-left font-medium text-fg-muted">Metric</th>
            {rows.map((r, i) => (
              <th key={r.run_id} scope="col" className="px-2 py-1.5 text-right font-semibold text-fg" style={{ boxShadow: `inset 0 3px 0 ${lawColour(r.law, i)}` }}>
                {rowName(r)}
              </th>
            ))}
          </tr>
        </thead>
        <tbody>
          <tr className="border-b border-line/60">
            <th scope="row" className="px-2 py-1 text-left font-normal text-fg-muted">Result</th>
            {rows.map((r) => (
              <td key={r.run_id} className="px-2 py-1 text-right">
                {r.metrics.success ? (
                  <Badge tone="normal"><Check className="mr-0.5 inline size-3" />reached goal</Badge>
                ) : (
                  <Badge tone="defect"><X className="mr-0.5 inline size-3" />FAILED</Badge>
                )}
              </td>
            ))}
          </tr>
          {body.map(({ spec, values, best }) => (
            <tr key={spec.key} className="border-b border-line/60">
              <th scope="row" className="px-2 py-1 text-left font-normal text-fg-muted">
                {spec.label} <span className="text-[10px]">({spec.unit})</span>
                {spec.key === "pos" && <span className="text-[10px]"> tol ≤ {tolerance.pos_mm}</span>}
                {spec.key === "rot" && <span className="text-[10px]"> tol ≤ {tolerance.rot_deg}</span>}
                {spec.key === "ttc" && <span className="text-[10px]"> — = never settled</span>}
              </th>
              {values.map((v, i) => (
                <td
                  key={rows[i]!.run_id}
                  className={`${cell} ${best.includes(i) ? "bg-emerald-500/15 font-bold text-fg" : "text-fg"} ${limit(spec.key, v) ? "!text-rose-500 font-bold" : ""}`}
                >
                  {best.includes(i) && <span className="mr-1 text-[10px] text-emerald-500" aria-label="best">★</span>}
                  {fmt(v, spec.key === "sat" || spec.key === "speed" || spec.key === "path" ? 1 : 2)}
                </td>
              ))}
            </tr>
          ))}
          <tr className="border-b border-line/60">
            <th scope="row" className="px-2 py-1 text-left font-normal text-fg-muted">Part left the image</th>
            {rows.map((r) => (
              <td key={r.run_id} className={`${cell} ${r.metrics.fov_exit ? "font-bold text-rose-500" : "text-fg"}`}>
                {r.metrics.fov_exit ? `yes (${r.metrics.fov_exit_steps} steps)` : "no"}
              </td>
            ))}
          </tr>
          <tr className="border-b border-line/60">
            <th scope="row" className="px-2 py-1 text-left font-normal text-fg-muted">Frames without a measurement</th>
            {rows.map((r) => (
              <td key={r.run_id} className={`${cell} text-fg`}>
                {r.metrics.lost_frames} / {r.metrics.total_frames}
              </td>
            ))}
          </tr>
          <tr>
            <th scope="row" className="px-2 py-1 text-left align-top font-normal text-fg-muted">Why it failed</th>
            {rows.map((r) => (
              <td key={r.run_id} className="px-2 py-1 text-right align-top text-[11px] leading-snug text-rose-500">
                {r.metrics.failure_reasons.length ? r.metrics.failure_reasons.map((f) => <div key={f}>{f}</div>) : <span className="text-fg-muted">—</span>}
              </td>
            ))}
          </tr>
        </tbody>
      </table>
      <p className="border-t border-line px-2 py-1 text-[11px] text-fg-muted">
        ★ best value in the row (lowest). Path length only compares laws that reached the goal.
        Peak speed is shown but not ranked: neither high nor low is better in itself.
      </p>
    </div>
  );
}

export function LawComparePanel() {
  const st = usePoseReachStore();
  const scenarios = usePoseScenarios();
  const fetched = useGuidanceStore((s) => s.scenarios.length > 0);
  const meta = scenarios.find((s) => s.slug === st.cmpScenario) ?? scenarios[0];
  const own = meta?.settings;
  const laws = meta?.guidance_laws ?? [];
  const canFilter = laws.some((l) => st.cmpLaws.includes(l.id) && l.supports_estimator);
  const [seedOn, setSeedOn] = useState(false);
  const data = st.cmpData;

  // First visit: run the default comparison once.
  const ranOnce = useRef(false);
  useEffect(() => {
    if (fetched && !ranOnce.current && !st.cmpData && !st.cmpLoading) {
      ranOnce.current = true;
      void st.runCmp();
    }
  }, [fetched, st]);

  // Shared playhead for every law.
  const nSteps = data?.runs[0]?.log.steps.length ?? 0;
  const dt = data?.runs[0]?.pose_reach?.time_s?.[1] ?? 0.01;
  const [idx, setIdx] = useState(0);
  const [playing, setPlaying] = useState(false);
  const [speed, setSpeed] = useState<"0.5" | "1" | "2">("1");
  useEffect(() => setIdx(0), [data]);
  useEffect(() => {
    if (!playing || nSteps === 0) return;
    let raf = 0;
    let last = performance.now();
    let carry = 0;
    const tick = (now: number) => {
      carry += (Math.min(0.1, (now - last) / 1000) * Number(speed)) / dt;
      last = now;
      const whole = Math.floor(carry);
      if (whole > 0) {
        carry -= whole;
        setIdx((i) => {
          const n = i + whole;
          if (n >= nSteps - 1) {
            setPlaying(false);
            return nSteps - 1;
          }
          return n;
        });
      }
      raf = requestAnimationFrame(tick);
    };
    raf = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(raf);
  }, [playing, nSteps, dt, speed]);

  const endT = data?.runs[0]?.pose_reach?.time_s?.[nSteps - 1] ?? 1;
  const posSeries = useMemo<Series[]>(
    () =>
      data?.runs.map((r, i) => ({
        name: rowName(data.rows[i]!),
        colour: lawColour(data.rows[i]!.law, i),
        points: r.pose_reach!.time_s.map((t, k) => ({ x: t, y: Math.max(FLOOR, r.pose_reach!.pos_err_mm[k]!) })),
      })) ?? [],
    [data],
  );
  const rotSeries = useMemo<Series[]>(
    () =>
      data?.runs.map((r, i) => ({
        name: rowName(data.rows[i]!),
        colour: lawColour(data.rows[i]!.law, i),
        points: r.pose_reach!.time_s.map((t, k) => ({ x: t, y: Math.max(FLOOR, r.pose_reach!.rot_err_deg[k]!) })),
      })) ?? [],
    [data],
  );
  const seekT = (t: number) => {
    setPlaying(false);
    setIdx(Math.max(0, Math.min(nSteps - 1, Math.round(t / dt))));
  };

  return (
    <div className="flex h-full flex-col gap-3 overflow-y-auto bg-ground p-3 [&>*]:shrink-0">
      <div className="flex flex-col gap-2 rounded-panel border border-line bg-surface p-2.5">
        <div className="flex flex-wrap items-center gap-x-4 gap-y-2">
          <ScenarioSelect value={st.cmpScenario} scenarios={scenarios} onChange={(v) => st.setCmp({ cmpScenario: v, cmpEstimator: null })} />
          <LawToggles laws={laws} selected={st.cmpLaws} min={2} onChange={(v) => st.setCmp({ cmpLaws: v })} />
          <Switch
            checked={(st.cmpEstimator ?? own?.use_estimator ?? false) && canFilter}
            disabled={!canFilter}
            onCheckedChange={(v) => st.setCmp({ cmpEstimator: v === own?.use_estimator ? null : v })}
            label="Target pose filter"
          />
          <div className="flex items-center gap-2">
            <Switch checked={seedOn} onCheckedChange={(v) => { setSeedOn(v); st.setCmp({ cmpSeedOverride: v ? (data?.seed ?? 1) : null }); }} label="Own seed" />
            {seedOn && (
              <NumberInput
                value={st.cmpSeedOverride ?? 1}
                step={1}
                min={0}
                max={999999}
                onValueChange={(v) => st.setCmp({ cmpSeedOverride: Math.max(0, Math.round(v)) })}
                className="w-24"
              />
            )}
          </div>
          <Button size="sm" onClick={() => void st.runCmp()} disabled={st.cmpLoading || st.cmpLaws.length < 2} className="ml-auto">
            <RefreshCw className={`size-3.5 ${st.cmpLoading ? "animate-spin" : ""}`} />
            {st.cmpLoading ? "Running…" : "Compare laws"}
          </Button>
        </div>
        <p className="text-[11px] leading-snug text-fg-muted">
          Every law starts from the identical imperfect pose and sees the identical part
          {meta?.pose_tolerance ? `; the goal is reached within ${meta.pose_tolerance.pos_mm} mm and ${meta.pose_tolerance.rot_deg}°` : ""}.
          Pick 2 to 4 laws.{" "}
          {!canFilter && "The selected laws cannot use the target pose filter."}
        </p>
        {st.cmpError && <ErrorCallout title="The comparison failed" messages={st.cmpError} />}
      </div>

      {data ? (
        <>
          <CellNotesCallout
            name={data.runs[0]?.log.cell?.name}
            notes={notesOfRuns(data.runs.map((r, i) => ({ name: rowName(data.rows[i]!), notes: r.cell_notes })))}
            runs="one or more of these runs"
          />
          <div className="grid min-h-0 grid-cols-1 gap-3 lg:grid-cols-2">
            <div className="h-[430px] overflow-hidden rounded-panel border border-line">
              <LawScene data={data} idx={idx} />
            </div>
            <div className="grid grid-cols-1 gap-3 sm:grid-cols-2 lg:grid-cols-1">
              <CurveChart
                title="Position error to goal"
                unit="mm, log scale"
                caption="Distance of each law's camera from the goal pose. Good: falls fast and ends under the dashed tolerance."
                series={posSeries}
                tol={data.tolerance.pos_mm}
                tolLabel={`tolerance ${data.tolerance.pos_mm} mm`}
                xEnd={endT}
                cursor={(idx * dt)}
                onPick={seekT}
              />
              <CurveChart
                title="Orientation error to goal"
                unit="°, log scale"
                caption="Rotation still missing at each moment. Good: falls and ends under the dashed tolerance."
                series={rotSeries}
                tol={data.tolerance.rot_deg}
                tolLabel={`tolerance ${data.tolerance.rot_deg}°`}
                xEnd={endT}
                cursor={(idx * dt)}
                onPick={seekT}
              />
            </div>
          </div>

          <div className="flex items-center gap-3 rounded-panel border border-line bg-surface px-3 py-2">
            <Button
              size="sm"
              onClick={() => {
                if (!playing && idx >= nSteps - 1) setIdx(0);
                setPlaying(!playing);
              }}
              className="w-28"
            >
              {playing ? <Pause className="size-3.5" /> : <Play className="size-3.5" />}
              {playing ? "Pause" : "Play all"}
            </Button>
            <ChoiceGroup
              ariaLabel="Playback speed"
              value={speed}
              options={[{ value: "0.5", label: "0.5×" }, { value: "1", label: "1×" }, { value: "2", label: "2×" }]}
              onValueChange={setSpeed}
              className="flex-nowrap"
            />
            <input
              type="range"
              min={0}
              max={Math.max(0, nSteps - 1)}
              value={idx}
              onChange={(e) => { setPlaying(false); setIdx(Number(e.target.value)); }}
              aria-label="Shared timeline position"
              className="h-1.5 flex-1 cursor-pointer accent-[var(--color-signal)]"
            />
            <span className="w-36 shrink-0 text-right font-mono text-[11px] text-fg-muted">
              t {(idx * dt).toFixed(2)} / {endT.toFixed(2)} s
            </span>
          </div>

          <MetricsTable data={data} />
          <p className="text-[11px] text-fg-muted">
            Seed {data.seed} · computed in {data.wall_time_ms.toFixed(0)} ms
          </p>
        </>
      ) : (
        <div className="grid flex-1 place-items-center text-xs text-fg-muted">
          {st.cmpLoading ? "Running every law on the same start…" : "Choose laws and press Compare laws."}
        </div>
      )}
    </div>
  );
}
