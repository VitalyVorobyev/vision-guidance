import { useMemo, useState } from "react";
import { LineChart, seriesColour, type Series } from "@vitavision/charts";
import { Button, Tooltip } from "@vitavision/ui";
import {
  ChevronDown,
  ChevronLeft,
  ChevronRight,
  ChevronUp,
  Info,
  Pause,
  Play,
  RotateCcw,
} from "lucide-react";
import { useGuidanceStore, type PlaybackSpeed } from "../store/useGuidanceStore";
import {
  chartOverlays,
  gatesOf,
  isLaserRun,
  stepAtTime,
  timelineEvents,
  type TimelineEvent,
} from "../lib/runModel";
import type { RunResponse, StepRecord } from "../types/api";
import { ChoiceGroup, type ChoiceOption } from "./ChoiceGroup";

/** Height of the transport row; the dock never shrinks below it so play controls stay reachable. */
export const TRANSPORT_H = 46;

const SPEED_OPTIONS: ChoiceOption<"0.25" | "0.5" | "1" | "2">[] = [
  { value: "0.25", label: "0.25×" },
  { value: "0.5", label: "0.5×" },
  { value: "1", label: "1×" },
  { value: "2", label: "2×" },
];

const EVENT_DOT: Record<TimelineEvent["tone"], string> = {
  warn: "bg-amber-400",
  normal: "bg-emerald-400",
  defect: "bg-rose-500",
  muted: "bg-sky-400",
};

function Transport({
  open,
  onToggleOpen,
}: {
  open: boolean;
  onToggleOpen: () => void;
}) {
  const runData = useGuidanceStore((s) => s.runData);
  const stepIndex = useGuidanceStore((s) => s.stepIndex);
  const setStepIndex = useGuidanceStore((s) => s.setStepIndex);
  const playing = useGuidanceStore((s) => s.playing);
  const setPlaying = useGuidanceStore((s) => s.setPlaying);
  const togglePlay = useGuidanceStore((s) => s.togglePlay);
  const playbackSpeed = useGuidanceStore((s) => s.playbackSpeed);
  const setPlaybackSpeed = useGuidanceStore((s) => s.setPlaybackSpeed);

  const steps = runData?.log.steps ?? [];
  const total = steps.length;
  const current = steps[stepIndex];
  const endT = steps[total - 1]?.sim_time_s ?? 0;

  return (
    <div
      className="flex shrink-0 items-center gap-3 border-b border-line bg-surface px-3"
      style={{ height: TRANSPORT_H }}
    >
      <div className="flex items-center gap-1">
        <Tooltip content="Back to start">
          <Button
            size="sm"
            variant="secondary"
            onClick={() => {
              setPlaying(false);
              setStepIndex(0);
            }}
            aria-label="Back to start"
          >
            <RotateCcw className="size-3.5" />
          </Button>
        </Tooltip>
        <Button
          size="sm"
          variant="secondary"
          onClick={() => setStepIndex(stepIndex - 1)}
          disabled={stepIndex <= 0}
          aria-label="Previous step"
        >
          <ChevronLeft className="size-3.5" />
        </Button>
        <Tooltip content="Replays the recorded run at the chosen speed. It does not re-run the simulation.">
          <Button size="sm" onClick={togglePlay} disabled={total === 0} className="w-34">
            {playing ? <Pause className="size-3.5" /> : <Play className="size-3.5" />}
            {playing ? "Pause" : "Play recording"}
          </Button>
        </Tooltip>
        <Button
          size="sm"
          variant="secondary"
          onClick={() => setStepIndex(stepIndex + 1)}
          disabled={stepIndex >= total - 1}
          aria-label="Next step"
        >
          <ChevronRight className="size-3.5" />
        </Button>
      </div>

      <ChoiceGroup
        ariaLabel="Playback speed (times real time)"
        value={String(playbackSpeed) as "0.25" | "0.5" | "1" | "2"}
        options={SPEED_OPTIONS}
        onValueChange={(v) => setPlaybackSpeed(Number(v) as PlaybackSpeed)}
        className="shrink-0 flex-nowrap"
      />

      <input
        type="range"
        min={0}
        max={Math.max(0, total - 1)}
        value={stepIndex}
        disabled={total === 0}
        onChange={(e) => {
          setPlaying(false);
          setStepIndex(Number(e.target.value));
        }}
        aria-label="Timeline position (simulation step)"
        className="h-1.5 min-w-20 flex-1 cursor-pointer accent-[var(--color-signal)]"
      />

      <span className="w-40 shrink-0 text-right font-mono text-[11px] whitespace-nowrap text-fg-muted">
        {current
          ? `t ${current.sim_time_s.toFixed(2)} / ${endT.toFixed(2)} s · step ${stepIndex}`
          : "no run"}
      </span>

      <Tooltip content={open ? "Hide plots" : "Show plots"}>
        <Button
          size="sm"
          variant="ghost"
          onClick={onToggleOpen}
          aria-label={open ? "Hide plots" : "Show plots"}
          aria-expanded={open}
        >
          {open ? <ChevronDown className="size-3.5" /> : <ChevronUp className="size-3.5" />}
        </Button>
      </Tooltip>
    </div>
  );
}

interface RefLine {
  value: number;
  label: string;
}

/** y range that holds the data, the reference lines and zero, with a little headroom. */
function yRange(values: number[], refs: number[], includeZero = true): [number, number] {
  const all = [...values, ...refs, ...(includeZero ? [0] : [])].filter(Number.isFinite);
  if (all.length === 0) return [-1, 1];
  let lo = Math.min(...all);
  let hi = Math.max(...all);
  if (hi - lo < 1e-9) {
    lo -= 1;
    hi += 1;
  }
  const pad = (hi - lo) * 0.08;
  return [lo - pad, hi + pad];
}

/**
 * Observation age is a sawtooth: it resets to the delay when an image arrives and grows until
 * the next one. Per image (same `seq`) we draw two lines: the age on arrival (the pipeline
 * delay) and the age just before the next image replaces it (the worst the controller acts
 * on). Lost steps lift the pen, so dropouts show as gaps.
 */
function ageEnvelope(steps: RunResponse["log"]["steps"]): Series[] {
  const fresh: { x: number; y: number }[] = [];
  const worst: { x: number; y: number }[] = [];
  let i = 0;
  while (i < steps.length) {
    const st = steps[i]!;
    if (st.observation.status === "lost") {
      fresh.push({ x: st.sim_time_s, y: NaN });
      worst.push({ x: st.sim_time_s, y: NaN });
      i++;
      continue;
    }
    const seq = st.observation.seq;
    let j = i;
    while (
      j + 1 < steps.length &&
      seq != null &&
      steps[j + 1]!.observation.seq === seq &&
      steps[j + 1]!.observation.status !== "lost"
    ) {
      j++;
    }
    let lo = Infinity;
    let hi = -Infinity;
    for (let k = i; k <= j; k++) {
      const a = steps[k]!.observation.age_ms;
      lo = Math.min(lo, a);
      hi = Math.max(hi, a);
    }
    fresh.push({ x: st.sim_time_s, y: lo });
    worst.push({ x: steps[j]!.sim_time_s, y: hi });
    i = j + 1;
  }
  return [
    { name: "Just before next image", colour: seriesColour(0), points: worst },
    { name: "On arrival", colour: seriesColour(1), points: fresh },
  ];
}

function ChartCard({
  title,
  unit,
  caption,
  series,
  refs,
  readout,
  hovering,
  xEnd,
  logY = false,
  overlays,
  cursor,
  onHover,
  onPick,
}: {
  title: string;
  unit: string;
  caption: string;
  series: Series[];
  refs: RefLine[];
  /** value text at the hovered time, or at the playhead; the swatch ties it to its line */
  readout: { label: string; text: string; colour?: string }[];
  hovering: boolean;
  xEnd: number;
  /** log10 y axis, for errors that fall over several decades */
  logY?: boolean;
  overlays: ReturnType<typeof chartOverlays>;
  cursor: number;
  onHover: (t: number | null) => void;
  onPick: (t: number) => void;
}) {
  const yDomain = useMemo(() => {
    const vals: number[] = [];
    for (const s of series) {
      s.points.forEach((p, i) => {
        vals.push(p.y);
        if (s.band) vals.push(s.band.lower[i] ?? NaN, s.band.upper[i] ?? NaN);
      });
    }
    if (logY) {
      const all = [...vals, ...refs.map((r) => r.value)].filter((v) => Number.isFinite(v) && v > 0);
      return [Math.min(...all, 1e-2) * 0.8, Math.max(...all, 1) * 1.3] as [number, number];
    }
    return yRange(vals, refs.map((r) => r.value));
  }, [series, refs, logY]);

  return (
    <figure className="m-0 flex min-w-0 flex-col rounded-panel border border-line bg-ground/40 px-2 pt-1.5 pb-1.5">
      <figcaption className="flex items-center gap-1 truncate text-xs font-semibold text-fg">
        <span className="truncate">
          {title} <span className="font-normal text-fg-muted">({unit})</span>
        </span>
        <Tooltip content={caption}>
          <button
            type="button"
            className="shrink-0 text-fg-muted hover:text-fg focus-visible:outline-2 focus-visible:outline-signal"
            aria-label={`About ${title}`}
          >
            <Info className="size-3" />
          </button>
        </Tooltip>
      </figcaption>
      {/* Fixed-height row: legend on the left, value at hover/playhead on the right. */}
      <div className="flex h-4 items-center justify-between gap-2 overflow-hidden whitespace-nowrap">
        <span
          className={`flex min-w-0 items-center gap-2 font-mono text-[11px] ${hovering ? "text-signal" : "text-fg"}`}
          aria-live="off"
        >
          {readout.map((r) => (
            <span key={r.label} className="flex items-center gap-1">
              {r.colour && (
                <span className="inline-block h-0.5 w-3 shrink-0 rounded" style={{ backgroundColor: r.colour }} />
              )}
              {r.text}
            </span>
          ))}
        </span>
      </div>
      <LineChart
        series={series}
        label={`${title} in ${unit} over simulated time`}
        xLabel="time (s)"
        variant="fluid"
        height={134}
        xDomain={[0, xEnd]}
        yDomain={yDomain}
        logY={logY}
        showLegend={false}
        bands={overlays.bands}
        markers={overlays.markers}
        cursor={cursor}
        onHover={onHover}
        onPick={onPick}
        underlay={(x, y) => (
          <g pointerEvents="none">
            {refs.map((r) => {
              const py = y.project(r.value);
              const x0 = x.project(x.domain[0]);
              const x1 = x.project(x.domain[1]);
              return (
                <g key={r.label}>
                  <line
                    x1={x0}
                    x2={x1}
                    y1={py}
                    y2={py}
                    strokeDasharray="4 3"
                    strokeWidth={1}
                    className="stroke-amber-500"
                  />
                  <text
                    x={x1 - 3}
                    y={r.value >= 0 ? py - 3 : py + 10}
                    textAnchor="end"
                    fontSize={9}
                    className="fill-amber-500"
                  >
                    {r.label}
                  </text>
                </g>
              );
            })}
          </g>
        )}
        className="mt-0.5"
      />
    </figure>
  );
}

/** Live 2D cross-section (v_mm, z_mm) of the triangulated laser stripe at the playhead. */
function LaserProfilePanel({
  step,
  mode,
  onModeChange,
}: {
  step: StepRecord | undefined;
  mode: "profile" | "age" | "manip";
  onModeChange: (m: "profile" | "age" | "manip") => void;
}) {
  const proj = useMemo(() => {
    const pts = step?.profile_3d_world_m ?? [];
    if (pts.length < 4) return null;
    const m = pts.length;
    const flankK = Math.max(2, Math.floor(m / 5));
    const avg = (slice: [number, number, number][]): [number, number, number] => {
      const s = slice.reduce<[number, number, number]>(
        (acc, p) => [acc[0] + p[0], acc[1] + p[1], acc[2] + p[2]],
        [0, 0, 0],
      );
      return [s[0] / slice.length, s[1] / slice.length, s[2] / slice.length];
    };
    const pL = avg(pts.slice(0, flankK));
    const pR = avg(pts.slice(m - flankK));
    const dx = pR[0] - pL[0];
    const dy = pR[1] - pL[1];
    const dz = pR[2] - pL[2];
    const len = Math.hypot(dx, dy, dz);
    if (len < 1e-6) return null;
    const uVec: [number, number, number] = [dx / len, dy / len, dz / len];
    const nRaw = step?.estimated_normal_world ?? [0, 0, 1];
    const nDotU = nRaw[0] * uVec[0] + nRaw[1] * uVec[1] + nRaw[2] * uVec[2];
    const nOrth: [number, number, number] = [
      nRaw[0] - nDotU * uVec[0],
      nRaw[1] - nDotU * uVec[1],
      nRaw[2] - nDotU * uVec[2],
    ];
    const nLen = Math.hypot(nOrth[0], nOrth[1], nOrth[2]);
    const nVec: [number, number, number] =
      nLen > 1e-6 ? [nOrth[0] / nLen, nOrth[1] / nLen, nOrth[2] / nLen] : [0, 0, 1];
    const mid: [number, number, number] = [
      0.5 * (pL[0] + pR[0]),
      0.5 * (pL[1] + pR[1]),
      0.5 * (pL[2] + pR[2]),
    ];

    const coords = pts.map((p) => {
      const rx = p[0] - mid[0];
      const ry = p[1] - mid[1];
      const rz = p[2] - mid[2];
      return {
        vMm: (rx * uVec[0] + ry * uVec[1] + rz * uVec[2]) * 1000,
        zMm: (rx * nVec[0] + ry * nVec[1] + rz * nVec[2]) * 1000,
      };
    });
    let minIdx = 0;
    let minZ = Infinity;
    coords.forEach((c, idx) => {
      if (c.zMm < minZ) {
        minZ = c.zMm;
        minIdx = idx;
      }
    });
    return { coords, minIdx, depthMm: -minZ };
  }, [step]);

  const W = 280;
  const H = 134;
  const padX = 24;
  const padY = 14;
  const vMax = 45;
  const zMin = -6;
  const zMax = 3;
  const toX = (v: number) => padX + ((v + vMax) / (2 * vMax)) * (W - 2 * padX);
  const toY = (z: number) => H - padY - ((z - zMin) / (zMax - zMin)) * (H - 2 * padY);

  return (
    <figure className="m-0 flex min-w-0 flex-col rounded-panel border border-line bg-ground/40 px-2 pt-1.5 pb-1.5">
      <figcaption className="flex items-center justify-between gap-1 text-xs font-semibold text-fg">
        <span className="flex items-center gap-1 truncate">
          <span>Laser profile</span>
          <Tooltip content="Live 2D cross-section of the triangulated laser stripe (v across seam, z relative to surface flanks).">
            <button type="button" className="shrink-0 text-fg-muted hover:text-fg" aria-label="About laser profile">
              <Info className="size-3" />
            </button>
          </Tooltip>
        </span>
        <span className="flex shrink-0 rounded border border-line bg-surface p-px text-[10px] font-normal">
          {(["profile", "age", "manip"] as const).map((k) => (
            <button
              key={k}
              type="button"
              onClick={() => onModeChange(k)}
              className={`rounded px-1.5 py-px capitalize ${
                mode === k ? "bg-signal text-white" : "text-fg-muted hover:text-fg"
              }`}
            >
              {k}
            </button>
          ))}
        </span>
      </figcaption>
      <div className="flex h-4 items-center justify-between gap-2 font-mono text-[11px] text-fg">
        {proj ? (
          <span>
            {proj.coords.length} pts · depth {proj.depthMm.toFixed(2)} mm
          </span>
        ) : (
          <span className="text-fg-muted">no stripe</span>
        )}
      </div>
      {proj ? (
        <svg viewBox={`0 0 ${W} ${H}`} className="mt-0.5 h-[134px] w-full">
          {/* Flank baseline z = 0 */}
          <line
            x1={padX}
            x2={W - padX}
            y1={toY(0)}
            y2={toY(0)}
            strokeDasharray="4 3"
            strokeWidth={1}
            className="stroke-amber-500/70"
          />
          <text x={W - padX} y={toY(0) - 3} textAnchor="end" fontSize={9} className="fill-amber-500">
            flank 0 mm
          </text>
          <polyline
            fill="none"
            stroke="#22d3ee"
            strokeWidth={1.8}
            points={proj.coords.map((c) => `${toX(c.vMm).toFixed(1)},${toY(c.zMm).toFixed(1)}`).join(" ")}
          />
          <circle
            cx={toX(proj.coords[proj.minIdx]!.vMm)}
            cy={toY(proj.coords[proj.minIdx]!.zMm)}
            r={3.5}
            fill="#84cc16"
          />
        </svg>
      ) : (
        <div className="mt-0.5 grid h-[134px] place-items-center text-[11px] text-fg-muted">
          No laser profile (stripe lost)
        </div>
      )}
    </figure>
  );
}

function EventChips({ events, run }: { events: TimelineEvent[]; run: RunResponse }) {
  const setStepIndex = useGuidanceStore((s) => s.setStepIndex);
  const setPlaying = useGuidanceStore((s) => s.setPlaying);
  if (events.length === 0) return null;
  return (
    <div className="flex h-6 shrink-0 items-center gap-1.5 overflow-hidden border-b border-line/60 px-3 text-[11px] text-fg-muted">
      <span className="shrink-0">Events (click to jump):</span>
      {events.slice(0, 12).map((e) => (
        <button
          key={e.id}
          type="button"
          onClick={() => {
            setPlaying(false);
            setStepIndex(stepAtTime(run, e.t0));
          }}
          className="flex shrink-0 items-center gap-1 rounded-control border border-line px-1.5 leading-4 hover:border-fg-muted/60 hover:text-fg focus-visible:outline-2 focus-visible:outline-signal"
        >
          <span className={`inline-block size-1.5 rounded-full ${EVENT_DOT[e.tone]}`} />
          <span className="max-w-48 truncate">{e.label}</span>
          <span className="font-mono">
            {e.t0.toFixed(2)}
            {e.t1 != null ? `–${e.t1.toFixed(2)}` : ""} s
          </span>
        </button>
      ))}
    </div>
  );
}

function Plots({ run }: { run: RunResponse }) {
  const stepIndex = useGuidanceStore((s) => s.stepIndex);
  const setStepIndex = useGuidanceStore((s) => s.setStepIndex);
  const setPlaying = useGuidanceStore((s) => s.setPlaying);
  const [hoverT, setHoverT] = useState<number | null>(null);
  const [laserSlotMode, setLaserSlotMode] = useState<"profile" | "age" | "manip">("profile");

  const steps = run.log.steps;
  const endT = steps[steps.length - 1]?.sim_time_s ?? 1;
  const gates = useMemo(() => gatesOf(run), [run]);
  const events = useMemo(() => timelineEvents(run), [run]);
  const overlays = useMemo(() => chartOverlays(events), [events]);
  const laser = isLaserRun(run);

  const model = useMemo(() => {
    const t = steps.map((s) => s.sim_time_s);
    const hasSigma = steps.some((s) => s.observation.sigma_lat_mm != null);
    const crossTrue = steps.map((s) => s.error.cross_track_mm);
    const standoff = steps.map((s) => s.error.standoff_mm);
    const est = steps.map((s) => s.observation.observed_lateral_mm ?? NaN);
    const two = steps.map((s) =>
      s.observation.observed_lateral_mm != null && s.observation.sigma_lat_mm != null
        ? 2 * s.observation.sigma_lat_mm
        : NaN,
    );
    const crossSeries: Series[] = [
      { name: "True error", colour: seriesColour(0), points: t.map((x, i) => ({ x, y: crossTrue[i]! })) },
    ];
    if (hasSigma && !laser) {
      crossSeries.push({
        name: "Camera estimate",
        colour: seriesColour(1),
        points: t.map((x, i) => ({ x, y: est[i]! })),
        band: {
          lower: est.map((e, i) => e - two[i]!),
          upper: est.map((e, i) => e + two[i]!),
          label: "± 2σ",
        },
      });
    }
    const yaw = steps.map((s) => s.error.yaw_deg);
    const age = steps.map((s) => (s.observation.status === "lost" ? NaN : s.observation.age_ms));
    const manip = steps.map((s) => s.manipulability);
    return {
      hasSigma,
      crossTrue,
      standoff,
      est,
      two,
      yaw,
      age,
      manip,
      crossSeries,
      standoffSeries: [{ name: "Standoff error", colour: seriesColour(0), points: t.map((x, i) => ({ x, y: standoff[i]! })) }] as Series[],
      yawSeries: [{ name: "Yaw error", colour: seriesColour(0), points: t.map((x, i) => ({ x, y: yaw[i]! })) }] as Series[],
      ageSeries: ageEnvelope(steps),
      manipSeries: [{ name: "Manipulability", colour: seriesColour(0), points: t.map((x, i) => ({ x, y: manip[i]! })) }] as Series[],
    };
  }, [steps, laser]);

  const idx = hoverT != null ? stepAtTime(run, hoverT) : stepIndex;
  const hovering = hoverT != null;
  const fmt = (v: number | undefined, d: number) => (v != null && Number.isFinite(v) ? v.toFixed(d) : "—");
  const playT = steps[stepIndex]?.sim_time_s ?? 0;

  const pick = (t: number) => {
    setPlaying(false);
    setStepIndex(stepAtTime(run, t));
  };
  const pose = run.pose_reach;
  const FLOOR = 1e-2;
  const poseSeries = (name: string, v: number[]): Series[] => [
    {
      name,
      colour: seriesColour(0),
      points: steps.map((s, i) => ({ x: s.sim_time_s, y: Math.max(FLOOR, v[i] ?? NaN) })),
    },
  ];
  const common = { xEnd: endT, overlays, cursor: playT, onHover: setHoverT, onPick: pick, hovering };

  const crossRefs: RefLine[] =
    gates.crossTrackRmsMm != null
      ? [
          { value: gates.crossTrackRmsMm, label: `RMS limit ${gates.crossTrackRmsMm} mm` },
          { value: -gates.crossTrackRmsMm, label: `−${gates.crossTrackRmsMm} mm` },
        ]
      : [];
  const standoffRefs: RefLine[] =
    gates.standoffRmsMm != null
      ? [
          { value: gates.standoffRmsMm, label: `RMS limit ${gates.standoffRmsMm} mm` },
          { value: -gates.standoffRmsMm, label: `−${gates.standoffRmsMm} mm` },
        ]
      : [];
  const yawRefs: RefLine[] =
    gates.yawRmsDeg != null
      ? laser
        ? [{ value: gates.yawRmsDeg, label: `RMS limit ${gates.yawRmsDeg}°` }]
        : [
            { value: gates.yawRmsDeg, label: `RMS limit ${gates.yawRmsDeg}°` },
            { value: -gates.yawRmsDeg, label: `−${gates.yawRmsDeg}°` },
          ]
      : [];
  const manipRefs: RefLine[] =
    gates.manipulabilityGuard != null
      ? [{ value: gates.manipulabilityGuard, label: `guard ${gates.manipulabilityGuard}` }]
      : [];

  const estText =
    model.hasSigma && !laser && Number.isFinite(model.est[idx] ?? NaN)
      ? `${fmt(model.est[idx], 2)}±${fmt(model.two[idx], 2)}`
      : "";

  return (
    <div className="@container flex min-h-0 flex-1 flex-col overflow-y-auto">
      <EventChips events={events} run={run} />
      <div className="grid grid-cols-2 gap-2 p-2 @3xl:grid-cols-4">
        {pose ? (
          <>
            <ChartCard
              title="Position error to goal"
              unit="mm, log scale"
              caption="Distance of the camera from the goal pose. Good: falls steadily and stays under the dashed tolerance line."
              series={poseSeries("Position error", steps.map((s) => s.error.pose_pos_mm))}
              refs={[{ value: pose.tolerance.pos_mm, label: `tolerance ${pose.tolerance.pos_mm} mm` }]}
              readout={[{ label: "v", text: fmt(steps[idx]?.error.pose_pos_mm, 2) }]}
              logY
              {...common}
            />
            <ChartCard
              title="Orientation error to goal"
              unit="°, log scale"
              caption="Angle between the camera and the goal orientation. Good: falls and stays under the dashed tolerance line."
              series={poseSeries("Orientation error", steps.map((s) => s.error.pose_rot_deg))}
              refs={[{ value: pose.tolerance.rot_deg, label: `tolerance ${pose.tolerance.rot_deg}°` }]}
              readout={[{ label: "v", text: fmt(steps[idx]?.error.pose_rot_deg, 2) }]}
              logY
              {...common}
            />
            <ChartCard
              title="Observation age"
              unit="ms"
              caption="Age of the camera data per image: low line on arrival, high line just before the next image. Good: low and steady; gaps are lost observations."
              series={model.ageSeries}
              refs={[]}
              readout={[{ label: "now", text: fmt(model.age[idx], 0) }]}
              {...common}
            />
            <ChartCard
              title="Manipulability"
              unit="unitless"
              caption="How far the arm is from a singular pose. Good: well above the guard; near 0 the arm cannot move in some direction."
              series={model.manipSeries}
              refs={manipRefs}
              readout={[{ label: "v", text: fmt(model.manip[idx], 3) }]}
              {...common}
            />
          </>
        ) : laser ? (
          <>
            <ChartCard
              title="Cross-track error"
              unit="mm"
              caption="Lateral distance from the 3D seam centerline. Good: near 0, inside the dashed limit."
              series={model.crossSeries}
              refs={crossRefs}
              readout={[{ label: "true", text: fmt(model.crossTrue[idx], 2), colour: seriesColour(0) }]}
              {...common}
            />
            <ChartCard
              title="Standoff error"
              unit="mm"
              caption="Normal height error relative to the desired 350 mm stand-off along the surface normal."
              series={model.standoffSeries}
              refs={standoffRefs}
              readout={[{ label: "v", text: fmt(model.standoff[idx], 2) }]}
              {...common}
            />
            <ChartCard
              title="Normal error"
              unit="°"
              caption="Angle between camera optical axis and inward surface normal. Good: near 0°, inside the dashed limit."
              series={model.yawSeries}
              refs={yawRefs}
              readout={[{ label: "v", text: fmt(model.yaw[idx], 2) }]}
              {...common}
            />
            {laserSlotMode === "profile" ? (
              <LaserProfilePanel
                step={steps[idx]}
                mode={laserSlotMode}
                onModeChange={setLaserSlotMode}
              />
            ) : laserSlotMode === "age" ? (
              <div className="flex flex-col">
                <div className="mb-1 flex justify-end gap-1 text-[10px]">
                  {(["profile", "age", "manip"] as const).map((k) => (
                    <button
                      key={k}
                      type="button"
                      onClick={() => setLaserSlotMode(k)}
                      className={`rounded px-1.5 py-px capitalize ${
                        laserSlotMode === k ? "bg-signal text-white" : "border border-line text-fg-muted hover:text-fg"
                      }`}
                    >
                      {k}
                    </button>
                  ))}
                </div>
                <ChartCard
                  title="Observation age"
                  unit="ms"
                  caption="Age of the laser stripe observation per frame."
                  series={model.ageSeries}
                  refs={[]}
                  readout={[{ label: "now", text: fmt(model.age[idx], 0) }]}
                  {...common}
                />
              </div>
            ) : (
              <div className="flex flex-col">
                <div className="mb-1 flex justify-end gap-1 text-[10px]">
                  {(["profile", "age", "manip"] as const).map((k) => (
                    <button
                      key={k}
                      type="button"
                      onClick={() => setLaserSlotMode(k)}
                      className={`rounded px-1.5 py-px capitalize ${
                        laserSlotMode === k ? "bg-signal text-white" : "border border-line text-fg-muted hover:text-fg"
                      }`}
                    >
                      {k}
                    </button>
                  ))}
                </div>
                <ChartCard
                  title="Manipulability"
                  unit="unitless"
                  caption="How far the arm is from a singular pose. Good: well above the guard; near 0 the arm cannot move in some direction."
                  series={model.manipSeries}
                  refs={manipRefs}
                  readout={[{ label: "v", text: fmt(model.manip[idx], 3) }]}
                  {...common}
                />
              </div>
            )}
          </>
        ) : (
          <>
            <ChartCard
              title="Cross-track error"
              unit="mm"
              caption={`Sideways distance from the target path. Good: near 0, inside the dashed limit.${model.hasSigma ? " Two lines: true error, and the camera's estimate with its ±2σ band." : ""}`}
              series={model.crossSeries}
              refs={crossRefs}
              readout={[
                { label: "true", text: fmt(model.crossTrue[idx], 2), colour: seriesColour(0) },
                ...(estText
                  ? [{ label: "est", text: estText, colour: seriesColour(1) }]
                  : []),
              ]}
              {...common}
            />
            <ChartCard
              title="Yaw error"
              unit="°"
              caption="How far the tool is rotated from the contour direction. Good: near 0, inside the dashed limit."
              series={model.yawSeries}
              refs={yawRefs}
              readout={[{ label: "v", text: fmt(model.yaw[idx], 2) }]}
              {...common}
            />
            <ChartCard
              title="Observation age"
              unit="ms"
              caption="Age of the camera data per image: low line on arrival, high line just before the next image. Good: low and steady; gaps are lost observations."
              series={model.ageSeries}
              refs={[]}
              readout={[{ label: "now", text: fmt(model.age[idx], 0) }]}
              {...common}
            />
            <ChartCard
              title="Manipulability"
              unit="unitless"
              caption="How far the arm is from a singular pose. Good: well above the guard; near 0 the arm cannot move in some direction."
              series={model.manipSeries}
              refs={manipRefs}
              readout={[{ label: "v", text: fmt(model.manip[idx], 3) }]}
              {...common}
            />
          </>
        )}
      </div>
    </div>
  );
}

export function TimelineDock({ open, onToggleOpen }: { open: boolean; onToggleOpen: () => void }) {
  const runData = useGuidanceStore((s) => s.runData);
  return (
    <div className="flex h-full min-h-0 flex-col overflow-hidden bg-surface">
      <Transport open={open} onToggleOpen={onToggleOpen} />
      {open && runData && <Plots run={runData} />}
    </div>
  );
}
