import { useMemo, type ReactNode } from "react";
import { LineChart, type Band, type Marker, type Series } from "@vitavision/charts";
import { Tooltip } from "@vitavision/ui";
import { Info } from "lucide-react";

/** One timeline chart of the Studio dock: title, a readout at the hover or playhead, the plot. */

export interface RefLine {
  value: number;
  label: string;
}

/** A vertical rule at an x position (e.g. the start of a scoring window). */
export interface VRule {
  x: number;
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

export function ChartCard({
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
  vRules = [],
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
  overlays: { bands: Band[]; markers: Marker[] };
  vRules?: VRule[] | undefined;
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

  // `LineChart` draws a single point as a circle, also where its value is missing: a live run
  // whose first step has no observation yet.
  const drawn = useMemo(
    () => series.map((s) => (s.points.length === 1 && !Number.isFinite(s.points[0]!.y) ? { ...s, points: [] } : s)),
    [series],
  );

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
        series={drawn}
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
        underlay={(x, y): ReactNode => (
          <g pointerEvents="none">
            {vRules.map((r) => {
              const px = x.project(r.x);
              const y0 = y.project(y.domain[0]);
              const y1 = y.project(y.domain[1]);
              return (
                <g key={r.label}>
                  <line x1={px} x2={px} y1={y0} y2={y1} strokeDasharray="2 3" strokeWidth={1} className="stroke-fg-muted" />
                  <text x={px + 3} y={y1 + 9} fontSize={9} className="fill-fg-muted">
                    {r.label}
                  </text>
                </g>
              );
            })}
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

