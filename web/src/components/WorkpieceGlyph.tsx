/**
 * Compact geometric SVG thumbnails for workpieces, 3D laser surfaces, and scenario sensor topologies.
 */

import { scenarioFamily } from "../lib/runFamily";
import type { ScenarioDescriptor, ShapePreset } from "../types/api";

export type WorkpieceShapeKind =
  | ShapePreset
  | "tilted_plane"
  | "cylindrical_fillet"
  | "lap_joint"
  | "fillet_corner"
  | "curved_variable_gap"
  | "dome_fixture"
  | "bead_snowflake"
  | "turned_housing"
  | "generic_workpiece";

export function ShapeThumbnail({
  shape,
  className = "h-8 w-11",
}: {
  shape: WorkpieceShapeKind;
  className?: string;
}) {
  switch (shape) {
    case "kidney":
      return (
        <svg viewBox="0 0 48 36" className={className} aria-hidden>
          <path
            d="M 15 8 C 29 5, 37 12, 37 18 C 37 24, 29 31, 15 28 C 11 27, 10 23, 14 21 C 21 19, 21 17, 14 15 C 10 13, 11 9, 15 8 Z"
            fill="currentColor"
            fillOpacity={0.18}
            stroke="currentColor"
            strokeWidth={1.6}
            strokeLinejoin="round"
          />
        </svg>
      );
    case "bracket_l":
      return (
        <svg viewBox="0 0 48 36" className={className} aria-hidden>
          <path
            d="M 11 6 H 21 V 20 H 37 V 30 H 11 Z"
            fill="currentColor"
            fillOpacity={0.18}
            stroke="currentColor"
            strokeWidth={1.6}
            strokeLinejoin="round"
          />
        </svg>
      );
    case "plate_with_hole":
      return (
        <svg viewBox="0 0 48 36" className={className} aria-hidden>
          <path
            fillRule="evenodd"
            d="M 8 7 H 40 V 29 H 8 Z M 28 18 A 5 5 0 1 0 18 18 A 5 5 0 1 0 28 18 Z"
            fill="currentColor"
            fillOpacity={0.18}
            stroke="currentColor"
            strokeWidth={1.6}
            strokeLinejoin="round"
          />
        </svg>
      );
    case "plate":
    case "plate_variant":
      return (
        <svg viewBox="0 0 48 36" className={className} aria-hidden>
          <rect
            x={8}
            y={8}
            width={32}
            height={20}
            rx={3}
            fill="currentColor"
            fillOpacity={0.18}
            stroke="currentColor"
            strokeWidth={1.6}
          />
        </svg>
      );
    case "straight_edge":
      return (
        <svg viewBox="0 0 48 36" className={className} aria-hidden>
          <rect
            x={6}
            y={13}
            width={36}
            height={10}
            rx={2}
            fill="currentColor"
            fillOpacity={0.18}
            stroke="currentColor"
            strokeWidth={1.6}
          />
        </svg>
      );
    case "tilted_plane":
      return (
        <svg viewBox="0 0 48 36" className={className} aria-hidden>
          {/* Tilted 3D plate with V-groove + red laser stripe */}
          <polygon
            points="6,23 20,9 42,13 28,28"
            fill="currentColor"
            fillOpacity={0.18}
            stroke="currentColor"
            strokeWidth={1.5}
            strokeLinejoin="round"
          />
          <line x1={13} y1={16} x2={35} y2={20} stroke="#38bdf8" strokeWidth={1.5} />
          <polyline
            points="17,11 24,20 26,22 33,24"
            fill="none"
            stroke="#ef4444"
            strokeWidth={1.6}
            strokeLinecap="round"
            strokeLinejoin="round"
          />
        </svg>
      );
    case "cylindrical_fillet":
      return (
        <svg viewBox="0 0 48 36" className={className} aria-hidden>
          {/* Curved cylindrical arch panel + seam + red laser stripe */}
          <path
            d="M 7 24 Q 21 8 36 12 L 42 22 Q 27 18 13 31 Z"
            fill="currentColor"
            fillOpacity={0.18}
            stroke="currentColor"
            strokeWidth={1.5}
            strokeLinejoin="round"
          />
          <path d="M 10 27 Q 24 13 39 17" fill="none" stroke="#38bdf8" strokeWidth={1.5} />
          <polyline
            points="21,11 24,18 26,20 30,25"
            fill="none"
            stroke="#ef4444"
            strokeWidth={1.6}
            strokeLinecap="round"
            strokeLinejoin="round"
          />
        </svg>
      );
    case "lap_joint":
      return (
        <svg viewBox="0 0 48 36" className={className} aria-hidden>
          <path
            d="M 6 22 H 23 V 15 H 42 V 25 H 6 Z"
            fill="currentColor"
            fillOpacity={0.18}
            stroke="currentColor"
            strokeWidth={1.5}
            strokeLinejoin="round"
          />
          <line x1={23} y1={13} x2={23} y2={24} stroke="#38bdf8" strokeWidth={1.5} />
          <polyline
            points="10,20 22,20 24,13 38,13"
            fill="none"
            stroke="#ef4444"
            strokeWidth={1.6}
            strokeLinecap="round"
            strokeLinejoin="round"
          />
        </svg>
      );
    case "fillet_corner":
      return (
        <svg viewBox="0 0 48 36" className={className} aria-hidden>
          <polyline
            points="7,12 24,25 41,12"
            fill="none"
            stroke="currentColor"
            strokeWidth={1.7}
            strokeLinecap="round"
            strokeLinejoin="round"
          />
          <line x1={24} y1={25} x2={24} y2={9} stroke="#38bdf8" strokeWidth={1.4} strokeDasharray="2 2" />
          <polyline
            points="12,14 24,23 36,14"
            fill="none"
            stroke="#ef4444"
            strokeWidth={1.6}
            strokeLinecap="round"
            strokeLinejoin="round"
          />
        </svg>
      );
    case "dome_fixture":
      return (
        <svg viewBox="0 0 48 36" className={className} aria-hidden>
          {/* Square fixture plate with a dome, and the dashed cyan outline of the tracked pose */}
          <rect
            x={8}
            y={6}
            width={32}
            height={24}
            rx={3}
            fill="currentColor"
            fillOpacity={0.18}
            stroke="currentColor"
            strokeWidth={1.5}
          />
          <circle cx={24} cy={18} r={7} fill="currentColor" fillOpacity={0.3} stroke="currentColor" strokeWidth={1.5} />
          <path d="M 20 16 A 5 5 0 0 1 24 13" fill="none" stroke="currentColor" strokeWidth={1.1} strokeLinecap="round" />
          <circle cx={24} cy={18} r={10} fill="none" stroke="#38bdf8" strokeWidth={1.4} strokeDasharray="2 2" />
        </svg>
      );
    case "bead_snowflake":
      return (
        <svg viewBox="0 0 48 36" className={className} aria-hidden>
          {/* Six-arm bead snowflake; the short two-bead tip (top) tells the arms apart */}
          <g stroke="currentColor" strokeWidth={1.5} strokeLinecap="round">
            <line x1={24} y1={18} x2={24} y2={10} />
            <line x1={24} y1={18} x2={34.4} y2={12} />
            <line x1={24} y1={18} x2={34.4} y2={24} />
            <line x1={24} y1={18} x2={24} y2={30} />
            <line x1={24} y1={18} x2={13.6} y2={24} />
            <line x1={24} y1={18} x2={13.6} y2={12} />
          </g>
          <g fill="currentColor" fillOpacity={0.35} stroke="currentColor" strokeWidth={1.2}>
            <circle cx={34.4} cy={12} r={1.9} />
            <circle cx={34.4} cy={24} r={1.9} />
            <circle cx={24} cy={30} r={1.9} />
            <circle cx={13.6} cy={24} r={1.9} />
            <circle cx={13.6} cy={12} r={1.9} />
          </g>
          <g fill="#38bdf8">
            <circle cx={24} cy={10} r={1.6} />
            <circle cx={24} cy={6.4} r={1.6} />
          </g>
        </svg>
      );
    case "turned_housing":
      return (
        <svg viewBox="0 0 48 36" className={className} aria-hidden>
          {/* Turned housing from above: flange with a milled flat (bottom), body, cap, a boss */}
          <path
            d="M 15.6 28.4 A 13 13 0 1 1 32.4 28.4 Z"
            fill="currentColor"
            fillOpacity={0.18}
            stroke="currentColor"
            strokeWidth={1.5}
            strokeLinejoin="round"
          />
          <circle cx={24} cy={18} r={9} fill="currentColor" fillOpacity={0.22} stroke="currentColor" strokeWidth={1.3} />
          <circle cx={24} cy={18} r={4.2} fill="currentColor" fillOpacity={0.3} stroke="currentColor" strokeWidth={1.1} />
          <circle cx={34.5} cy={12.5} r={1.6} fill="currentColor" fillOpacity={0.35} stroke="currentColor" strokeWidth={1} />
          <line x1={15.6} y1={28.4} x2={32.4} y2={28.4} stroke="#38bdf8" strokeWidth={1.6} strokeLinecap="round" />
        </svg>
      );
    case "curved_variable_gap":
      return (
        <svg viewBox="0 0 48 36" className={className} aria-hidden>
          <rect
            x={7}
            y={8}
            width={34}
            height={20}
            rx={3}
            fill="currentColor"
            fillOpacity={0.18}
            stroke="currentColor"
            strokeWidth={1.5}
          />
          <path
            d="M 10 18 C 17 11, 21 25, 24 18 C 27 11, 31 25, 38 18"
            fill="none"
            stroke="#38bdf8"
            strokeWidth={2.0}
          />
          <polyline
            points="21,10 24,21 27,26"
            fill="none"
            stroke="#ef4444"
            strokeWidth={1.5}
            strokeLinecap="round"
          />
        </svg>
      );
    case "generic_workpiece":
    default:
      return (
        <svg viewBox="0 0 48 36" className={className} aria-hidden>
          {/* Neutral block for a workpiece without its own glyph (e.g. a local model) */}
          <path
            d="M 24 7 L 36 13 L 36 25 L 24 31 L 12 25 L 12 13 Z"
            fill="currentColor"
            fillOpacity={0.18}
            stroke="currentColor"
            strokeWidth={1.5}
            strokeLinejoin="round"
          />
          <path d="M 12 13 L 24 19 L 36 13 M 24 19 L 24 31" fill="none" stroke="currentColor" strokeWidth={1.1} />
          <circle cx={24} cy={19} r={13} fill="none" stroke="#38bdf8" strokeWidth={1.4} strokeDasharray="2 2" />
        </svg>
      );
  }
}

const BUILTIN_GLYPHS: readonly WorkpieceShapeKind[] = ["dome_fixture", "bead_snowflake", "turned_housing"];

/** Glyph of a G7 workpiece asset: the built-ins have their own, any other slug a neutral block. */
export function workpieceGlyph(assetId: string): WorkpieceShapeKind {
  const builtin = BUILTIN_GLYPHS.find((g) => g === assetId);
  return builtin ?? "generic_workpiece";
}

/** The workpiece thumbnail of a scenario. G7 has its own glyphs: dome fixture, bead snowflake or turned housing. */
export function shapeFor(sc: Pick<ScenarioDescriptor, "slug" | "experiment">): WorkpieceShapeKind {
  const slug = sc.slug;
  const family = scenarioFamily(slug, sc);
  if (family === "object_follow") {
    if (slug.includes("snowflake")) return "bead_snowflake";
    return slug.includes("housing") ? "turned_housing" : "dome_fixture";
  }
  return slug.includes("lap_joint")
    ? "lap_joint"
    : slug.includes("fillet_corner")
      ? "fillet_corner"
      : slug.includes("variable_gap")
        ? "curved_variable_gap"
        : slug.includes("curved")
          ? "cylindrical_fillet"
          : family === "laser"
            ? "tilted_plane"
            : slug.startsWith("g1_")
              ? "bracket_l"
              : slug.startsWith("e6_")
                ? "plate"
                : slug.startsWith("e0_") || slug.startsWith("e1_")
                  ? "straight_edge"
                  : "kidney";
}

function sensorAndShapeFor(sc: ScenarioDescriptor): {
  sensor: "laser" | "overhead_laser" | "ext" | "wrist" | "analytical";
  shape: WorkpieceShapeKind;
  hazard: "motion" | "glare" | "calib" | "stop" | "delay" | null;
} {
  const tags = sc.tags ?? [];
  const slug = sc.slug;
  const sensor = tags.includes("overhead + laser") || slug.includes("overhead_guided") || slug.includes("watchdog")
    ? "overhead_laser"
    : tags.includes("laser stripe") || scenarioFamily(slug, sc) === "laser"
      ? "laser"
      : tags.includes("external camera") || /^e[12]_/.test(slug)
        ? "ext"
        : tags.includes("no image") || sc.fidelity === "analytical"
          ? "analytical"
          : "wrist";

  const hazard =
    tags.includes("safe stop") || slug.includes("stop") || slug.includes("guard") || slug.includes("watchdog")
      ? "stop"
      : slug.includes("glare") || slug.includes("harsh") || slug.includes("uncertainty") || slug.includes("spatter")
        ? "glare"
        : slug.includes("calib") || slug.includes("mismatch")
          ? "calib"
          : slug.includes("latency") || slug.includes("lag")
            ? "delay"
            : tags.includes("moving part") || slug.startsWith("e3_") || slug.includes("moving")
              ? "motion"
              : null;

  return { sensor, shape: shapeFor(sc), hazard };
}

const SENSOR_BADGE: Record<
  ReturnType<typeof sensorAndShapeFor>["sensor"],
  { label: string; color: string }
> = {
  laser: { label: "Laser 3D", color: "text-rose-500 border-rose-500/35 bg-rose-500/10" },
  overhead_laser: { label: "Overhead + Laser", color: "text-indigo-400 border-indigo-400/35 bg-indigo-500/10" },
  ext: { label: "Overhead", color: "text-sky-500 border-sky-500/35 bg-sky-500/10" },
  wrist: { label: "Wrist cam", color: "text-emerald-500 border-emerald-500/35 bg-emerald-500/10" },
  analytical: { label: "Analytical", color: "text-amber-500 border-amber-500/35 bg-amber-500/10" },
};

const HAZARD_LABEL: Record<NonNullable<ReturnType<typeof sensorAndShapeFor>["hazard"]>, string> = {
  motion: "Moving target",
  glare: "Glare / blur",
  calib: "Calib mismatch",
  stop: "Loss / safety stop",
  delay: "Latency / jitter",
};

/** Visual schematic badge of a scenario's sensor topology, target geometry, and stress factor. */
export function ScenarioSchematic({
  sc,
  compact = false,
  inverted = false,
}: {
  sc: ScenarioDescriptor;
  compact?: boolean;
  inverted?: boolean;
}) {
  const { sensor, shape, hazard } = sensorAndShapeFor(sc);

  if (compact) {
    const dotColor =
      sensor === "laser"
        ? "bg-rose-400"
        : sensor === "overhead_laser"
          ? "bg-indigo-400"
          : sensor === "ext"
            ? "bg-sky-400"
            : sensor === "wrist"
              ? "bg-emerald-400"
              : "bg-amber-400";
    return (
      <span
        className={`relative flex h-6 w-8 shrink-0 items-center justify-center rounded border ${
          inverted ? "border-white/25 bg-white/10 text-white" : "border-line bg-ground/70 text-fg"
        }`}
      >
        <ShapeThumbnail shape={shape} className="h-5 w-7" />
        <span className={`absolute -top-0.5 -right-0.5 size-2 rounded-full ${dotColor}`} />
      </span>
    );
  }

  const sMeta = SENSOR_BADGE[sensor];
  return (
    <div className="flex items-center gap-3 rounded-control border border-line bg-ground/50 px-3 py-2">
      <div className="flex h-11 w-14 shrink-0 items-center justify-center rounded border border-line bg-surface text-fg">
        <ShapeThumbnail shape={shape} className="h-9 w-12" />
      </div>
      <div className="flex min-w-0 flex-1 flex-wrap items-center gap-1.5 text-[11px]">
        <span className={`rounded border px-1.5 py-0.5 font-medium ${sMeta.color}`}>
          {sMeta.label}
        </span>
        <span className="rounded border border-line bg-surface px-1.5 py-0.5 text-fg-muted">
          {(sc.tags ?? []).includes("open loop") ? "Open loop" : "Closed loop"}
        </span>
        {hazard && (
          <span className="rounded border border-amber-500/30 bg-amber-500/10 px-1.5 py-0.5 text-amber-500">
            {HAZARD_LABEL[hazard]}
          </span>
        )}
      </div>
    </div>
  );
}
