/**
 * Presentation mode (`?present=1`): the 3D cell full-bleed with the lead camera's image and a
 * caption, for screenshots and README media. URL parameters choose what runs.
 */

import type { ShapePreset } from "../types/api";

export interface PresentOptions {
  present: boolean;
  /** Scenario slug to run first (`scenario=`). */
  scenario?: string;
  /** Workpiece preset (`shape=`), for image scenarios. */
  shape?: ShapePreset;
  /** Seed (`seed=`). */
  seed?: number;
  /** Only the title and that it is simulated (`caption=short`), for small images. */
  shortCaption?: boolean;
}

const SHAPES: readonly ShapePreset[] = ["kidney", "bracket_l", "plate_with_hole", "plate", "straight_edge"];

export function parsePresent(search: string): PresentOptions {
  const q = new URLSearchParams(search);
  const out: PresentOptions = { present: q.get("present") === "1" };
  const scenario = q.get("scenario");
  if (scenario && /^[a-z0-9_]+$/.test(scenario)) out.scenario = scenario;
  const shape = q.get("shape");
  if (shape && (SHAPES as readonly string[]).includes(shape)) out.shape = shape as ShapePreset;
  const seed = Number(q.get("seed") ?? NaN);
  if (q.has("seed") && Number.isInteger(seed) && seed >= 0) out.seed = seed;
  if (q.get("caption") === "short") out.shortCaption = true;
  return out;
}
