/**
 * Grouping, search and keyboard order for the scenario browser. Pure.
 */

import type { ScenarioDescriptor } from "../types/api";
import { experimentOf } from "./runModel";

export { experimentOf };

/** Short evidence-tier tag (ADR 0008). */
export const FIDELITY_TAG: Record<string, string> = {
  analytical: "A",
  synthetic_image: "B",
  physically_rendered: "C",
  replayed_real: "R",
  live_physical: "L",
};

export const FIDELITY_NAME: Record<string, string> = {
  analytical: "Tier A · analytical model",
  synthetic_image: "Tier B · synthetic images",
  physically_rendered: "Tier C · physically rendered",
  replayed_real: "Tier R · replayed real data",
  live_physical: "Tier L · live hardware",
};

/** The title without its "E4: " prefix (the group shows it). */
export function shortTitle(sc: ScenarioDescriptor): string {
  return sc.title.replace(/^[A-Z]\d+:\s*/, "");
}

export interface ScenarioGroup {
  experiment: string;
  /** "E4 · Wrist camera following a contour", or just "E4" from an older server. */
  heading: string;
  items: ScenarioDescriptor[];
}

/** Scenarios grouped by experiment, groups in natural order (E0, E1, …, E10, G1). */
export function groupScenarios(scenarios: readonly ScenarioDescriptor[]): ScenarioGroup[] {
  const map = new Map<string, ScenarioDescriptor[]>();
  for (const sc of scenarios) {
    const g = experimentOf(sc);
    (map.get(g) ?? map.set(g, []).get(g)!).push(sc);
  }
  return [...map.entries()]
    .sort(([a], [b]) => a.localeCompare(b, undefined, { numeric: true }))
    .map(([experiment, items]) => {
      const title = items.find((i) => i.experiment_title)?.experiment_title;
      return { experiment, heading: title ? `${experiment} · ${title}` : experiment, items };
    });
}

function haystack(sc: ScenarioDescriptor): string {
  return [
    sc.slug,
    sc.title,
    sc.description,
    sc.goal ?? "",
    sc.experiment ?? "",
    sc.experiment_title ?? "",
    ...(sc.tags ?? []),
    FIDELITY_NAME[sc.fidelity] ?? sc.fidelity,
  ]
    .join("\n")
    .toLowerCase();
}

/** Scenarios matching every word of `query` (case-insensitive) in any of their texts. */
export function filterScenarios(
  scenarios: readonly ScenarioDescriptor[],
  query: string,
): ScenarioDescriptor[] {
  const words = query.toLowerCase().split(/\s+/).filter(Boolean);
  if (words.length === 0) return [...scenarios];
  return scenarios.filter((sc) => {
    const h = haystack(sc);
    return words.every((w) => h.includes(w));
  });
}

/** The visible order (groups, then items), for arrow-key navigation. */
export function flatOrder(groups: readonly ScenarioGroup[]): string[] {
  return groups.flatMap((g) => g.items.map((i) => i.slug));
}

/** The slug `delta` rows away from `current` in `order`, clamped; the first one if unknown. */
export function moveHighlight(order: readonly string[], current: string | null, delta: number): string | null {
  if (order.length === 0) return null;
  const i = current == null ? -1 : order.indexOf(current);
  if (i < 0) return order[0]!;
  return order[Math.max(0, Math.min(order.length - 1, i + delta))]!;
}

export type ScenarioBucket = "curated" | "suite" | "all";

const SUITE_SLUGS = new Set([
  "e4_open_loop_baseline",
  "e4_occlusion_hold_stop",
  "e4_uncertainty_ablation",
  "e5_grazing_ray_guard",
  "g1_pose_reach_reference",
]);

/** Partition scenarios into flagship research experiments vs. regression/sanity suite presets. */
export function scenarioBucket(sc: ScenarioDescriptor): "curated" | "suite" {
  if (sc.category === "regression_suite") return "suite";
  if (sc.category === "experiment") return "curated";
  if (/^e[012]_/.test(sc.slug) || SUITE_SLUGS.has(sc.slug)) return "suite";
  return "curated";
}

export function filterByBucket(
  scenarios: readonly ScenarioDescriptor[],
  bucket: ScenarioBucket,
): ScenarioDescriptor[] {
  if (bucket === "all") return [...scenarios];
  return scenarios.filter((sc) => scenarioBucket(sc) === bucket);
}
