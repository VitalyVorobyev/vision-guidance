/**
 * Grouping, search and keyboard order for the scenario browser. Pure.
 */

import type { ScenarioDescriptor } from "../types/api";
import { experimentOf } from "./runModel";

/** The runs that show best what the camera corrects, in the order to try them. */
export const FEATURED: readonly string[] = [
  "g7_occlusion_reacquire",
  "e4_eye_in_hand_contour_follow",
  "g1_pose_reach_nominal",
  "e5_tilted_plane_laser",
  "g8_static_guide",
];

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

export interface ScenarioGroup {
  /** The experiment, or "featured". */
  key: string;
  heading: string;
  items: ScenarioDescriptor[];
}

/** The featured runs first, then the others by experiment in natural order (E0, E1, …, E10, G1). */
export function groupScenarios(scenarios: readonly ScenarioDescriptor[]): ScenarioGroup[] {
  const featured = FEATURED.flatMap((slug) => scenarios.filter((sc) => sc.slug === slug));
  const map = new Map<string, ScenarioDescriptor[]>();
  for (const sc of scenarios) {
    if (featured.includes(sc)) continue;
    const g = experimentOf(sc);
    (map.get(g) ?? map.set(g, []).get(g)!).push(sc);
  }
  const others = [...map.entries()]
    .sort(([a], [b]) => a.localeCompare(b, undefined, { numeric: true }))
    .map(([key, items]) => ({ key, heading: items[0]!.experiment_title || key, items }));
  return featured.length > 0 ? [{ key: "featured", heading: "Start here", items: featured }, ...others] : others;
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
