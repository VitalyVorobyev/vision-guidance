/**
 * What a run is called: the name that the user gave their scenario, and which scenario it comes
 * from. A run without a name of its own is called by its scenario. Pure.
 */

import type { ScenarioConfig, ShownRun } from "../types/api";
import { runConfig } from "./runFamily";

/** The name of a scenario of the user, if it has one. A saved log may hold anything in its place. */
export function ownName(cfg: Pick<ScenarioConfig, "custom_title"> | null | undefined): string | undefined {
  const title: unknown = cfg?.custom_title;
  return (typeof title === "string" && title.trim()) || undefined;
}

/** Where a run with a name of its own comes from: "from e5_tilted_plane_laser, 3 changed". */
export function originText(run: ShownRun): string {
  const n = run.changes?.length ?? 0;
  return `from ${run.log.scenario_id}${n > 0 ? `, ${n} changed` : ""}`;
}

export interface RunName {
  name: string;
  /** Only with a name of its own, for a second and quieter place beside it. */
  from?: string;
}

/** `scenario`: what a run without a name of its own is called. */
export function runName(run: ShownRun, scenario: string): RunName {
  const name = ownName(runConfig(run));
  return name === undefined ? { name: scenario } : { name, from: originText(run) };
}
