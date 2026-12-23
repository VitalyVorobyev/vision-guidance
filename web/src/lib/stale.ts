import type { StaleReason } from "../store/useGuidanceStore";
import type { KnownFailure, ShownRun } from "../types/api";

/** How the page says that the run on screen is not what a run would give now. */
export const STALE_TEXT: Record<StaleReason, { short: string; button: string; long: string }> = {
  scenario: {
    short: "other scenario",
    button: "Run chosen scenario",
    long: "The run on screen is one of another scenario.",
  },
  saved: {
    short: "saved run",
    button: "Run simulation",
    long: "This is a saved run. A new run can differ from it or be refused.",
  },
  settings: {
    short: "settings changed",
    button: "Re-run (settings changed)",
    long: "The run on screen was made with other settings.",
  },
  cell: { short: "other cell", button: "Re-run (other cell)", long: "The run on screen was made in another cell." },
};

/** Why a saved run cannot be repeated as it is, in the server's words. */
export function savedRunNotes(run: ShownRun): string[] {
  return [...(run.no_scene !== undefined ? [run.no_scene] : []), ...(run.no_repeat ?? [])];
}

/**
 * Why the scenario of a failed run fails. Only a run of this server, in the built-in cell and
 * without changes, is known to be the scenario as it is. Another one can fail for another reason.
 */
export function failureText(why: KnownFailure, run: { changed: boolean; saved: boolean; builtInCell: boolean }): string {
  if (run.changed) return why.changed;
  return run.saved || !run.builtInCell ? why.scenario : why.as_is;
}
