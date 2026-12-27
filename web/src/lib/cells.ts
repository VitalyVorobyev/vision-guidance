/** Names of cells, and how a chosen cell compares with the server's list. Pure. */

import type { CellId, CellInfo, CellList, CellNotes } from "../types/api";

/** One text per cell and content; empty when no cell is named. */
export function cellKey(id: CellId | null | undefined): string {
  return id ? `${id.name}/${id.content_hash}` : "";
}

/**
 * What the list says about the chosen cell. `changed`: its file has other content now, and that
 * is usable; `unusable`: it has other content with errors; `gone`: there is no such file.
 */
export type CellStanding =
  | { state: "listed" }
  | { state: "changed"; now: CellId }
  | { state: "unusable"; now: CellInfo }
  | { state: "gone" };

export function standingOf(list: CellList | null, chosen: CellId | null): CellStanding {
  if (!chosen || !list) return { state: "listed" };
  const named = list.cells.filter((c) => c.name === chosen.name);
  if (named.some((c) => cellKey(c.id) === cellKey(chosen))) return { state: "listed" };
  const now = named.find((c) => !c.built_in);
  if (!now) return { state: "gone" };
  return now.id ? { state: "changed", now: now.id } : { state: "unusable", now };
}

/** The built-in cell that a scenario names, or the bench, the first one, for a scenario that names none. */
export function ownCell(list: CellList | null, name: string | null | undefined): CellInfo | undefined {
  return list?.cells.find((c) => c.built_in && (name == null || c.name === name));
}

/**
 * Whether a run was made in the cell that the next one gets: the chosen one, or the built-in cell
 * `own` that its scenario names. `ran` is the cell of the run. A log without one is from the time
 * when there was only the bench.
 */
export function ranInChosenCell(
  ran: CellId | undefined,
  chosen: CellId | null,
  list: CellList | null,
  own: string | null | undefined,
): boolean {
  const wanted = chosen ?? ownCell(list, own)?.id;
  // Before the first list arrives no cell can have been chosen.
  if (!wanted) return true;
  return cellKey(ran ?? ownCell(list, undefined)?.id) === cellKey(wanted);
}

/** The server's notes on several runs, each once; one that is not for all runs names its runs. */
export function notesOfRuns(runs: readonly { name: string; notes: CellNotes }[]): CellNotes {
  const merged = (kind: keyof CellNotes) =>
    [...new Set(runs.flatMap((r) => r.notes[kind]))].map((text) => {
      const names = runs.filter((r) => r.notes[kind].includes(text)).map((r) => r.name);
      return names.length === runs.length ? text : `${names.join(", ")}: ${text}`;
    });
  return { mismatch: merged("mismatch"), ignored: merged("ignored"), unused: merged("unused") };
}

export const hasNotes = (n: CellNotes) => n.mismatch.length + n.ignored.length + n.unused.length > 0;
