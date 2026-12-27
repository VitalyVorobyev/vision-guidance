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
 * What to say if `chosen` is another cell than the one that a scenario is made for, which names
 * `named`. A scenario that names none may well be made for the user's own cell, so only another
 * built-in one is worth a word then. The notes of the server on a run follow the same rule.
 */
export function otherCellText(
  list: CellList | null,
  chosen: CellId | null,
  named: string | null | undefined,
): string | undefined {
  const own = ownCell(list, named);
  if (!chosen || cellKey(chosen) === cellKey(own?.id)) return undefined;
  const isBuiltIn = list?.cells.some((c) => c.built_in && cellKey(c.id) === cellKey(chosen));
  if (named == null && !isBuiltIn) return undefined;
  const made = named ?? own?.name;
  return made === chosen.name
    ? `The scenario is made for the built-in cell ${made}. The chosen cell has the same name, but other content, and the limits of the scenario may not fit there.`
    : `The scenario is made for the cell ${made}. Its limits may not fit in the cell ${chosen.name}.`;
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
