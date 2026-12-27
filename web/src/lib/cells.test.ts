import { describe, expect, it } from "vitest";
import cellList from "../types/__fixtures__/cellList";
import type { CellList } from "../types/api";
import { cellKey, hasNotes, notesOfRuns, otherCellText, ownCell, ranInChosenCell, standingOf } from "./cells";

const list = cellList as CellList;
const file = list.cells.find((c) => !c.built_in && c.id)!.id!;
const without = (name: string): CellList => ({ ...list, cells: list.cells.filter((c) => c.name !== name) });

describe("the chosen cell in the server's list", () => {
  it("is listed while its file has the same content", () => {
    expect(standingOf(list, file).state).toBe("listed");
    expect(standingOf(list, null).state).toBe("listed");
    expect(standingOf(null, file).state).toBe("listed");
  });

  it("is changed when the name has other content, and says which", () => {
    const older = { ...file, content_hash: "0123456789abcdef" };
    expect(standingOf(list, older)).toEqual({ state: "changed", now: file });
  });

  it("is unusable when the file has errors now", () => {
    const broken = list.cells.find((c) => c.state === "invalid")!;
    expect(standingOf(list, { name: broken.name, content_hash: "0" })).toEqual({ state: "unusable", now: broken });
  });

  it("is gone without a file, also when the built-in cell has the same name", () => {
    expect(standingOf(without(file.name), file).state).toBe("gone");
    const builtIn = list.cells.find((c) => c.built_in)!;
    expect(standingOf(list, { name: builtIn.name, content_hash: "0" }).state).toBe("gone");
  });
});

it("one text per name and content", () => {
  expect(cellKey(null)).toBe("");
  expect(cellKey(file)).not.toBe(cellKey({ ...file, content_hash: "0" }));
});

it("a note says which runs it is about, unless it is about all", () => {
  const notes = (ignored: string[]) => ({ mismatch: [], ignored, unused: ["pedestal_size_m"] });
  const runs = [
    { name: "PBVS", notes: notes(["all", "two"]) },
    { name: "IBVS", notes: notes(["all", "one"]) },
    { name: "Hybrid", notes: notes(["all", "two"]) },
  ];
  expect(notesOfRuns(runs)).toEqual(notes(["all", "PBVS, Hybrid: two", "IBVS: one"]));
  expect(hasNotes(notesOfRuns(runs))).toBe(true);
  expect(hasNotes({ mismatch: [], ignored: [], unused: [] })).toBe(false);
});

it("another cell than that of the scenario is worth a word, and a user's own one if the scenario names a cell", () => {
  const [bench, fixed] = list.cells.filter((c) => c.built_in).map((c) => c.id!);
  const about = (chosen: typeof file | null, named?: string | null) => otherCellText(list, chosen, named);
  expect(about(null, fixed!.name)).toBeUndefined();
  expect(about(fixed!, fixed!.name)).toBeUndefined();
  expect(about(file, fixed!.name)).toContain(`made for the cell ${fixed!.name}. Its limits may not fit in the cell ${file.name}`);
  // A scenario that names none is made for the bench, or for the user's own cell.
  for (const none of [undefined, null]) {
    expect(about(bench!, none)).toBeUndefined();
    expect(about(file, none)).toBeUndefined();
    expect(about({ ...bench!, content_hash: "0" }, none)).toBeUndefined();
    expect(about(fixed!, none)).toContain(`made for the cell ${bench!.name}`);
  }
  // The same name twice would say nothing.
  const sameName = about({ ...fixed!, content_hash: "0" }, fixed!.name);
  expect(sameName).toContain("the same name, but other content");
});

it("a run was made in the cell of the next one, which is the chosen cell or that of the scenario", () => {
  const [bench, fixed] = list.cells.filter((c) => c.built_in).map((c) => c.id!);
  expect(ownCell(list, undefined)!.id).toEqual(bench);
  expect(ownCell(list, fixed!.name)!.id).toEqual(fixed);
  expect(ownCell(list, file.name)).toBeUndefined();
  expect(ranInChosenCell(bench, null, list, undefined)).toBe(true);
  expect(ranInChosenCell(bench, null, list, fixed!.name)).toBe(false);
  expect(ranInChosenCell(fixed, null, list, fixed!.name)).toBe(true);
  expect(ranInChosenCell(fixed, bench!, list, fixed!.name)).toBe(false);
  // From the time when there was only the bench.
  expect(ranInChosenCell(undefined, null, list, undefined)).toBe(true);
  expect(ranInChosenCell(undefined, null, list, fixed!.name)).toBe(false);
});
