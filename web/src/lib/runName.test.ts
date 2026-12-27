import { expect, it } from "vitest";
import type { ShownRun } from "../types/api";
import { ownName, runName } from "./runName";

const run = (custom_title: unknown, changes?: string[]) =>
  ({ log: { scenario_id: "e5_tilted_plane_laser", config: { custom_title } }, changes }) as unknown as ShownRun;

it("puts the user's own name first and says where it comes from", () => {
  expect(runName(run(" Steep bevel, 2nd try ", ["a", "b", "c"]), "Tilted plane")).toEqual({
    name: "Steep bevel, 2nd try",
    from: "from e5_tilted_plane_laser, 3 changed",
  });
  expect(runName(run("Mine", []), "Tilted plane").from).toBe("from e5_tilted_plane_laser");
  expect(runName(run("Mine"), "Tilted plane").from).toBe("from e5_tilted_plane_laser");
});

it("calls a run without a name by its scenario", () => {
  for (const title of [undefined, null, "", "  ", 7]) {
    expect(runName(run(title, ["a"]), "Tilted plane")).toEqual({ name: "Tilted plane" });
  }
  expect(ownName(null)).toBeUndefined();
});

it("reads the name as the server does", () => {
  const read = { ...run("a\nb"), config: { custom_title: "a b" } } as unknown as ShownRun;
  expect(runName(read, "x").name).toBe("a b");
});
