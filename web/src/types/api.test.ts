import { expect, it } from "vitest";
import type { ExperimentLog } from "./api";
import e4 from "./__fixtures__/runResponse.e4";

it("accepts a log saved before logs named their cell", () => {
  const { cell, ...saved } = e4.log;
  // The type check fails here if `cell` becomes a required field.
  const old: ExperimentLog = saved;
  expect(cell.name).toBe("ur5e-bench");
  expect(old.cell).toBeUndefined();
});
