import { expect, test } from "vitest";
import e4 from "../types/__fixtures__/runResponse.e4";
import type { RunResponse } from "../types/api";
import { withTask } from "./runFamily";
import { runPassed, trackingCoverage, verdictText } from "./runModel";

test("a run whose stop is not judged does not look like one that passed in full", () => {
  const why = "Neither the time of the stop nor the way after it is judged: the clock of the camera is wrong.";
  expect(verdictText({ success: true })).toBe("passed");
  expect(verdictText({ success: true, stop_not_judged: why })).toBe("passed, time of the stop not judged");
  expect(verdictText({ success: false, stop_not_judged: why })).toBe("failed");
});

test("an open-loop run has no coverage, also in a log from before", () => {
  const run = structuredClone(e4) as unknown as RunResponse;
  expect(trackingCoverage(run)).toBeCloseTo(99.56, 2);
  const set = (controller: string) => (run.log.config = withTask(run.log.config, { controller }));
  set("open_loop_baseline");
  expect(trackingCoverage(run)).toBeUndefined();
  set("contour_closed_loop");
  delete run.log.summary.tracking_coverage_pct;
  expect(trackingCoverage(run)).toBeUndefined();
});

test("a run fails by a limit of its gate also when the report of its task found nothing", () => {
  const verdict = (success: boolean, reasons: string[]) =>
    runPassed({ log: { summary: { success } }, pose_reach: { metrics: { failure_reasons: reasons } } } as unknown as RunResponse);
  expect(verdict(true, [])).toBe(true);
  expect(verdict(false, [])).toBe(false);
  expect(verdict(true, ["final position error"])).toBe(false);
});
