import { expect, test } from "vitest";
import { verdictText } from "./runModel";

test("a run whose stop is not judged does not look like one that passed in full", () => {
  const why = "Neither the time of the stop nor the way after it is judged: the clock of the camera is wrong.";
  expect(verdictText({ success: true })).toBe("passed");
  expect(verdictText({ success: true, stop_not_judged: why })).toBe("passed, time of the stop not judged");
  expect(verdictText({ success: false, stop_not_judged: why })).toBe("failed");
});
