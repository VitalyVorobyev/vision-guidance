import { expect, it } from "vitest";
import { type RecordedFrame, frameAt } from "./recorded";

it("shows the last image that was taken before the step", () => {
  const at = (step_index: number) => ({ step_index }) as RecordedFrame;
  const frames = [at(2), at(5), at(9)];
  expect([0, 2, 4, 5, 8, 100].map((k) => frameAt(frames, k)?.step_index)).toEqual([2, 2, 2, 5, 5, 9]);
  expect(frameAt([], 3)).toBeUndefined();
});
