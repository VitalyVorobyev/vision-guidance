import { describe, expect, it } from "vitest";
import type { RunSummary, StereoPitchVerdict } from "../types/api";
import { pitchCheckText } from "./stereoPitch";

const text = (check?: StereoPitchVerdict, frac?: number, gap?: number) =>
  pitchCheckText({
    stereo_pitch_check: check,
    stereo_pitch_checked_frac: frac,
    stereo_pitch_unchecked_s: gap,
  } as RunSummary);

describe("pitchCheckText", () => {
  it("never calls a run in order that was not checked throughout", () => {
    expect(text("in_order", 1, 0.05)).toBe("in order");
    expect(text("fault", 0.4, 1)).toBe("fault");
    expect(text("not_checked", 0, 4.5)).toBe("not checked");
    expect(text("not_checked", 0.4, 0.85)).toBe(
      "not checked throughout: 40 % of the image pairs, up to 0.85 s without",
    );
  });

  it("is empty without a stereo pair", () => {
    expect(text()).toBe("");
  });
});
