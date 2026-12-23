import { describe, expect, it } from "vitest";
import type { RunSummary, StereoPitchVerdict } from "../types/api";
import { pitchCheckText } from "./stereoPitch";

const text = (check?: StereoPitchVerdict, frac?: number, gap?: number, above?: number) =>
  pitchCheckText({
    stereo_pitch_check: check,
    stereo_pitch_checked_frac: frac,
    stereo_pitch_unchecked_s: gap,
    stereo_pitch_pairs_above: above,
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

  it("gives the pairs above the limit when they were too few for a fault", () => {
    expect(text("not_checked", 1, 0.05, 2)).toBe(
      "not checked: image pairs above the limit 2, never enough in a row for a fault",
    );
    expect(text("fault", 1, 0.05, 3)).toBe("fault");
  });

  it("is empty without a stereo pair", () => {
    expect(text()).toBe("");
  });
});
