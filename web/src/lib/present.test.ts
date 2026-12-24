import { describe, expect, it } from "vitest";
import { parsePresent } from "./present";

describe("parsePresent", () => {
  it("reads the mode, scenario, shape and seed", () => {
    expect(parsePresent("?present=1&scenario=e1_external_line_open_loop&shape=plate_with_hole&seed=7")).toEqual({
      present: true,
      scenario: "e1_external_line_open_loop",
      shape: "plate_with_hole",
      seed: 7,
    });
  });

  it("reads the short caption", () => {
    expect(parsePresent("?present=1&caption=short")).toEqual({ present: true, shortCaption: true });
    expect(parsePresent("?present=1&caption=long")).toEqual({ present: true });
  });

  it("ignores malformed values", () => {
    expect(parsePresent("?present=yes&scenario=../x&shape=cube&seed=-3")).toEqual({ present: false });
    expect(parsePresent("")).toEqual({ present: false });
  });
});
