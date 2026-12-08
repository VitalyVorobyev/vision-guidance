import { describe, expect, it } from "vitest";
import { shapeFor, workpieceGlyph } from "./WorkpieceGlyph";

describe("workpieceGlyph", () => {
  it("keeps the built-in glyphs and gives any other slug the neutral one", () => {
    expect(workpieceGlyph("dome_fixture")).toBe("dome_fixture");
    expect(workpieceGlyph("bead_snowflake")).toBe("bead_snowflake");
    expect(workpieceGlyph("turned_housing")).toBe("turned_housing");
    expect(workpieceGlyph("some_local_part")).toBe("generic_workpiece");
  });
});

describe("shapeFor", () => {
  it("gives G7 scenarios their own glyphs, not the kidney default", () => {
    expect(shapeFor({ slug: "g7_dome_conveyor_wobble" })).toBe("dome_fixture");
    expect(shapeFor({ slug: "g7_dome_fast_motion" })).toBe("dome_fixture");
    expect(shapeFor({ slug: "g7_occlusion_reacquire" })).toBe("dome_fixture");
    expect(shapeFor({ slug: "g7_snowflake_turntable_tilt" })).toBe("bead_snowflake");
    expect(shapeFor({ slug: "g7_housing_turntable" })).toBe("turned_housing");
    expect(shapeFor({ slug: "custom", experiment: "G7" })).toBe("dome_fixture");
  });

  it("keeps the other families' shapes", () => {
    expect(shapeFor({ slug: "e1_external_line_open_loop" })).toBe("straight_edge");
    expect(shapeFor({ slug: "e4_eye_in_hand_contour_follow" })).toBe("kidney");
    expect(shapeFor({ slug: "e5_tilted_plane_laser" })).toBe("tilted_plane");
    expect(shapeFor({ slug: "e5_curved_surface_seam" })).toBe("cylindrical_fillet");
    expect(shapeFor({ slug: "g1_pose_reach_nominal" })).toBe("bracket_l");
    expect(shapeFor({ slug: "e6_x" })).toBe("plate");
  });
});
