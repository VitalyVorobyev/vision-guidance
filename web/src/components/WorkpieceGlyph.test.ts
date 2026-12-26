import { describe, expect, it } from "vitest";
import scenarioList from "../types/__fixtures__/scenarioList";
import type { ScenarioDescriptor } from "../types/api";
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
  const shape = (slug: string) => shapeFor(scenarioList.find((d) => d.slug === slug)!);

  it("gives a 3D part its own glyph", () => {
    expect(shape("g7_dome_conveyor_wobble")).toBe("dome_fixture");
    expect(shape("g7_occlusion_reacquire")).toBe("dome_fixture");
    expect(shape("g7_snowflake_turntable_tilt")).toBe("bead_snowflake");
    expect(shape("g7_housing_turntable")).toBe("turned_housing");
    expect(shape("g8_static_guide")).toBe("dome_fixture");
  });

  it("shows the seam, the bracket, and the flat part that the scenario has", () => {
    expect(shape("e0_line_follow_disturbance")).toBe("straight_edge");
    expect(shape("e1_external_line_open_loop")).toBe("straight_edge");
    expect(shape("e4_eye_in_hand_contour_follow")).toBe("kidney");
    expect(shape("e5_tilted_plane_laser")).toBe("tilted_plane");
    expect(shape("e5_curved_surface_seam")).toBe("cylindrical_fillet");
    expect(shape("e6_prior_guided_acquisition_moved")).toBe("plate");
    expect(shape("g1_pose_reach_nominal")).toBe("bracket_l");
  });

  it("goes by the task and the part, whatever the name says", () => {
    const e4 = scenarioList.find((d) => d.slug === "e4_eye_in_hand_contour_follow")! as ScenarioDescriptor;
    expect(shapeFor({ ...e4, slug: "g7_dome" })).toBe("kidney");
    expect(shapeFor({ ...e4, slug: "e4_x", task: "pose_reach" })).toBe("bracket_l");
  });
});
