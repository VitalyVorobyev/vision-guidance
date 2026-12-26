import { createElement } from "react";
import { renderToStaticMarkup } from "react-dom/server";
import { TooltipProvider } from "@vitavision/ui";
import { describe, expect, it } from "vitest";
import { SceneSection } from "../components/editor/SceneSection";
import type { ObjectMotion, RunResponse, ScenarioConfig } from "../types/api";
import e4 from "../types/__fixtures__/runResponse.e4";
import g7 from "../types/__fixtures__/runResponse.g7";
import g8 from "../types/__fixtures__/runResponse.g8";
import { PLATFORM_FIELDS, motionChoices, sceneKind } from "./editorScene";

const configOf = (run: unknown) => (run as RunResponse).log.config as unknown as ScenarioConfig;
const planar = configOf(e4);
const moving = configOf(g7);
const staticCamera = configOf(g8);
const poseReach: ScenarioConfig = {
  ...planar,
  task: { kind: "pose_reach" },
  object_motion: { type: "static" },
  pose_reach: {} as NonNullable<ScenarioConfig["pose_reach"]>,
};

const scene = (draft: ScenarioConfig) =>
  renderToStaticMarkup(
    createElement(TooltipProvider, null, createElement(SceneSection, { draft, update: () => {} })),
  );

describe("the motions the Editor offers", () => {
  it("are the 6-DoF platform only for a 3D part, whatever the draft says", () => {
    expect(motionChoices(moving)).toEqual(["rigid6_dof"]);
    expect(motionChoices(staticCamera)).toEqual(["rigid6_dof"]);
    expect(motionChoices({ ...moving, object_motion: { type: "static" } })).toEqual(["rigid6_dof"]);
  });

  it("are the table-plane motions for the others, plus a 6-DoF motion that is already there", () => {
    expect(motionChoices(planar)).toEqual(["static", "step_shift", "constant_velocity", "sinusoidal"]);
    const imported: ObjectMotion = moving.object_motion;
    expect(motionChoices({ ...planar, object_motion: imported })).toContain("rigid6_dof");
  });
});

describe("the Editor's Scene section", () => {
  it("edits the platform motion of a 3D part and hides planar choices", () => {
    for (const cfg of [moving, staticCamera]) {
      expect(sceneKind(cfg)).toBe("object");
      const html = scene(cfg);
      for (const { key, label } of PLATFORM_FIELDS) {
        expect(cfg.object_motion).toHaveProperty(key);
        expect(html).toContain(label);
      }
      for (const absent of ["Workpiece shape", "Contour offset", "Elevation", "Step shift", "Sinusoid"]) {
        expect(html).not.toContain(absent);
      }
      expect(html).toContain("Part X");
    }
  });

  it("says what is wrong with a 3D part that has a table-plane motion", () => {
    const html = scene({ ...moving, object_motion: { type: "static" } });
    expect(html).toContain("does not work for a 3D part");
    expect(html).toContain("Use the motion of the scenario");
  });

  it("offers the seam for the task of a seam", () => {
    const seam = scene({
      ...planar,
      task: { kind: "seam" },
      surface_3d: { kind: "lap_joint_seam", origin_world_m: [0, 0, 0], tilt_x_deg: 7, tilt_y_deg: -8, seam_half_length_m: 0.14, step_height_m: 0.004 },
    });
    expect(seam).toContain("Step height");
    expect(seam).not.toContain("Workpiece shape");
    const kindOnly = scene({ ...planar, task: { kind: "seam" }, seam_kind: "lap_joint_seam" });
    expect(kindOnly).toContain("only the kind of its seam, lap joint seam");
    expect(kindOnly).not.toContain("Workpiece shape");
    expect(scene({ ...planar, task: { kind: "seam" } })).toContain("states no seam");
  });

  it("offers the shape for planar scenarios and only the plane for pose reach", () => {
    const flat = scene(planar);
    for (const shown of ["Workpiece shape", "Part X", "Elevation", "Step shift"]) expect(flat).toContain(shown);
    const reach = scene(poseReach);
    expect(reach).toContain("Elevation");
    for (const absent of ["Workpiece shape", "Part X", "Contour offset"]) expect(reach).not.toContain(absent);
  });
});
