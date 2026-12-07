import { describe, expect, it } from "vitest";
import type { L1MethodInspection, L1SceneCatalogEntry } from "../types/api";
import {
  collectSceneFamilies,
  filterL1Scenes,
  filterL4Scenes,
  formatAcquisitionStatus,
  keypointErrorStroke,
  pickDefaultL4Method,
  pickDefaultMethod,
  shortModelVersion,
  statusBadgeTone,
  toSvgPointsAttr,
} from "./visionLab";

const SCENES: L1SceneCatalogEntry[] = [
  {
    id: "e2_clutter",
    split: "dev",
    family: "e2",
    target: "kidney",
    text_prompt: "C-shaped object",
    operator_click_px: [320, 240],
    seed: 203,
  },
  {
    id: "l1_glare_04",
    split: "heldout",
    family: "glare",
    target: "bracket",
    text_prompt: "gray L",
    operator_click_px: [300, 220],
    seed: 7204,
  },
  {
    id: "l1_overlap_05",
    split: "heldout",
    family: "overlap",
    target: "kidney",
    text_prompt: "C-shaped object",
    operator_click_px: [290, 250],
    seed: 7305,
  },
];

describe("visionLab helpers", () => {
  it("filters scenes by split and family", () => {
    expect(filterL1Scenes(SCENES, "all", "all")).toHaveLength(3);
    expect(filterL1Scenes(SCENES, "heldout", "all").map((s) => s.id)).toEqual([
      "l1_glare_04",
      "l1_overlap_05",
    ]);
    expect(filterL1Scenes(SCENES, "heldout", "overlap").map((s) => s.id)).toEqual([
      "l1_overlap_05",
    ]);
    expect(collectSceneFamilies(SCENES)).toEqual(["all", "e2", "glare", "overlap"]);
  });

  it("formats SVG points and shortens SHA revisions", () => {
    expect(
      toSvgPointsAttr([
        [10.125, 20.5],
        [30, 40.75],
      ]),
    ).toBe("10.13,20.50 30.00,40.75");
    expect(
      shortModelVersion("facebook/sam2.1-hiera-tiny@de431c4043854a71d8101e17995dfe596bf101a5"),
    ).toBe("facebook/sam2.1-hiera-tiny@de431c4");
  });

  it("maps status badges and picks default learned method", () => {
    expect(statusBadgeTone("success")).toBe("normal");
    expect(statusBadgeTone("wrong_object")).toBe("warning");
    expect(statusBadgeTone("gross_error")).toBe("defect");
    expect(formatAcquisitionStatus("no_object")).toBe("none");

    const dummy = (method: string): L1MethodInspection => ({
      method,
      prior_source: "learned",
      is_learned: true,
      operator_input: "click",
      model_version: "v1",
      license: "apache-2.0",
      status: "success",
      rms_mm: 0.12,
      p95_mm: 0.25,
      model_wall_ms: 120,
      rust_wall_ms: 8,
      selected_point_px: null,
      coarse_boundary_px: [],
      refined_boundary_px: [],
      proposal: null,
    });
    expect(pickDefaultMethod([dummy("classical_otsu_largest"), dummy("sam2_click")])).toBe(
      "sam2_click",
    );
  });

  it("filters L4 scenes and maps keypoint error colors", () => {
    const l4 = [
      { id: "a", split: "dev" as const, family: "aspect_stretch" as const, image_path: "frames/a.png" },
      { id: "b", split: "heldout" as const, family: "clutter_variant" as const, image_path: "frames/b.png" },
    ];
    expect(filterL4Scenes(l4, "heldout", "all").map((s) => s.id)).toEqual(["b"]);
    expect(filterL4Scenes(l4, "all", "aspect_stretch").map((s) => s.id)).toEqual(["a"]);
    expect(keypointErrorStroke(1.2)).toBe("#10b981");
    expect(keypointErrorStroke(2.8)).toBe("#f59e0b");
    expect(keypointErrorStroke(4.9)).toBe("#f43f5e");
    expect(
      pickDefaultL4Method([
        { method: "classical_similarity" } as never,
        { method: "pe_core_s16_interm" } as never,
      ]),
    ).toBe("pe_core_s16_interm");
  });
});
