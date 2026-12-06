import { describe, expect, it } from "vitest";
import type { ScenarioDescriptor } from "../types/api";
import {
  filterByBucket,
  filterScenarios,
  flatOrder,
  groupScenarios,
  moveHighlight,
  scenarioBucket,
  shortTitle,
} from "./scenarioBrowser";

function sc(slug: string, title: string, extra: Partial<ScenarioDescriptor> = {}): ScenarioDescriptor {
  return {
    id: slug,
    slug,
    title,
    description: "",
    fidelity: "synthetic_image",
    default_controller: "contour_closed_loop",
    ...extra,
  } as ScenarioDescriptor;
}

const ALL = [
  sc("e10_x", "E10: Later", { experiment: "E10" }),
  sc("e4_follow", "E4: Contour Follow", {
    experiment: "E4",
    experiment_title: "Wrist camera following a contour",
    tags: ["wrist camera", "closed loop"],
    goal: "Follow the kidney edge",
  }),
  sc("e1_line", "E1: External LSD Line Guidance", { experiment: "E1", tags: ["external camera", "open loop"] }),
  sc("e4_open", "E4: Open-Loop Baseline", { experiment: "E4", tags: ["wrist camera", "open loop"] }),
  sc("e2_old", "E2: Old server row"),
];

describe("groupScenarios", () => {
  it("orders groups naturally and uses the server's family title", () => {
    const groups = groupScenarios(ALL);
    expect(groups.map((g) => g.experiment)).toEqual(["E1", "E2", "E4", "E10"]);
    expect(groups[2]!.heading).toBe("E4 · Wrist camera following a contour");
    expect(groups[1]!.heading).toBe("E2");
    expect(flatOrder(groups)).toEqual(["e1_line", "e2_old", "e4_follow", "e4_open", "e10_x"]);
  });
});

describe("filterScenarios", () => {
  it("needs every word, in any field, ignoring case", () => {
    expect(filterScenarios(ALL, "open LOOP").map((s) => s.slug)).toEqual(["e1_line", "e4_open"]);
    expect(filterScenarios(ALL, "wrist open").map((s) => s.slug)).toEqual(["e4_open"]);
    expect(filterScenarios(ALL, "kidney").map((s) => s.slug)).toEqual(["e4_follow"]);
    expect(filterScenarios(ALL, "  ")).toHaveLength(ALL.length);
  });
});

describe("moveHighlight", () => {
  it("clamps at the ends and starts at the first row", () => {
    const order = ["a", "b", "c"];
    expect(moveHighlight(order, "b", 1)).toBe("c");
    expect(moveHighlight(order, "c", 1)).toBe("c");
    expect(moveHighlight(order, "a", -1)).toBe("a");
    expect(moveHighlight(order, "gone", 1)).toBe("a");
    expect(moveHighlight([], "a", 1)).toBeNull();
  });
});

it("drops the experiment prefix from titles", () => {
  expect(shortTitle(ALL[1]!)).toBe("Contour Follow");
});

describe("scenarioBucket & filterByBucket", () => {
  it("separates regression/sanity presets from curated experiments", () => {
    expect(scenarioBucket(sc("e0_pbvs_converge", "E0"))).toBe("suite");
    expect(scenarioBucket(sc("e2_unknown_contour_suite", "E2"))).toBe("suite");
    expect(scenarioBucket(sc("e4_open_loop_baseline", "E4"))).toBe("suite");
    expect(scenarioBucket(sc("e5_grazing_ray_guard", "E5"))).toBe("suite");
    expect(scenarioBucket(sc("e5_tilted_plane_laser", "E5"))).toBe("curated");
    expect(scenarioBucket(sc("g1_pose_reach_nominal", "G1"))).toBe("curated");

    const curated = filterByBucket(ALL, "curated");
    expect(curated.map((s) => s.slug)).toEqual(["e10_x", "e4_follow", "e4_open"]);
    const suite = filterByBucket(ALL, "suite");
    expect(suite.map((s) => s.slug)).toEqual(["e1_line", "e2_old"]);
    expect(filterByBucket(ALL, "all")).toHaveLength(ALL.length);
  });

  it("prefers backend category over slug heuristics when provided", () => {
    const customExp = { ...sc("e0_pbvs_converge", "E0"), category: "experiment" as const };
    const customSuite = { ...sc("e4_eye_in_hand_contour_follow", "E4"), category: "regression_suite" as const };
    expect(scenarioBucket(customExp)).toBe("curated");
    expect(scenarioBucket(customSuite)).toBe("suite");
  });
});
