import { describe, expect, it } from "vitest";
import type { ScenarioDescriptor } from "../types/api";
import {
  filterScenarios,
  flatOrder,
  groupScenarios,
  moveHighlight,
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

describe("G7 object following", () => {
  it("comes right after G1 with its family title, and its titles lose the prefix", () => {
    const g7 = sc("g7_dome_conveyor_wobble", "G7: Follow a Moving Dome Fixture", {
      experiment: "G7",
      experiment_title: "Following a moving 3D workpiece",
      tags: ["wrist camera", "3D object", "moving part"],
    });
    const g1 = sc("g1_pose_reach_nominal", "G1: Pose Reach — Nominal", { experiment: "G1" });
    const groups = groupScenarios([g7, ...ALL, g1]);
    expect(groups.map((g) => g.experiment)).toEqual(["E1", "E2", "E4", "E10", "G1", "G7"]);
    expect(groups[5]!.heading).toBe("G7 · Following a moving 3D workpiece");
    expect(shortTitle(g7)).toBe("Follow a Moving Dome Fixture");
    expect(filterScenarios([g7, g1], "3d object").map((s) => s.slug)).toEqual(["g7_dome_conveyor_wobble"]);
  });
});

it("drops the experiment prefix from titles", () => {
  expect(shortTitle(ALL[1]!)).toBe("Contour Follow");
});
