import { describe, expect, it } from "vitest";
import type { ScenarioDescriptor } from "../types/api";
import scenarioList from "../types/__fixtures__/scenarioList";
import {
  FEATURED,
  filterScenarios,
  flatOrder,
  groupScenarios,
  moveHighlight,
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
  sc("e10_x", "Later", { experiment: "E10" }),
  sc("e4_follow", "Contour Follow", {
    experiment: "E4",
    experiment_title: "Wrist camera following a contour",
    tags: ["wrist camera", "closed loop"],
    goal: "Follow the kidney edge",
  }),
  sc("e1_line", "External LSD Line Guidance", { experiment: "E1", tags: ["external camera", "open loop"] }),
  sc("e4_open", "Open-Loop Baseline", { experiment: "E4", tags: ["wrist camera", "open loop"] }),
  sc("e2_old", "Old server row"),
];

describe("groupScenarios", () => {
  it("orders groups naturally and uses the server's family title", () => {
    const groups = groupScenarios(ALL);
    expect(groups.map((g) => g.key)).toEqual(["E1", "E2", "E4", "E10"]);
    expect(groups[2]!.heading).toBe("Wrist camera following a contour");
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

it("puts the featured runs first, and once only", () => {
  const groups = groupScenarios(scenarioList);
  expect(groups[0]!.items.map((s) => s.slug)).toEqual(FEATURED);
  expect(groups[0]!.items.every((s) => s.category === "showcase" && !s.known_failure)).toBe(true);
  expect(flatOrder(groups)).toHaveLength(scenarioList.length);
  expect(new Set(flatOrder(groups)).size).toBe(scenarioList.length);
});
