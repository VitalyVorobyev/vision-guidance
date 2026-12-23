// @vitest-environment happy-dom
import { act } from "react";
import { type Root, createRoot } from "react-dom/client";
import { TooltipProvider } from "@vitavision/ui";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import scenarioList from "../types/__fixtures__/scenarioList";
import type { ScenarioConfig, ScenarioDescriptor } from "../types/api";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { SetupTab } from "./SettingsTabs";

vi.mock("../api/client", () => ({ api: new Proxy({}, { get: () => () => new Promise(() => {}) }) }));

const slug = "e4_eye_in_hand_contour_follow";
let page: HTMLElement;
let root: Root;

beforeEach(async () => {
  vi.stubGlobal("IS_REACT_ACT_ENVIRONMENT", true);
  useGuidanceStore.setState({ scenarios: scenarioList, activeScenario: slug, changes: {}, activeCustomConfig: null });
  page = document.body.appendChild(document.createElement("div"));
  root = createRoot(page);
  await act(async () =>
    root.render(
      <TooltipProvider>
        <SetupTab />
      </TooltipProvider>,
    ),
  );
});
afterEach(async () => {
  await act(async () => root.unmount());
  page.remove();
});

const sliders = () => [...page.querySelectorAll('[role="slider"]')];
const off = (e: Element) => e.hasAttribute("data-disabled");
const button = (name: string) => [...page.querySelectorAll("button")].find((b) => b.textContent === name);

it("disables the settings that a run with its own configuration ignores, says why, and gives the way back", async () => {
  expect(sliders().length).toBeGreaterThan(4);
  expect(sliders().some(off)).toBe(false);
  expect(page.querySelector("fieldset[disabled]")).toBeNull();

  const activeCustomConfig = { id: slug, seed: 1 } as ScenarioConfig;
  await act(async () => useGuidanceStore.setState({ activeCustomConfig }));
  expect(sliders().every(off)).toBe(true);
  const groups = [...page.querySelectorAll("fieldset")];
  expect(groups).toHaveLength(2);
  for (const group of groups) {
    expect(group.disabled).toBe(true);
    expect(page.querySelector(`#${group.getAttribute("aria-describedby")}`)?.textContent).toContain("no effect");
  }

  const { scenarios } = useGuidanceStore.getState();
  await act(async () => useGuidanceStore.setState({ scenarios: [] }));
  expect(button("Run the scenario with its settings")).toBeUndefined();
  expect(page.textContent).toContain("Choose a scenario to use them.");
  await act(async () => useGuidanceStore.setState({ scenarios }));

  await act(async () => button("Run the scenario with its settings")!.click());
  expect(sliders().some(off)).toBe(false);
  expect(useGuidanceStore.getState().activeCustomConfig).toBeNull();
});

it("shows the values of the scenario, marks a changed one, and gives the way back", async () => {
  expect(page.textContent).toContain("4.5 mm");
  expect(page.textContent).not.toContain("differ");
  await act(async () => useGuidanceStore.getState().changeSettings({ disturbance_mm: 9, seed: 7 }));
  expect(page.textContent).toContain("2 settings differ from the scenario.");
  expect(page.textContent).toContain("Changed. Scenario: 4.5 mm");
  expect(page.textContent).toContain("Changed. Scenario: 401");
  await act(async () => (page.querySelector('[aria-label="Undo the change of Step shift ΔY"]') as HTMLElement).click());
  expect(document.activeElement?.getAttribute("aria-label")).toBe("Step shift ΔY (mm)");
  expect(page.textContent).toContain("1 setting differs from the scenario.");
  await act(async () => button("Undo all")!.click());
  expect(document.activeElement).not.toBe(document.body);
  expect(useGuidanceStore.getState().changes).toEqual({});
  expect(page.textContent).not.toContain("Changed.");
  const sliders = [...document.querySelectorAll("[role=slider]")];
  expect(sliders.map((e) => e.getAttribute("aria-label"))).toContain("Transport delay (ms)");
  expect(sliders.filter((e) => !e.getAttribute("aria-label"))).toEqual([]);
});

it("leaves the way back open to a value outside the usual range", async () => {
  const own: ScenarioDescriptor = scenarioList.find((d) => d.slug === slug)!;
  const scenarios = [{ ...own, settings: { ...own.settings, delay_ms: 180, part_tilt_deg: [20, 0] as [number, number] } }];
  await act(async () => useGuidanceStore.setState({ scenarios }));
  const limit = (name: string) => page.querySelector(`[role="slider"][aria-label="${name}"]`)?.getAttribute("aria-valuemax");
  expect(limit("Transport delay (ms)")).toBe("180");
  await act(async () => useGuidanceStore.getState().changeSettings({ delay_ms: 100, part_tilt_deg: [0, 0] }));
  expect(limit("Transport delay (ms)")).toBe("180");
  expect(limit("Part roll (°)")).toBe("20");
  expect(limit("Part pitch (°)")).toBe("15");
});

it("says how the part of a scenario moves that no step describes", async () => {
  const drifting = scenarioList.find((d) => d.settings.motion && d.settings.disturbance_mm == null && d.slug.startsWith("e3_"))!;
  await act(async () => useGuidanceStore.setState({ activeScenario: drifting.slug }));
  expect(page.textContent).toContain(`${drifting.settings.motion}. A step shift replaces this motion.`);
  expect(page.textContent).toContain("of the scenario");
});
