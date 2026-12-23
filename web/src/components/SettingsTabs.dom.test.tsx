// @vitest-environment happy-dom
import { act } from "react";
import { type Root, createRoot } from "react-dom/client";
import { TooltipProvider } from "@vitavision/ui";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import type { ScenarioConfig, ScenarioDescriptor } from "../types/api";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { SetupTab } from "./SettingsTabs";

vi.mock("../api/client", () => ({ api: new Proxy({}, { get: () => () => new Promise(() => {}) }) }));

const slug = "e4_eye_in_hand_contour_follow";
let page: HTMLElement;
let root: Root;

beforeEach(async () => {
  vi.stubGlobal("IS_REACT_ACT_ENVIRONMENT", true);
  const scenario = { slug, id: slug, title: "Contour", fidelity: "synthetic_image" } as unknown as ScenarioDescriptor;
  useGuidanceStore.setState({ scenarios: [scenario], activeScenario: slug });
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
