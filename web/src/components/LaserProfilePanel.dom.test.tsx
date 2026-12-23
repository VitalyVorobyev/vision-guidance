// @vitest-environment happy-dom
import { act } from "react";
import { type Root, createRoot } from "react-dom/client";
import { TooltipProvider } from "@vitavision/ui";
import { afterEach, beforeEach, expect, it } from "vitest";
import { profileView } from "../lib/laserProfile";
import type { StepRecord } from "../types/api";
import { LaserProfilePanel } from "./TimelineDock";

(globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;

/**
 * A groove 3 mm deep along x, on a surface that is tilted by 30 degrees about y. The light sheet
 * leans by 35 degrees, so the bottom is lit further along y.
 */
const tilt = Math.PI / 6;
const lean = Math.tan((35 * Math.PI) / 180);
const along = [Math.cos(tilt), 0, -Math.sin(tilt)];
const normal: [number, number, number] = [Math.sin(tilt), 0, Math.cos(tilt)];
const profile = Array.from({ length: 21 }, (_, i): [number, number, number] => {
  const v = (i - 10) * 0.002;
  const depth = Math.max(0, 0.003 - Math.abs(v));
  const at = (k: 0 | 1 | 2) => along[k]! * v - normal[k] * depth + (k === 1 ? lean * depth : 0);
  return [at(0), at(1), at(2)];
});
const step = (estimated?: [number, number, number]) =>
  ({
    profile_3d_world_m: profile,
    estimated_normal_world: estimated,
    assumed_world_se3_cam: { rotation: [1, 0, 0, 0], translation: [0.17, 0, 0.3] },
  }) as unknown as StepRecord;

let root: Root;
let page: HTMLElement;
const show = (s: StepRecord | undefined) =>
  act(async () =>
    root.render(
      <TooltipProvider>
        <LaserProfilePanel step={s} mode="profile" onModeChange={() => {}} />
      </TooltipProvider>,
    ),
  );

beforeEach(() => {
  page = document.body.appendChild(document.createElement("div"));
  root = createRoot(page);
});
afterEach(async () => {
  await act(async () => root.unmount());
  page.remove();
});

it("states the depth when the normal is measured", async () => {
  await show(step(normal));
  expect(page.textContent).toContain("depth 3.00 mm");
  expect(page.textContent).not.toContain("not known");
});

it("says that the surface direction is not known, and still draws the profile", async () => {
  // The second normal runs along the lit line and gives no direction across it.
  for (const s of [step(), step([along[0]!, 0, along[2]!])]) {
    await show(s);
    expect(page.textContent).toContain("surface direction not known yet");
    expect(page.textContent).not.toContain("depth");
    expect(page.querySelector("polyline")?.getAttribute("points")?.split(" ")).toHaveLength(21);
    // Within the light sheet the bottom is 3 mm / cos(35 degrees) from the lit line.
    const view = profileView(s)!;
    expect(view.minIdx).toBe(10);
    expect(view.coords[10]!.zMm).toBeCloseTo(-3 / Math.cos((35 * Math.PI) / 180), 6);
  }
});

it("draws nothing without a profile", async () => {
  await show(undefined);
  expect(page.textContent).toContain("No laser profile");
});
