// @vitest-environment happy-dom
import { act } from "react";
import { type Root, createRoot } from "react-dom/client";
import { TooltipProvider } from "@vitavision/ui";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { ApiRequestError } from "../lib/apiError";
import type { L1SceneInspection, L4SceneInspection, RunResponse } from "../types/api";

/** Run requests, answered by hand. */
interface Pending {
  signal: AbortSignal | undefined;
  resolve: (r: RunResponse) => void;
  reject: (e: unknown) => void;
}
const labRuns: Pending[] = [];
const studioRuns: Pending[] = [];
/** The abort signal is the last argument of a run request. */
const ask =
  (queue: Pending[]) =>
  (...args: unknown[]) =>
    new Promise<RunResponse>((resolve, reject) => {
      const signal = args.find((a): a is AbortSignal => a instanceof AbortSignal);
      queue.push({ signal, resolve, reject });
    });

const image = { split: "heldout", family: "glare", width: 640, height: 480 } as const;
const corners: [number, number][] = [[0, 0], [9, 0], [9, 9], [0, 9]];
const l1Scene = {
  ...image,
  scene_id: "l1",
  text_prompt: "part",
  operator_click_px: [1, 1],
  png_base64: "",
  true_boundary_px: corners,
  methods: [
    {
      method: "sam2_click",
      prior_source: "mask",
      model_version: "1",
      operator_input: "click",
      status: "success",
      rust_wall_ms: 1,
      coarse_boundary_px: corners,
      refined_boundary_px: corners,
      proposal: {},
    },
  ],
} as unknown as L1SceneInspection;
const l4Scene = {
  ...image,
  scene_id: "l4",
  reference_keypoints_px: corners,
  true_keypoints_px: corners,
  true_outer_boundary_px: corners,
  methods: [
    {
      method: "dinov3_vits16_interm",
      model_version: "1",
      wrong_feature_pct: 0,
      rust_wall_ms: 1,
      coarse_keypoints_px: corners,
      snapped_keypoints_px: corners,
      snapped_keypoints_table_mm: corners,
      per_keypoint_err_mm: [0, 0, 0, 0],
    },
  ],
} as unknown as L4SceneInspection;

vi.mock("../api/client", () => ({
  api: {
    mlStatus: () => Promise.reject(new Error("not running")),
    learnedStudies: async () => [],
    learnedScene: async () => l1Scene,
    l4Catalog: () => new Promise(() => {}),
    l4Scene: async () => l4Scene,
    l4ImageUrl: () => "image.png",
    runLearnedGuidance: ask(labRuns),
    runL4Guidance: ask(labRuns),
    run: ask(studioRuns),
    frame: () => new Promise(() => {}),
    stereoFrame: () => new Promise(() => {}),
  },
}));

const { useGuidanceStore } = await import("../store/useGuidanceStore");
const { VisionLabPanel } = await import("./VisionLabPanel");
const { L4VariantTransferView } = await import("./L4VariantTransferView");

(globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;

const store = () => useGuidanceStore.getState();
const run = (scenario: string) =>
  ({ run_id: scenario, capture_stride_steps: 1, log: { scenario_id: scenario, steps: [] } }) as unknown as RunResponse;

let root: Root;
let page: HTMLElement;
beforeEach(() => {
  labRuns.length = studioRuns.length = 0;
  useGuidanceStore.setState({ running: false, error: null, runData: null, workspaceTab: "vision" });
  page = document.body.appendChild(document.createElement("div"));
  root = createRoot(page);
});
afterEach(async () => {
  await act(async () => root.unmount());
  page.remove();
});

describe.each([
  ["Follow in Studio", VisionLabPanel],
  ["Run G6 in Studio", L4VariantTransferView],
])("%s", (name, Panel) => {
  const press = async () => {
    const button = [...page.querySelectorAll("button")].find((b) => b.textContent?.trim() === name)!;
    await act(async () => button.click());
  };
  const start = async () => {
    await act(async () => root.render(<TooltipProvider><Panel /></TooltipProvider>));
    await press();
    expect(labRuns).toHaveLength(1);
  };

  it("does not replace a run that was started after it", async () => {
    await start();
    act(() => store().selectScenario("g8_static_guide"));
    await act(async () => labRuns[0]!.resolve(run("from_the_lab")));
    expect(studioRuns[0]!.signal!.aborted).toBe(false);
    expect(store()).toMatchObject({ running: true, runData: null, activeScenario: "g8_static_guide" });
    expect(labRuns[0]!.signal!.aborted).toBe(true);
    await act(async () => studioRuns[0]!.resolve(run("g8_static_guide")));
    expect(store().runData?.run_id).toBe("g8_static_guide");
  });

  it("shows its run in the Studio, or the reason in the Lab", async () => {
    await start();
    expect(store().running).toBe(true);
    await act(async () => labRuns[0]!.reject(new ApiRequestError(400, ["no such scene"])));
    expect(page.textContent).toContain("no such scene");
    expect(store()).toMatchObject({ running: false, error: null });
    await press();
    await act(async () => labRuns[1]!.resolve(run("from_the_lab")));
    expect(store()).toMatchObject({ running: false, workspaceTab: "studio" });
    expect(store().runData?.run_id).toBe("from_the_lab");
  });

  it("says in the Studio why it failed when the user has gone there", async () => {
    await start();
    act(() => store().setWorkspaceTab("studio"));
    await act(async () => labRuns[0]!.reject(new ApiRequestError(400, ["no such scene"])));
    expect(store()).toMatchObject({ running: false, error: { source: "studio", messages: ["no such scene"] } });
  });
});
