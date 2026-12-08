import { beforeEach, describe, expect, it, vi } from "vitest";
import type { RunRequest, RunResponse } from "../types/api";

/** Run requests the test answers by hand, in any order. */
const pending: { req: RunRequest; resolve: (r: RunResponse) => void }[] = [];

vi.mock("../api/client", () => ({
  api: {
    run: (req: RunRequest) => new Promise<RunResponse>((resolve) => pending.push({ req, resolve })),
    // Frames are not under test: never answer.
    frame: () => new Promise(() => {}),
    stereoFrame: () => new Promise(() => {}),
  },
}));

const { useGuidanceStore } = await import("./useGuidanceStore");

function fakeRun(scenario: string): RunResponse {
  return {
    run_id: `run-${scenario}`,
    capture_stride_steps: 1,
    log: { scenario_id: scenario, steps: [] },
  } as unknown as RunResponse;
}

/** Answer the pending request for `scenario` and let the store's continuation run. */
async function answer(scenario: string) {
  const i = pending.findIndex((p) => p.req.scenario === scenario);
  pending.splice(i, 1)[0]!.resolve(fakeRun(scenario));
  await new Promise((r) => setTimeout(r, 0));
}

describe("run requests are latest-wins", () => {
  beforeEach(() => {
    pending.length = 0;
    useGuidanceStore.setState({ runData: null, running: false });
  });

  it("drops the default run's response when it lands after a newer pick", async () => {
    const { selectScenario } = useGuidanceStore.getState();
    selectScenario("e4_eye_in_hand_contour_follow");
    selectScenario("e1_external_line_open_loop");
    await answer("e1_external_line_open_loop");
    await answer("e4_eye_in_hand_contour_follow");
    const s = useGuidanceStore.getState();
    expect(s.activeScenario).toBe("e1_external_line_open_loop");
    expect(s.runData?.log.scenario_id).toBe("e1_external_line_open_loop");
    expect(s.running).toBe(false);
  });

  it("keeps the newer pick loading while a stale response lands first", async () => {
    const { selectScenario } = useGuidanceStore.getState();
    selectScenario("e4_eye_in_hand_contour_follow");
    selectScenario("e1_external_line_open_loop");
    await answer("e4_eye_in_hand_contour_follow");
    let s = useGuidanceStore.getState();
    expect(s.runData).toBeNull();
    expect(s.running).toBe(true);
    await answer("e1_external_line_open_loop");
    s = useGuidanceStore.getState();
    expect(s.runData?.log.scenario_id).toBe("e1_external_line_open_loop");
    expect(s.running).toBe(false);
  });
});
