import { describe, expect, it } from "vitest";
import type { LiveStepEvent, RunResponse, StageWallMs } from "../types/api";
import { appendSteps, budgetBar, dominantStage, formatRtf, initialLiveStats, onStart, reduceStep } from "./liveRun";

function step(
  i: number,
  stages: StageWallMs | null,
  live: Partial<LiveStepEvent["live"]> = {},
): LiveStepEvent {
  const pipeline = stages ? (stages.understand ?? 0) + (stages.detect ?? 0) + (stages.track ?? 0) + (stages.control ?? 0) : null;
  const hasPerception = stages != null && (stages.understand != null || stages.detect != null || stages.track != null);
  return {
    record: { step: i, sim_time_s: i * 0.01, stage_wall_ms: stages } as LiveStepEvent["record"],
    link_keyframe: [[i, 0, 0]],
    link_sample: [i],
    live: {
      rtf: 1,
      lag_ms: 0,
      camera_period_ms: 33.3,
      pipeline_ms: hasPerception ? pipeline : null,
      render_ms: stages?.render ?? null,
      over_budget: hasPerception && (pipeline ?? 0) > 33.3,
      encode_total_ms: 0,
      ...live,
    },
  };
}

const started = onStart(initialLiveStats("live-1"), { n_steps: 100, camera_period_ms: 33.3 });

describe("reduceStep", () => {
  it("starts in the connecting state and runs after start", () => {
    expect(initialLiveStats("live-1").status).toBe("connecting");
    expect(started).toMatchObject({ status: "running", nSteps: 100, cameraPeriodMs: 33.3 });
  });

  it("counts steps, over-budget perception steps and tracks the worst one with its stage", () => {
    const events = [
      step(0, { render: 70, detect: 80, control: 0.1 }, { rtf: 0.06, lag_ms: 150 }), // cold start
      step(1, { control: 0.1 }), // control only: no perception, not budgeted
      step(2, { render: 3, track: 3, control: 0.1 }, { rtf: 0.9 }),
      step(3, { render: 3, understand: 40, control: 0.1 }), // another stall, smaller than the first
    ];
    const s = events.reduce(reduceStep, started);
    expect(s.steps).toBe(4);
    expect(s.perceptionSteps).toBe(3);
    expect(s.overBudget).toBe(2);
    expect(s.worst).toMatchObject({ step: 0, stage: "detect" });
    expect(s.worst!.ms).toBeCloseTo(80.1);
    expect(s.rtf).toBe(1); // the latest event's factor
  });

  it("keeps the last perception step for the bar, not a control-only step after it", () => {
    const s = [step(0, { render: 4, track: 3, control: 0.1 }), step(1, { control: 0.1 })].reduce(reduceStep, started);
    expect(s.last).toMatchObject({ step: 0, renderMs: 4, over: false });
    expect(s.last!.pipelineMs).toBeCloseTo(3.1);
  });

  it("follows an unsplit runner through its capture block", () => {
    const s = reduceStep(started, step(0, { capture: 12, control: 0.2 }));
    expect(s.worst).toBeNull();
    expect(s.overBudget).toBe(0);
    expect(s.last).toMatchObject({ pipelineMs: null, captureMs: 12 });
  });

  it("picks the dominant stage", () => {
    expect(dominantStage({ understand: 70, detect: 2, track: 1, control: 0.1 })).toBe("understand");
    expect(dominantStage({ control: 0.3 })).toBe("control");
    expect(dominantStage(null)).toBe("track");
  });
});

describe("budgetBar", () => {
  it("draws the pipeline against the camera period, render muted after it", () => {
    const b = budgetBar({ step: 0, pipelineMs: 16.65, renderMs: 10, captureMs: null, over: false }, 33.3);
    expect(b.spanMs).toBeCloseTo(66.6);
    expect(b.periodPct).toBeCloseTo(50);
    expect(b.pipelinePct).toBeCloseTo(25, 0);
    expect(b.simulatorPct).toBeCloseTo(15, 0);
    expect(b.over).toBe(false);
  });

  it("widens the span for a stall so the segments never overflow", () => {
    const b = budgetBar({ step: 0, pipelineMs: 80, renderMs: 70, captureMs: null, over: true }, 33.3);
    expect(b.pipelinePct + b.simulatorPct).toBeCloseTo(100);
    expect(b.periodPct).toBeLessThan(25);
    expect(b.over).toBe(true);
  });

  it("is empty before the first perception step", () => {
    expect(budgetBar(null, 33.3)).toMatchObject({ pipelinePct: 0, simulatorPct: 0, over: false });
  });
});

describe("appendSteps", () => {
  const skeleton = {
    run_id: "live-1",
    log: { steps: [] as LiveStepEvent["record"][] },
    link_keyframes: [] as [number, number, number][][],
    link_frames: { robot_id: "ur5e", dt: 0.01, frames: ["world"], samples: [] as number[][] },
  } as unknown as RunResponse;

  it("grows the log, the arm key frames and the link poses together, without mutating", () => {
    const a = appendSteps(skeleton, [step(0, null), step(1, null)]);
    const b = appendSteps(a, [step(2, null)]);
    expect(skeleton.log.steps).toHaveLength(0);
    expect(b.log.steps.map((s) => s.step)).toEqual([0, 1, 2]);
    expect(b.link_keyframes).toHaveLength(3);
    expect(b.link_frames!.samples).toEqual([[0], [1], [2]]);
    expect(appendSteps(b, [])).toBe(b);
  });
});

describe("formatRtf", () => {
  it("shows two decimals and a times sign", () => {
    expect(formatRtf(1)).toBe("1.00×");
    expect(formatRtf(0.874)).toBe("0.87×");
  });
});
