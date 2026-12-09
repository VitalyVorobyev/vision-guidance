import { describe, expect, it } from "vitest";
import { percentile, pipelineMs, rateText, stackedSeries, summariseTiming } from "./stageTiming";

const step = (t: number, stage_wall_ms: Record<string, number> | null, sim_time_s = t) => ({
  sim_time_s,
  stage_wall_ms,
});

describe("stage timing", () => {
  it("takes nearest-rank percentiles", () => {
    const v = Array.from({ length: 20 }, (_, i) => i + 1);
    expect(percentile(v, 0.5)).toBe(10);
    expect(percentile(v, 0.95)).toBe(19);
    expect(percentile([], 0.5)).toBeNaN();
  });

  it("is null for a run without timing", () => {
    expect(summariseTiming([step(0, null), step(1, null)], 30)).toBeNull();
    expect(summariseTiming([{}], 30)).toBeNull();
  });

  it("summarises per stage over the steps that ran it, and the achievable rate", () => {
    const steps = [
      step(0, { render: 20, detect: 4, track: 1, control: 1 }),
      step(1, { control: 1 }), // no frame this step: control only
      step(2, { render: 20, track: 3, control: 1 }),
      step(3, { render: 20, track: 5, control: 2 }),
    ];
    const t = summariseTiming(steps, 30)!;
    expect(t.stages.map((s) => [s.stage, s.n])).toEqual([
      ["render", 3],
      ["detect", 1],
      ["track", 3],
      ["control", 4],
    ]);
    expect(t.stages.find((s) => s.stage === "control")!.p95).toBe(2);
    // Frame cost = perception + control on the steps that ran perception: 6, 4, 7.
    expect(t.pipeline).toMatchObject({ n: 3, p50Ms: 6, p95Ms: 7 });
    expect(t.pipeline!.hzPossible).toBeCloseTo(1000 / 7);
    expect(t.renderP95Ms).toBe(20);
    expect(rateText(t)).toBe("p95 7.0 ms → 143 Hz possible; camera 30 Hz");
  });

  it("makes no pipeline claim when render and perception are not split", () => {
    const t = summariseTiming([step(0, { capture: 9, control: 1 }), step(1, { control: 1 })], 20)!;
    expect(t.pipeline).toBeNull();
    expect(rateText(t)).toBeNull();
  });

  it("keeps a step without perception out of the frame cost", () => {
    expect(pipelineMs({ control: 1 })).toBeNull();
    expect(pipelineMs({ track: 2, control: 1 })).toBe(3);
  });

  it("stacks the groups bottom to top and skips the empty ones", () => {
    const s = stackedSeries([
      step(0, { render: 5, track: 2, control: 1 }, 0),
      step(1, { control: 1 }, 0.1),
    ]);
    expect(s.map((x) => x.name)).toEqual(["Control", "Perception", "Render (simulator)"]);
    expect(s[2]!.points.map((p) => p.y)).toEqual([8, 1]);
    expect(s[1]!.band!.lower).toEqual([1, 1]);
    expect(s[1]!.band!.upper).toEqual([3, 1]);
  });
});
