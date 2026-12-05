import { describe, expect, it } from "vitest";
import { PAUSE_MS, SLOW_FRAME_MS, SLOW_RUN_FRAMES, SlowFrameDetector, WARMUP_FRAMES } from "./frameRateGuard";

function feed(d: SlowFrameDetector, dtMs: number, n: number): (number | null)[] {
  return Array.from({ length: n }, () => d.push(dtMs));
}

describe("SlowFrameDetector", () => {
  it("never trips at 60 or 30 frames per second", () => {
    const d = new SlowFrameDetector();
    expect(feed(d, 16.7, 2000).every((r) => r === null)).toBe(true);
    expect(feed(d, 33.4, 2000).every((r) => r === null)).toBe(true);
  });

  it("trips after a sustained slow run and reports its mean frame time", () => {
    const d = new SlowFrameDetector();
    const out = feed(d, 50, WARMUP_FRAMES + SLOW_RUN_FRAMES);
    expect(out.slice(0, -1).every((r) => r === null)).toBe(true);
    expect(out[out.length - 1]).toBeCloseTo(50);
  });

  it("ignores the warm-up frames", () => {
    const d = new SlowFrameDetector();
    feed(d, 120, WARMUP_FRAMES);
    expect(feed(d, 16.7, 500).every((r) => r === null)).toBe(true);
  });

  it("is reset by a single fast frame", () => {
    const d = new SlowFrameDetector();
    feed(d, 16.7, WARMUP_FRAMES);
    for (let i = 0; i < 10; i++) {
      expect(feed(d, SLOW_FRAME_MS, SLOW_RUN_FRAMES - 1).every((r) => r === null)).toBe(true);
      expect(d.push(16.7)).toBeNull();
    }
  });

  it("does not count pauses (hidden tab) or nonsense as slow frames", () => {
    const d = new SlowFrameDetector();
    feed(d, 16.7, WARMUP_FRAMES);
    expect(feed(d, PAUSE_MS, 500).every((r) => r === null)).toBe(true);
    expect(feed(d, 5000, 500).every((r) => r === null)).toBe(true);
    expect([d.push(Number.NaN), d.push(0), d.push(-1)]).toEqual([null, null, null]);
  });
});
