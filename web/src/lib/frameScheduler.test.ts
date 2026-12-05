import { describe, expect, it } from "vitest";
import {
  FrameScheduler,
  snapToCapture,
  type Camera,
  type FrameKey,
} from "./frameScheduler";

interface TestFrame {
  run_id: string;
  camera: Camera;
  step_index: number;
}

/** A fake server: every request is held until the test resolves it. */
function harness(opts: { cacheSize?: number } = {}) {
  const requests: { key: FrameKey; resolve: () => void; reject: () => void }[] = [];
  const shown: TestFrame[] = [];
  const pendingLog: boolean[] = [];
  let inFlight = 0;
  let maxInFlight = 0;
  const sched = new FrameScheduler<TestFrame>({
    cacheSize: opts.cacheSize,
    fetchFrame: (key) =>
      new Promise<TestFrame>((resolve, reject) => {
        inFlight++;
        maxInFlight = Math.max(maxInFlight, inFlight);
        requests.push({
          key,
          resolve: () => {
            inFlight--;
            resolve({ run_id: key.runId, camera: key.camera, step_index: key.step });
          },
          reject: () => {
            inFlight--;
            reject(new Error("boom"));
          },
        });
      }),
    onFrame: (f) => shown.push(f),
    onPending: (p) => pendingLog.push(p),
  });
  /** Resolve the oldest outstanding request and let promise callbacks run. */
  const settle = async (i = 0) => {
    const r = requests.splice(i, 1)[0]!;
    r.resolve();
    await Promise.resolve();
    await Promise.resolve();
  };
  return { sched, requests, shown, pendingLog, settle, maxInFlight: () => maxInFlight };
}

const key = (step: number, camera: Camera = "eih", runId = "r1"): FrameKey => ({
  runId,
  camera,
  step,
});

describe("snapToCapture", () => {
  it("snaps down to a multiple of the stride", () => {
    expect(snapToCapture(0, 5)).toBe(0);
    expect(snapToCapture(4, 5)).toBe(0);
    expect(snapToCapture(5, 5)).toBe(5);
    expect(snapToCapture(23, 5)).toBe(20);
  });
  it("treats a missing or invalid stride as 1", () => {
    expect(snapToCapture(7, undefined)).toBe(7);
    expect(snapToCapture(7, 0)).toBe(7);
  });
});

describe("FrameScheduler coalescing", () => {
  it("never has more than one request in flight and ends on the last wanted step", async () => {
    const h = harness();
    for (let s = 0; s <= 10; s++) h.sched.want(key(s));
    expect(h.requests).toHaveLength(1);
    expect(h.requests[0]!.key.step).toBe(0);

    await h.settle(); // step 0 returns, shown, then step 10 requested
    expect(h.shown.map((f) => f.step_index)).toEqual([0]);
    expect(h.requests).toHaveLength(1);
    expect(h.requests[0]!.key.step).toBe(10);

    await h.settle();
    expect(h.shown.map((f) => f.step_index)).toEqual([0, 10]);
    expect(h.requests).toHaveLength(0);
    expect(h.maxInFlight()).toBe(1);
  });

  it("displays a response even though the wanted step moved on while it was in flight", async () => {
    const h = harness();
    h.sched.want(key(1));
    h.sched.want(key(2));
    await h.settle();
    expect(h.shown.map((f) => f.step_index)).toEqual([1]);
  });

  it("reports pending while a wanted request is outstanding and clears it afterwards", async () => {
    const h = harness();
    h.sched.want(key(3));
    expect(h.pendingLog).toEqual([true]);
    await h.settle();
    expect(h.pendingLog).toEqual([true, false]);
  });
});

describe("FrameScheduler camera switching", () => {
  it("never displays a frame from a camera other than the wanted one", async () => {
    const h = harness();
    h.sched.want(key(0, "eih"));
    h.sched.want(key(0, "ext")); // user switches camera while the eih request is in flight
    await h.settle(); // eih frame arrives: must be cached but not shown
    expect(h.shown).toEqual([]);
    expect(h.requests).toHaveLength(1);
    expect(h.requests[0]!.key.camera).toBe("ext");
    await h.settle();
    expect(h.shown.map((f) => f.camera)).toEqual(["ext"]);
  });

  it("does not show a cached frame of the old run after reset", async () => {
    const h = harness();
    h.sched.want(key(0, "eih", "old"));
    h.sched.reset();
    await h.settle(); // old response arrives after reset
    expect(h.shown).toEqual([]);
    expect(h.sched.cached).toBe(0);
  });
});

describe("FrameScheduler cache", () => {
  it("serves a cache hit without a request", async () => {
    const h = harness();
    h.sched.want(key(5));
    await h.settle();
    h.sched.want(key(10));
    await h.settle();
    expect(h.shown.map((f) => f.step_index)).toEqual([5, 10]);

    h.sched.want(key(5)); // seen before
    expect(h.requests).toHaveLength(0);
    expect(h.shown.map((f) => f.step_index)).toEqual([5, 10, 5]);
  });

  it("evicts the least recently used entry", async () => {
    const h = harness({ cacheSize: 2 });
    for (const s of [0, 1, 2]) {
      h.sched.want(key(s));
      await h.settle();
    }
    expect(h.sched.cached).toBe(2);
    h.sched.want(key(0)); // evicted -> must refetch
    expect(h.requests).toHaveLength(1);
  });

  it("prefetches the next capture step when idle, without displaying it", async () => {
    const h = harness();
    h.sched.want(key(0), key(5));
    await h.settle(); // wanted step 0 shown, then prefetch of 5 starts
    expect(h.shown.map((f) => f.step_index)).toEqual([0]);
    expect(h.requests.map((r) => r.key.step)).toEqual([5]);
    await h.settle();
    expect(h.shown.map((f) => f.step_index)).toEqual([0]); // still not shown

    h.sched.want(key(5), key(10)); // now a cache hit
    expect(h.shown.map((f) => f.step_index)).toEqual([0, 5]);
    expect(h.requests.map((r) => r.key.step)).toEqual([10]);
  });
});

describe("FrameScheduler errors", () => {
  it("recovers: a later want triggers a new request after a failure", async () => {
    const h = harness();
    h.sched.want(key(1));
    const r = h.requests.splice(0, 1)[0]!;
    r.reject();
    await Promise.resolve();
    await Promise.resolve();
    expect(h.pendingLog[h.pendingLog.length - 1]).toBe(false);
    h.sched.want(key(2));
    expect(h.requests).toHaveLength(1);
  });
});

describe("FrameScheduler display invalidation", () => {
  it("re-shows a cached frame after the display was cleared (camera switched back)", async () => {
    const h = harness();
    h.sched.want(key(0, "eih"));
    await h.settle();
    h.sched.want(key(0, "ext"));
    h.sched.invalidateDisplay();
    await h.settle();
    h.sched.invalidateDisplay();
    h.sched.want(key(0, "eih")); // cached
    expect(h.shown.map((f) => f.camera)).toEqual(["eih", "ext", "eih"]);
    expect(h.requests).toHaveLength(0);
  });
});
