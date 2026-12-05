/**
 * Latest-wins frame request scheduler. Pure TypeScript, no React, no network:
 * the caller injects `fetchFrame`, so the whole policy is unit-testable.
 *
 * Policy
 *  - At most one request is in flight.
 *  - Whatever frame arrives is cached; it is displayed if (and only if) it is for the
 *    run and camera currently wanted. A frame for a *different step* of the wanted
 *    camera is still displayed (it is better than the stale one), then the scheduler
 *    immediately requests the step that is wanted now.
 *  - A frame for another camera or run is cached but never displayed.
 *  - Requested steps are snapped to capture steps, so identical images are not re-fetched.
 *  - Small LRU cache keyed (run, camera, step). While idle, the next capture step is
 *    prefetched into the cache.
 */

export type Camera = "eih" | "ext";

export interface FrameKey {
  runId: string;
  camera: Camera;
  /** Snapped capture step that was requested (not necessarily the frame's own step). */
  step: number;
}

export interface SchedulerOptions<F extends { camera: Camera; run_id: string }> {
  fetchFrame: (key: FrameKey) => Promise<F>;
  /** Called with a frame that should be shown now. */
  onFrame: (frame: F, key: FrameKey) => void;
  /** Called when "a request is in flight for something the user wants to see" changes. */
  onPending?: ((pending: boolean) => void) | undefined;
  onError?: ((error: unknown, key: FrameKey) => void) | undefined;
  cacheSize?: number | undefined;
}

/** Snap a sim step to the most recent capture step (captures happen at multiples of the stride). */
export function snapToCapture(step: number, strideSteps: number | undefined): number {
  const stride = strideSteps && strideSteps >= 1 ? Math.floor(strideSteps) : 1;
  const s = Math.max(0, Math.floor(step));
  return Math.floor(s / stride) * stride;
}

export const keyString = (k: FrameKey) => `${k.runId}|${k.camera}|${k.step}`;

export class FrameScheduler<F extends { camera: Camera; run_id: string }> {
  private readonly opts: SchedulerOptions<F>;
  private readonly cacheSize: number;
  private cache = new Map<string, F>();
  private wanted: FrameKey | null = null;
  private prefetchKey: FrameKey | null = null;
  private inFlight: FrameKey | null = null;
  private displayedKey: string | null = null;
  private pending = false;
  /** Bumped by reset() so late responses from before the reset are ignored. */
  private epoch = 0;

  constructor(opts: SchedulerOptions<F>) {
    this.opts = opts;
    this.cacheSize = opts.cacheSize ?? 48;
  }

  /** Declare what the user wants to see now. Cheap to call on every tick. */
  want(key: FrameKey, prefetch?: FrameKey | null): void {
    this.wanted = key;
    this.prefetchKey = prefetch ?? null;
    this.pump();
  }

  /** Forget everything (new run, or teardown). In-flight responses are discarded. */
  reset(): void {
    this.epoch++;
    this.cache.clear();
    this.wanted = null;
    this.prefetchKey = null;
    this.inFlight = null;
    this.displayedKey = null;
    this.setPending(false);
  }

  /** Forget which frame is on screen (call after clearing the display) so it can be re-shown. Follow with want(). */
  invalidateDisplay(): void {
    this.displayedKey = null;
  }

  /** Test/diagnostic access. */
  get cached(): number {
    return this.cache.size;
  }

  private setPending(p: boolean) {
    if (p !== this.pending) {
      this.pending = p;
      this.opts.onPending?.(p);
    }
  }

  private cacheGet(key: FrameKey): F | undefined {
    const ks = keyString(key);
    const hit = this.cache.get(ks);
    if (hit) {
      this.cache.delete(ks);
      this.cache.set(ks, hit); // refresh recency
    }
    return hit;
  }

  private cachePut(key: FrameKey, frame: F) {
    const ks = keyString(key);
    this.cache.delete(ks);
    this.cache.set(ks, frame);
    while (this.cache.size > this.cacheSize) {
      const oldest = this.cache.keys().next().value;
      if (oldest === undefined) break;
      this.cache.delete(oldest);
    }
  }

  private show(frame: F, key: FrameKey) {
    const ks = keyString(key);
    if (this.displayedKey === ks) return;
    this.displayedKey = ks;
    this.opts.onFrame(frame, key);
  }

  private pump(): void {
    if (this.inFlight) return; // one request at a time; the response handler re-pumps.
    const want = this.wanted;
    if (want) {
      const hit = this.cacheGet(want);
      if (hit) {
        this.show(hit, want);
        this.setPending(false);
      } else {
        this.start(want, false);
        return;
      }
    }
    // Idle: warm the cache with the next capture step.
    const pre = this.prefetchKey;
    if (pre && !this.cache.has(keyString(pre))) {
      this.start(pre, true);
    }
  }

  private start(key: FrameKey, isPrefetch: boolean) {
    const epoch = this.epoch;
    this.inFlight = key;
    // Prefetching is silent: it must not light the "loading" indicator.
    this.setPending(!isPrefetch);
    this.opts.fetchFrame(key).then(
      (frame) => {
        if (epoch !== this.epoch) return;
        this.inFlight = null;
        this.cachePut(key, frame);
        const w = this.wanted;
        if (!isPrefetch && w && frame.camera === w.camera && frame.run_id === w.runId) {
          this.show(frame, key);
        }
        this.finish();
      },
      (err) => {
        if (epoch !== this.epoch) return;
        this.inFlight = null;
        this.opts.onError?.(err, key);
        // Do not auto-retry the same key (would hot-loop on a dead server); the next
        // want() with a different key, or the same key again, will try again.
        this.setPending(false);
        const w = this.wanted;
        if (w && keyString(w) !== keyString(key)) this.pump();
      },
    );
  }

  private finish() {
    this.setPending(false);
    this.pump();
  }
}
