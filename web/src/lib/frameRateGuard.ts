/**
 * Detects a view that cannot draw the robot's link meshes at an interactive rate (typically
 * software WebGL: no GPU). A slow view starves the main thread, and the camera images then
 * fall behind the playhead, so the 3D view goes back to the primitive arm.
 */

/** A frame at or above this is slow: under 25 frames per second. */
export const SLOW_FRAME_MS = 40;
/** A gap this long is a pause (hidden tab, breakpoint, a blocking load), not a slow frame. */
export const PAUSE_MS = 250;
/** Frames ignored after the meshes appear: geometry upload and shader compilation. */
export const WARMUP_FRAMES = 30;
/** Consecutive slow frames (about two seconds) before the view is declared too slow. */
export const SLOW_RUN_FRAMES = 45;

/** Feed it every frame's duration; it reports when slowness has been sustained. */
export class SlowFrameDetector {
  #seen = 0;
  #run = 0;
  #runMs = 0;

  /**
   * Record a frame that took `dtMs`. Returns the mean frame time of the slow run once
   * `SLOW_RUN_FRAMES` consecutive slow frames have been seen, otherwise null.
   */
  push(dtMs: number): number | null {
    if (!Number.isFinite(dtMs) || dtMs <= 0 || dtMs >= PAUSE_MS) return null; // a pause proves nothing
    this.#seen += 1;
    if (this.#seen <= WARMUP_FRAMES) return null;
    if (dtMs < SLOW_FRAME_MS) {
      this.#run = 0;
      this.#runMs = 0;
      return null;
    }
    this.#run += 1;
    this.#runMs += dtMs;
    return this.#run >= SLOW_RUN_FRAMES ? this.#runMs / this.#run : null;
  }
}
