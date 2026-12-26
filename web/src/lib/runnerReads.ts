/**
 * Which settings of a configuration its runner reads (`crates/vg-eval`). The Editor hides the
 * others: changing them would change nothing. Whether a value is allowed is the server's decision.
 * It refuses a noise that is not read and not at its default, so that one stays on the page.
 */

import type { ControllerMode, ScenarioConfig, StereoRigMode } from "../types/api";
import { configFamily, controllerOf, fidelityOf, taskOf } from "./runFamily";

export interface RunnerReads {
  /** `timing.pixel_noise_std_px`: noise on projected features, only where no image is rendered. */
  pixelNoise: boolean;
  /** An image is rendered: `render`, `render_occlusion_window`. */
  image: boolean;
  /** `render.noise_std_dn`; the photometric model has its own sensor noise. */
  readoutNoise: boolean;
  /** `render.fg_dn`. */
  partAlbedo: boolean;
  /** `render.fg_texture_amp_dn`, `render.bg_texture_amp_dn`. */
  textures: boolean;
  /** `calibration_mismatch.eih_*`: nothing in a static-camera run uses the wrist camera. */
  handEyeError: boolean;
  /** Shape, height and tilt of a contour run's part; without images it is a flat straight edge. */
  contourPart: boolean;
  /** `initial_offset_mm_deg`: an image run starts from the path that the overhead camera found. */
  startOffset: boolean;
  /** `external_prior_mode`: how the contour is found in the overhead image. */
  externalPrior: boolean;
  /** `task.laser.control.search_enabled`: a start guided from above always approaches on its own. */
  laserSearch: boolean;
  /** `task.laser.control.watchdog_max_residual_px`. */
  laserWatchdog: boolean;
  /** `gate.max_yaw_rms_deg`; a 3D part's run has no yaw error, only a full rotation error. */
  yawGate: boolean;
  /** `gate.max_tilt_rms_deg`: only a planar contour run measures the tilt of the tool. */
  tiltGate: boolean;
  /** `gate.max_normal_rms_deg`: only a laser run measures the angle to the surface normal. */
  normalGate: boolean;
  /** The values of `stereo_rig` that make a difference; one or none means there is no choice. */
  stereoRigs: readonly StereoRigMode[];
  /** The values of `controller` with which the arm moves; none where the run has its own. */
  controllers: readonly ControllerMode[];
}

/**
 * The limits of `gate` that are set although the run does not measure their error. Such a run
 * fails, so a form has to show them.
 */
export function unmeasuredLimits(cfg: ScenarioConfig): ("max_yaw_rms_deg" | "max_tilt_rms_deg" | "max_normal_rms_deg")[] {
  const reads = runnerReads(cfg);
  const measured = { max_yaw_rms_deg: reads.yawGate, max_tilt_rms_deg: reads.tiltGate, max_normal_rms_deg: reads.normalGate };
  return (["max_yaw_rms_deg", "max_tilt_rms_deg", "max_normal_rms_deg"] as const).filter((key) => !measured[key] && cfg.gate[key] != null);
}

export const UNMEASURED_LIMIT =
  "This kind of run does not measure this error, so the run fails while a limit is set. Empty the field to remove the limit.";

/** Defaults of `timing.pixel_noise_std_px` and `render.noise_std_dn`. */
const PIXEL_NOISE_PX = 0.15;
const READOUT_NOISE_DN = 2;

export function runnerReads(cfg: ScenarioConfig): RunnerReads {
  const family = configFamily(cfg);
  const laser = family === "laser";
  const sensors = taskOf(cfg, "seam")?.laser?.sensor_mode;
  const object = family === "object_follow";
  const image = fidelityOf(cfg) === "synthetic_image";
  const photometric = !laser && cfg.render.shading === "photometric";
  return {
    pixelNoise: !image || cfg.timing.pixel_noise_std_px !== PIXEL_NOISE_PX,
    image,
    readoutNoise: image && (!photometric || cfg.render.noise_std_dn !== READOUT_NOISE_DN),
    partAlbedo: image && !laser && !object && !photometric,
    textures: image && !laser && !object,
    handEyeError: taskOf(cfg, "part_following")?.static_camera == null,
    contourPart: image,
    startOffset: !image,
    externalPrior: image && family === "contour",
    laserSearch: laser && sensors !== "overhead_guided",
    laserWatchdog: laser && sensors === "overhead_watchdog",
    yawGate: !object,
    tiltGate: family === "contour" && controllerOf(cfg) !== "pbvs" && controllerOf(cfg) !== "ibvs",
    normalGate: laser,
    stereoRigs: object || !image
      ? []
      : !laser
        ? ["mono", "wrist_stereo", "ceiling_stereo", "dual_stereo"]
        : // A laser run looks through a stereo pair once, to find the seam from above.
          sensors === "overhead_guided"
          ? ["mono", "ceiling_stereo"]
          : [],
    // The point targets of `pbvs` and `ibvs` exist only without images: on images such a run takes
    // no picture, and the arm stands still.
    controllers: laser || object || family === "pose_reach"
      ? []
      : image
        ? ["contour_closed_loop", "open_loop_baseline"]
        : ["contour_closed_loop", "open_loop_baseline", "pbvs", "ibvs"],
  };
}
