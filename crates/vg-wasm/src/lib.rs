//! WebAssembly bindings for the live demos of the `vision-guidance` book.
//!
//! [`api`] holds the target-independent functions (plain Rust, used by the native tests and
//! the parity example). The `#[wasm_bindgen]` functions below only convert between JS values
//! and those types. See ADR 0011 for the boundary rules.

pub mod api;
pub mod parity;

use serde::Serialize;
use serde::de::DeserializeOwned;
use wasm_bindgen::prelude::*;

#[wasm_bindgen(typescript_custom_section)]
const TS_TYPES: &str = r#"
export type GuidanceLaw = "look_then_move" | "pbvs" | "ibvs" | "hybrid_2_5d";

/** Conditions of one pose-reach run; omitted fields take the `g1_pose_reach_reference` values. */
export interface PoseReachOptions {
  seed?: number;
  law?: GuidanceLaw;
  use_filter?: boolean;
  pixel_noise_px?: number;
  /** True minus assumed hand-eye translation [x, y, z] (mm); z is the stand-off error. */
  handeye_error_mm?: [number, number, number];
  handeye_yaw_deg?: number;
  delay_ms?: number;
  start_xy_mm?: number;
  start_z_mm?: [number, number];
  start_yaw_deg?: number;
  start_tilt_deg?: number;
  duration_s?: number;
}

export interface PoseReachMetrics {
  final_pos_err_mm: number;
  final_rot_err_deg: number;
  success: boolean;
  time_to_converge_s: number | null;
  path_length_mm: number;
  start_distance_mm: number;
  peak_speed_mm_s: number;
  fov_exit: boolean;
  fov_exit_steps: number;
  lost_frames: number;
  total_frames: number;
  saturation_steps: number;
  saturation_fraction: number;
  singularity_guard_steps: number;
  stopped: boolean;
  failure_reasons: string[];
}

export interface PoseReachRun {
  base_scenario: string;
  fidelity: string;
  seed: number;
  law: GuidanceLaw;
  law_label: string;
  filter_applied: boolean;
  tolerance: { pos_mm: number; rot_deg: number };
  draw: {
    part_pose_mm_deg: [number, number, number];
    start_offset: number[];
    start_offset_pos_mm: number;
    start_offset_rot_deg: number;
    rejected_draws: number;
    initial_q: number[];
  };
  metrics: PoseReachMetrics;
  min_manipulability: number;
  time_s: number[];
  pos_err_mm: number[];
  rot_err_deg: number[];
  standoff_err_mm: number[];
  lateral_err_mm: [number, number][];
  image_size: [number, number];
  goal_pixels: [number, number][];
  frames: { time_s: number; pixels: [number, number][] }[];
}

export interface PoseReachTrial {
  seed: number;
  law: GuidanceLaw;
  filter_applied: boolean;
  start_offset_pos_mm: number;
  start_offset_rot_deg: number;
  success: boolean;
  final_pos_err_mm: number;
  final_rot_err_deg: number;
  time_to_converge_s: number | null;
  fov_exit: boolean;
  stopped: boolean;
  singularity_guard_steps: number;
}

export interface LawInfo {
  slug: GuidanceLaw;
  label: string;
  description: string;
  supports_filter: boolean;
}

type Vec6 = [number, number, number, number, number, number];

export interface DlsSweepOptions {
  q_start?: Vec6;
  q_end?: Vec6;
  samples?: number;
  /** Requested flange twist [vx, vy, vz, wx, wy, wz] in the base frame (m/s, rad/s). */
  twist?: Vec6;
  lambda_min?: number;
  lambda_max?: number;
  manipulability_threshold?: number;
  velocity_scale?: number;
}

export type ResolverStatus = "tracking" | "singularity_guard" | "limit_saturated";

export interface DlsSweep {
  q: Vec6[];
  manipulability: number[];
  lambda: number[];
  commanded_twist: Vec6[];
  joint_rates: Vec6[];
  achieved_twist: Vec6[];
  status: ResolverStatus[];
  undamped_joint_rates: Vec6[];
  joint_speed_limit: Vec6;
  link_names: string[];
  link_positions_m: [number, number, number][][];
}

export interface DlsDefaults {
  options: Required<DlsSweepOptions>;
  reference_q: Vec6;
  joint_names: string[];
}

/** Run one tier A pose-reach simulation (`vg_eval::run_pose_reach_analytical`). */
export function poseReachRun(options?: PoseReachOptions): PoseReachRun;
/** Same run, outcome only (for batches over seeds). */
export function poseReachTrial(options?: PoseReachOptions): PoseReachTrial;
/** `PoseReachOptions` of the `g1_pose_reach_reference` preset. */
export function poseReachDefaults(): Required<PoseReachOptions>;
/** `PoseReachOptions` of the `g1_pose_reach_wide_start` preset. */
export function poseReachWideStart(): Required<PoseReachOptions>;
/** The four guidance laws with their labels and descriptions. */
export function guidanceLaws(): LawInfo[];
/** Resolve one twist with `DlsVelocityResolver::resolve` along a joint sweep of the built-in robot. */
export function dlsSweep(options?: DlsSweepOptions): DlsSweep;
/** Default schedule parameters, reference posture and joint names. */
export function dlsDefaults(): DlsDefaults;

export type ParityCase =
  | { kind: "pose_reach"; name: string; options: Required<PoseReachOptions> }
  | { kind: "dls"; name: string; options: Required<DlsSweepOptions> };
/** Fixed cases of the native-vs-WebAssembly parity check (not used by the demos). */
export function parityCases(): ParityCase[];
"#;

fn from_js<T: DeserializeOwned + Default>(value: JsValue) -> Result<T, JsError> {
    if value.is_undefined() || value.is_null() {
        return Ok(T::default());
    }
    serde_wasm_bindgen::from_value(value).map_err(|e| JsError::new(&e.to_string()))
}

fn to_js<T: Serialize>(value: &T) -> Result<JsValue, JsError> {
    value
        .serialize(&serde_wasm_bindgen::Serializer::json_compatible())
        .map_err(|e| JsError::new(&e.to_string()))
}

fn run<T: Serialize>(result: Result<T, String>) -> Result<JsValue, JsError> {
    to_js(&result.map_err(|e| JsError::new(&e))?)
}

/// `poseReachRun(options?)` — see [`api::pose_reach_run`].
#[wasm_bindgen(js_name = poseReachRun, skip_typescript)]
pub fn pose_reach_run(options: JsValue) -> Result<JsValue, JsError> {
    run(api::pose_reach_run(&from_js(options)?))
}

/// `poseReachTrial(options?)` — see [`api::pose_reach_trial`].
#[wasm_bindgen(js_name = poseReachTrial, skip_typescript)]
pub fn pose_reach_trial(options: JsValue) -> Result<JsValue, JsError> {
    run(api::pose_reach_trial(&from_js(options)?))
}

/// `poseReachDefaults()` — [`api::PoseReachOptions::default`].
#[wasm_bindgen(js_name = poseReachDefaults, skip_typescript)]
pub fn pose_reach_defaults() -> Result<JsValue, JsError> {
    to_js(&api::PoseReachOptions::default())
}

/// `poseReachWideStart()` — [`api::PoseReachOptions::wide_start`].
#[wasm_bindgen(js_name = poseReachWideStart, skip_typescript)]
pub fn pose_reach_wide_start() -> Result<JsValue, JsError> {
    to_js(&api::PoseReachOptions::wide_start())
}

/// `guidanceLaws()` — see [`api::guidance_laws`].
#[wasm_bindgen(js_name = guidanceLaws, skip_typescript)]
pub fn guidance_laws() -> Result<JsValue, JsError> {
    to_js(&api::guidance_laws())
}

/// `dlsSweep(options?)` — see [`api::dls_sweep`].
#[wasm_bindgen(js_name = dlsSweep, skip_typescript)]
pub fn dls_sweep(options: JsValue) -> Result<JsValue, JsError> {
    run(api::dls_sweep(&from_js(options)?))
}

/// `dlsDefaults()` — see [`api::dls_defaults`].
#[wasm_bindgen(js_name = dlsDefaults, skip_typescript)]
pub fn dls_defaults() -> Result<JsValue, JsError> {
    run(api::dls_defaults())
}

/// `parityCases()` — see [`parity::parity_cases`].
#[wasm_bindgen(js_name = parityCases, skip_typescript)]
pub fn parity_cases() -> Result<JsValue, JsError> {
    to_js(&parity::parity_cases())
}
