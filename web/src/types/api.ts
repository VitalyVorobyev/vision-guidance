export type FidelityTier =
  | "analytical"
  | "synthetic_image"
  | "physically_rendered"
  | "replayed_real"
  | "live_physical";

export type ControllerMode =
  | "pbvs"
  | "ibvs"
  | "contour_closed_loop"
  | "open_loop_baseline";

export type ShapePreset =
  | "straight_edge"
  | "plate"
  | "kidney"
  | "bracket_l"
  | "plate_with_hole"
  | "plate_variant";

export type ObservationStatus =
  | "valid"
  | "delayed"
  | "stale"
  | "lost"
  | "ambiguous"
  | "out_of_view";

export type ControllerStatus =
  | "tracking"
  | "converged"
  | "hold"
  | "stopped"
  | "limit_saturated"
  | "singularity_guard";

export interface Isometry3Json {
  rotation: [number, number, number, number];
  translation: [number, number, number];
}

export interface ScenarioDescriptor {
  id: string;
  slug: string;
  title: string;
  description: string;
  fidelity: FidelityTier;
  default_controller: ControllerMode;
  /** Experiment group, e.g. "E4". Absent on older servers. */
  experiment?: string;
  /** One-paragraph statement of what the guidance is trying to achieve. */
  goal?: string;
  success_criteria?: string[];
  pipeline?: PipelineStageMeta[];
  /** What is simulated exactly and what is not. */
  fidelity_note?: string;
}

export type PipelineStageId = "camera" | "perception" | "estimator" | "controller" | "robot";

export interface PipelineStageMeta {
  stage: PipelineStageId;
  label: string;
  detail: string;
}

export interface RunEvent {
  kind: string;
  label: string;
  t_start_s: number;
  /** null for an instantaneous event. */
  t_end_s: number | null;
}

export interface OverlayPoint2D {
  u: number;
  v: number;
  valid: boolean;
}

export interface OverlayPolyline2D {
  label: string;
  points: [number, number][];
  closed: boolean;
}

export interface OverlaySnapshot2D {
  width: number;
  height: number;
  polylines: OverlayPolyline2D[];
  points: OverlayPoint2D[];
}

export interface TaskError {
  cross_track_mm: number;
  along_track_mm: number;
  standoff_mm: number;
  yaw_deg: number;
  pose_pos_mm: number;
  pose_rot_deg: number;
  progress_frac: number;
}

export type RecoveryEventKind =
  | "tier2_local_recovered"
  | "tier3_global_proposal_accepted"
  | "tier3_global_proposal_rejected"
  | "safe_stop_latched";

export interface RecoveryEvent {
  kind: RecoveryEventKind;
  detail: string;
}

export interface ObservationSummary {
  seq: number | null;
  status: ObservationStatus;
  age_ms: number;
  quality: number;
  observed_lateral_mm: number | null;
  sigma_lat_mm?: number | null;
  sigma_yaw_deg?: number | null;
  perception_lat_err_mm?: number | null;
  is_predicted?: boolean;
}

export interface RobotCommand {
  joint_vel_rad_s: number[];
  tcp_twist_base: number[];
  status: ControllerStatus;
  reason?: string;
}

export interface StepRecord {
  step: number;
  sim_time_s: number;
  wall_step_ms: number;
  q: number[];
  q_dot: number[];
  true_world_se3_tcp: Isometry3Json;
  true_world_se3_cam: Isometry3Json;
  true_world_se3_object: Isometry3Json;
  observation: ObservationSummary;
  assumed_calibration_version: string;
  command: RobotCommand;
  actuator_saturated: boolean;
  manipulability: number;
  min_joint_margin_rad: number;
  error: TaskError;
  nees?: number | null;
  recovery_event?: RecoveryEvent | null;
  overlay?: OverlaySnapshot2D;
  profile_3d_world_m?: [number, number, number][];
  estimated_normal_world?: [number, number, number] | null;
}

export interface RunSummary {
  total_steps: number;
  total_sim_time_s: number;
  total_wall_time_ms: number;
  cross_track_rms_mm: number;
  cross_track_p95_mm: number;
  cross_track_max_mm: number;
  yaw_rms_deg: number;
  yaw_p95_deg: number;
  yaw_max_deg: number;
  standoff_rms_mm: number;
  settling_time_s: number | null;
  overshoot_mm: number;
  saturation_fraction: number;
  min_manipulability: number;
  min_joint_margin_rad: number;
  tracking_coverage_pct: number;
  lost_steps: number;
  mean_latency_ms: number;
  p95_latency_ms: number;
  final_progress_frac: number;
  control_jerk_rms_rad_s3?: number;
  along_track_speed_err_rms_mm_s?: number;
  recovery_count?: number;
  mean_time_to_recovery_s?: number | null;
  false_recovery_count?: number;
  nees_mean?: number | null;
  uncertainty_coverage_95_pct?: number | null;
  prior_provenance?: string | null;
  success: boolean;
  failure_reasons: string[];
}

export interface ExperimentLog {
  schema_version: number;
  scenario_id: string;
  fidelity: FidelityTier;
  seed: number;
  upstream_pins: string;
  config: Record<string, unknown>;
  steps: StepRecord[];
  summary: RunSummary;
}

export interface RunRequest {
  scenario: string;
  seed?: number;
  shape_preset?: ShapePreset;
  controller?: ControllerMode;
  disturbance_mm?: number;
  disturbance_yaw_deg?: number;
  delay_ms?: number;
  dropout_enabled?: boolean;
  calib_mismatch_mm?: number;
  calib_mismatch_deg?: number;
  contour_offset_mm?: number;
}

export interface RunResponse {
  run_id: string;
  log: ExperimentLog;
  table_centre_world_m: [number, number, number];
  external_camera_pose: Isometry3Json;
  eih_border_rays_z1: number[];
  ext_border_rays_z1: number[];
  true_contour_obj_mm: [number, number][];
  link_keyframes: [number, number, number][][];
  /** Camera frames are captured every this many sim steps. Absent on older servers. */
  capture_stride_steps?: number;
  events?: RunEvent[];
}

export interface ComparisonReport {
  baseline_id: string;
  candidate_id: string;
  delta_cross_track_rms_mm: number;
  delta_cross_track_max_mm: number;
  delta_yaw_rms_deg: number;
  cross_track_improvement_factor: number;
}

export interface CompareResponse {
  baseline: RunResponse;
  candidate: RunResponse;
  comparison: ComparisonReport;
}

export interface SweepPoint {
  param_name: string;
  param_value: number;
  cross_track_rms_mm: number;
  cross_track_max_mm: number;
  yaw_rms_deg: number;
  success: boolean;
  wall_time_ms: number;
}

export type FrameSource = "tracker_input" | "re_render";

export interface FrameResponse {
  run_id: string;
  /** The step the image actually corresponds to (may be earlier than requested). */
  step_index: number;
  /** Echo of the requested step (new servers). */
  requested_step_index?: number;
  /** Absent on older servers. */
  sim_time_s?: number;
  /** Absent on older servers. */
  source?: FrameSource;
  camera: "eih" | "ext";
  width: number;
  height: number;
  png_base64: string;
  overlay: OverlaySnapshot2D;
}
