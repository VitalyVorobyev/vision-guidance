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

export type StereoRigMode = "mono" | "wrist_stereo" | "ceiling_stereo" | "dual_stereo";

export type FrameCameraId = "eih" | "ext" | "eih_left" | "eih_right" | "ext_left" | "ext_right";

export interface StereoCalibrationMismatch {
  eih_baseline_mm: number;
  eih_vergence_deg: number;
  eih_pitch_deg: number;
  eih_roll_deg: number;
  ext_baseline_mm: number;
  ext_vergence_deg: number;
  ext_pitch_deg: number;
  ext_roll_deg: number;
}

export interface StereoRigWire {
  mode: StereoRigMode;
  eih_left_in_cam?: Isometry3Json | null;
  eih_right_in_cam?: Isometry3Json | null;
  eih_baseline_mm: number;
  ext_left_world?: Isometry3Json | null;
  ext_right_world?: Isometry3Json | null;
  ext_baseline_mm: number;
}

export interface StereoFrameResponse {
  run_id: string;
  step_index: number;
  requested_step_index: number;
  sim_time_s: number;
  rig: "eih" | "ext";
  baseline_mm: number;
  left: FrameResponse;
  right: FrameResponse;
}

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
  | "searching"
  | "approaching"
  | "converged"
  | "hold"
  | "stopped"
  | "limit_saturated"
  | "singularity_guard";

export interface Isometry3Json {
  rotation: [number, number, number, number];
  translation: [number, number, number];
}

/** `showcase` presets are listed in the Studio; `regression` presets only with `?include=regression`. */
export type ScenarioCategory = "showcase" | "regression";

/** Why a scenario fails, in whole sentences (`vg_eval::KnownFailure`). */
export interface KnownFailure {
  as_is: string;
  /** For a run with changed values, which can fail for another reason. */
  changed: string;
  /** About the scenario and not about a run: for a saved log and for another cell. */
  scenario: string;
}

export interface ScenarioDescriptor {
  id: string;
  slug: string;
  title: string;
  description: string;
  /** What its run does. */
  task: TaskKind;
  fidelity: FidelityTier;
  /** `null`: the task has no such setting. */
  default_controller: ControllerMode | null;
  category?: ScenarioCategory;
  /** Experiment group, e.g. "E4". Absent on older servers. */
  experiment?: string;
  /** What the experiment group studies, in a few words. Absent on older servers. */
  experiment_title?: string;
  /** Short facets: sensor, open/closed loop, notable conditions. Absent on older servers. */
  tags?: string[];
  /** One-paragraph statement of what the guidance is trying to achieve. */
  goal?: string;
  success_criteria?: string[];
  /** The built-in cell that the scenario is made for. Absent: the bench. */
  cell?: string;
  /** Why the scenario fails as it is, for one that does. */
  known_failure?: KnownFailure;
  pipeline?: PipelineStageMeta[];
  /** What is simulated exactly and what is not. */
  fidelity_note?: string;
  /** G1 pose-reach scenarios only: the selectable guidance laws (empty/absent otherwise). */
  guidance_laws?: GuidanceLawMeta[];
  default_guidance_law?: string | null;
  pose_tolerance?: PoseTolerance | null;
  /** Its values for the settings that a run request can change. */
  settings: ScenarioSettings;
  /**
   * The same after a request for each controller, which can lead to another task with other settings.
   * Empty if a request cannot name a controller.
   */
  with_controller: ScenarioSettings[];
}

/** Answer of `GET /api/scenarios`. */
export type ScenarioList = ScenarioDescriptor[];

/**
 * What a scenario has for the fields of a `RunRequest`, under the same names. `null`: the scenario
 * refuses the setting or has no use for it, so a request leaves it out. Only a step of the part can be
 * `null` and still be asked for, see `takes_step`.
 */
export interface ScenarioSettings {
  seed: number;
  shape_preset: ShapePreset | null;
  controller: ControllerMode | null;
  disturbance_mm: number | null;
  disturbance_yaw_deg: number | null;
  /** Whether a request can ask for a step of the part, which replaces another motion. Not a setting. */
  takes_step: boolean;
  /** How the part moves, in words; null at rest. Not a setting. */
  motion: string | null;
  /** The mean, if the latency of the scenario has stages. */
  delay_ms: number;
  dropout_enabled: boolean;
  calib_mismatch_mm: number;
  calib_mismatch_deg: number;
  calib_mismatch_z_mm: number;
  stereo_rig: StereoRigMode | null;
  part_elevation_mm: number | null;
  part_tilt_deg: [number, number] | null;
  bound_mpc: boolean | null;
  guidance_law: string | null;
  use_estimator: boolean | null;
  fov_governor: boolean | null;
  feedforward: boolean | null;
}

export type GuidanceLawId = "look_then_move" | "pbvs" | "ibvs" | "hybrid_2_5d";

export interface GuidanceLawMeta {
  id: GuidanceLawId | string;
  label: string;
  description: string;
  supports_estimator: boolean;
}

export interface PoseTolerance {
  pos_mm: number;
  rot_deg: number;
}

export interface DetectionSample {
  capture_time_s: number;
  detected_mm_deg: [number, number, number];
  true_mm_deg: [number, number, number];
  /** 3D position error (mm). */
  pos_err_mm: number;
  yaw_err_deg: number;
  tilt_err_deg?: number;
}

/** `JointLimitsSummary` of `vg-core`. */
export interface JointLimitsSummary {
  /** Joints that the simulator held at their position limit; the first joint is 1. */
  at_position: { joint: number; time_s: number }[];
  steps_at_speed_limit_frac: number;
  /** Normal, also when it is large: a command from rest is faster than the robot can follow. */
  steps_at_acceleration_limit_frac: number;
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
  joint_limits?: JointLimitsSummary;
  saturation_steps: number;
  saturation_fraction: number;
  singularity_guard_steps: number;
  stopped: boolean;
  failure_reasons: string[];
}

export interface PoseReachInfo {
  scenario: string;
  fidelity: FidelityTier;
  seed: number;
  law: string;
  law_label: string;
  use_estimator: boolean;
  estimator_applied: boolean;
  part_se3_cam_goal: Isometry3Json;
  true_world_se3_cam_goal: Isometry3Json;
  tolerance: PoseTolerance;
  feature_points_m: [number, number, number][];
  goal_pixels: [number, number][];
  part_outline_mm: [number, number][];
  draw: {
    part_pose_mm_deg: [number, number, number];
    start_offset: number[];
    start_offset_pos_mm: number;
    start_offset_rot_deg: number;
    rejected_draws: number;
    initial_q: number[];
  };
  /** Absent without a measurement. A report from before has it with a count of 0. */
  detection?: {
    count: number;
    first: DetectionSample | null;
    last: DetectionSample | null;
    pos_err_rms_mm: number;
    pos_err_max_mm: number;
    yaw_err_rms_deg: number;
    yaw_err_max_deg: number;
    /** Tilt error of the detected part plane (deg). */
    tilt_err_rms_deg?: number;
    tilt_err_max_deg?: number;
  };
  metrics: PoseReachMetrics;
  time_s: number[];
  pos_err_mm: number[];
  rot_err_deg: number[];
}

export interface PoseCompareRow {
  law: string;
  law_label: string;
  estimator_applied: boolean;
  run_id: string;
  metrics: PoseReachMetrics;
}

export interface PoseCompareResponse {
  scenario: string;
  seed: number;
  tolerance: PoseTolerance;
  rows: PoseCompareRow[];
  runs: RunResponse[];
  wall_time_ms: number;
}

export interface Quantiles {
  p50: number;
  p95: number;
  max: number;
}

export interface McSummary {
  law: string;
  use_estimator: boolean;
  label: string;
  trials: number;
  successes: number;
  success_rate: number;
  final_pos_err_mm: Quantiles;
  final_rot_err_deg: Quantiles;
  converged: number;
  time_to_converge_s: Quantiles | null;
  fov_exit_trials: number;
  observation_loss_trials: number;
  saturation_trials: number;
  mean_saturation_fraction: number;
  singularity_guard_trials: number;
  stopped_trials: number;
  mean_path_length_mm: number;
  mean_peak_speed_mm_s: number;
}

export interface McRecord {
  trial: number;
  seed: number;
  law: string;
  use_estimator: boolean;
  start_offset_pos_mm: number;
  start_offset_rot_deg: number;
  part_pose_mm_deg: [number, number, number];
  success: boolean;
  final_pos_err_mm: number;
  final_rot_err_deg: number;
  time_to_converge_s: number | null;
  path_length_mm: number;
  peak_speed_mm_s: number;
  fov_exit: boolean;
  lost_frames: number;
  saturation_fraction: number;
  singularity_guard_steps: number;
  stopped: boolean;
  failure: string | null;
}

export interface McResponse {
  scenario: string;
  fidelity: FidelityTier;
  base_seed: number;
  trials: number;
  tolerance: PoseTolerance;
  part_box: { x_mm: number; y_mm: number; yaw_deg: number };
  start_box: { xy_mm: number; z_mm: [number, number]; yaw_deg: number; tilt_deg: number };
  perturbations: string;
  summary: McSummary[];
  records: McRecord[];
  sim_duration_s: number;
  wall_time_ms: number;
}

export type PipelineStageId = "camera" | "perception" | "estimator" | "controller" | "robot";

export interface PipelineStageMeta {
  stage: PipelineStageId;
  label: string;
  detail: string;
}

/** Kind of a scheduled perturbation (`vg_eval::ScenarioEventKind`). */
export type RunEventKind = "disturbance" | "dropout" | "motion";

export interface RunEvent {
  kind: RunEventKind;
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

/**
 * Scale of a NEES value. Absent means `half_chi2_dof2`: half of a 2-DoF chi-square, mean 1 when
 * the covariance is right. `chi2_dof6`: a 6-DoF chi-square, mean 6.
 */
export type NeesScale = "half_chi2_dof2" | "chi2_dof6";

export interface TaskError {
  /** Absent on a frame of a replayed dataset in which nothing was tracked. */
  cross_track_mm?: number;
  along_track_mm: number;
  /** Absent in the replay of a dataset, which does not measure it. */
  standoff_mm?: number;
  /** Rotation about the path normal (deg); absent for tasks without a path. */
  yaw_deg?: number;
  /** Lean of the tool along the path (deg), forwards positive; only planar contour runs. That of the tip if the run brings a tool to the edge. */
  tilt_along_deg?: number;
  /** Lean of the tool across the path (deg), to the left positive. */
  tilt_across_deg?: number;
  /** Absent in the replay of a dataset, which does not measure it. */
  pose_pos_mm?: number;
  /** Absent in the replay of a dataset, which does not measure it. */
  pose_rot_deg?: number;
  /** Share of the task completed; absent for tasks without an end. */
  progress_frac?: number;
}

export type RecoveryEventKind =
  | "tier2_local_recovered"
  | "tier3_global_proposal_accepted"
  | "tier3_global_proposal_rejected"
  | "safe_stop_latched"
  | "seam_locked"
  | "overhead_coarse_localized"
  | "cross_sensor_calibration_fault"
  | "stereo_pitch_fault"
  | "image_without_pose";

/** Pitch check of a stereo pair. `not_checked` is no evidence of a good rig. */
export type StereoPitchVerdict = "not_checked" | "in_order" | "fault";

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
  /** The two sigmas with that of the tool; absent without a tool or if one part is not known. */
  tip_sigma_lat_mm?: number;
  tip_sigma_yaw_deg?: number;
  perception_lat_err_mm?: number | null;
  perception_yaw_err_deg?: number | null;
  is_predicted?: boolean;
}

/** Kind of the reason why a controller latched a stop. */
export type StopCause =
  | "observation_lost"
  | "robot_state_lost"
  | "calibration_fault"
  | "acquisition_timeout"
  | "clock_fault"
  | "no_path";

export interface RobotCommand {
  joint_vel_rad_s: number[];
  tcp_twist_base: number[];
  status: ControllerStatus;
  reason?: string;
  /** Only in steps with the status `stopped`. */
  stop_cause?: StopCause;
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
  assumed_world_se3_tcp?: Isometry3Json | null;
  assumed_world_se3_cam?: Isometry3Json | null;
  has_ground_truth_poses?: boolean;
  observation: ObservationSummary;
  assumed_calibration_version: string;
  command: RobotCommand;
  actuator_saturated: boolean;
  manipulability: number;
  /** Absent in a replay, which moves no joint. */
  min_joint_margin_rad?: number;
  /** The joint limits that acted in the step; absent when none did, and in a log of an older version. */
  joint_limits?: { at_position?: number[]; speed?: boolean; acceleration?: boolean };
  error: TaskError;
  /** Laser: angle between the tool axis and the true surface normal (deg). */
  normal_err_deg?: number;
  nees?: number | null;
  nees_scale?: NeesScale;
  recovery_event?: RecoveryEvent | null;
  overlay?: OverlaySnapshot2D;
  profile_3d_world_m?: [number, number, number][];
  estimated_normal_world?: [number, number, number] | null;
  groove_area_mm2?: number | null;
  commanded_feed_mm_s?: number | null;
  cross_sensor_residual_px?: number | null;
  /** The cross-sensor watchdog saw too little of the stripe to judge this frame. Absent = false. */
  cross_sensor_unevaluated?: boolean;
  /** Stereo: pitch check of the image pair of this step. Absent without a pair. */
  stereo_pitch_check?: StereoPitchVerdict;
  /** Stereo: difference between the eyes' edges that a pitch error explains, rms (px). */
  stereo_pitch_residual_px?: number;
  /** G7 object-follow runs only: the filter estimate and its truth scoring. */
  object_pose?: ObjectPoseStep | null;
  /** Host wall time per pipeline stage of this step. Absent on wasm runs and older logs. */
  stage_wall_ms?: StageWallMs | null;
}

/**
 * Host wall time per pipeline stage (ms), measured on the machine that computed the run.
 * A stage that did not run in a step is absent, never 0. G7 splits render / understand /
 * detect / track / control; other runners report their whole capture hook as `capture`
 * (render plus perception) and the controller as `control`.
 */
export interface StageWallMs {
  render?: number | null;
  understand?: number | null;
  detect?: number | null;
  track?: number | null;
  capture?: number | null;
  control?: number | null;
}

/** Perception state of a G7 object measurement (`vg_core::ObjectTrackState`). */
export type ObjectTrackState = "detecting" | "tracked" | "degraded" | "lost";

/** SE(3) filter update of a G7 step (`vg_core::ObjectPoseUpdate`). */
export type ObjectPoseUpdate = "initialized" | "accepted" | "rejected" | "reinitialized" | "out_of_order";

/** One ranked cold-start detection hypothesis (`vg_core::ObjectDetectCandidate`): an estimate, not truth. */
export interface ObjectDetectCandidate {
  /** Refined hypothesis (assumed world). */
  est_world_se3_object: Isometry3Json;
  /** Tracker score: inliers discounted by the edge residual. */
  score: number;
  inlier_ratio: number;
  /** Dense verification samples without an image edge nearby (the ranking key; lower wins). */
  misses: number;
}

/**
 * Why a detection names no winner (`vg_core::ObjectDetectRefusal`): the best hypothesis does not
 * track cleanly, another pose of the same part fits about as well, or a second part of the same
 * shape lies beside it.
 */
export type ObjectDetectRefusal = "fit_unclear" | "poses_tie" | "second_part";

/** Evidence of one cold-start detection (`vg_core::ObjectDetectEvidence`). */
export interface ObjectDetectEvidence {
  /** Up to four mutually distinct hypotheses, best first. Overlay label of rank k: `candidate_k`. */
  candidates: ObjectDetectCandidate[];
  /** log10 of the odds of the best hypothesis against its closest rival. Absent without a rival. */
  choice_log10_odds?: number | null;
  /** What the odds must reach to call a winner. Absent in logs that hold a margin instead. */
  min_choice_log10_odds?: number;
  /** Highest share (0 to 1) of edges found at a place beside the best pose; high for a second part. Absent without such a place. */
  other_place_support?: number;
  /** No winner; `refusal` says why. */
  ambiguous: boolean;
  /** Absent with a winner, and in logs that do not say it. */
  refusal?: ObjectDetectRefusal;
  /** The refusal comes from what lies outside the image: too much of the part for a clear fit, or the edges that could tell the poses apart. Absent if not, and in logs that do not say it. */
  needs_more_in_view?: boolean;
  /** Share (0 to 1) of the best hypothesis' visible edges inside the image. Absent in logs that do not say it. */
  in_view_ratio?: number;
  /** Chamfer hypotheses searched. */
  hypotheses: number;
}

/**
 * A region proposal for one part instance (`vg_core::ObjectProposal`, ADR 0017). It only
 * narrows the classical search; it is never a pose. Pixel boxes are `[u0, v0, u1, v1]`.
 */
export interface ObjectProposal {
  box_px: [number, number, number, number];
  /** Optional instance outline (image pixels); absent when the proposer gives only a box. */
  polygon_px?: [number, number][];
  /** Part label; absent for a class-agnostic proposer. */
  label?: string;
  confidence: number;
  /** Who made it: `truth_perturbed_sim` for the simulated source. */
  provider: string;
  /** `n/a` for simulated proposals. */
  model_version: string;
  license: string;
  /** Host wall time of the proposer (ms); 0 when simulated or replayed. */
  wall_ms: number;
}

/** What the understand stage did with a proposal (`vg_core::ProposalVerdict`). */
export type ProposalVerdict = "chosen" | "rejected_label" | "rejected_verification" | "not_tried";

export interface ProposalRecord {
  proposal: ObjectProposal;
  verdict: ProposalVerdict;
  /** Dense-verification misses of the best fit inside the proposal (when searched). */
  misses?: number | null;
}

/** Outcome of the understand stage (`vg_core::UnderstandOutcome`). */
export type UnderstandOutcome = "found" | "ambiguous" | "not_found";

/**
 * Scene-understanding record of a survey step (`vg_core::SceneUnderstandingRecord`): which
 * part and where, from the survey frame, before metric tracking. Estimates only.
 */
export interface SceneUnderstandingRecord {
  /** Proposal source: `none`, `simulated` or `frozen`. */
  source: string;
  /** Survey pass (0-based). */
  attempt: number;
  capture_time_s: number;
  outcome: UnderstandOutcome;
  /** Proposals in the order tried; absent for the classical source. */
  proposals?: ProposalRecord[];
  /** Chosen pose (assumed world) when found. */
  est_world_se3_object?: Isometry3Json | null;
  detect?: ObjectDetectEvidence | null;
  /** Chamfer hypotheses searched (all proposals together). */
  hypotheses: number;
  /** Hypotheses refined by the tracker. */
  refined: number;
  /** Modelled latency of the stage (s): proposer + search + refinement. */
  modelled_latency_s: number;
  /** Host wall time of the stage (ms). */
  wall_time_ms: number;
}

/** Per-step record of a G7 object-follow run (`vg_core::ObjectPoseStep`). */
export interface ObjectPoseStep {
  /** State of the latest delivered measurement; absent before the first or after an ambiguous detection. */
  track_state?: ObjectTrackState | null;
  /** A cold-start detection ran on this step's capture. */
  detection: boolean;
  /** What that detection weighed (only on detection steps). */
  detect?: ObjectDetectEvidence | null;
  /** Filter estimate `world_se3_object` (assumed world) at the control time. */
  est_world_se3_object?: Isometry3Json | null;
  /** 1σ of the estimate: position (mm) and rotation (deg) per world axis. */
  est_sigma_mm_deg?: [number, number, number, number, number, number] | null;
  /** Commanded goal camera pose (assumed world); absent while the follower holds. */
  goal_world_se3_cam?: Isometry3Json | null;
  /** Filter update of this step. */
  update?: ObjectPoseUpdate | null;
  /** Normalised innovation squared of this step's update. */
  nis?: number | null;
  /** Time since the last fused measurement (s). */
  coast_s: number;
  inlier_ratio?: number | null;
  /** Edge residual of the latest measurement (px). */
  residual_px?: number | null;
  /** Truth: estimate position error, modulo the model symmetry (mm). */
  est_pos_err_mm?: number | null;
  /** Truth: estimate rotation error, modulo the model symmetry (deg). */
  est_rot_err_deg?: number | null;
  /** Truth: the camera can see the object's tracking edges. */
  object_in_view: boolean;
  /** Scene understanding of a survey step (cluttered scenes only, ADR 0017). */
  scene?: SceneUnderstandingRecord;
  /** Static-camera (G8) runs only: the eye-to-hand view and the tool goal of this step. */
  static_view?: StaticViewStep;
}

/** Per-step record of a static-camera (eye-to-hand) G8 run (`vg_core::StaticViewStep`, ADR 0018). */
export interface StaticViewStep {
  /** A frame was captured and processed on this step. */
  captured: boolean;
  /** Share of the visible model-edge samples the predicted robot did not mask (captured steps only). */
  visible_fraction?: number;
  /** Model-edge samples masked by the predicted robot (captured steps only). */
  n_masked?: number;
  /** The robot hid too much of the object to measure it: no measurement, the filter coasts. */
  blind: boolean;
  /** Why the capture gave no usable measurement (`occluded by robot`, ...). */
  blind_reason?: string;
  /**
   * Truth (scoring only): share of the true object's samples the robot at its true joints hides
   * from the true camera, no margin (captured steps only). Compare with `1 − visible_fraction`.
   */
  true_hidden_fraction?: number;
  /** Commanded goal of the controlled tool frame (assumed world). */
  goal_world_se3_tool?: Isometry3Json;
  /** Truth: position error of the controlled tool frame to the true goal (mm). */
  tool_err_mm?: number;
  /** Truth: rotation error of the controlled tool frame to the true goal (deg). */
  tool_err_deg?: number;
  /** Truth: the two errors without the effect of the declared joint error (runs with one only). */
  tool_err_without_joint_error_mm?: number;
  tool_err_without_joint_error_deg?: number;
}

export interface RunSummary {
  total_steps: number;
  total_sim_time_s: number;
  total_wall_time_ms: number;
  /** Cross-track values are absent when no step measured the error. */
  cross_track_rms_mm?: number;
  cross_track_p95_mm?: number;
  cross_track_max_mm?: number;
  yaw_rms_deg?: number;
  yaw_p95_deg?: number;
  yaw_max_deg?: number;
  /** Angle between the tool axis and the normal of the part, RMS and largest value. */
  tilt_rms_deg?: number;
  tilt_max_deg?: number;
  /** RMS and last value of the steps' `tilt_along_deg` and `tilt_across_deg`. */
  tilt_along_rms_deg?: number;
  tilt_across_rms_deg?: number;
  final_tilt_along_deg?: number;
  final_tilt_across_deg?: number;
  /** Laser: RMS of the steps' `normal_err_deg`. */
  normal_rms_deg?: number;
  /** Absent when no step measured the stand-off. */
  standoff_rms_mm?: number;
  /** Signed stand-off error of the last step (mm). */
  final_standoff_mm?: number;
  height_approach_mm?: number;
  height_approach_s?: number;
  /** RMS over the last 0.3 s before the scenario takes the observation away from a run that has to stop. */
  cross_track_before_event_mm?: number;
  yaw_before_event_deg?: number;
  /** Way of the tool after the observation was taken away (mm). The limit follows from the speed and the safety settings. */
  stop_travel_mm?: number;
  /** Why neither the time of the stop nor the path before it was judged. */
  stop_not_judged?: string;
  /** Not scored: the tool's error for a goal given in part coordinates instead of shown. */
  tool_miss_if_goal_from_part_mm?: number;
  tool_miss_if_goal_from_part_deg?: number;
  settling_time_s: number | null;
  /** Absent without a cross-track error. */
  overshoot_mm?: number;
  /** Share of the steps in which any limit of the motion acted, also the speed limit of the controller. */
  saturation_fraction: number;
  min_manipulability: number;
  /** Absent in a replay. */
  min_joint_margin_rad?: number;
  /** Absent in a replay and in a log of an older version. */
  joint_limits?: JointLimitsSummary;
  /** Absent in a run whose controller uses no observation; 100 or 0 in such a log of an older version. */
  tracking_coverage_pct?: number;
  lost_steps?: number;
  mean_latency_ms?: number;
  p95_latency_ms?: number;
  final_progress_frac?: number;
  control_jerk_rms_rad_s3?: number;
  /** RMS of planar TCP speed minus the logged commanded speed, which on a joint-limited step is
   *  the one before scaling (mm/s). Absent when the robot never follows. */
  along_track_speed_err_rms_mm_s?: number;
  recovery_count?: number;
  mean_time_to_recovery_s?: number | null;
  false_recovery_count?: number;
  nees_mean?: number | null;
  nees_scale?: NeesScale;
  uncertainty_frame_count?: number;
  uncertainty_coverage_95_pct?: number | null;
  uncertainty_coverage_95_ci_pct?: [number, number] | null;
  yaw_coverage_95_pct?: number | null;
  yaw_coverage_95_ci_pct?: [number, number] | null;
  joint_coverage_95_pct?: number | null;
  hold_fraction?: number;
  /** Per-stage wall-time median over the steps that ran the stage (ms). */
  stage_wall_p50_ms?: StageWallMs | null;
  /** Per-stage wall-time 95th percentile over the steps that ran the stage (ms). */
  stage_wall_p95_ms?: StageWallMs | null;
  prior_provenance?: string | null;
  lock_time_s?: number | null;
  cross_sensor_residual_px?: number | null;
  /** Fraction of the watchdog's readings that it could judge. Absent without a watchdog. */
  cross_sensor_evaluated_frac?: number | null;
  /** Stereo: pitch check of the whole run. Absent without a stereo pair. */
  stereo_pitch_check?: StereoPitchVerdict;
  /** Stereo: share of the image pairs that the pitch check could judge. */
  stereo_pitch_checked_frac?: number;
  /** Stereo: longest time without a judgement (s). */
  stereo_pitch_unchecked_s?: number;
  /** Stereo: image pairs above the limit of the pitch check. Absent if there are none. */
  stereo_pitch_pairs_above?: number;
  success: boolean;
  failure_reasons: string[];
}

export interface ExperimentLog {
  schema_version: number;
  scenario_id: string;
  fidelity: FidelityTier;
  seed: number;
  upstream_pins: string;
  /** The program that wrote the log, `0.1.0 (0123456789ab)`. Absent in logs of older versions. */
  program?: string;
  /** Where the run was computed, `aarch64-macos`. Absent in logs of older versions. */
  host_platform?: string;
  /** The cell of the run. Absent in logs of older versions. */
  cell?: CellId;
  /** Id of the tool of the cell. Absent for a cell without a tool. */
  tool?: string;
  config: ScenarioConfig;
  /** Content of the files that `config` names, by slug or path. Absent without such a file and in logs of older versions. */
  files?: { name: string; content_hash: string }[];
  steps: StepRecord[];
  summary: RunSummary;
  /**
   * The path perception handed the controller, on the work plane (world metres, assumed
   * calibration; not truth). Absent for runs without an acquired path and on older servers.
   */
  planned_path_world_m?: [number, number, number][];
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
  /** G1 pose-reach scenarios only; the server answers 400 for any other scenario. */
  guidance_law?: string;
  use_estimator?: boolean;
  calib_mismatch_z_mm?: number;
  stereo_rig?: StereoRigMode;
  part_elevation_mm?: number;
  part_tilt_deg?: [number, number];
  /** Planar contour scenarios only: BoundMPC corridor speed governor. */
  bound_mpc?: boolean;
  /** G1 pose-reach and G7 object-follow scenarios only: FOV-safe reference governor. */
  fov_governor?: boolean;
  /** G7 object-follow scenarios only: velocity feedforward of the follower. */
  feedforward?: boolean;
  /** G7 object-follow scenarios only: the workpiece (built-in or local slug, see `GET /api/workpieces`). */
  asset?: WorkpieceAssetId;
  /** Cell to run in, one of `GET /api/cells`. Absent: the one that the scenario is made for. */
  cell?: CellId;
}

/** What names a cell: its file name without the extension, and the hash of its content. */
export interface CellId {
  name: string;
  content_hash: string;
}

/** What to know about a run in its cell (`vg_eval::CellNotes`). */
export interface CellNotes {
  /** Where the scenario does not fit the cell. */
  mismatch: string[];
  /** Statements of the cell file that a reader would expect in the result and that have no effect. */
  ignored: string[];
  /** Every field of the cell file that the run does not use. A name stands for everything below it. */
  unused: string[];
}

/** One cell the server knows (`vg_server::wire::CellInfo`). Only a `ready` one can be chosen. */
export interface CellInfo {
  name: string;
  /** Part of the program; the others are files of the server's cell folder. */
  built_in: boolean;
  /** `invalid`: the file has errors. `unsupported`: it is valid, but the simulator cannot run it. */
  state: "ready" | "invalid" | "unsupported";
  id: CellId | null;
  /** Name of the robot. */
  robot: string | null;
  /** Everything that is wrong with it, each text with the path of the field. */
  problems: string[];
  /** What the user should know before choosing a task in it. An older server does not send it. */
  notes?: string[];
}

/** `GET /api/cells`: the built-in cells first, and of these the bench. */
export interface CellList {
  cells: CellInfo[];
  /** What the user should know about the cell folder itself. */
  notes: string[];
}

/** What a run does, as its settings say and whatever scenario it names. Each as in `ScenarioDescriptor`. */
export interface RunDescription {
  tags: string[];
  pipeline: PipelineStageMeta[];
  fidelity_note: string;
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
  /** World pose of every robot link at every step. Absent on older servers. */
  link_frames?: LinkFramesWire;
  /** Camera frames are captured every this many sim steps. Absent on older servers. */
  capture_stride_steps?: number;
  events?: RunEvent[];
  /** Present only for G1 pose-reach scenarios. */
  pose_reach?: PoseReachInfo;
  /** Exact part outlines (object frame, mm). Absent for laser-seam runs and older servers. */
  workpiece?: WorkpieceWire;
  /** Triangulated 3D surface mesh and target seam curve in surface-origin-local metres (E5 laser runs). */
  surface_mesh?: SurfaceMeshWire;
  /** The cell the images are rendered in (ADR 0012). Absent on older servers. */
  cell?: CellWire;
  /** What the user should know about this run in its cell. For the built-in one only `mismatch`. */
  cell_notes: CellNotes;
  /** What the run does, from its settings (`vg_eval::RunDescription`). */
  description: RunDescription;
  /** The configuration of the run as the server reads it, if `log.config` has another form, as in the log of an older version. */
  config?: ScenarioConfig;
  /**
   * How the run differs from the scenario that it names, one text for each value; empty if it does not.
   * A long list is cut, and its last text says how many are missing.
   */
  changes: string[];
  /** How many values differ, also those that `changes` leaves out. */
  changes_total: number;
  /**
   * What an older configuration has and its run never used, one sentence each, which begins with the
   * setting: the blocks that were left out, and an `external_prior_mode` that was replaced. Absent if none.
   */
  left_out?: string[];
  /**
   * What a reader of the configuration may take for something else, one sentence each, such as a
   * changed setting that the run did not read (`vg_eval::ScenarioConfig::notes`). Absent if none.
   */
  notes?: string[];
  /** Active stereo rig extrinsics and baseline geometry (`F22`). Absent on older servers. */
  stereo_rig?: StereoRigWire;
  /** G7 object-follow runs only: the 3D workpiece (display mesh, tracking edges, platform, goal). */
  object_asset?: ObjectAssetWire;
  /** G7 object-follow runs only: follow, estimate and NEES statistics, gates and error series. */
  object_follow?: ObjectFollowReport;
  /** Only a `LoggedRun` has it. */
  no_scene?: undefined;
  /**
   * Only a saved run has it (`vg_server::DrawnRun`): why a run with the configuration of its log
   * can differ from it or is refused, one sentence each.
   */
  no_repeat?: string[];
  /**
   * Only a saved run has it: that another version of the program made it, one that is not known, or
   * the same one on another platform, so that a repeat can differ. Information, no warning.
   */
  program_note?: string;
  /** Only a saved run has it: what the 3D view and the camera images can show wrongly. */
  scene_note?: string;
}

type InBothRuns = "run_id" | "log" | "description" | "config" | "changes" | "changes_total" | "left_out" | "notes" | "events" | "no_repeat" | "program_note" | "no_scene";

/**
 * A saved run of which only the log can be shown (`vg_server::LoggedRun`): its cell or its
 * configuration is not to be had. The server has no images of it.
 */
export type LoggedRun = Pick<RunResponse, "run_id" | "log" | "config" | "changes" | "changes_total" | "left_out" | "notes" | "events" | "no_repeat" | "program_note"> & {
  /** Absent if the server cannot read the configuration in the log. */
  description?: RunDescription;
  /** Why nothing is drawn, and what to do about it. */
  no_scene: string;
} & { [K in Exclude<keyof RunResponse, InBothRuns>]?: undefined };

/** A run on screen; `no_scene` tells the two apart. */
export type ShownRun = RunResponse | LoggedRun;

/**
 * A G7 workpiece slug: a built-in asset (`dome_fixture`, `bead_snowflake`, `turned_housing`) or a local one
 * (`[a-z0-9_-]+`) from the server's `--workpiece-dir` (`vg_core::WorkpieceRef`).
 */
export type WorkpieceAssetId = string;

/** One workpiece the server offers (`GET /api/workpieces`, `vg_core::WorkpieceEntry`). */
export interface WorkpieceEntry {
  id: WorkpieceAssetId;
  title: string;
  /** Compiled in; `false` for a local, uncommitted model. */
  builtin: boolean;
}

/** Carrier slab under a 6-DoF object: top face at object `z = 0`, down to `z = -thickness`. */
export interface PlatformSpec {
  half_x_mm: number;
  half_y_mm: number;
  thickness_mm: number;
  /** Relative albedo of the slab top, `[0, 1]`. */
  albedo: number;
}

/** A 3D workpiece of an object-follow (G7) run (`vg_server::wire::ObjectAssetWire`). */
export interface ObjectAssetWire {
  asset_id: WorkpieceAssetId;
  title: string;
  /** URL of the full-resolution display GLB (Y-up glTF). */
  glb_url: string;
  /** Pose of the GLB scene in the object frame. */
  object_se3_glb: Isometry3Json;
  /** Edges of the simplified model the tracker matches (object frame, metres), one polyline per chain. */
  tracking_edges_obj_m: [number, number, number][][];
  /** Centre of the model (object frame, metres). */
  center_obj_m: [number, number, number];
  platform: PlatformSpec;
  /** Gap between the tabletop and the platform's underside at rest (mm); display only. */
  stand_mm: number;
  /** Desired camera pose in the object frame. */
  object_se3_cam_goal: Isometry3Json;
  /** Static distractor instances of a cluttered scene, each on a plate like `platform`. */
  extra_instances?: ObjectInstanceWire[];
}

/** A static workpiece instance for display (`vg_server::wire::ObjectInstanceWire`). */
export interface ObjectInstanceWire {
  asset_id: WorkpieceAssetId;
  title: string;
  glb_url: string;
  /** `<asset>`, plus `_x<scale>` / `_a<albedo>` for variants. */
  label: string;
  /** Uniform scale applied to the GLB. */
  scale: number;
  /** Albedo multiplier of the finish (1 = as modelled). */
  albedo_scale: number;
  /** Pose of the object frame in the world (plate top face); static. */
  world_se3_object: Isometry3Json;
}

/** RMS, p95 and max of position (mm) and rotation (deg) errors. */
export interface PoseErrorStats {
  n: number;
  rms_mm: number;
  rms_deg: number;
  p95_mm: number;
  p95_deg: number;
  max_mm: number;
  max_deg: number;
}

export interface FollowFrameCounts {
  total: number;
  tracked: number;
  degraded: number;
  lost: number;
  ambiguous: number;
  detections: number;
  lost_after_lock: number;
  after_lock: number;
}

/**
 * Report of one object-follow (G7) run (`vg_eval::ObjectFollowReport`). Truth in here is for
 * scoring and display. The per-step series are `NaN` (sent as `null`) where undefined.
 */
export interface ObjectFollowReport {
  scenario: string;
  seed: number;
  asset: WorkpieceAssetId;
  feedforward: boolean;
  object_se3_cam_goal: Isometry3Json;
  platform: PlatformSpec;
  /** First fused measurement (s). */
  lock_time_s: number | null;
  /** Start of the steady-state scoring window (s). */
  steady_from_s: number | null;
  /**
   * Steady-state follow error at the workpiece. Absent without a steady window, as the next two; a
   * report from before has zeros with `n` = 0, see `measuredStats`.
   */
  follow?: PoseErrorStats;
  /** Steady-state follow error at the camera. */
  follow_camera?: PoseErrorStats;
  /** Steady-state estimate error vs the true object. */
  estimate?: PoseErrorStats;
  nees_mean: number | null;
  coverage_95_pct: number | null;
  frames: FollowFrameCounts;
  /** Absent without a lock-on, as `max_coast_s` and `fov_exit_steps`. */
  symmetry_flips?: number;
  /** Time from the occluder leaving to the next fused measurement (s). */
  reacquire_s: number | null;
  max_coast_s?: number;
  fov_exit_steps?: number;
  stopped: boolean;
  /** Gate failures (empty = pass). */
  failure_reasons: string[];
  time_s: number[];
  follow_pos_mm: (number | null)[];
  follow_rot_deg: (number | null)[];
  est_pos_mm: (number | null)[];
  est_rot_deg: (number | null)[];
  /** Scene-understanding result (cluttered scenes only). */
  scene?: SceneRunReport;
  /** Static-camera guidance (G8 only): measured object pose, blind fraction, final tool error. */
  static_guide?: StaticGuideReport;
}

/** Error of an estimated object pose against the truth, in the object frame (`vg_eval::ObjectFrameError`). */
export interface ObjectFrameError {
  /** Time of the estimate (s). */
  t_s: number;
  pos_mm: number;
  rot_deg: number;
  /** Angle between the true and estimated object `+Z` axes (deg). */
  tilt_deg: number;
  /** Rotation about the object `+Z` after the tilt is removed (deg, signed). */
  yaw_deg: number;
  /**
   * Reported 1σ of the position, filter plus the calibration that the cell states, per world axis
   * (mm). `null`, with both NEES of it, if the cell leaves an error of the camera open.
   */
  sigma_pos_mm: [number, number, number] | null;
  /** Position-block NEES (3 DoF), filter plus declared calibration covariance. */
  nees_pos_with_calibration: number | null;
  /** Position-block NEES with the filter's covariance alone (no declared systematic term). */
  nees_pos_filter_alone?: number;
  /** Full 6-DoF NEES, filter plus declared calibration covariance. */
  nees_6_with_calibration: number | null;
}

/** First cold-start detection of a static-camera run, scored against the truth (`vg_eval::StaticColdStart`). */
export interface StaticColdStart {
  ambiguous: boolean;
  pos_mm: number | null;
  rot_deg: number | null;
}

/** The predicted mask against the true robot, over the true object's samples (`vg_eval::OcclusionScore`). */
export interface OcclusionScore {
  n_samples: number;
  /** Hidden by the robot at its true joints from the true camera (no margin). */
  n_true_hidden: number;
  /** Removed by the predicted mask at the tracker's pose. */
  n_masked: number;
  /** Both masked and truly hidden. */
  n_masked_true_hidden: number;
}

/** Truth-side report of a static-camera (G8) run (`vg_eval::StaticGuideReport`, ADR 0018). */
export interface StaticGuideReport {
  resolution: [number, number];
  focal_px: number;
  /** Image scale at the aim point (px/mm). */
  px_per_mm: number;
  range_m: number;
  elevation_deg: number;
  azimuth_deg: number;
  /** Assumed camera pose (world): what perception and control use. */
  assumed_world_se3_camera: Isometry3Json;
  /** True camera pose (world): what rendered the image. */
  true_world_se3_camera: Isometry3Json;
  /** The controlled tool frame in the robot's tool link. */
  tool0_se3_tool: Isometry3Json;
  /** Goal of the tool frame in the object frame. */
  object_se3_tool: Isometry3Json;
  /** Held plate half extents (mm), if a plate is held. */
  plate_half_extents_mm?: [number, number, number];
  /** Held plate pose in the robot's tool link. */
  tool0_se3_plate?: Isometry3Json;
  /** The tool was guided (`false`: measurement only). */
  guide: boolean;
  cold_start: StaticColdStart | null;
  /** Measured object pose error at the last fused (visible) frame. */
  measured: ObjectFrameError | null;
  /** Time of the last fused frame (s). */
  last_visible_s: number | null;
  captures_after_lock: number;
  /** Of those, captures the robot made blind. */
  blind_after_lock: number;
  blind_fraction?: number;
  /** The last capture was blind by the tracker's own verdict (predicted mask). */
  hidden_at_end: boolean;
  /** Truth: captures after lock-on on which the true robot hid the part (zero margin). */
  true_blind_after_lock?: number;
  true_blind_fraction?: number;
  /** Truth: the true robot hid the part at the last capture (what the gate scores). */
  true_hidden_at_end?: boolean;
  /** Share of the samples the predicted mask removed at the last capture. */
  predicted_hidden_fraction_end?: number;
  /** Truth: share of the true object's samples the true robot hid at the last capture. */
  true_hidden_fraction_end?: number;
  /** The mask against truth, summed over the tracked captures after lock-on. */
  mask_score?: OcclusionScore;
  /** Share of the truly hidden samples the predicted mask removed (`OcclusionScore::recall`). */
  mask_recall?: number;
  /** Share of the masked samples that were truly visible (`OcclusionScore::false_mask_fraction`). */
  mask_false_fraction?: number;
  final_tool_mm: number;
  final_tool_deg: number;
  /** Only in a run with a declared joint error. */
  tool_without_joint_error?: ToolWithoutJointError;
  /** Static gate failures (empty = pass); also merged into the report's `failure_reasons`. */
  failure_reasons: string[];
}

/** Score of a scene-understanding result against truth (`vg_eval::object_scene::SceneScore`). */
export type SceneScore = "found_correct" | "wrong_object" | "wrong_pose" | "ambiguous" | "not_found";

/** A seeded instance of a cluttered scene (truth). */
export interface SceneInstance {
  asset: WorkpieceAssetId;
  scale: number;
  albedo_scale: number;
  label: string;
  table_pose: { x_m: number; y_m: number; yaw_rad: number };
}

/** Seeded layout of a cluttered scene (truth). */
export interface SceneLayout {
  target_start: { x_m: number; y_m: number; yaw_rad: number };
  distractors: SceneInstance[];
}

/** Scene-understanding part of an object-follow report (`vg_eval::object_scene::SceneRunReport`). */
export interface SceneRunReport {
  source: string;
  layout: SceneLayout;
  attempts: number;
  score: SceneScore | null;
  /** Error of the found pose to the target `[mm, deg]`. */
  error_mm_deg?: [number, number];
  /** When the result reached the controller (s). */
  result_arrival_s?: number;
  modelled_latency_s: number;
}

/** Pre-registered gates of an object-follow run (`gates` of the task). */
export interface ObjectFollowGates {
  max_follow_rms_mm?: number | null;
  max_follow_rms_deg?: number | null;
  max_follow_p95_mm?: number | null;
  max_follow_p95_deg?: number | null;
  max_est_rms_mm?: number | null;
  max_est_rms_deg?: number | null;
  max_lock_time_s?: number | null;
  max_lost_frame_frac?: number | null;
  max_symmetry_flips?: number | null;
  max_reacquire_s?: number | null;
  forbid_stop?: boolean;
  max_fov_exit_steps?: number | null;
  min_coverage_95_pct?: number | null;
}

/** Desired camera pose relative to a G7 object (`vg_eval::FollowGoal`). */
export interface FollowGoal {
  standoff_m: number;
  elevation_deg: number;
  azimuth_deg: number;
}

/** A dark rectangle painted over the wrist image during `[start_s, end_s)` (`vg_eval::FollowOccluder`). */
export interface FollowOccluder {
  start_s: number;
  end_s: number;
  /** `[u0, v0, u1, v1]` as fractions of the image size. */
  rect_frac: [number, number, number, number];
  dn: number;
}

/** Edge tracker and cold-start detector tuning (`vg_perception::ObjectTrackerConfig`). */
export interface ObjectTrackerConfig {
  sample_spacing_px: number;
  max_samples: number;
  search_radius_px: number;
  refine_radius_px: number;
  passes: number;
  iterations: number;
  min_gradient: number;
  huber_k: number;
  tukey_c: number;
  min_scale_px: number;
  covariance_scale: number;
  floor_pos_m: number;
  floor_rot_rad: number;
  min_samples: number;
  lost_inlier_ratio: number;
  degraded_in_view_ratio: number;
  lost_in_view_ratio: number;
  degraded_inlier_ratio: number;
  degraded_residual_px: number;
  detect_step_m: number;
  detect_yaw_steps: number;
  detect_refine_top: number;
  verify_spacing_px: number;
  verify_tolerance_px: number;
  min_choice_log10_odds: number;
}

/** SE(3) constant-velocity filter tuning (`vg_control::Se3FilterConfig`). */
export interface Se3FilterConfig {
  accel_psd: number;
  ang_accel_psd: number;
  init_vel_sigma_m_s: number;
  init_ang_vel_sigma_rad_s: number;
  extra_pos_sigma_m: number;
  extra_rot_sigma_rad: number;
  nis_gate: number;
  reinit_after_rejects: number;
}

/** Field-of-view reference governor (`vg_control::FovGovernorConfig`). */
export interface FovGovernorConfig {
  enabled: boolean;
  margin_px: number;
  horizon_s: number;
  centering_gain: number;
  retreat_z_gain: number;
  fallback_depth_m: number;
  dls: DlsConfig;
}

/** Object follower tuning (`vg_control::ObjectFollowConfig`). */
export interface ObjectFollowConfig {
  gain_pos: number;
  gain_rot: number;
  feedforward: boolean;
  lookahead_s: number;
  max_coast_s: number;
  max_dropout_s: number;
  degraded_cov_inflation: number;
  filter: Se3FilterConfig;
  fov: FovGovernorConfig;
  dls: DlsConfig;
}

/** Settings of the task `part_following` (`vg_eval::ObjectFollowSpec`). */
export interface ObjectFollowSpec {
  asset: WorkpieceAssetId;
  platform: PlatformSpec;
  goal: FollowGoal;
  /** Start camera offset from the goal: camera-frame x, y, z (mm) and roll (deg). */
  start_offset_mm_deg: [number, number, number, number];
  /** Wrist-camera resolution scale over the cell's 320 × 240. */
  eih_scale: number;
  shadows: boolean;
  /** Mesh renderer worker threads (0 = all cores); frames do not depend on it. */
  render_threads: number;
  detect_half_extent_mm: number;
  redetect_after_lost: number;
  tracker: ObjectTrackerConfig;
  follow: ObjectFollowConfig;
  occluder: FollowOccluder | null;
  steady_after_lock_s: number;
  gates: ObjectFollowGates;
  /** Where the part is at t = 0. */
  initial_object_pose: { x_m: number; y_m: number; yaw_rad: number };
  /** Where the task expects the part at t = 0; absent when it is at `initial_object_pose`. */
  station?: { x_m: number; y_m: number; yaw_rad: number };
  /** Cluttered scene with a survey step (ADR 0017); absent for a single part. */
  scene?: SceneSpec;
  /** G8: a static (eye-to-hand) camera guides a tool frame to the part (ADR 0018); absent for G7. */
  static_camera?: StaticCameraSpec;
}

/** A pose as a translation (mm) and roll, pitch, yaw (deg; `Rz(yaw)·Ry(pitch)·Rx(roll)`). */
export interface PoseMmDeg {
  xyz_mm: [number, number, number];
  rpy_deg: [number, number, number];
}

/** A flat plate held at a fixed pose on the flange (`vg_eval::HeldToolSpec`). */
export interface HeldToolSpec {
  half_extents_mm: [number, number, number];
  /** Pose of the plate centre in the robot's tool link. */
  tool0_se3_plate: PoseMmDeg;
}

/** The final tool error without the effect of the joint error (`vg_eval::ToolWithoutJointError`). */
export interface ToolWithoutJointError {
  pos_mm: number;
  rot_deg: number;
  /** How far the declared joint error moves and turns the tool. */
  effect_mm: number;
  effect_deg: number;
}

/** Pre-registered gates of a static-camera run (`vg_eval::StaticGates`). */
export interface StaticGates {
  max_object_pos_mm?: number | null;
  max_object_rot_deg?: number | null;
  max_final_tool_mm?: number | null;
  max_final_tool_deg?: number | null;
  max_tool_without_joint_error_mm?: number;
  max_tool_without_joint_error_deg?: number;
  require_hidden_at_end?: boolean;
}

/**
 * Tracking by the external camera of the cell, and the tool goal of a G8 run
 * (`vg_eval::StaticCameraSpec`). The cell states the camera and its uncertainty;
 * `calibration_mismatch.ext_*` is its simulated error.
 */
export interface StaticCameraSpec {
  /** Centre of the search in the table frame (mm; `z` above the work plane). */
  search_center_mm: [number, number, number];
  search_half_extent_mm: number;
  scale_thresholds: boolean;
  /** Drive the tool to the goal (`false`: the robot stays parked; measurement only). */
  guide: boolean;
  /** The controlled tool frame in the robot's tool link (assumed). */
  tool0_se3_tool: PoseMmDeg;
  /** Goal of the controlled tool frame in the object frame. */
  object_se3_tool: PoseMmDeg;
  /** A plate held on the flange, drawn and predicted as an occluder. */
  held_tool?: HeldToolSpec;
  /** Parked start joints (rad); empty = the presets' parked posture. */
  start_q: number[];
  mask: {
    predict: boolean;
    margin_mm: number;
    margin_px: number;
    min_visible_fraction: number;
  };
  gates: StaticGates;
}

/** A distractor kind of a cluttered scene (`vg_eval::object_scene::DistractorSpec`). */
export interface DistractorSpec {
  asset: WorkpieceAssetId;
  count: number;
  scale: number;
  albedo_scale: number;
  region_half_mm?: [number, number];
}

/** Truth-derived simulated proposer (no model). */
export interface SimulatedProposals {
  centre_noise_px: number;
  box_inflation: number;
  miss_rate: number;
  confusion_rate: number;
  latency_s: number;
}

/** Where the survey frame's proposals come from (`vg_eval::object_scene::ProposalSource`). */
export type ProposalSource =
  | { source: "none" }
  | ({ source: "simulated" } & SimulatedProposals)
  | { source: "frozen"; path: string; latency_s?: number | null };

/** Cluttered scene of an object-follow scenario (`vg_eval::object_scene::SceneSpec`). */
export interface SceneSpec {
  target_region_half_mm: [number, number];
  clutter_region_half_mm: [number, number];
  distractors: DistractorSpec[];
  min_gap_mm: number;
  survey_height_m: number;
  proposals: ProposalSource;
  search_margin_mm: number;
  search_refine_top: number;
  proposal_centre_fraction: number;
  cost: { per_khyp_s: number; per_refine_s: number };
  survey_attempts: number;
}

/** Triangulated 3D workpiece surface mesh in surface-origin-local metres. */
export interface SurfaceMeshWire {
  kind: string;
  positions: [number, number, number][];
  normals: [number, number, number][];
  indices: number[];
  seam_curve: [number, number, number][];
}

/** One part outline: outer loop counter-clockwise, holes clockwise (object frame, mm). */
export interface OutlineWire {
  outer_mm: [number, number][];
  holes_mm: [number, number][][];
}

export interface WorkpieceWire {
  primary: OutlineWire;
  /** Distractor parts, offsets applied. */
  distractors: OutlineWire[];
}

/**
 * The rendered cell. Textures are grayscale PNGs where 128 is the mean albedo; their row 0
 * is the `+Y` edge and column 0 the `-X` edge of the surface they cover.
 */
export interface CellWire {
  /** Which cell this is; `GET /api/cells/{name}/{content_hash}/robot` describes its robot. */
  id: CellId;
  floor_z_m: number;
  table: {
    /** Centre of the tabletop surface. */
    world_se3_top: Isometry3Json;
    size_m: [number, number];
    albedo: number;
    texture_url: string;
  };
  light: {
    /** Panel centre; it emits along its -Z axis. */
    world_se3_light: Isometry3Json;
    size_m: [number, number];
    ambient_frac: number;
  };
  part: {
    /** The top face is object z = 0; the part extends down to -thickness. */
    thickness_m: number;
    albedo: number;
    /** GGX roughness along the brush (object X) and across it. */
    roughness: [number, number];
    texture_url: string;
    texture_size_m: number;
  };
  pedestal: { size_m: [number, number] };
}

/**
 * Per-step link poses, packed. `samples[k]` holds `frames.length` poses of 7 numbers each:
 * `[tx, ty, tz, qx, qy, qz, qw]` (`world_se3_frame`, metres). Visualisation only.
 */
export interface LinkFramesWire {
  robot_id: string;
  dt: number;
  /** `"world"` first, then `"<robot_id>/<link>"`. */
  frames: string[];
  samples: number[][];
}

export interface RobotVisualInfo {
  link: string;
  /** Path relative to `RobotInfo.assets_url`. */
  mesh: string;
  available: boolean;
  bytes: number;
}

/** `GET /api/cells/{name}/{content_hash}/robot`, and `GET /api/robot` for the built-in cell. */
export interface RobotInfo {
  id: string;
  name: string;
  base_link: string;
  tcp_link: string;
  assets_url: string;
  visuals: RobotVisualInfo[];
  /** True when every mesh of `visuals` is on the server. */
  meshes_available: boolean;
  /** What to do when meshes are missing or do not load: whole sentences. */
  meshes_hint: string;
  license: Record<string, unknown> | null;
  source: Record<string, unknown> | null;
}

export interface ComparisonReport {
  baseline_id: string;
  candidate_id: string;
  delta_cross_track_rms_mm?: number;
  delta_cross_track_max_mm?: number;
  delta_yaw_rms_deg?: number;
  cross_track_improvement_factor?: number;
}

export interface CompareResponse {
  baseline: RunResponse;
  candidate: RunResponse;
  comparison: ComparisonReport;
}

export interface SweepPoint {
  param_name: string;
  param_value: number;
  cross_track_rms_mm?: number;
  cross_track_max_mm?: number;
  yaw_rms_deg?: number;
  /** Error to the goal pose at the last step, for a run that guides to a pose. */
  final_pose_pos_mm?: number;
  final_pose_rot_deg?: number;
  success: boolean;
  /** As `RunSummary.failure_reasons`. */
  failure_reasons: string[];
  /** As `RunSummary.stop_not_judged`. */
  stop_not_judged?: string;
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
  /** The image in the hosted demo, which has no PNG. A server never sends it. */
  image_url?: string;
  overlay: OverlaySnapshot2D;
}

/** Where a laser panel stands: these fields of `Surface3D`. */
export interface PanelPlace {
  origin_world_m: [number, number, number];
  yaw_deg: number;
}

export type Surface3D =
  | {
      kind: "tilted_plane_seam";
      origin_world_m: [number, number, number];
      /** Turn about the vertical; absent means 0. With an overhead view, at most 90 from the table's +X. */
      yaw_deg?: number;
      tilt_x_deg: number;
      tilt_y_deg: number;
      seam_half_length_m: number;
      groove_depth_m: number;
      groove_half_width_m: number;
    }
  | {
      kind: "cylindrical_fillet_seam";
      origin_world_m: [number, number, number];
      /** Turn about the vertical; absent means 0. With an overhead view, at most 90 from the table's +X. */
      yaw_deg?: number;
      radius_m: number;
      roll_deg: number;
      seam_half_length_m: number;
      groove_depth_m: number;
      groove_half_width_m: number;
    }
  | {
      kind: "lap_joint_seam";
      origin_world_m: [number, number, number];
      /** Turn about the vertical; absent means 0. With an overhead view, at most 90 from the table's +X. */
      yaw_deg?: number;
      tilt_x_deg: number;
      tilt_y_deg: number;
      seam_half_length_m: number;
      step_height_m: number;
    }
  | {
      kind: "fillet_corner_seam";
      origin_world_m: [number, number, number];
      /** Turn about the vertical; absent means 0. With an overhead view, at most 90 from the table's +X. */
      yaw_deg?: number;
      tilt_x_deg: number;
      tilt_y_deg: number;
      seam_half_length_m: number;
      dihedral_deg: number;
    }
  | {
      kind: "curved_variable_gap_seam";
      origin_world_m: [number, number, number];
      /** Turn about the vertical; absent means 0. With an overhead view, at most 90 from the table's +X. */
      yaw_deg?: number;
      tilt_x_deg: number;
      tilt_y_deg: number;
      seam_half_length_m: number;
      lateral_amp_m: number;
      lateral_wavelength_m: number;
      groove_depth_min_m: number;
      groove_depth_max_m: number;
      groove_half_width_min_m: number;
      groove_half_width_max_m: number;
    };

export type LaserSensorMode = "wrist_only" | "overhead_guided" | "overhead_watchdog";

export interface LaserRenderHazards {
  ghost_reflection_strength: number;
  ghost_offset_px: number;
  spatter_blob_count: number;
  spatter_peak_dn: number;
}

export interface Surface3dControlConfig {
  /** Absent: the value of the program, or of the tool of the cell. */
  desired_standoff_m?: number;
  nominal_speed_m_s: number;
  gain_pos: number;
  gain_ori: number;
  max_linear_m_s: number;
  max_angular_rad_s: number;
  /** Absent: as `desired_standoff_m`. */
  tool_lookahead_m?: number;
  adaptive_speed_enabled: boolean;
  nominal_groove_area_mm2: number;
  min_speed_m_s: number;
  max_speed_m_s: number;
  search_enabled: boolean;
  search_sweep_amp_m: number;
  search_sweep_speed_m_s: number;
  search_timeout_s: number;
  lock_frames_required: number;
  watchdog_max_residual_px: number;
  watchdog_fault_frames: number;
  /** Observability hold: largest admissible 1σ seam position uncertainty (mm). */
  max_pos_sigma_mm?: number;
  safety: SafetyConfig;
  dls: DlsConfig;
}

/** Observation staleness and loss limits of a controller (`vg_control::SafetyConfig`). */
export interface SafetyConfig {
  max_stale_s: number;
  max_dropout_s: number;
  stale_clear_margin_s?: number;
  min_hold_s?: number;
}

/** Damped-least-squares velocity resolver limits (`vg_control::DlsConfig`). */
export interface DlsConfig {
  lambda_min: number;
  lambda_max: number;
  manipulability_threshold: number;
  velocity_scale: number;
  max_linear_speed_m_s: number;
  max_angular_speed_rad_s: number;
}

export interface LaserRunConfig {
  sensor_mode: LaserSensorMode;
  control: Surface3dControlConfig;
  hazards: LaserRenderHazards;
  initial_search_offset_mm_deg: [number, number, number, number];
  panel_pose_offset_mm_deg: [number, number, number];
}

export type ObjectMotion =
  | { type: "static" }
  | {
      type: "step_shift";
      at_s: number;
      delta_x_mm: number;
      delta_y_mm: number;
      delta_yaw_deg: number;
    }
  | {
      type: "constant_velocity";
      vx_mm_s: number;
      vy_mm_s: number;
      omega_deg_s: number;
    }
  | {
      type: "sinusoidal";
      amp_y_mm: number;
      freq_hz: number;
      start_s: number;
    }
  | ({ type: "rigid6_dof" } & Motion6Dof);

/** Closed-form 6-DoF platform motion of a G7 workpiece (`vg_sim::Motion6Dof`). */
export interface Motion6Dof {
  start_s: number;
  base_height_mm: number;
  conveyor_vx_mm_s: number;
  conveyor_vy_mm_s: number;
  turntable_deg_s: number;
  wobble_roll_deg: number;
  wobble_pitch_deg: number;
  wobble_freq_hz: number;
  wobble_pitch_phase_deg: number;
  pivot_height_mm: number;
  ramp_s: number;
  heave_amp_mm: number;
  heave_freq_hz: number;
}

/** What a run does (`vg_eval::TaskKind`). Together with `fidelity` it selects the runner. */
export type TaskKind = "planar_contour" | "seam" | "pose_reach" | "part_following" | "set_point";

/** Settings of the task `seam` (`vg_eval::SeamSpec`). */
export interface SeamSpec {
  /** The server leaves it out of a configuration that it answers with, and writes `surface_3d` out. */
  seam_kind?: SeamKind | null;
  surface_3d?: Surface3D | null;
  laser: LaserRunConfig;
  laser_mismatch: {
    normal_tilt_deg: number;
    offset_mm: number;
  };
}

/** Settings of the task `pose_reach` (`vg_eval::PoseReachSpec`). */
export interface PoseReachSpec {
  fidelity: FidelityTier;
  law: string;
  use_estimator: boolean;
  part: Record<string, number>;
  goal_offset_mm: [number, number];
  goal_standoff_m: number;
  goal_yaw_deg: number;
  part_box: { x_mm: number; y_mm: number; yaw_deg: number };
  start_box: { xy_mm: number; z_mm: [number, number]; yaw_deg: number; tilt_deg: number };
  tolerance: PoseTolerance;
  part_elevation_mm: number;
  part_tilt_deg: [number, number];
  [key: string]: unknown;
}

/** Settings of the task `planar_contour` (`vg_eval::PlanarContourSpec`). */
export interface PlanarContourSpec {
  fidelity: FidelityTier;
  controller: ControllerMode;
  initial_offset_mm_deg: [number, number, number, number];
  initial_object_pose: { x_m: number; y_m: number; yaw_rad: number };
  contour: {
    nominal_speed_m_s: number;
    desired_lateral_offset_mm: number;
    /** Absent: the value of the program, or of the tool of the cell. */
    desired_standoff_m?: number;
    gain_lateral: number;
    gain_standoff: number;
    gain_yaw: number;
    curvature_slowdown_mm: number;
    use_delay_filter: boolean;
    delay_filter: Record<string, unknown>;
    bound_mpc?: Record<string, unknown>;
    safety: Record<string, number>;
    dls: Record<string, number>;
  };
  shape_preset: ShapePreset;
  contour_offset_mm: number;
  global_reloc_fps: number;
  global_reloc_delay_s: number;
  inject_false_proposals: boolean;
  /** Simulation times (s) of the injected false proposals, increasing. */
  false_proposal_times_s?: number[];
  external_prior_mode: ExternalPriorMode;
  part_elevation_mm?: number;
  part_tilt_deg?: [number, number];
  reject_glare_stations?: boolean;
  /** The outline of the part, in place of `shape_preset`. */
  custom_scene?: Record<string, unknown> | null;
  /** Distance from the tip of the cell's tool to the part. */
  tool_gap_mm?: number;
  /** Error of the tip in the frame of the stated tip: x, y, z (mm), roll, pitch, yaw (deg). */
  tool_error_mm_deg?: [number, number, number, number, number, number];
}

/** Settings of the task `set_point` (`vg_eval::SetPointSpec`), which has no images. */
export interface SetPointSpec {
  controller: "pbvs" | "ibvs";
  initial_offset_mm_deg: [number, number, number, number];
  initial_object_pose: { x_m: number; y_m: number; yaw_rad: number };
  /** Height of the camera at the goal. */
  height_m: number;
  pbvs: {
    gain_pos: number;
    gain_rot: number;
    converge_pos_mm: number;
    converge_rot_deg: number;
    safety: Record<string, number>;
    dls: Record<string, number>;
  };
  ibvs: {
    gain: number;
    assumed_depth_m: number;
    interaction_damping: number;
    converge_pixel_rms: number;
    safety: Record<string, number>;
    dls: Record<string, number>;
  };
}

/** What a run does, with the settings that only this task has (`vg_eval::Task`). */
export type Task =
  | ({ kind: "planar_contour" } & PlanarContourSpec)
  | ({ kind: "seam" } & SeamSpec)
  | ({ kind: "pose_reach" } & PoseReachSpec)
  | ({ kind: "part_following" } & ObjectFollowSpec)
  | ({ kind: "set_point" } & SetPointSpec);

/** The kind of seam of a `seam` run without a `surface_3d`: the run puts a panel of it on the table. */
export type SeamKind =
  | "tilted_plane_seam"
  | "cylindrical_fillet_seam"
  | "lap_joint_seam"
  | "fillet_corner_seam"
  | "curved_variable_gap_seam";

export type ExternalPriorMode =
  | { mode: "otsu" }
  | { mode: "coarse_mask_only" }
  | { mode: "hybrid_subpixel_from_prior" }
  | { mode: "frozen_json_prior"; path: string }
  | { mode: "inline_prior"; proposal: PriorProposalWire }
  /** The longest straight line instead of a contour. `use_render`: the image has the look of `render`. */
  | { mode: "straight_line"; use_render?: boolean };

export interface AcceptanceGate {
  max_cross_track_rms_mm: number | null;
  max_final_pos_mm: number | null;
  max_yaw_rms_deg: number | null;
  /** Limit of the tilt along and across the path together; only planar contour runs. */
  max_tilt_rms_deg?: number | null;
  /** Laser: limit on `normal_rms_deg`. */
  max_normal_rms_deg?: number | null;
  max_standoff_rms_mm?: number | null;
  max_final_standoff_mm?: number | null;
  max_height_approach_frac?: number | null;
  /** The controller has to stop for this reason. Without it, a run in which it stops fails. */
  expect_stopped?: StopCause;
  /** The scene hides what the robot follows from the first frame on. */
  view_lost_from_start?: boolean | undefined;
  /** Limits over the last 0.3 s before the scenario takes the observation away. */
  max_cross_track_before_event_mm?: number | undefined;
  max_yaw_before_event_deg?: number | undefined;
  /** Minimum fraction of the path covered by the end of the run. */
  min_progress_frac?: number | null;
  min_tracking_coverage_pct?: number | null;
  /** Minimum fraction of the cross-sensor watchdog's readings that it could judge. */
  min_watchdog_evaluated_frac?: number | null;
  /** Require the laser watchdog or the stereo pitch check to report a calibration fault. */
  expect_calibration_fault?: boolean;
}

export type PhotometricMaterialPreset =
  | "brushed_steel"
  | "machined_aluminum"
  | "anodized_dark"
  | "ceramic_matte"
  | "glossy_glass";

export type PhotometricLightRig =
  | "overhead_panel"
  | "coaxial_ring"
  | "low_angle_darkfield";

export type PhotometricPolarization =
  | "unpolarized"
  | "cross_polarized"
  | "parallel_polarized";

export interface PhotometricConfig {
  part_material: PhotometricMaterialPreset;
  table_material: PhotometricMaterialPreset;
  light_rig: PhotometricLightRig;
  polarization: PhotometricPolarization;
  total_optical_power_w: number;
  ambient_w_m2: number;
  wavelength_nm: number;
  exposure_ms: number;
  f_number: number;
  focus_distance_m: number;
  enable_dof: boolean;
  enable_emva1288_noise: boolean;
  enable_arm_occlusion: boolean;
  /** Workpiece material of a mesh (G7) scene; absent = each model material's dielectric. */
  object_material?: PhotometricMaterialPreset;
}

export interface ScenarioConfig {
  id: string;
  /** Name of the built-in cell that the scenario is made for. Absent or null: the bench. */
  cell?: string | null;
  task: Task;
  seed: number;
  dt_s: number;
  duration_s: number;
  object_motion: ObjectMotion;
  timing: {
    camera_fps: number;
    delay_s: number;
    jitter_s: number;
    dropout_windows: [number, number][];
    random_dropout_prob: number;
    pixel_noise_std_px: number;
    /** The stages of the latency; when set, `delay_s` and `jitter_s` have no effect. */
    pipeline_latency?: {
      exposure_s: number;
      readout_transfer_s: number;
      inference_mean_s: number;
      inference_jitter_s: number;
      transport_s: number;
    } | null;
    burst_drop?: { enter_drop_prob: number; recover_prob: number } | null;
    /** Unmodeled camera-to-robot clock offset (s, `F10`). */
    clock_offset_s?: number;
    /** Unmodeled camera clock drift relative to the robot clock (ppm, `F10`). */
    clock_drift_ppm?: number;
  };
  calibration_mismatch: {
    eih_dx_mm: number;
    eih_dy_mm: number;
    eih_dz_mm: number;
    eih_dyaw_deg: number;
    /** Hand-eye tilt error about the camera's X and Y (deg); absent when zero. */
    eih_dtilt_deg?: [number, number];
    /** Error of the external camera along (mm) and about (deg) its own axes; absent when zero. */
    ext_d_mm?: [number, number, number];
    ext_drot_deg?: [number, number, number];
  };
  actuator: {
    velocity_scale: number;
    accel_scale: number;
    position_margin_rad: number;
    tau_servo_s: number;
    command_delay_steps: number;
    repeatability_std_rad: number;
    joint_bias_rad: number[];
  };
  render_occlusion_window: [number, number] | null;
  render: {
    bg_dn: number;
    fg_dn: number;
    edge_sigma_mm: number;
    grad_x_dn_per_m: number;
    noise_std_dn: number;
    occlusion_rect_px: [number, number, number, number] | null;
    fg_texture_amp_dn: number;
    bg_texture_amp_dn: number;
    texture_freq_per_mm: number;
    glare_spots: { x_mm: number; y_mm: number; sigma_mm: number; amp_dn: number }[];
    motion_blur_samples: number;
    shading: "lit" | "flat" | "photometric";
    photometric?: PhotometricConfig | undefined;
  };
  stereo_rig?: StereoRigMode;
  stereo_mismatch?: StereoCalibrationMismatch;
  custom_title?: string | null;
  gate: AcceptanceGate;
}

/** `POST /api/read-config`. */
export interface ReadConfigResponse {
  config: ScenarioConfig;
  /** As in `RunResponse`, but always there. */
  left_out: string[];
  /** As in `RunResponse`, but always there. */
  notes: string[];
}

/** What the user has chosen in the form of a configuration (`vg_eval::TaskChange`). */
export type TaskChange = { kind: TaskKind } | { controller: ControllerMode } | { fidelity: FidelityTier };

/**
 * Settings of the user that the task of the configuration has no place for (`vg_eval::KeptSettings`).
 * They come back with the task that has one.
 */
export interface KeptSettings {
  /** The blocks of the tasks that the user has left. */
  tasks: Task[];
  /** The `cell` of the configuration for each of these tasks that had one. */
  cells?: [Task["kind"], string][];
  /** The motion of the part, or that of its platform. */
  object_motion?: ObjectMotion;
  /** The `render.shading` that a seam run cannot have. */
  shading?: ScenarioConfig["render"]["shading"];
  /** `tool_gap_mm` and `tool_error_mm_deg` of a contour run, for a cell with a tool. */
  at_tool?: [gap_mm: number, error_mm_deg: number[] | null];
}

/** `POST /api/change-task`. */
export interface ChangeTaskResponse {
  config: ScenarioConfig;
  kept: KeptSettings;
}

export interface PreviewSceneResponse {
  table_centre_world_m: [number, number, number];
  external_camera_pose: Isometry3Json;
  eih_border_rays_z1: number[];
  ext_border_rays_z1: number[];
  link_frames: LinkFramesWire;
  true_world_se3_object: Isometry3Json;
  true_world_se3_tcp: Isometry3Json;
  true_world_se3_cam: Isometry3Json;
  true_contour_obj_mm: [number, number][];
  workpiece?: WorkpieceWire | null;
  surface_mesh?: SurfaceMeshWire | null;
  cell: CellWire;
  /** What the user should know about a run in this cell; empty for the built-in one. */
  cell_notes: CellNotes;
  /** As in `RunResponse`. */
  changes: string[];
  /** As in `RunResponse`, but always there. */
  notes: string[];
  /** The place of the scenario's laser panel on this cell's table, when `surface_3d` puts it elsewhere. */
  panel_place?: PanelPlace;
  eih_png_base64?: string | null;
  ext_png_base64?: string | null;
  image_width: number;
  image_height: number;
  ik_warning?: string | null;
  stereo_rig?: StereoRigWire;
  /** 3D workpiece of an object-follow (G7) scenario. */
  object_asset?: ObjectAssetWire | null;
}

export type StudySplit = "dev" | "heldout";
export type AcquisitionStatus = "success" | "wrong_object" | "no_object" | "gross_error";

export interface MlSidecarStatus {
  url: string;
  connected: boolean;
  default_backend?: string | null;
  default_device?: string | null;
  learned_available: boolean;
  available_backends: string[];
  error?: string | null;
}

export interface PriorProposalWire {
  provider: string;
  model_version: string;
  license: string;
  wall_ms: number;
  confidence: number;
  boundary_px: [number, number][];
  closed: boolean;
}

export interface L1SceneCatalogEntry {
  id: string;
  split: StudySplit;
  family: string;
  target: "kidney" | "bracket";
  text_prompt: string;
  operator_click_px: [number, number];
  seed: number;
}

export interface L1StudySummaryRow {
  row: string;
  prior_source: string;
  prompt_kind: string;
  n: number;
  failures: number;
  wrong_object: number;
  no_object: number;
  gross_error: number;
  rms_mean_mm: number | null;
  p95_mean_mm: number | null;
  model_wall_ms_mean: number | null;
}

export interface L1GateOutcomeWire {
  row: string;
  comparator: string;
  n: number;
  failures: number;
  comparator_failures: number;
  learned_only_successes: number;
  comparator_only_successes: number;
  common_successes: number;
  rms_mean_common_mm: number | null;
  comparator_rms_mean_common_mm: number | null;
  lower_failure_rate: boolean;
  accuracy_not_degraded: boolean;
  pass: boolean;
  sign_test_p_value?: number | null;
  failure_rate_wilson_95?: [number, number] | null;
}

export interface ManifestMethodWire {
  provider: string;
  prompt_kind: string;
  models: { repo_id: string; revision: string; license: string }[];
  device: string;
}

export interface L1StudyCatalog {
  study_id: string;
  label: string;
  shading: "flat" | "lit";
  include_q1a: boolean;
  include_overlap: boolean;
  scene_count: number;
  scenes: L1SceneCatalogEntry[];
  learned_methods: Record<string, ManifestMethodWire>;
  summary_rows: L1StudySummaryRow[];
  gate_outcomes: L1GateOutcomeWire[];
}

export interface L1MethodInspection {
  method: string;
  prior_source: string;
  is_learned: boolean;
  operator_input: string;
  model_version: string;
  license: string;
  status: AcquisitionStatus;
  rms_mm: number | null;
  p95_mm: number | null;
  model_wall_ms: number | null;
  rust_wall_ms: number;
  selected_point_px: [number, number] | null;
  coarse_boundary_px: [number, number][];
  refined_boundary_px: [number, number][];
  proposal: PriorProposalWire | null;
}

export interface L1SceneInspection {
  study_id: string;
  scene_id: string;
  split: StudySplit;
  family: string;
  target: "kidney" | "bracket";
  text_prompt: string;
  operator_click_px: [number, number];
  width: number;
  height: number;
  png_base64: string;
  true_boundary_px: [number, number][];
  methods: L1MethodInspection[];
}

export interface LiveProposeRequest {
  study: string;
  scene_id: string;
  backend: string;
  device?: string;
  label?: string;
  click_px?: [number, number] | null;
}

export interface LiveProposeResponse {
  proposal: PriorProposalWire;
  inspection: L1MethodInspection;
}

export interface RunLearnedGuidanceRequest {
  study: string;
  scene_id: string;
  method?: string;
  proposal?: PriorProposalWire;
}

/** Answer of `POST /api/live`. */
export interface LiveStarted {
  live_id: string;
  events_url: string;
}

/** Measured real-time standing carried by every live `step` event (`vg-server` `LiveStepStats`). */
export interface LiveStepStats {
  /** Simulated seconds per wall second so far (PNG encoding excluded), at most 1. */
  rtf: number;
  /** How far emission runs behind simulated time (ms). */
  lag_ms: number;
  /** Camera frame period of the scenario (ms). */
  camera_period_ms: number;
  /** Perception + control wall time of the step (ms); null when the step ran no perception stage. */
  pipeline_ms: number | null;
  /** Simulated camera render wall time (ms): simulator cost, not pipeline. */
  render_ms: number | null;
  /** Perception + control exceeded the camera period. */
  over_budget: boolean;
  /** Wall time spent PNG-encoding frames so far (ms); excluded from the figures above. */
  encode_total_ms: number;
}

/** `start` event: the scene skeleton (no steps yet) and the run's timing. */
export interface LiveStartEvent {
  live_id: string;
  response: RunResponse;
  dt_s: number;
  n_steps: number;
  camera_period_ms: number;
  frame_min_interval_ms: number;
}

/** `step` event: one step record with the arm poses for the 3D view. */
export interface LiveStepEvent {
  record: StepRecord;
  link_keyframe: [number, number, number][];
  link_sample: number[];
  live: LiveStepStats;
}

/** `frame` event: the image the tracker processed (like `FrameResponse`, plus its encode cost). */
export interface LiveFrameEvent {
  run_id: string;
  step_index: number;
  sim_time_s: number;
  camera: "eih";
  source: FrameSource;
  width: number;
  height: number;
  png_base64: string;
  /** The image in the hosted demo, which has no PNG. A server never sends it. */
  image_url?: string;
  overlay: OverlaySnapshot2D;
  /** PNG encoding and base64 time of this frame (ms). */
  encode_ms: number;
}

/** `done` event: the finished run is cached under `run_id` for normal replay. */
export interface LiveDoneEvent {
  run_id: string;
  summary: RunSummary;
  steps: number;
  rtf: number;
  over_budget_steps: number;
  encode_total_ms: number;
  encoded_frames: number;
}

/** The settings of a scenario with their explanations: a JSON Schema (`scenario_schema` in vg-eval). */
export type { JsonSchema } from "@vitavision/forms";

/** Why a scenario configuration cannot be run (`ConfigError` in vg-eval). */
export interface ConfigError {
  /**
   * Dot path of the setting or of the group of settings at fault, as in
   * `timing.dropout_windows.0`; empty when it is about no single one.
   */
  path: string;
  /** The whole sentence, complete without `path`. */
  text: string;
}

/** The body of every answer that refuses a request. */
export interface ApiErrorBody {
  /** Everything that is wrong, in one line. */
  error: string;
  /** One entry per problem, when the content of the request is at fault. */
  validation_errors?: ConfigError[];
}
