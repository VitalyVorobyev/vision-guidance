//! Pose reach with guidance-law comparison (roadmap item G1, ADR 0009).
//!
//! One task, one runner, one swappable guidance law:
//!
//! - **Task.** An L-bracket of known nominal shape lies on the table at a pose drawn from a
//!   declared box. The eye-in-hand camera starts at an imperfect pose drawn from a second
//!   declared box, conditioned on the whole part being in view. The goal is a camera pose
//!   defined relative to the part.
//! - **Observation.** Tier A: exact projections of the part's model points with pixel noise.
//!   Tier B: a rendered image processed by `vg_perception::measure_part_pose`. Either way
//!   the law receives a `PointSetObservation` and the assumed calibration only.
//! - **Law.** `vg_control::GuidanceLaw`, optionally fed through `vg_control::TargetPoseFilter`.
//! - **Scoring.** Ground truth is used here and only here: the achieved camera pose relative
//!   to the true part pose, path length, speed, field-of-view exits and saturation.
//!
//! The draw of part and start pose and all noise streams depend only on the seed, never on
//! the law, so different laws run under identical conditions.

use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};

use anyhow::{Context, Result, bail, ensure};
use etendue_kinematics::IkOptions;
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_control::{
    FovGovernorConfig, FovReferenceGovernor, GuidanceConfig, GuidanceLaw, GuidanceLawKind,
    Hybrid25dConfig, IbvsConfig, LookThenMoveConfig, PbvsConfig, PoseReachTask, TargetFilterConfig,
    TargetPoseFilter, build_guidance_law, estimate_world_se3_object, face_normal_cam,
};
use vg_core::frames::{m_to_mm, mm_to_m, wrap_angle_rad};
use vg_core::stats::percentile_nearest_rank;
use vg_core::{
    AssumedCalibration, CalibrationBridge, ControllerStatus, DeterministicRng, ExperimentLog,
    FidelityTier, JointLimitsSummary, ObservationEnvelope, ObservationStatus, OverlayPoint2D,
    OverlayPolyline2D, OverlaySnapshot2D, PointSetObservation, Pose2D, RobotCommand, StepRecord,
    StereoPitchVerdict, StereoRigMode, StereoStepExt, TaskError,
};
use vg_perception::{
    PartModel, PartPoseConfig, PerceptionError, StereoPartPoseConfig, StereoPartPoseMeasurement,
    measure_part_pose, measure_stereo_part_pose,
};
use vg_sim::workcell::ResolvedCellPoses;
use vg_sim::{
    Cell, PlanarShape, RayCache, RenderConfig, SceneShapeSpec, Workcell, observe_point_set_mode_a,
    project_target_points_with_calib, render_planar_image,
};

use crate::frame_sink::{CancelFlag, EihFrameSink, RunCancelled, RunOptions};
use crate::joint_limits::{add_failures, joint_limit_failure, joint_limits};
use crate::metrics::{exceeds, summarize_scenario};
use crate::run_files::RunFiles;
use crate::runner::add_tool_miss;
use crate::scenarios::ScenarioConfig;
use crate::sim_loop::{
    Capture, LoopKernel, LoopMode, ObsChannel, StepCtx, StepExtras, base_summary, run_loop,
};
use crate::wall_clock::WallClock;
use crate::workcell::scenario_workcell;

/// Nominal geometry of the L-bracket part (origin at the centre of its bounding box).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PartSpec {
    /// Outer width along part X (mm).
    pub outer_w_mm: f64,
    /// Outer height along part Y (mm).
    pub outer_h_mm: f64,
    /// Arm thickness (mm).
    pub arm_mm: f64,
    /// Fillet radius of the convex corners (mm).
    pub fillet_mm: f64,
}

impl Default for PartSpec {
    fn default() -> Self {
        Self {
            outer_w_mm: 80.0,
            outer_h_mm: 60.0,
            arm_mm: 26.0,
            fillet_mm: 4.0,
        }
    }
}

impl PartSpec {
    /// The simulated shape rendered at tier B.
    #[must_use]
    pub const fn shape(&self) -> PlanarShape {
        PlanarShape::BracketL {
            outer_w_mm: self.outer_w_mm,
            outer_h_mm: self.outer_h_mm,
            arm_mm: self.arm_mm,
            fillet_mm: self.fillet_mm,
        }
    }

    /// The six corners of the L (sharp, without fillets), counter-clockwise, in mm.
    #[must_use]
    pub fn corners_mm(&self) -> [[f64; 2]; 6] {
        let (x0, y0) = (-0.5 * self.outer_w_mm, -0.5 * self.outer_h_mm);
        let (x1, y1) = (x0 + self.outer_w_mm, y0 + self.outer_h_mm);
        let (xa, ya) = (x0 + self.arm_mm, y0 + self.arm_mm);
        [[x0, y0], [x1, y0], [x1, ya], [xa, ya], [xa, y1], [x0, y1]]
    }

    /// Nominal outline (mm, counter-clockwise): the L with filleted convex corners and a
    /// sharp concave corner, matching the union-of-rounded-boxes shape of
    /// [`PlanarShape::BracketL`].
    #[must_use]
    pub fn outline_mm(&self) -> Vec<[f64; 2]> {
        const ARC_SEGMENTS: usize = 8;
        let corners = self.corners_mm();
        let r = self.fillet_mm.min(0.5 * self.arm_mm).max(0.0);
        let n = corners.len();
        let mut out = Vec::with_capacity(n * (ARC_SEGMENTS + 1));
        for i in 0..n {
            let v = corners[i];
            let prev = corners[(i + n - 1) % n];
            let next = corners[(i + 1) % n];
            let unit = |a: [f64; 2], b: [f64; 2]| {
                let d = [b[0] - a[0], b[1] - a[1]];
                let l = d[0].hypot(d[1]).max(1e-12);
                [d[0] / l, d[1] / l]
            };
            let d_in = unit(prev, v);
            let d_out = unit(v, next);
            let convex = d_in[0] * d_out[1] - d_in[1] * d_out[0] > 0.0;
            if !convex || r <= 0.0 {
                out.push(v);
                continue;
            }
            let c = [
                v[0] - r * d_in[0] + r * d_out[0],
                v[1] - r * d_in[1] + r * d_out[1],
            ];
            let a0 = (-d_out[1]).atan2(-d_out[0]);
            for k in 0..=ARC_SEGMENTS {
                let a = a0 + std::f64::consts::FRAC_PI_2 * k as f64 / ARC_SEGMENTS as f64;
                out.push([c[0] + r * a.cos(), c[1] + r * a.sin()]);
            }
        }
        out
    }

    /// Model points used as image features: the six sharp corners of the L (metres).
    #[must_use]
    pub fn feature_points_m(&self) -> Vec<[f64; 3]> {
        self.corners_mm()
            .iter()
            .map(|p| [mm_to_m(p[0]), mm_to_m(p[1]), 0.0])
            .collect()
    }

    /// The nominal part model handed to perception.
    #[must_use]
    pub fn model(&self) -> PartModel {
        PartModel {
            outline_mm: self.outline_mm(),
            feature_points_m: self.feature_points_m(),
        }
    }
}

/// Box from which the part pose on the table is drawn (uniform, symmetric half-ranges).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PartPoseBox {
    /// Half-range of the part position along table X (mm).
    pub x_mm: f64,
    /// Half-range of the part position along table Y (mm).
    pub y_mm: f64,
    /// Half-range of the part yaw (deg).
    pub yaw_deg: f64,
}

/// Box from which the start camera pose is drawn, as an offset from the goal pose.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct StartPoseBox {
    /// Half-range of the lateral offset along part X and Y (mm).
    pub xy_mm: f64,
    /// `[min, max]` stand-off offset along the part normal (mm, positive = farther away).
    pub z_mm: [f64; 2],
    /// Half-range of the rotation about the part normal (deg).
    pub yaw_deg: f64,
    /// Half-range of each of the two camera tilt angles (deg).
    pub tilt_deg: f64,
}

/// Declared final-pose tolerance; also the band used for the time to converge.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PoseTolerance {
    /// Maximum position error of the camera relative to the part (mm).
    pub pos_mm: f64,
    /// Maximum orientation error of the camera relative to the part (deg).
    pub rot_deg: f64,
}

/// Pose-reach task definition and run parameters carried by a [`ScenarioConfig`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PoseReachSpec {
    /// How the part is measured: computed points (`analytical`) or rendered images
    /// (`synthetic_image`). The other values are refused.
    #[serde(default = "without_images")]
    pub fidelity: FidelityTier,
    /// Guidance law of this run.
    pub law: GuidanceLawKind,
    /// Feed the law through the target pose filter / delay compensation.
    /// Ignored by look-then-move.
    pub use_estimator: bool,
    /// Nominal part geometry.
    pub part: PartSpec,
    /// Goal stand-off of the camera above the part face (m).
    pub goal_standoff_m: f64,
    /// Goal camera position over the part, in the part frame (mm).
    pub goal_offset_mm: [f64; 2],
    /// Goal rotation of the camera about the part normal (deg).
    pub goal_yaw_deg: f64,
    /// Box of part poses on the table.
    pub part_box: PartPoseBox,
    /// Box of start poses relative to the goal. A start that does not show the whole part, or that
    /// the arm cannot reach, is drawn again together with the pose of the part. After 200 draws
    /// the run ends with an error.
    pub start_box: StartPoseBox,
    /// Errors at the end within which the pose counts as reached.
    pub tolerance: PoseTolerance,
    /// Settings of the look-then-move law.
    pub look_then_move: LookThenMoveConfig,
    /// Settings of the hybrid law.
    pub hybrid: Hybrid25dConfig,
    /// Filter of the measured pose of the part. Only with `use_estimator`.
    pub filter: TargetFilterConfig,
    /// Settings of the measurement of the part in the image. Only for runs on images.
    pub perception: PartPoseConfig,
    /// Keeps the part in the image during the motion.
    #[serde(default)]
    pub fov_governor: FovGovernorConfig,
    /// Settings of the law `pbvs`. The time until an old measurement is no longer used holds for
    /// every law.
    #[serde(default)]
    pub pbvs: PbvsConfig,
    /// Settings of the law `ibvs`.
    #[serde(default)]
    pub ibvs: IbvsConfig,
    /// Height of the plane under the part above the table (mm). It is raised with `part_tilt_deg`.
    #[serde(default)]
    pub part_elevation_mm: f64,
    /// Tilt of the plane under the part: roll, pitch (deg).
    #[serde(default)]
    pub part_tilt_deg: [f64; 2],
}

const fn without_images() -> FidelityTier {
    FidelityTier::Analytical
}

impl Default for PoseReachSpec {
    fn default() -> Self {
        Self {
            fidelity: without_images(),
            law: GuidanceLawKind::Pbvs,
            use_estimator: false,
            part: PartSpec::default(),
            goal_standoff_m: 0.30,
            goal_offset_mm: [0.0, 0.0],
            goal_yaw_deg: 0.0,
            part_box: PartPoseBox {
                x_mm: 30.0,
                y_mm: 30.0,
                yaw_deg: 30.0,
            },
            start_box: StartPoseBox {
                xy_mm: 35.0,
                z_mm: [0.0, 60.0],
                yaw_deg: 25.0,
                tilt_deg: 6.0,
            },
            tolerance: PoseTolerance {
                pos_mm: 1.0,
                rot_deg: 0.5,
            },
            look_then_move: LookThenMoveConfig::default(),
            hybrid: Hybrid25dConfig::default(),
            filter: TargetFilterConfig::default(),
            perception: PartPoseConfig::default(),
            fov_governor: FovGovernorConfig::default(),
            pbvs: PbvsConfig::default(),
            ibvs: IbvsConfig::default(),
            part_elevation_mm: 0.0,
            part_tilt_deg: [0.0; 2],
        }
    }
}

impl PoseReachSpec {
    /// Goal camera pose in the part frame: above `goal_offset_mm` at the goal stand-off,
    /// optical axis along the part's inward normal, rotated by `goal_yaw_deg` about it.
    #[must_use]
    pub fn part_se3_cam_goal(&self) -> Isometry3<f64> {
        Isometry3::from_parts(
            Translation3::new(
                mm_to_m(self.goal_offset_mm[0]),
                mm_to_m(self.goal_offset_mm[1]),
                self.goal_standoff_m,
            ),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), self.goal_yaw_deg.to_radians())
                * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        )
    }

    /// The task as handed to the guidance law.
    #[must_use]
    pub fn task(&self) -> PoseReachTask {
        PoseReachTask {
            part_se3_cam_goal: self.part_se3_cam_goal(),
            feature_points_m: self.part.feature_points_m(),
        }
    }

    /// Whether the target pose filter is actually in the loop for this run.
    #[must_use]
    pub const fn estimator_applied(&self) -> bool {
        self.use_estimator && self.law.supports_estimator()
    }
}

/// One seeded draw of the task conditions (identical for every law at the same seed).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PoseReachDraw {
    /// True part pose on the table `[x_mm, y_mm, yaw_deg]` at `t = 0`.
    pub part_pose_mm_deg: [f64; 3],
    /// Start offset of the camera from the goal pose in the part frame
    /// `[dx_mm, dy_mm, dz_mm, yaw_deg, tilt_x_deg, tilt_y_deg]`.
    pub start_offset: [f64; 6],
    /// Magnitude of the start position offset (mm).
    pub start_offset_pos_mm: f64,
    /// Magnitude of the start orientation offset (deg).
    pub start_offset_rot_deg: f64,
    /// Number of rejected draws before this one (part not fully in view, or no IK solution).
    pub rejected_draws: usize,
    /// Initial joint configuration (rad).
    pub initial_q: Vec<f64>,
}

impl PoseReachDraw {
    fn part_pose(&self) -> Pose2D {
        Pose2D::from_mm_deg(
            self.part_pose_mm_deg[0],
            self.part_pose_mm_deg[1],
            self.part_pose_mm_deg[2],
        )
    }
}

/// Pixel margin every model point must keep from the image border at the start pose.
const START_VIEW_MARGIN_PX: f64 = 12.0;
const MAX_DRAW_ATTEMPTS: usize = 200;

/// Draw the part pose and the start pose for `seed`.
///
/// Draws are rejected (and repeated) until all model points project at least
/// `START_VIEW_MARGIN_PX` inside the true start image and the start pose has an inverse
/// kinematics solution. This conditioning is part of the scenario definition; it uses the
/// simulator's truth and happens before any controller runs.
pub fn sample_draw(spec: &PoseReachSpec, seed: u64, cell: &Workcell) -> Result<PoseReachDraw> {
    let mut rng = DeterministicRng::new(seed).fork(0xD4A3_0001);
    let true_cal = cell.true_calibration().inner();
    let eih = true_cal.wrist_camera()?;
    let cam_model = CalibrationBridge::to_calib_camera(&eih.params)?;
    let features = spec.part.feature_points_m();
    let goal = spec.part_se3_cam_goal();

    for attempt in 0..MAX_DRAW_ATTEMPTS {
        let pb = spec.part_box;
        let part = [
            rng.uniform_range(-pb.x_mm, pb.x_mm),
            rng.uniform_range(-pb.y_mm, pb.y_mm),
            rng.uniform_range(-pb.yaw_deg, pb.yaw_deg),
        ];
        let sb = spec.start_box;
        let off = [
            rng.uniform_range(-sb.xy_mm, sb.xy_mm),
            rng.uniform_range(-sb.xy_mm, sb.xy_mm),
            rng.uniform_range(sb.z_mm[0], sb.z_mm[1]),
            rng.uniform_range(-sb.yaw_deg, sb.yaw_deg),
            rng.uniform_range(-sb.tilt_deg, sb.tilt_deg),
            rng.uniform_range(-sb.tilt_deg, sb.tilt_deg),
        ];
        let part_se3_cam_start = Isometry3::from_parts(
            Translation3::from(
                goal.translation.vector
                    + Vector3::new(mm_to_m(off[0]), mm_to_m(off[1]), mm_to_m(off[2])),
            ),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), off[3].to_radians())
                * goal.rotation
                * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), off[4].to_radians())
                * UnitQuaternion::from_axis_angle(&Vector3::y_axis(), off[5].to_radians()),
        );
        let world_se3_part = true_cal.world_se3_table()?
            * Pose2D::from_mm_deg(part[0], part[1], part[2]).to_isometry();
        let world_se3_cam = world_se3_part * part_se3_cam_start;

        if project_target_points_with_calib(
            &cam_model,
            eih.resolution,
            &world_se3_cam,
            &world_se3_part,
            &features,
            START_VIEW_MARGIN_PX,
        )
        .is_none()
        {
            continue;
        }
        let base_se3_tool0 = world_se3_cam * eih.parent_se3_camera.inverse();
        let Ok(sol) = cell
            .robot()
            .ik(&base_se3_tool0, cell.home_q(), &IkOptions::default())
        else {
            continue;
        };
        let reached = cell.robot().tcp_pose(&sol.q);
        let ik_err = reached.inverse() * base_se3_tool0;
        if ik_err.translation.vector.norm() > 1e-5 || ik_err.rotation.angle() > 1e-4 {
            continue;
        }

        let rot_off = goal.rotation.inverse() * part_se3_cam_start.rotation;
        return Ok(PoseReachDraw {
            part_pose_mm_deg: part,
            start_offset: off,
            start_offset_pos_mm: (off[0] * off[0] + off[1] * off[1] + off[2] * off[2]).sqrt(),
            start_offset_rot_deg: rot_off.angle().to_degrees(),
            rejected_draws: attempt,
            initial_q: sol.q,
        });
    }
    bail!(
        "no start pose with the part fully in view found in {MAX_DRAW_ATTEMPTS} draws (seed {seed})"
    )
}

/// Part pose reported by perception against the true pose, for scoring and display only.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PartDetection {
    /// Simulation time of the image the measurement came from (s).
    pub capture_time_s: f64,
    /// Measured part pose in the assumed table frame `[x_mm, y_mm, yaw_deg]`.
    pub detected_mm_deg: [f64; 3],
    /// True part pose in the table frame at that time `[x_mm, y_mm, yaw_deg]`.
    pub true_mm_deg: [f64; 3],
    /// Position error of the measurement in all three axes (mm).
    pub pos_err_mm: f64,
    /// Absolute yaw error of the measurement (deg).
    pub yaw_err_deg: f64,
    /// Angle between the measured and the true part normal (deg).
    #[serde(default)]
    pub tilt_err_deg: f64,
}

impl PartDetection {
    /// Score a measured part pose against the true one, both in the table frame.
    fn new(capture_time_s: f64, detected: &Isometry3<f64>, truth: &Isometry3<f64>) -> Self {
        let detected_mm_deg = table_pose_mm_deg(detected);
        let true_mm_deg = table_pose_mm_deg(truth);
        let normal_angle =
            (detected.rotation * Vector3::z()).angle(&(truth.rotation * Vector3::z()));
        Self {
            capture_time_s,
            detected_mm_deg,
            true_mm_deg,
            pos_err_mm: m_to_mm((detected.translation.vector - truth.translation.vector).norm()),
            yaw_err_deg: wrap_angle_rad((detected_mm_deg[2] - true_mm_deg[2]).to_radians())
                .to_degrees()
                .abs(),
            tilt_err_deg: normal_angle.to_degrees(),
        }
    }
}

/// Statistics of the part-pose measurement error over a run (scoring only).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DetectionStats {
    /// Number of usable measurements, at least one.
    pub count: usize,
    /// The first usable measurement (the one look-then-move acts on).
    pub first: PartDetection,
    /// The last usable measurement.
    pub last: PartDetection,
    /// RMS position error over all usable measurements (mm).
    pub pos_err_rms_mm: f64,
    /// Largest position error (mm).
    pub pos_err_max_mm: f64,
    /// RMS yaw error (deg).
    pub yaw_err_rms_deg: f64,
    /// Largest yaw error (deg).
    pub yaw_err_max_deg: f64,
    /// RMS tilt error (deg).
    #[serde(default)]
    pub tilt_err_rms_deg: f64,
    /// Largest tilt error (deg).
    #[serde(default)]
    pub tilt_err_max_deg: f64,
}

/// Per-run pose-reach metrics, scored against ground truth by `vg-eval`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PoseReachMetrics {
    /// Final position error of the camera relative to the part (mm).
    pub final_pos_err_mm: f64,
    /// Final orientation error of the camera relative to the part (deg).
    pub final_rot_err_deg: f64,
    /// Final pose within the declared tolerance.
    pub success: bool,
    /// Earliest time from which the pose error stays within the tolerance until the end of
    /// the run (s); `None` means the run did not converge.
    pub time_to_converge_s: Option<f64>,
    /// Cartesian path length of the camera (mm).
    pub path_length_mm: f64,
    /// Straight-line distance from the start to the goal camera position (mm).
    pub start_distance_mm: f64,
    /// Peak Cartesian speed of the camera (mm/s).
    pub peak_speed_mm_s: f64,
    /// A model point of the part left the true image at some step.
    pub fov_exit: bool,
    /// Number of steps with a model point outside the true image.
    pub fov_exit_steps: usize,
    /// Number of captured frames that reached the controller without a usable measurement
    /// (part clipped or not found by perception, or the frame dropped in transport).
    pub lost_frames: usize,
    /// Number of captured frames.
    pub total_frames: usize,
    /// Joint limits that acted in the run.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub joint_limits: Option<JointLimitsSummary>,
    /// Steps in which any limit of the motion acted: position, speed or acceleration of a joint,
    /// or the speed limit of the controller.
    pub saturation_steps: usize,
    /// `saturation_steps` over the number of steps.
    pub saturation_fraction: f64,
    /// Steps on which the singularity guard was active.
    pub singularity_guard_steps: usize,
    /// The law latched a safe stop.
    pub stopped: bool,
    /// Why the run failed (empty on success).
    pub failure_reasons: Vec<String>,
}

/// Everything a consumer needs to show one pose-reach run next to its [`ExperimentLog`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PoseReachReport {
    /// Scenario slug.
    pub scenario: String,
    /// Evidence tier of the observations.
    pub fidelity: FidelityTier,
    /// Seed.
    pub seed: u64,
    /// Guidance law.
    pub law: GuidanceLawKind,
    /// Display name of the law.
    pub law_label: String,
    /// Estimator requested.
    pub use_estimator: bool,
    /// Estimator actually in the loop (false for look-then-move).
    pub estimator_applied: bool,
    /// Goal camera pose in the part frame.
    pub part_se3_cam_goal: Isometry3<f64>,
    /// Goal camera pose in the world frame for the true part pose at `t = 0` (display only).
    pub true_world_se3_cam_goal: Isometry3<f64>,
    /// Declared final-pose tolerance.
    pub tolerance: PoseTolerance,
    /// Part model points (part frame, m).
    pub feature_points_m: Vec<[f64; 3]>,
    /// Goal pixels of the model points.
    pub goal_pixels: Vec<[f64; 2]>,
    /// Nominal part outline (part frame, mm).
    pub part_outline_mm: Vec<[f64; 2]>,
    /// The seeded task draw.
    pub draw: PoseReachDraw,
    /// Detected against true part pose (scoring/display; never fed back). Absent for a run without
    /// a usable measurement.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detection: Option<DetectionStats>,
    /// Metrics.
    pub metrics: PoseReachMetrics,
    /// Simulation time of every step (s).
    pub time_s: Vec<f64>,
    /// Position error to the goal at every step (mm).
    pub pos_err_mm: Vec<f64>,
    /// Orientation error to the goal at every step (deg).
    pub rot_err_deg: Vec<f64>,
}

/// A completed pose-reach run.
#[derive(Clone, Debug)]
pub struct PoseReachOutcome {
    /// Full replayable log.
    pub log: ExperimentLog,
    /// Task, draw and metrics.
    pub report: PoseReachReport,
}

fn table_pose_mm_deg(table_se3_part: &Isometry3<f64>) -> [f64; 3] {
    let p = Pose2D::from_isometry(table_se3_part);
    [m_to_mm(p.x_m), m_to_mm(p.y_m), p.yaw_rad.to_degrees()]
}

fn point_overlay(resolution: [u32; 2], obs: &[[f64; 2]], goal: &[[f64; 2]]) -> OverlaySnapshot2D {
    OverlaySnapshot2D {
        width: resolution[0],
        height: resolution[1],
        polylines: vec![goal_polyline(goal)],
        points: obs
            .iter()
            .map(|p| OverlayPoint2D {
                u: p[0] as f32,
                v: p[1] as f32,
                valid: true,
            })
            .collect(),
    }
}

struct ProjectedPartFeatures {
    pixels: Vec<[f64; 2]>,
    depths_m: Vec<f64>,
    normal_cam: [f64; 3],
}

fn project_measured_part_into_eih(
    assumed: &AssumedCalibration,
    assumed_cam_now: &Isometry3<f64>,
    world_se3_part: &Isometry3<f64>,
    object_points_m: &[[f64; 3]],
) -> Result<Option<ProjectedPartFeatures>> {
    let cam = CalibrationBridge::to_calib_camera(&assumed.wrist_camera()?.params)?;
    let cam_se3_part = assumed_cam_now.inverse() * world_se3_part;
    let mut pixels = Vec::with_capacity(object_points_m.len());
    let mut depths_m = Vec::with_capacity(object_points_m.len());
    for &[x, y, z] in object_points_m {
        let p = cam_se3_part * Point3::new(x, y, z);
        if p.z <= 1e-3 {
            return Ok(None);
        }
        let Some(px) = cam.project_point(&p) else {
            return Ok(None);
        };
        pixels.push([px.x, px.y]);
        depths_m.push(p.z);
    }
    Ok(Some(ProjectedPartFeatures {
        pixels,
        depths_m,
        normal_cam: face_normal_cam(&cam_se3_part, object_points_m),
    }))
}

#[allow(clippy::too_many_arguments)]
fn measure_stereo_observation(
    m: &StereoPartPoseMeasurement,
    assumed: &AssumedCalibration,
    assumed_cam_now: &Isometry3<f64>,
    task: &PoseReachTask,
    resolution: [u32; 2],
    goal_pixels: &[[f64; 2]],
    max_residual_rms_mm: f64,
) -> Result<(
    ObservationStatus,
    f64,
    Option<PointSetObservation>,
    Option<OverlaySnapshot2D>,
)> {
    let Some(projected) = project_measured_part_into_eih(
        assumed,
        assumed_cam_now,
        &m.world_se3_part,
        &task.feature_points_m,
    )?
    else {
        return Ok((ObservationStatus::OutOfView, 0.0, None, None));
    };
    let support = m.support_left.min(m.support_right);
    let quality = (support * (1.0 - m.residual_rms_mm / max_residual_rms_mm)).clamp(0.0, 1.0);
    let overlay = point_overlay(resolution, &projected.pixels, goal_pixels);
    Ok((
        ObservationStatus::Valid,
        quality,
        Some(PointSetObservation {
            object_points_m: task.feature_points_m.clone(),
            observed_pixels: projected.pixels,
            goal_pixels: goal_pixels.to_vec(),
            feature_depths_m: Some(projected.depths_m),
            surface_normal_cam: Some(projected.normal_cam),
        }),
        Some(overlay),
    ))
}

#[allow(clippy::too_many_arguments)]
fn sample_stereo_rig_pose(
    caches: &(RayCache, RayCache),
    rig: &vg_core::StereoRigCalibration,
    pose_left: &Isometry3<f64>,
    pose_right: &Isometry3<f64>,
    assumed_left: &Isometry3<f64>,
    render_ctx: &vg_sim::CellRenderContext,
    true_world_se3_part: &Isometry3<f64>,
    scene: &SceneShapeSpec,
    render_cfg: &RenderConfig,
    part_model: &PartModel,
    stereo_cfg: &StereoPartPoseConfig,
    rng: &mut DeterministicRng,
) -> (
    std::result::Result<StereoPartPoseMeasurement, PerceptionError>,
    vision_metrology::Image<u8>,
) {
    let img_l = render_planar_image(
        &caches.0,
        render_ctx,
        pose_left,
        true_world_se3_part,
        scene,
        render_cfg,
        rng,
    );
    let img_r = render_planar_image(
        &caches.1,
        render_ctx,
        pose_right,
        true_world_se3_part,
        scene,
        render_cfg,
        rng,
    );
    let meas = measure_stereo_part_pose(&img_l, &img_r, part_model, rig, assumed_left, stereo_cfg);
    (meas, img_l)
}

fn goal_polyline(goal: &[[f64; 2]]) -> OverlayPolyline2D {
    OverlayPolyline2D {
        label: "goal_features".to_owned(),
        points: goal.iter().map(|p| [p[0] as f32, p[1] as f32]).collect(),
        closed: true,
    }
}

/// Run one pose-reach scenario in the cell that `cfg` names. `cfg` must have the task `pose_reach`.
pub fn run_pose_reach(cfg: &ScenarioConfig) -> Result<PoseReachOutcome> {
    run_pose_reach_with(cfg.own_cell()?, cfg, RunOptions::default())
}

/// Same as [`run_pose_reach`] in `cell` and with [`RunOptions`] (e.g. a passive frame sink for every
/// tier B image fed to perception).
pub fn run_pose_reach_with(
    cell: &Cell,
    cfg: &ScenarioConfig,
    opts: RunOptions<'_>,
) -> Result<PoseReachOutcome> {
    if cfg.fidelity() == FidelityTier::SyntheticImage {
        run_with_sensor::<true>(cell, cfg, opts)
    } else {
        run_with_sensor::<false>(cell, cfg, opts)
    }
}

/// [`run_pose_reach`] for analytical scenarios (tier A) only; every other tier is refused. A program
/// that calls only this function contains neither the renderer nor the image processing (the book's
/// demos).
pub fn run_pose_reach_analytical(cfg: &ScenarioConfig) -> Result<PoseReachOutcome> {
    ensure!(
        cfg.fidelity() == FidelityTier::Analytical,
        "scenario `{}` is tier {}; this runner has only analytical observations (tier A)",
        cfg.id.slug(),
        cfg.fidelity().code()
    );
    run_with_sensor::<false>(cfg.own_cell()?, cfg, RunOptions::default())
}

/// `IMAGE`: the wrist or ceiling cameras deliver rendered images (tier B), not projected points.
fn run_with_sensor<const IMAGE: bool>(
    cell: &Cell,
    cfg: &ScenarioConfig,
    opts: RunOptions<'_>,
) -> Result<PoseReachOutcome> {
    let frame_sink = opts.frame_sink;
    let wants_images =
        frame_sink.is_some() || opts.step_sink.as_ref().is_some_and(|s| s.wants_images());
    let spec = cfg
        .pose_reach()
        .context("scenario has no pose-reach specification")?;
    let run_clock = WallClock::start();
    let files = RunFiles::for_run(cfg, opts.files, opts.workpieces)?;
    let cell = scenario_workcell(cell, cfg)?;
    let draw = sample_draw(spec, cfg.seed, &cell)?;
    // Sensor/actuator noise stream: independent of the draw and of the law.
    let rng = DeterministicRng::new(cfg.seed).fork(0x5E50_0002);
    let mode = PoseReachMode::<IMAGE>::new(cfg, spec, &cell, draw, wants_images)?;
    let q0 = mode.draw.initial_q.clone();
    let kernel = LoopKernel::new(cfg, &cell, files, rng, q0, run_clock);
    run_loop(kernel, mode, frame_sink, opts.step_sink)
}

/// `true` when every model point projects into the true eye-in-hand image.
type FovCheck = Box<dyn Fn(&Isometry3<f64>, &Isometry3<f64>) -> bool>;

/// Measurement of one frame: status, quality and the point-set payload.
type PartObservation = (ObservationStatus, f64, Option<PointSetObservation>);

/// The observation of an image that gave no measurement: a lost frame, never a substitute
/// measurement.
///
/// # Errors
/// `why`, if the measurement cannot run with this calibration or these settings.
fn unmeasured(why: PerceptionError) -> Result<PartObservation> {
    match why {
        why if why.is_wrong_setup() => Err(why.into()),
        PerceptionError::OutOfView(_) => Ok((ObservationStatus::OutOfView, 0.0, None)),
        _ => Ok((ObservationStatus::Lost, 0.0, None)),
    }
}

/// The G1 pose-reach loop: measure the part (tier A projection or tier B perception,
/// mono or stereo), feed the guidance law (optionally through the target pose filter and
/// the FOV governor), and score the camera pose against the true part.
struct PoseReachMode<'a, const IMAGE: bool> {
    spec: &'a PoseReachSpec,
    part_plane: Isometry3<f64>,
    initial_part_pose: Pose2D,
    draw: PoseReachDraw,
    resolution: [u32; 2],
    eih_cache: Option<RayCache>,
    /// Noise of the views rendered only for a sink, so that watching a run cannot change it.
    sink_rng: DeterministicRng,
    wrist_caches: Option<(RayCache, RayCache)>,
    ceil_caches: Option<(RayCache, RayCache)>,
    scene: SceneShapeSpec,
    part_model: PartModel,
    task: PoseReachTask,
    goal_pixels: Vec<[f64; 2]>,
    law: Box<dyn GuidanceLaw>,
    fov_governor: FovReferenceGovernor,
    filter: Option<TargetPoseFilter>,
    max_stale_s: f64,
    in_true_view: FovCheck,
    channel: ObsChannel<PointSetObservation>,
    last_scored_seq: Option<u64>,
    detections: Vec<PartDetection>,
    total_frames: usize,
    lost_frames: usize,
    fov_exit_steps: usize,
    true_goal_at_start: Option<Isometry3<f64>>,
    // Per-step state.
    desired_true_cam: Isometry3<f64>,
    overlay: Option<OverlaySnapshot2D>,
    step_stereo: StereoStepExt,
    predicted: Option<ObservationEnvelope<PointSetObservation>>,
}

fn stereo_rig_caches(rig: &vg_core::StereoRigCalibration) -> Result<(RayCache, RayCache)> {
    Ok((
        RayCache::build(&rig.left.params, rig.left.resolution)?,
        RayCache::build(&rig.right.params, rig.right.resolution)?,
    ))
}

impl<'a, const IMAGE: bool> PoseReachMode<'a, IMAGE> {
    fn new(
        cfg: &'a ScenarioConfig,
        spec: &'a PoseReachSpec,
        cell: &Workcell,
        draw: PoseReachDraw,
        has_sink: bool,
    ) -> Result<Self> {
        let assumed = cell.assumed_calibration();
        let true_cal = cell.true_calibration().inner();
        let true_eih = true_cal.wrist_camera()?;
        let true_eih_model = CalibrationBridge::to_calib_camera(&true_eih.params)?;
        let resolution = true_eih.resolution;
        let eih_cache = if IMAGE
            && (cfg.stereo_rig == StereoRigMode::Mono
                || (cfg.stereo_rig == StereoRigMode::CeilingStereo && has_sink))
        {
            Some(RayCache::build(&true_eih.params, resolution)?)
        } else {
            None
        };
        let wrist_caches = if IMAGE
            && matches!(
                cfg.stereo_rig,
                StereoRigMode::WristStereo | StereoRigMode::DualStereo
            ) {
            Some(stereo_rig_caches(true_cal.wrist_stereo()?)?)
        } else {
            None
        };
        let ceil_caches = if IMAGE
            && matches!(
                cfg.stereo_rig,
                StereoRigMode::CeilingStereo | StereoRigMode::DualStereo
            ) {
            Some(stereo_rig_caches(true_cal.external_stereo()?)?)
        } else {
            None
        };

        let task = spec.task();
        let goal_pixels = task
            .goal_pixels(assumed)?
            .context("goal view does not contain all model points")?;
        let law: Box<dyn GuidanceLaw> = build_guidance_law(
            spec.law,
            &task,
            &GuidanceConfig {
                look_then_move: spec.look_then_move,
                pbvs: spec.pbvs,
                ibvs: spec.ibvs,
                hybrid: spec.hybrid,
            },
        );
        let features = task.feature_points_m.clone();
        let in_true_view: FovCheck = Box::new(move |world_se3_cam, world_se3_part| {
            project_target_points_with_calib(
                &true_eih_model,
                resolution,
                world_se3_cam,
                world_se3_part,
                &features,
                0.0,
            )
            .is_some()
        });

        Ok(Self {
            spec,
            part_plane: cfg.table_se3_part_plane(),
            initial_part_pose: draw.part_pose(),
            draw,
            resolution,
            eih_cache,
            sink_rng: DeterministicRng::new(cfg.seed).fork(0x5E50_0003),
            wrist_caches,
            ceil_caches,
            scene: SceneShapeSpec::single(spec.part.shape()),
            part_model: spec.part.model(),
            task,
            goal_pixels,
            law,
            fov_governor: FovReferenceGovernor::new(spec.fov_governor),
            filter: spec
                .estimator_applied()
                .then(|| TargetPoseFilter::new(spec.filter)),
            max_stale_s: spec.pbvs.safety.max_stale_s,
            in_true_view,
            channel: ObsChannel::new(),
            last_scored_seq: None,
            detections: Vec::new(),
            total_frames: 0,
            lost_frames: 0,
            fov_exit_steps: 0,
            true_goal_at_start: None,
            desired_true_cam: Isometry3::identity(),
            overlay: None,
            step_stereo: StereoStepExt::default(),
            predicted: None,
        })
    }

    /// Render the wrist (`ceiling == false`) or ceiling stereo pair and measure the part.
    fn sample_stereo(
        &self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        render_cfg: &RenderConfig,
        ceiling: bool,
    ) -> Result<(
        std::result::Result<StereoPartPoseMeasurement, PerceptionError>,
        vision_metrology::Image<u8>,
    )> {
        let cell = k.cell;
        let assumed = cell.assumed_calibration().inner();
        let (caches, rig, assumed_left, true_pair, stereo_cfg) = if ceiling {
            (
                self.ceil_caches
                    .as_ref()
                    .context("ceiling caches missing")?,
                assumed.external_stereo()?,
                cell.assumed_world_se3_cam_ext_stereo(),
                s.poses.world_se3_cam_ext_stereo,
                StereoPartPoseConfig {
                    part_pose: PartPoseConfig {
                        max_scale_deviation: 0.40,
                        ..self.spec.perception
                    },
                    z_max_m: 1.80,
                    pixel_sigma_px: assumed.uncertainty.pixel_noise_floor_px,
                    ..StereoPartPoseConfig::default()
                },
            )
        } else {
            (
                self.wrist_caches.as_ref().context("wrist caches missing")?,
                assumed.wrist_stereo()?,
                cell.assumed_world_se3_cam_eih_stereo(&s.cap_q),
                s.poses.world_se3_cam_eih_stereo,
                StereoPartPoseConfig {
                    part_pose: PartPoseConfig {
                        max_scale_deviation: 0.35,
                        ..self.spec.perception
                    },
                    pixel_sigma_px: assumed.uncertainty.pixel_noise_floor_px,
                    ..StereoPartPoseConfig::default()
                },
            )
        };
        let missing = "the cell has no such stereo pair";
        let (assumed_left, _) = assumed_left.context(missing)?;
        let (pose_left, pose_right) = true_pair.context(missing)?;
        Ok(sample_stereo_rig_pose(
            caches,
            rig,
            &pose_left,
            &pose_right,
            &assumed_left,
            cell.render_context(),
            &s.true_world_se3_object,
            &self.scene,
            render_cfg,
            &self.part_model,
            &stereo_cfg,
            &mut k.rng,
        ))
    }

    /// Stereo measurement of the wrist or ceiling pair; sets the step overlay. The pitch of the
    /// pair is not checked on this path.
    fn stereo_observation(
        &mut self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        meas: std::result::Result<StereoPartPoseMeasurement, PerceptionError>,
    ) -> Result<PartObservation> {
        self.step_stereo.stereo_pitch_check = Some(StereoPitchVerdict::NotChecked);
        match meas {
            Ok(m) => {
                let (st, qv, obs, ov) = measure_stereo_observation(
                    &m,
                    k.cell.assumed_calibration(),
                    &s.assumed_cam_cap,
                    &self.task,
                    self.resolution,
                    &self.goal_pixels,
                    self.spec.perception.max_residual_rms_mm,
                )?;
                self.overlay = ov;
                Ok((st, qv, obs))
            }
            Err(why) => unmeasured(why),
        }
    }

    /// Tier B mono: render the eye-in-hand image and register the part outline.
    fn observe_mono(
        &mut self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        render_cfg: &RenderConfig,
        sink: Option<&mut dyn EihFrameSink>,
    ) -> Result<PartObservation> {
        let cell = k.cell;
        let cache = self.eih_cache.as_ref().context("mono eih cache missing")?;
        let image = render_planar_image(
            cache,
            cell.render_context(),
            &s.poses.world_se3_cam_eih,
            &s.true_world_se3_object,
            &self.scene,
            render_cfg,
            &mut k.rng,
        );
        if let Some(sink) = sink {
            sink.on_eih_frame(s.step_idx, s.t_sim, &image);
        }
        match measure_part_pose(
            &image,
            &self.part_model,
            cell.assumed_calibration(),
            &s.assumed_cam_cap,
            &self.spec.perception,
        ) {
            Ok(m) => {
                let mut ov = m.overlay;
                ov.polylines.push(goal_polyline(&self.goal_pixels));
                self.overlay = Some(ov);
                let quality = (m.support
                    * (1.0 - m.residual_rms_mm / self.spec.perception.max_residual_rms_mm))
                    .clamp(0.0, 1.0);
                Ok((
                    ObservationStatus::Valid,
                    quality,
                    Some(PointSetObservation {
                        object_points_m: self.task.feature_points_m.clone(),
                        observed_pixels: m.feature_pixels,
                        goal_pixels: self.goal_pixels.clone(),
                        feature_depths_m: None,
                        surface_normal_cam: None,
                    }),
                ))
            }
            Err(why) => unmeasured(why),
        }
    }

    /// Tier B: render the configured rig and measure the part pose.
    fn observe_image(
        &mut self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        sink: Option<&mut dyn EihFrameSink>,
    ) -> Result<PartObservation> {
        let cfg = k.cfg;
        let t_sim = s.t_sim;
        let occluded = cfg
            .render_occlusion_window
            .is_some_and(|(s, e)| t_sim >= s && t_sim <= e);
        let render_cfg = RenderConfig {
            occlusion_rect_px: if occluded {
                Some([0, 0, self.resolution[0], self.resolution[1]])
            } else {
                cfg.render.occlusion_rect_px
            },
            ..cfg.render.clone()
        };
        match cfg.stereo_rig {
            StereoRigMode::Mono => self.observe_mono(k, s, &render_cfg, sink),
            StereoRigMode::WristStereo => {
                let (meas, img_l) = self.sample_stereo(k, s, &render_cfg, false)?;
                if let Some(sink) = sink {
                    sink.on_eih_frame(s.step_idx, t_sim, &img_l);
                }
                self.stereo_observation(k, s, meas)
            }
            StereoRigMode::CeilingStereo => {
                let (meas, _) = self.sample_stereo(k, s, &render_cfg, true)?;
                // The sink still sees the wrist view, which the run itself does not use: render
                // it only when a sink is attached, with noise from the sink's own stream.
                if let (Some(sink), Some(sink_cache)) = (sink, self.eih_cache.as_ref()) {
                    let eih_vis = render_planar_image(
                        sink_cache,
                        k.cell.render_context(),
                        &s.poses.world_se3_cam_eih,
                        &s.true_world_se3_object,
                        &self.scene,
                        &render_cfg,
                        &mut self.sink_rng,
                    );
                    sink.on_eih_frame(s.step_idx, t_sim, &eih_vis);
                }
                self.stereo_observation(k, s, meas)
            }
            StereoRigMode::DualStereo => {
                let (w_meas, img_wl) = self.sample_stereo(k, s, &render_cfg, false)?;
                if let Some(sink) = sink {
                    sink.on_eih_frame(s.step_idx, t_sim, &img_wl);
                }
                if w_meas.as_ref().is_err_and(|why| !why.is_wrong_setup()) {
                    let (c_meas, _) = self.sample_stereo(k, s, &render_cfg, true)?;
                    self.stereo_observation(k, s, c_meas)
                } else {
                    self.stereo_observation(k, s, w_meas)
                }
            }
        }
    }
}

impl<const IMAGE: bool> LoopMode for PoseReachMode<'_, IMAGE> {
    type Outcome = PoseReachOutcome;

    fn true_world_se3_object(
        &self,
        k: &LoopKernel<'_>,
        poses: &ResolvedCellPoses,
        t_sim: f64,
    ) -> Isometry3<f64> {
        poses.world_se3_table
            * self.part_plane
            * k.cfg
                .object_motion
                .table_se3_object(&self.initial_part_pose, t_sim)
    }

    fn begin_step(&mut self, _k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
        self.desired_true_cam = s.true_world_se3_object * self.task.part_se3_cam_goal;
        self.true_goal_at_start.get_or_insert(self.desired_true_cam);
        Ok(())
    }

    fn capture(
        &mut self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        sink: Option<&mut dyn EihFrameSink>,
    ) -> Result<()> {
        self.total_frames += 1;
        let (status, quality, payload) = if IMAGE {
            self.observe_image(k, s, sink)?
        } else {
            let out = observe_point_set_mode_a(
                k.cell.true_calibration(),
                &s.poses.world_se3_cam_eih,
                &s.true_world_se3_object,
                &self.task.feature_points_m,
                &self.goal_pixels,
                k.cfg.timing.pixel_noise_std_px,
                &mut k.rng,
            )?;
            if let Some(p) = out.2.as_ref() {
                self.overlay = Some(point_overlay(
                    self.resolution,
                    &p.observed_pixels,
                    &self.goal_pixels,
                ));
            }
            out
        };
        k.push(&mut self.channel, Capture::eih(s, status, quality, payload));
        Ok(())
    }

    fn deliver(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
        self.channel.poll(s.t_sim);

        // Score each delivered measurement once against the true part pose at its capture
        // time. This never reaches the law.
        let assumed = k.cell.assumed_calibration();
        if let Some(env) = self.channel.latest()
            && self.last_scored_seq != Some(env.seq)
        {
            self.last_scored_seq = Some(env.seq);
            // Lost to perception (part clipped or not found) or to transport (dropout).
            if !env.status.is_usable() || env.payload.is_none() {
                self.lost_frames += 1;
            }
            if env.status.is_usable()
                && let Some(obs) = env.payload.as_ref()
                && let Some(world_se3_part) = estimate_world_se3_object(env, obs, assumed)?
            {
                let detected = assumed.world_se3_table()?.inverse() * world_se3_part;
                let truth = self.part_plane
                    * k.cfg
                        .object_motion
                        .table_se3_object(&self.initial_part_pose, env.capture_time_s);
                self.detections
                    .push(PartDetection::new(env.capture_time_s, &detected, &truth));
            }
        }
        Ok(())
    }

    fn control(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<RobotCommand> {
        let assumed = k.cell.assumed_calibration();
        let robot = k.cell.robot();
        self.predicted = match self.filter.as_mut() {
            Some(f) => f.step(s.t_sim, self.channel.latest(), assumed, &s.assumed_cam_now)?,
            None => None,
        };
        let law_input = self.predicted.as_ref().or(self.channel.latest());
        let raw_command = self.law.step(s.t_sim, robot, &k.q, assumed, law_input)?;
        let command = self
            .fov_governor
            .govern(robot, &k.q, assumed, law_input, raw_command)?;
        let newest = self.channel.latest();
        let predicted = self
            .filter
            .as_ref()
            .is_some_and(|f| f.is_predicting(newest));
        // The governor can make a hold of a motion, and the law has not seen that. Nor can it see
        // that the filter bridges a lost image.
        Ok(self.law.judge(s.t_sim, command, predicted))
    }

    fn score(
        &mut self,
        _k: &LoopKernel<'_>,
        s: &StepCtx,
        _command: &RobotCommand,
    ) -> Result<StepExtras> {
        let mut observation = match self.predicted.as_ref() {
            Some(p) => base_summary(s.t_sim, Some(p), self.max_stale_s),
            None => self.channel.summary(s.t_sim, self.max_stale_s),
        };
        observation.is_predicted = self.predicted.is_some();

        // Ground-truth scoring: achieved camera pose relative to the true part.
        let cam_err = self.desired_true_cam.inverse() * s.poses.world_se3_cam_eih;
        let pos_mm = m_to_mm(cam_err.translation.vector.norm());
        let rot_deg = cam_err.rotation.angle().to_degrees();
        let x_axis = cam_err.rotation * Vector3::x();
        let tol = &self.spec.tolerance;
        let error = TaskError {
            cross_track_mm: Some(m_to_mm(cam_err.translation.vector.y)),
            along_track_mm: m_to_mm(cam_err.translation.vector.x),
            standoff_mm: Some(-m_to_mm(cam_err.translation.vector.z)),
            yaw_deg: Some(x_axis.y.atan2(x_axis.x).to_degrees()),
            pose_pos_mm: Some(pos_mm),
            pose_rot_deg: Some(rot_deg),
            tilt_along_deg: None,
            tilt_across_deg: None,
            progress_frac: Some(if pos_mm <= tol.pos_mm && rot_deg <= tol.rot_deg {
                1.0
            } else {
                0.0
            }),
        };
        if !(self.in_true_view)(&s.poses.world_se3_cam_eih, &s.true_world_se3_object) {
            self.fov_exit_steps += 1;
        }
        Ok(StepExtras {
            overlay: self.overlay.take(),
            stereo: std::mem::take(&mut self.step_stereo),
            ..StepExtras::new(observation, error)
        })
    }

    fn finish(self, k: LoopKernel<'_>, steps: Vec<StepRecord>) -> Result<PoseReachOutcome> {
        let cfg = k.cfg;
        let spec = self.spec;
        let metrics = score_run(
            &steps,
            &spec.tolerance,
            self.lost_frames,
            self.total_frames,
            self.fov_exit_steps,
        );
        let mut summary = summarize_scenario(&steps, k.total_wall_ms(), cfg);
        add_failures(&mut summary, metrics.failure_reasons.iter().cloned());
        summary.settling_time_s = metrics.time_to_converge_s;
        add_tool_miss(&mut summary, k.cell, &self.task.part_se3_cam_goal, &steps);

        let report = PoseReachReport {
            scenario: cfg.id.slug().to_owned(),
            fidelity: cfg.fidelity(),
            seed: cfg.seed,
            law: spec.law,
            law_label: spec.law.label().to_owned(),
            use_estimator: spec.use_estimator,
            estimator_applied: spec.estimator_applied(),
            part_se3_cam_goal: self.task.part_se3_cam_goal,
            true_world_se3_cam_goal: self.true_goal_at_start.unwrap_or_else(Isometry3::identity),
            tolerance: spec.tolerance,
            feature_points_m: self.task.feature_points_m,
            goal_pixels: self.goal_pixels,
            part_outline_mm: self.part_model.outline_mm,
            draw: self.draw,
            detection: detection_stats(&self.detections),
            metrics,
            time_s: steps.iter().map(|s| s.sim_time_s).collect(),
            pos_err_mm: steps.iter().filter_map(|s| s.error.pose_pos_mm).collect(),
            rot_err_deg: steps.iter().filter_map(|s| s.error.pose_rot_deg).collect(),
        };
        let log = k.experiment_log(steps, summary, Vec::new())?;
        Ok(PoseReachOutcome { log, report })
    }
}

/// `None` for a run without a usable measurement.
fn detection_stats(d: &[PartDetection]) -> Option<DetectionStats> {
    let (first, last) = (d.first()?.clone(), d.last()?.clone());
    let rms_max = |get: fn(&PartDetection) -> f64| {
        let sum_sq: f64 = d.iter().map(|x| get(x).powi(2)).sum();
        let max = d.iter().map(get).fold(0.0, f64::max);
        ((sum_sq / d.len() as f64).sqrt(), max)
    };
    let (pos_err_rms_mm, pos_err_max_mm) = rms_max(|x| x.pos_err_mm);
    let (yaw_err_rms_deg, yaw_err_max_deg) = rms_max(|x| x.yaw_err_deg);
    let (tilt_err_rms_deg, tilt_err_max_deg) = rms_max(|x| x.tilt_err_deg);
    Some(DetectionStats {
        count: d.len(),
        first,
        last,
        pos_err_rms_mm,
        pos_err_max_mm,
        yaw_err_rms_deg,
        yaw_err_max_deg,
        tilt_err_rms_deg,
        tilt_err_max_deg,
    })
}

fn score_run(
    steps: &[StepRecord],
    tol: &PoseTolerance,
    lost_frames: usize,
    total_frames: usize,
    fov_exit_steps: usize,
) -> PoseReachMetrics {
    // An error that was not measured is not within any tolerance.
    let errors = |s: &StepRecord| {
        (
            s.error.pose_pos_mm.unwrap_or(f64::INFINITY),
            s.error.pose_rot_deg.unwrap_or(f64::INFINITY),
        )
    };
    let within = |s: &StepRecord| {
        let (pos_mm, rot_deg) = errors(s);
        pos_mm <= tol.pos_mm && rot_deg <= tol.rot_deg
    };
    let (final_pos, final_rot) = steps.last().map_or((f64::INFINITY, f64::INFINITY), errors);
    let mut settled = None;
    for s in steps.iter().rev() {
        if within(s) {
            settled = Some(s.sim_time_s);
        } else {
            break;
        }
    }

    let dt = if steps.len() >= 2 {
        (steps[1].sim_time_s - steps[0].sim_time_s).max(1e-6)
    } else {
        0.01
    };
    let mut path_m = 0.0;
    let mut peak_m_s = 0.0_f64;
    for w in steps.windows(2) {
        let d = (w[1].true_world_se3_cam.translation.vector
            - w[0].true_world_se3_cam.translation.vector)
            .norm();
        path_m += d;
        peak_m_s = peak_m_s.max(d / dt);
    }
    let saturation_steps = steps
        .iter()
        .filter(|s| s.actuator_saturated || s.command.status == ControllerStatus::LimitSaturated)
        .count();
    let singularity_guard_steps = steps
        .iter()
        .filter(|s| s.command.status == ControllerStatus::SingularityGuard)
        .count();
    let stopped = steps
        .iter()
        .any(|s| s.command.status == ControllerStatus::Stopped);

    let mut failure_reasons = Vec::new();
    if exceeds(final_pos, tol.pos_mm) {
        failure_reasons.push(format!(
            "final position error {final_pos:.3} mm > tolerance {:.3} mm",
            tol.pos_mm
        ));
    }
    if exceeds(final_rot, tol.rot_deg) {
        failure_reasons.push(format!(
            "final orientation error {final_rot:.3} deg > tolerance {:.3} deg",
            tol.rot_deg
        ));
    }
    if stopped {
        failure_reasons.push("controller latched a safe stop (target lost)".to_owned());
    }
    let joint_limits = joint_limits(steps, dt);
    failure_reasons.extend(joint_limit_failure(joint_limits.as_ref()));

    PoseReachMetrics {
        final_pos_err_mm: final_pos,
        final_rot_err_deg: final_rot,
        success: failure_reasons.is_empty(),
        time_to_converge_s: settled,
        path_length_mm: m_to_mm(path_m),
        start_distance_mm: steps.first().map_or(0.0, |s| errors(s).0),
        peak_speed_mm_s: m_to_mm(peak_m_s),
        fov_exit: fov_exit_steps > 0,
        fov_exit_steps,
        lost_frames,
        total_frames,
        joint_limits,
        saturation_steps,
        saturation_fraction: if steps.is_empty() {
            0.0
        } else {
            saturation_steps as f64 / steps.len() as f64
        },
        singularity_guard_steps,
        stopped,
        failure_reasons,
    }
}

/// One law configuration compared in a Monte Carlo batch.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct LawVariant {
    /// Guidance law.
    pub law: GuidanceLawKind,
    /// Target pose filter / delay compensation in the loop.
    pub use_estimator: bool,
}

impl LawVariant {
    /// Every law without the estimator, and every closed-loop law with it.
    #[must_use]
    pub fn all() -> Vec<Self> {
        let mut out = Vec::new();
        for law in GuidanceLawKind::ALL {
            out.push(Self {
                law,
                use_estimator: false,
            });
            if law.supports_estimator() {
                out.push(Self {
                    law,
                    use_estimator: true,
                });
            }
        }
        out
    }

    /// Display label, e.g. `"IBVS + estimator"`.
    #[must_use]
    pub fn label(&self) -> String {
        if self.use_estimator {
            format!("{} + estimator", self.law.label())
        } else {
            self.law.label().to_owned()
        }
    }
}

/// Outcome of one trial of one law variant.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TrialRecord {
    /// Trial index (`0..trials`); the same index means the same conditions for every law.
    pub trial: usize,
    /// Seed of this trial (`base_seed + trial`).
    pub seed: u64,
    /// Guidance law.
    pub law: GuidanceLawKind,
    /// Estimator in the loop.
    pub use_estimator: bool,
    /// Start position offset magnitude (mm).
    pub start_offset_pos_mm: f64,
    /// Start orientation offset magnitude (deg).
    pub start_offset_rot_deg: f64,
    /// True part pose `[x_mm, y_mm, yaw_deg]`.
    pub part_pose_mm_deg: [f64; 3],
    /// Final pose within tolerance.
    pub success: bool,
    /// Final position error (mm).
    pub final_pos_err_mm: f64,
    /// Final orientation error (deg).
    pub final_rot_err_deg: f64,
    /// Time to converge (s), `None` if the run did not converge.
    pub time_to_converge_s: Option<f64>,
    /// Camera path length (mm).
    pub path_length_mm: f64,
    /// Peak camera speed (mm/s).
    pub peak_speed_mm_s: f64,
    /// A model point left the image.
    pub fov_exit: bool,
    /// Frames without a usable measurement.
    pub lost_frames: usize,
    /// Fraction of steps in which any limit of the motion acted, as [`PoseReachMetrics`] counts.
    pub saturation_fraction: f64,
    /// Steps with the singularity guard active.
    pub singularity_guard_steps: usize,
    /// The law latched a safe stop.
    pub stopped: bool,
    /// First failure reason, if any.
    pub failure: Option<String>,
}

/// Median, 95th percentile and maximum of a sample (nearest-rank).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Quantiles {
    /// Median.
    pub p50: f64,
    /// 95th percentile.
    pub p95: f64,
    /// Maximum.
    pub max: f64,
}

fn quantiles(values: &[f64]) -> Option<Quantiles> {
    if values.is_empty() {
        return None;
    }
    let mut v = values.to_vec();
    v.sort_by(f64::total_cmp);
    Some(Quantiles {
        p50: percentile_nearest_rank(&v, 0.5),
        p95: percentile_nearest_rank(&v, 0.95),
        max: v[v.len() - 1],
    })
}

/// Aggregate of all trials of one law variant.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LawSummary {
    /// Guidance law.
    pub law: GuidanceLawKind,
    /// Estimator in the loop.
    pub use_estimator: bool,
    /// Display label.
    pub label: String,
    /// Number of trials (denominator of every rate).
    pub trials: usize,
    /// Trials whose final pose is within tolerance (numerator of the success rate).
    pub successes: usize,
    /// `successes / trials`.
    pub success_rate: f64,
    /// Final position error over all trials (mm).
    pub final_pos_err_mm: Quantiles,
    /// Final orientation error over all trials (deg).
    pub final_rot_err_deg: Quantiles,
    /// Trials that converged (stayed within tolerance to the end of the run).
    pub converged: usize,
    /// Time to converge over the converged trials (s); `None` when none converged.
    pub time_to_converge_s: Option<Quantiles>,
    /// Trials in which a model point left the image.
    pub fov_exit_trials: usize,
    /// Trials with at least one frame without a usable measurement.
    pub observation_loss_trials: usize,
    /// Trials with at least one step in which a limit of the motion acted.
    pub saturation_trials: usize,
    /// Mean fraction of the steps in which a limit of the motion acted.
    pub mean_saturation_fraction: f64,
    /// Trials in which the singularity guard was active.
    pub singularity_guard_trials: usize,
    /// Trials that ended in a latched safe stop.
    pub stopped_trials: usize,
    /// Mean camera path length (mm).
    pub mean_path_length_mm: f64,
    /// Mean peak camera speed (mm/s).
    pub mean_peak_speed_mm_s: f64,
}

/// Result of [`run_pose_reach_monte_carlo`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MonteCarloReport {
    /// Scenario slug.
    pub scenario: String,
    /// Evidence tier.
    pub fidelity: FidelityTier,
    /// Seed of trial 0; trial `k` uses `base_seed + k`.
    pub base_seed: u64,
    /// Trials per law variant.
    pub trials: usize,
    /// Declared final-pose tolerance.
    pub tolerance: PoseTolerance,
    /// Box of part poses.
    pub part_box: PartPoseBox,
    /// Box of start poses.
    pub start_box: StartPoseBox,
    /// One-line statement of the perturbations in force.
    pub perturbations: String,
    /// One row per law variant, in request order.
    pub summary: Vec<LawSummary>,
    /// Per-trial records, grouped by variant in request order, then by trial.
    pub records: Vec<TrialRecord>,
    /// Simulated duration of one run (s).
    pub sim_duration_s: f64,
    /// Wall-clock time of the whole batch (ms).
    pub wall_time_ms: f64,
}

fn describe_perturbations(cfg: &ScenarioConfig) -> String {
    let m = &cfg.calibration_mismatch;
    let latency = if let Some(p) = cfg.timing.pipeline_latency {
        format!(
            "staged latency {:.0} ms ± {:.0} ms",
            p.stages(0.0).total_delay_s() * 1e3,
            p.inference_jitter_s * 1e3
        )
    } else {
        format!(
            "delay {:.0} ms ± {:.0} ms",
            cfg.timing.delay_s * 1e3,
            cfg.timing.jitter_s * 1e3
        )
    };
    let sensing = if cfg.fidelity() == FidelityTier::SyntheticImage {
        format!("image noise {:.1} DN", cfg.render.noise_std_dn)
    } else {
        format!("pixel noise {:.2} px", cfg.timing.pixel_noise_std_px)
    };
    format!(
        "{sensing}; hand-eye error [{:.1}, {:.1}, {:.1}] mm / {:.1} deg; {latency}; camera {:.0} Hz",
        m.eih_dx_mm, m.eih_dy_mm, m.eih_dz_mm, m.eih_dyaw_deg, cfg.timing.camera_fps
    )
}

fn summarize_variant(variant: LawVariant, records: &[&TrialRecord]) -> LawSummary {
    let n = records.len();
    let nf = n.max(1) as f64;
    let count = |f: &dyn Fn(&TrialRecord) -> bool| records.iter().filter(|r| f(r)).count();
    let successes = count(&|r| r.success);
    let conv: Vec<f64> = records
        .iter()
        .filter_map(|r| r.time_to_converge_s)
        .collect();
    LawSummary {
        law: variant.law,
        use_estimator: variant.use_estimator,
        label: variant.label(),
        trials: n,
        successes,
        success_rate: successes as f64 / nf,
        final_pos_err_mm: quantiles(
            &records
                .iter()
                .map(|r| r.final_pos_err_mm)
                .collect::<Vec<_>>(),
        )
        .unwrap_or_default(),
        final_rot_err_deg: quantiles(
            &records
                .iter()
                .map(|r| r.final_rot_err_deg)
                .collect::<Vec<_>>(),
        )
        .unwrap_or_default(),
        converged: conv.len(),
        time_to_converge_s: quantiles(&conv),
        fov_exit_trials: count(&|r| r.fov_exit),
        observation_loss_trials: count(&|r| r.lost_frames > 0),
        saturation_trials: count(&|r| r.saturation_fraction > 0.0),
        mean_saturation_fraction: records.iter().map(|r| r.saturation_fraction).sum::<f64>() / nf,
        singularity_guard_trials: count(&|r| r.singularity_guard_steps > 0),
        stopped_trials: count(&|r| r.stopped),
        mean_path_length_mm: records.iter().map(|r| r.path_length_mm).sum::<f64>() / nf,
        mean_peak_speed_mm_s: records.iter().map(|r| r.peak_speed_mm_s).sum::<f64>() / nf,
    }
}

fn trial_record(trial: usize, seed: u64, variant: LawVariant, r: &PoseReachReport) -> TrialRecord {
    let m = &r.metrics;
    TrialRecord {
        trial,
        seed,
        law: variant.law,
        use_estimator: variant.use_estimator,
        start_offset_pos_mm: r.draw.start_offset_pos_mm,
        start_offset_rot_deg: r.draw.start_offset_rot_deg,
        part_pose_mm_deg: r.draw.part_pose_mm_deg,
        success: m.success,
        final_pos_err_mm: m.final_pos_err_mm,
        final_rot_err_deg: m.final_rot_err_deg,
        time_to_converge_s: m.time_to_converge_s,
        path_length_mm: m.path_length_mm,
        peak_speed_mm_s: m.peak_speed_mm_s,
        fov_exit: m.fov_exit,
        lost_frames: m.lost_frames,
        saturation_fraction: m.saturation_fraction,
        singularity_guard_steps: m.singularity_guard_steps,
        stopped: m.stopped,
        failure: m.failure_reasons.first().cloned(),
    }
}

/// Seeded Monte Carlo comparison of guidance laws on one pose-reach scenario.
///
/// For each of `trials` seeds (`base_seed + k`) every variant runs on the identical part
/// pose, start pose and noise streams. Runs are distributed over the available CPU cores;
/// each run is self-contained and seeded, so the result does not depend on the thread
/// count or scheduling.
pub fn run_pose_reach_monte_carlo(
    base_cfg: &ScenarioConfig,
    variants: &[LawVariant],
    trials: usize,
    base_seed: u64,
) -> Result<MonteCarloReport> {
    run_pose_reach_monte_carlo_with(
        base_cfg,
        variants,
        trials,
        base_seed,
        &CancelFlag::default(),
    )
}

/// [`run_pose_reach_monte_carlo`] that ends early, with the error [`RunCancelled`], when
/// `cancel` is set.
///
/// # Errors
/// As [`run_pose_reach_monte_carlo`], and [`RunCancelled`].
pub fn run_pose_reach_monte_carlo_with(
    base_cfg: &ScenarioConfig,
    variants: &[LawVariant],
    trials: usize,
    base_seed: u64,
    cancel: &CancelFlag,
) -> Result<MonteCarloReport> {
    let spec = base_cfg
        .pose_reach()
        .context("scenario has no pose-reach specification")?;
    let cell = base_cfg.own_cell()?;
    if variants.is_empty() || trials == 0 {
        bail!("Monte Carlo needs at least one law variant and one trial");
    }
    let start = WallClock::start();
    let jobs: Vec<(usize, LawVariant)> = variants
        .iter()
        .flat_map(|&v| (0..trials).map(move |k| (k, v)))
        .collect();
    let slots: Vec<Mutex<Option<Result<TrialRecord>>>> =
        jobs.iter().map(|_| Mutex::new(None)).collect();
    let next = AtomicUsize::new(0);
    let workers = std::thread::available_parallelism()
        .map_or(1, std::num::NonZero::get)
        .min(jobs.len());

    std::thread::scope(|scope| {
        for _ in 0..workers {
            scope.spawn(|| {
                while !cancel.is_cancelled() {
                    let i = next.fetch_add(1, Ordering::Relaxed);
                    let Some(&(trial, variant)) = jobs.get(i) else {
                        break;
                    };
                    let seed = base_seed.wrapping_add(trial as u64);
                    let mut cfg = base_cfg.clone();
                    cfg.seed = seed;
                    if let Some(pr) = cfg.pose_reach_mut() {
                        pr.law = variant.law;
                        pr.use_estimator = variant.use_estimator;
                    }
                    let mut cancel = cancel.clone();
                    let opts = RunOptions::with_step_sink(&mut cancel);
                    let res = run_pose_reach_with(cell, &cfg, opts)
                        .map(|o| trial_record(trial, seed, variant, &o.report));
                    *slots[i].lock().expect("slot lock") = Some(res);
                }
            });
        }
    });

    if cancel.is_cancelled() {
        return Err(RunCancelled.into());
    }
    let mut records = Vec::with_capacity(jobs.len());
    for slot in slots {
        records.push(
            slot.into_inner()
                .expect("slot lock")
                .context("Monte Carlo worker did not produce a result")??,
        );
    }
    let summary = variants
        .iter()
        .map(|&v| {
            let rows: Vec<&TrialRecord> = records
                .iter()
                .filter(|r| r.law == v.law && r.use_estimator == v.use_estimator)
                .collect();
            summarize_variant(v, &rows)
        })
        .collect();

    Ok(MonteCarloReport {
        scenario: base_cfg.id.slug().to_owned(),
        fidelity: base_cfg.fidelity(),
        base_seed,
        trials,
        tolerance: spec.tolerance,
        part_box: spec.part_box,
        start_box: spec.start_box,
        perturbations: describe_perturbations(base_cfg),
        summary,
        records,
        sim_duration_s: base_cfg.duration_s,
        wall_time_ms: start.elapsed_ms(),
    })
}

/// Format a [`MonteCarloReport`] as a GitHub-flavoured Markdown table.
#[must_use]
pub fn format_monte_carlo_markdown(report: &MonteCarloReport) -> String {
    let mut out = format!(
        "Scenario `{}` — tier {} — base seed {} — N = {} per law — tolerance {} mm / {} deg\nPerturbations: {}\n\n",
        report.scenario,
        report.fidelity.code(),
        report.base_seed,
        report.trials,
        report.tolerance.pos_mm,
        report.tolerance.rot_deg,
        report.perturbations
    );
    out.push_str(
        "| Law | Success | Pos err p50 / p95 (mm) | Rot err p50 / p95 (deg) | Converge p50 / p95 (s) | FOV exit | Obs loss | Sat. steps | Sing. guard | Stopped | Path (mm) | Peak (mm/s) |\n|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n",
    );
    for s in &report.summary {
        let conv = s.time_to_converge_s.map_or_else(
            || "did not converge".to_owned(),
            |q| format!("{:.2} / {:.2}", q.p50, q.p95),
        );
        out.push_str(&format!(
            "| {} | {}/{} ({:.0}%) | {:.3} / {:.3} | {:.3} / {:.3} | {} | {}/{} | {}/{} | {:.1}% | {}/{} | {}/{} | {:.1} | {:.1} |\n",
            s.label,
            s.successes,
            s.trials,
            s.success_rate * 100.0,
            s.final_pos_err_mm.p50,
            s.final_pos_err_mm.p95,
            s.final_rot_err_deg.p50,
            s.final_rot_err_deg.p95,
            conv,
            s.fov_exit_trials,
            s.trials,
            s.observation_loss_trials,
            s.trials,
            s.mean_saturation_fraction * 100.0,
            s.singularity_guard_trials,
            s.trials,
            s.stopped_trials,
            s.trials,
            s.mean_path_length_mm,
            s.mean_peak_speed_mm_s,
        ));
    }
    out.push_str(&format!(
        "\nWall time {:.1} s for {} runs of {:.1} s simulated time each.\n",
        report.wall_time_ms / 1000.0,
        report.records.len(),
        report.sim_duration_s
    ));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nominal_outline_lies_on_the_simulated_shape_boundary() {
        let part = PartSpec::default();
        let shape = part.shape();
        let outline = part.outline_mm();
        assert!(outline.len() > 30);
        for p in &outline {
            let d = shape.sdf_mm(*p);
            assert!(d.abs() < 1e-6, "outline point {p:?} has sdf {d}");
        }
        // Counter-clockwise.
        let area: f64 = (0..outline.len())
            .map(|i| {
                let a = outline[i];
                let b = outline[(i + 1) % outline.len()];
                a[0] * b[1] - a[1] * b[0]
            })
            .sum::<f64>()
            * 0.5;
        assert!(area > 0.0);
    }

    /// A wrong setting of the measurement must end the run, whichever camera measures: it would
    /// otherwise look as if the part were lost in every image.
    #[test]
    fn a_measurement_that_cannot_run_ends_the_run() {
        for rig in [
            StereoRigMode::Mono,
            StereoRigMode::WristStereo,
            StereoRigMode::CeilingStereo,
            StereoRigMode::DualStereo,
        ] {
            let mut cfg = ScenarioConfig::preset(crate::scenarios::ScenarioId::G1PoseReachNominal);
            cfg.duration_s = 0.1;
            cfg.stereo_rig = rig;
            let mut spec = cfg.pose_reach().unwrap().clone();
            spec.perception.rdp_eps_px = f32::NAN;
            let cell = scenario_workcell(Cell::built_in(), &cfg).unwrap();
            let draw = sample_draw(&spec, cfg.seed, &cell).unwrap();
            let files = RunFiles::for_run(&cfg, None, None).unwrap();
            let mode = PoseReachMode::<true>::new(&cfg, &spec, &cell, draw, false).unwrap();
            let (q0, rng) = (mode.draw.initial_q.clone(), DeterministicRng::new(cfg.seed));
            let kernel = LoopKernel::new(&cfg, &cell, files, rng, q0, WallClock::start());
            let Err(error) = run_loop(kernel, mode, None, None) else {
                panic!("{rig:?} ran with a wrong setting");
            };
            assert!(error.to_string().contains("epsilon"), "{rig:?}: {error:#}");
        }
    }

    /// What the image does not show is a status, and what the calibration lacks is an error.
    #[test]
    fn only_what_the_image_does_not_show_is_a_status() {
        let why = || "test".to_owned();
        let status = |e| unmeasured(e).map(|(status, ..)| status);
        assert_eq!(
            status(PerceptionError::NoValidFeature(why())).unwrap(),
            ObservationStatus::Lost
        );
        assert_eq!(
            status(PerceptionError::OutOfView(why())).unwrap(),
            ObservationStatus::OutOfView
        );
        let missing = vg_core::MissingRole {
            role: vg_core::CalibrationRole::Table,
        };
        let error = status(missing.into()).unwrap_err();
        assert_eq!(error.to_string(), "the calibration has no table");
    }

    #[test]
    fn quantiles_use_nearest_rank() {
        let q = quantiles(&[5.0, 1.0, 3.0, 2.0, 4.0]).unwrap();
        assert_eq!((q.p50, q.p95, q.max), (3.0, 5.0, 5.0));
        assert!(quantiles(&[]).is_none());
    }

    /// A face 0.1 m beside the optical axis at 0.4 m depth whose normal points a little away from the
    /// image plane (n.z = 0.1). The camera sees its front, so the normal is that of the part.
    #[test]
    fn the_normal_of_a_face_seen_at_a_flat_angle_points_to_the_camera() {
        let part = Isometry3::from_parts(
            Translation3::new(0.1, 0.0, 0.4),
            UnitQuaternion::from_axis_angle(&Vector3::y_axis(), -0.1_f64.acos()),
        );
        let points = [[-0.02, -0.02, 0.0], [0.02, -0.02, 0.0], [0.0, 0.02, 0.0]];
        let assumed = AssumedCalibration::new(Cell::built_in().assumed_calibration().unwrap());
        let seen = project_measured_part_into_eih(&assumed, &Isometry3::identity(), &part, &points)
            .unwrap()
            .unwrap();
        let normal = part.rotation * Vector3::z();
        let agreement = normal.dot(&Vector3::from_row_slice(&seen.normal_cam));
        assert!((agreement - 1.0).abs() < 1e-9, "{agreement}");
    }
}
