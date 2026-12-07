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

use anyhow::{Context, Result, bail};
use etendue_kinematics::IkOptions;
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_control::{
    AdaptiveIbvsConfig, AdaptiveIbvsController, FovGovernorConfig, FovReferenceGovernor,
    GuidanceConfig, GuidanceLaw, GuidanceLawKind, Hybrid25dConfig, LookThenMoveConfig,
    PoseReachTask, TargetFilterConfig, TargetPoseFilter, build_guidance_law,
    estimate_world_se3_object,
};
use vg_core::frames::{m_to_mm, mm_to_m, wrap_angle_rad};
use vg_core::{
    AssumedCalibration, CalibrationBridge, CameraId, ControllerStatus, DeterministicRng,
    ExperimentLog, FidelityTier, ObservationEnvelope, ObservationStatus, ObservationSummary,
    OverlayPoint2D, OverlayPolyline2D, OverlaySnapshot2D, PointSetObservation, Pose2D, StepRecord,
    StereoRigMode, TaskError,
};
use vg_perception::{
    PartModel, PartPoseConfig, PerceptionError, StereoCalibrationWatchdog, StereoPartPoseConfig,
    StereoPartPoseMeasurement, StereoWatchdogConfig, measure_part_pose, measure_stereo_part_pose,
};
use vg_sim::workcell::DEFAULT_INITIAL_Q;
use vg_sim::{
    ActuatorState, ObservationQueue, PlanarShape, RayCache, RenderConfig, SceneShapeSpec, Workcell,
    observe_point_set_mode_a, project_target_points_with_calib, render_planar_image,
};

use crate::frame_sink::EihFrameSink;
use crate::metrics::summarize_run;
use crate::runner::{UPSTREAM_PINS, apply_joint_bias, effective_obs_status};
use crate::scenarios::ScenarioConfig;
use crate::wall_clock::WallClock;

/// Nominal geometry of the L-bracket part (origin at the centre of its bounding box).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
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
pub struct PoseTolerance {
    /// Maximum position error of the camera relative to the part (mm).
    pub pos_mm: f64,
    /// Maximum orientation error of the camera relative to the part (deg).
    pub rot_deg: f64,
}

/// Pose-reach task definition and run parameters carried by a [`ScenarioConfig`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PoseReachSpec {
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
    /// Box of start poses relative to the goal.
    pub start_box: StartPoseBox,
    /// Final-pose tolerance.
    pub tolerance: PoseTolerance,
    /// Look-then-move tuning.
    pub look_then_move: LookThenMoveConfig,
    /// Hybrid 2.5D tuning.
    pub hybrid: Hybrid25dConfig,
    /// Target pose filter tuning.
    pub filter: TargetFilterConfig,
    /// Tier B part-pose perception tuning.
    pub perception: PartPoseConfig,
    /// Online composite Jacobian Adaptive IBVS tuning (`LIT-008`, opt-in).
    #[serde(default)]
    pub adaptive_ibvs: AdaptiveIbvsConfig,
    /// Outer FOV-safe predictive reference governor (`LIT-010`, opt-in).
    #[serde(default)]
    pub fov_governor: FovGovernorConfig,
}

impl Default for PoseReachSpec {
    fn default() -> Self {
        Self {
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
            adaptive_ibvs: AdaptiveIbvsConfig::default(),
            fov_governor: FovGovernorConfig::default(),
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
    let eih = &true_cal.eye_in_hand;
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
        let world_se3_part =
            true_cal.world_se3_table * Pose2D::from_mm_deg(part[0], part[1], part[2]).to_isometry();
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
            .ik(&base_se3_tool0, &DEFAULT_INITIAL_Q, &IkOptions::default())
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
    /// Position error of the measurement (mm).
    pub pos_err_mm: f64,
    /// Absolute yaw error of the measurement (deg).
    pub yaw_err_deg: f64,
}

/// Statistics of the part-pose measurement error over a run (scoring only).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DetectionStats {
    /// Number of usable measurements.
    pub count: usize,
    /// The first usable measurement (the one look-then-move acts on).
    pub first: Option<PartDetection>,
    /// The last usable measurement.
    pub last: Option<PartDetection>,
    /// RMS position error over all usable measurements (mm).
    pub pos_err_rms_mm: f64,
    /// Largest position error (mm).
    pub pos_err_max_mm: f64,
    /// RMS yaw error (deg).
    pub yaw_err_rms_deg: f64,
    /// Largest yaw error (deg).
    pub yaw_err_max_deg: f64,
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
    /// Steps on which a joint velocity/acceleration/position limit saturated.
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
    /// Detected against true part pose (scoring/display; never fed back).
    pub detection: DetectionStats,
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
    let cam = CalibrationBridge::to_calib_camera(&assumed.inner().eye_in_hand.params)?;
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
    let mut n = (cam_se3_part.rotation * Vector3::z()).normalize();
    if n.z > 0.0 {
        n = -n;
    }
    Ok(Some(ProjectedPartFeatures {
        pixels,
        depths_m,
        normal_cam: [n.x, n.y, n.z],
    }))
}

#[allow(clippy::too_many_arguments)]
fn measure_stereo_observation(
    m: &StereoPartPoseMeasurement,
    watchdog: &mut StereoCalibrationWatchdog,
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
    watchdog.update(m.diagnostics.median_epipolar_err_px);
    if watchdog.is_faulted() {
        return Ok((ObservationStatus::Lost, 0.0, None, None));
    }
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

/// Run one pose-reach scenario. `cfg.pose_reach` must be set.
pub fn run_pose_reach(cfg: &ScenarioConfig) -> Result<PoseReachOutcome> {
    run_pose_reach_with_sink(cfg, None)
}

/// Same as [`run_pose_reach`], handing every tier B image fed to perception to `frame_sink`.
#[allow(clippy::too_many_lines)]
pub fn run_pose_reach_with_sink(
    cfg: &ScenarioConfig,
    mut frame_sink: Option<&mut dyn EihFrameSink>,
) -> Result<PoseReachOutcome> {
    let spec = cfg
        .pose_reach
        .as_ref()
        .context("scenario has no pose-reach specification")?;
    let run_start = WallClock::start();
    let cell = Workcell::new_with_calibration(
        &cfg.calibration_mismatch,
        &cfg.laser_mismatch,
        &cfg.stereo_mismatch,
    )?;
    let part_plane = cfg.table_se3_part_plane();
    let draw = sample_draw(spec, cfg.seed, &cell)?;
    // Sensor/actuator noise stream: independent of the draw and of the law.
    let mut rng = DeterministicRng::new(cfg.seed).fork(0x5E50_0002);

    let assumed = cell.assumed_calibration();
    let true_eih = &cell.true_calibration().inner().eye_in_hand;
    let true_eih_model = CalibrationBridge::to_calib_camera(&true_eih.params)?;
    let resolution = true_eih.resolution;
    let is_image = cfg.fidelity == FidelityTier::SyntheticImage;
    let eih_cache = if is_image
        && (cfg.stereo_rig == StereoRigMode::Mono
            || (cfg.stereo_rig == StereoRigMode::CeilingStereo && frame_sink.is_some()))
    {
        Some(RayCache::build(&true_eih.params, resolution)?)
    } else {
        None
    };
    let wrist_caches = if is_image
        && matches!(
            cfg.stereo_rig,
            StereoRigMode::WristStereo | StereoRigMode::DualStereo
        ) {
        let rig = cell
            .true_calibration()
            .inner()
            .stereo_eih
            .as_ref()
            .context("true calibration missing stereo_eih rig")?;
        Some((
            RayCache::build(&rig.left.params, rig.left.resolution)?,
            RayCache::build(&rig.right.params, rig.right.resolution)?,
        ))
    } else {
        None
    };
    let ceil_caches = if is_image
        && matches!(
            cfg.stereo_rig,
            StereoRigMode::CeilingStereo | StereoRigMode::DualStereo
        ) {
        let rig = cell
            .true_calibration()
            .inner()
            .stereo_ext
            .as_ref()
            .context("true calibration missing stereo_ext rig")?;
        Some((
            RayCache::build(&rig.left.params, rig.left.resolution)?,
            RayCache::build(&rig.right.params, rig.right.resolution)?,
        ))
    } else {
        None
    };
    let mut wrist_watchdog = StereoCalibrationWatchdog::new(StereoWatchdogConfig::default());
    let mut ceil_watchdog = StereoCalibrationWatchdog::new(StereoWatchdogConfig::default());
    let scene = SceneShapeSpec::single(spec.part.shape());
    let part_model = spec.part.model();

    let task = spec.task();
    let goal_pixels = task
        .goal_pixels(assumed)
        .context("goal view does not contain all model points")?;
    let mut law: Box<dyn GuidanceLaw> = if spec.adaptive_ibvs.enabled {
        Box::new(AdaptiveIbvsController::new(AdaptiveIbvsConfig {
            assumed_depth_m: task.goal_depth_m(),
            ..spec.adaptive_ibvs
        }))
    } else {
        build_guidance_law(
            spec.law,
            &task,
            &GuidanceConfig {
                look_then_move: spec.look_then_move,
                pbvs: cfg.pbvs,
                ibvs: cfg.ibvs,
                hybrid: spec.hybrid,
            },
        )
    };
    let fov_governor = FovReferenceGovernor::new(spec.fov_governor);
    let mut filter = spec
        .estimator_applied()
        .then(|| TargetPoseFilter::new(spec.filter));
    let max_stale_s = cfg.pbvs.safety.max_stale_s;

    let initial_part_pose = draw.part_pose();
    let mut q = draw.initial_q.clone();
    let mut true_q = apply_joint_bias(&q, &cfg.actuator);
    let mut q_dot = vec![0.0_f64; cell.robot().dof()];
    let mut act_state = ActuatorState::new(cell.robot().dof());

    let mut queue: ObservationQueue<PointSetObservation> = ObservationQueue::new();
    let mut latest: Option<ObservationEnvelope<PointSetObservation>> = None;
    let mut last_scored_seq: Option<u64> = None;
    let mut detections: Vec<PartDetection> = Vec::new();

    let n_steps = (cfg.duration_s / cfg.dt_s).round().max(1.0) as usize;
    let cam_period_s = 1.0 / cfg.timing.camera_fps.max(1.0);
    let mut next_capture_s = 0.0_f64;
    let mut steps: Vec<StepRecord> = Vec::with_capacity(n_steps);
    let mut total_frames = 0usize;
    let mut lost_frames = 0usize;
    let mut fov_exit_steps = 0usize;
    let mut true_goal_at_start = None;

    for step_idx in 0..n_steps {
        let step_wall_start = WallClock::start();
        let t_sim = step_idx as f64 * cfg.dt_s;

        let poses = cell.resolve_true_poses(&true_q);
        let true_world_se3_part = poses.world_se3_table
            * part_plane
            * cfg
                .object_motion
                .table_se3_object(&initial_part_pose, t_sim);
        let assumed_cam_now = cell.assumed_world_se3_cam_eih(&q);
        let desired_true_cam = true_world_se3_part * task.part_se3_cam_goal;
        true_goal_at_start.get_or_insert(desired_true_cam);
        let mut overlay = None;

        if t_sim + 1e-12 >= next_capture_s {
            next_capture_s += cam_period_s;
            total_frames += 1;
            let (status, quality, payload) = if is_image {
                let occluded = cfg
                    .render_occlusion_window
                    .is_some_and(|(s, e)| t_sim >= s && t_sim <= e);
                let render_cfg = RenderConfig {
                    occlusion_rect_px: if occluded {
                        Some([0, 0, resolution[0], resolution[1]])
                    } else {
                        cfg.render.occlusion_rect_px
                    },
                    ..cfg.render.clone()
                };
                match cfg.stereo_rig {
                    StereoRigMode::Mono => {
                        let cache = eih_cache.as_ref().context("mono eih cache missing")?;
                        let image = render_planar_image(
                            cache,
                            cell.render_context(),
                            &poses.world_se3_cam_eih,
                            &true_world_se3_part,
                            &scene,
                            &render_cfg,
                            &mut rng,
                        );
                        if let Some(sink) = frame_sink.as_deref_mut() {
                            sink.on_eih_frame(step_idx, t_sim, &image);
                        }
                        match measure_part_pose(
                            &image,
                            &part_model,
                            assumed,
                            &assumed_cam_now,
                            &spec.perception,
                        ) {
                            Ok(m) => {
                                let mut ov = m.overlay;
                                ov.polylines.push(goal_polyline(&goal_pixels));
                                overlay = Some(ov);
                                let quality = (m.support
                                    * (1.0
                                        - m.residual_rms_mm / spec.perception.max_residual_rms_mm))
                                    .clamp(0.0, 1.0);
                                (
                                    ObservationStatus::Valid,
                                    quality,
                                    Some(PointSetObservation {
                                        object_points_m: task.feature_points_m.clone(),
                                        observed_pixels: m.feature_pixels,
                                        goal_pixels: goal_pixels.to_vec(),
                                        feature_depths_m: None,
                                        surface_normal_cam: None,
                                    }),
                                )
                            }
                            Err(PerceptionError::OutOfView(_)) => {
                                (ObservationStatus::OutOfView, 0.0, None)
                            }
                            // Any other perception failure is a lost frame, never a crash and never
                            // a substitute measurement.
                            Err(_) => (ObservationStatus::Lost, 0.0, None),
                        }
                    }
                    StereoRigMode::WristStereo => {
                        let caches = wrist_caches.as_ref().context("wrist caches missing")?;
                        let rig = assumed
                            .inner()
                            .stereo_eih
                            .as_ref()
                            .context("assumed stereo_eih missing")?;
                        let (assumed_left, _) = cell.assumed_world_se3_cam_eih_stereo(&q);
                        let stereo_cfg = StereoPartPoseConfig {
                            part_pose: PartPoseConfig {
                                max_scale_deviation: 0.35,
                                ..spec.perception
                            },
                            ..StereoPartPoseConfig::default()
                        };
                        let (meas, img_l) = sample_stereo_rig_pose(
                            caches,
                            rig,
                            &poses.world_se3_cam_eih_left,
                            &poses.world_se3_cam_eih_right,
                            &assumed_left,
                            cell.render_context(),
                            &true_world_se3_part,
                            &scene,
                            &render_cfg,
                            &part_model,
                            &stereo_cfg,
                            &mut rng,
                        );
                        if let Some(sink) = frame_sink.as_deref_mut() {
                            sink.on_eih_frame(step_idx, t_sim, &img_l);
                        }
                        match meas {
                            Ok(m) => {
                                let (st, qv, obs, ov) = measure_stereo_observation(
                                    &m,
                                    &mut wrist_watchdog,
                                    assumed,
                                    &assumed_cam_now,
                                    &task,
                                    resolution,
                                    &goal_pixels,
                                    spec.perception.max_residual_rms_mm,
                                )?;
                                overlay = ov;
                                (st, qv, obs)
                            }
                            Err(PerceptionError::OutOfView(_)) => {
                                (ObservationStatus::OutOfView, 0.0, None)
                            }
                            Err(_) => (ObservationStatus::Lost, 0.0, None),
                        }
                    }
                    StereoRigMode::CeilingStereo => {
                        let caches = ceil_caches.as_ref().context("ceiling caches missing")?;
                        let rig = assumed
                            .inner()
                            .stereo_ext
                            .as_ref()
                            .context("assumed stereo_ext missing")?;
                        let (assumed_left, _) = cell.assumed_world_se3_cam_ext_stereo();
                        let stereo_cfg = StereoPartPoseConfig {
                            part_pose: PartPoseConfig {
                                max_scale_deviation: 0.40,
                                ..spec.perception
                            },
                            z_max_m: 1.80,
                            ..StereoPartPoseConfig::default()
                        };
                        let (meas, _) = sample_stereo_rig_pose(
                            caches,
                            rig,
                            &poses.world_se3_cam_ext_left,
                            &poses.world_se3_cam_ext_right,
                            &assumed_left,
                            cell.render_context(),
                            &true_world_se3_part,
                            &scene,
                            &render_cfg,
                            &part_model,
                            &stereo_cfg,
                            &mut rng,
                        );
                        if let (Some(sink), Some(sink_cache)) =
                            (frame_sink.as_deref_mut(), eih_cache.as_ref())
                        {
                            let eih_vis = render_planar_image(
                                sink_cache,
                                cell.render_context(),
                                &poses.world_se3_cam_eih,
                                &true_world_se3_part,
                                &scene,
                                &render_cfg,
                                &mut rng,
                            );
                            sink.on_eih_frame(step_idx, t_sim, &eih_vis);
                        }
                        match meas {
                            Ok(m) => {
                                let (st, qv, obs, ov) = measure_stereo_observation(
                                    &m,
                                    &mut ceil_watchdog,
                                    assumed,
                                    &assumed_cam_now,
                                    &task,
                                    resolution,
                                    &goal_pixels,
                                    spec.perception.max_residual_rms_mm,
                                )?;
                                overlay = ov;
                                (st, qv, obs)
                            }
                            Err(PerceptionError::OutOfView(_)) => {
                                (ObservationStatus::OutOfView, 0.0, None)
                            }
                            Err(_) => (ObservationStatus::Lost, 0.0, None),
                        }
                    }
                    StereoRigMode::DualStereo => {
                        let w_caches = wrist_caches.as_ref().context("wrist caches missing")?;
                        let w_rig = assumed
                            .inner()
                            .stereo_eih
                            .as_ref()
                            .context("assumed stereo_eih missing")?;
                        let (assumed_w_left, _) = cell.assumed_world_se3_cam_eih_stereo(&q);
                        let stereo_cfg_w = StereoPartPoseConfig {
                            part_pose: PartPoseConfig {
                                max_scale_deviation: 0.35,
                                ..spec.perception
                            },
                            ..StereoPartPoseConfig::default()
                        };
                        let (w_meas, img_wl) = sample_stereo_rig_pose(
                            w_caches,
                            w_rig,
                            &poses.world_se3_cam_eih_left,
                            &poses.world_se3_cam_eih_right,
                            &assumed_w_left,
                            cell.render_context(),
                            &true_world_se3_part,
                            &scene,
                            &render_cfg,
                            &part_model,
                            &stereo_cfg_w,
                            &mut rng,
                        );
                        if let Some(sink) = frame_sink.as_deref_mut() {
                            sink.on_eih_frame(step_idx, t_sim, &img_wl);
                        }
                        if let Ok(m) = w_meas {
                            let (st, qv, obs, ov) = measure_stereo_observation(
                                &m,
                                &mut wrist_watchdog,
                                assumed,
                                &assumed_cam_now,
                                &task,
                                resolution,
                                &goal_pixels,
                                spec.perception.max_residual_rms_mm,
                            )?;
                            overlay = ov;
                            (st, qv, obs)
                        } else {
                            let c_caches =
                                ceil_caches.as_ref().context("ceiling caches missing")?;
                            let c_rig = assumed
                                .inner()
                                .stereo_ext
                                .as_ref()
                                .context("assumed stereo_ext missing")?;
                            let (assumed_c_left, _) = cell.assumed_world_se3_cam_ext_stereo();
                            let stereo_cfg_c = StereoPartPoseConfig {
                                part_pose: PartPoseConfig {
                                    max_scale_deviation: 0.40,
                                    ..spec.perception
                                },
                                z_max_m: 1.80,
                                ..StereoPartPoseConfig::default()
                            };
                            let (c_meas, _) = sample_stereo_rig_pose(
                                c_caches,
                                c_rig,
                                &poses.world_se3_cam_ext_left,
                                &poses.world_se3_cam_ext_right,
                                &assumed_c_left,
                                cell.render_context(),
                                &true_world_se3_part,
                                &scene,
                                &render_cfg,
                                &part_model,
                                &stereo_cfg_c,
                                &mut rng,
                            );
                            match c_meas {
                                Ok(m) => {
                                    let (st, qv, obs, ov) = measure_stereo_observation(
                                        &m,
                                        &mut ceil_watchdog,
                                        assumed,
                                        &assumed_cam_now,
                                        &task,
                                        resolution,
                                        &goal_pixels,
                                        spec.perception.max_residual_rms_mm,
                                    )?;
                                    overlay = ov;
                                    (st, qv, obs)
                                }
                                Err(PerceptionError::OutOfView(_)) => {
                                    (ObservationStatus::OutOfView, 0.0, None)
                                }
                                Err(_) => (ObservationStatus::Lost, 0.0, None),
                            }
                        }
                    }
                }
            } else {
                let out = observe_point_set_mode_a(
                    cell.true_calibration(),
                    &poses.world_se3_cam_eih,
                    &true_world_se3_part,
                    &task.feature_points_m,
                    &goal_pixels,
                    cfg.timing.pixel_noise_std_px,
                    &mut rng,
                )?;
                if let Some(p) = out.2.as_ref() {
                    overlay = Some(point_overlay(resolution, &p.observed_pixels, &goal_pixels));
                }
                out
            };
            queue.push_capture(
                CameraId::EyeInHand,
                t_sim,
                assumed_cam_now,
                &cfg.timing,
                &mut rng,
                status,
                quality,
                payload,
            );
        }

        if let Some(env) = queue.poll_ready(t_sim) {
            latest = Some(env);
        }

        // Score each delivered measurement once against the true part pose at its capture
        // time. This never reaches the law.
        if let Some(env) = latest.as_ref()
            && last_scored_seq != Some(env.seq)
        {
            last_scored_seq = Some(env.seq);
            // Lost to perception (part clipped or not found) or to transport (dropout).
            if !env.status.is_usable() || env.payload.is_none() {
                lost_frames += 1;
            }
            if env.status.is_usable()
                && let Some(obs) = env.payload.as_ref()
                && let Some(world_se3_part) = estimate_world_se3_object(env, obs, assumed)?
            {
                let detected = table_pose_mm_deg(
                    &(assumed.inner().world_se3_table.inverse() * world_se3_part),
                );
                let truth = table_pose_mm_deg(
                    &(part_plane
                        * cfg
                            .object_motion
                            .table_se3_object(&initial_part_pose, env.capture_time_s)),
                );
                detections.push(PartDetection {
                    capture_time_s: env.capture_time_s,
                    detected_mm_deg: detected,
                    true_mm_deg: truth,
                    pos_err_mm: (detected[0] - truth[0]).hypot(detected[1] - truth[1]),
                    yaw_err_deg: wrap_angle_rad((detected[2] - truth[2]).to_radians())
                        .to_degrees()
                        .abs(),
                });
            }
        }

        let predicted = match filter.as_mut() {
            Some(f) => f.step(latest.as_ref(), assumed, &assumed_cam_now)?,
            None => None,
        };
        let law_input = predicted.as_ref().or(latest.as_ref());
        let raw_command = law.step(t_sim, cell.robot(), &q, assumed, law_input)?;
        let command = fov_governor.govern(cell.robot(), &q, assumed, law_input, raw_command);

        let obs_summary = match law_input {
            Some(env) => ObservationSummary {
                seq: Some(env.seq),
                status: effective_obs_status(t_sim, env, max_stale_s),
                age_ms: (t_sim - env.capture_time_s).max(0.0) * 1000.0,
                quality: env.quality,
                observed_lateral_mm: None,
                sigma_lat_mm: None,
                sigma_yaw_deg: None,
                perception_lat_err_mm: None,
                perception_yaw_err_deg: None,
                is_predicted: predicted.is_some(),
            },
            None => ObservationSummary {
                seq: None,
                status: ObservationStatus::Lost,
                age_ms: 0.0,
                quality: 0.0,
                observed_lateral_mm: None,
                sigma_lat_mm: None,
                sigma_yaw_deg: None,
                perception_lat_err_mm: None,
                perception_yaw_err_deg: None,
                is_predicted: false,
            },
        };

        // Ground-truth scoring: achieved camera pose relative to the true part.
        let cam_err = desired_true_cam.inverse() * poses.world_se3_cam_eih;
        let pos_mm = m_to_mm(cam_err.translation.vector.norm());
        let rot_deg = cam_err.rotation.angle().to_degrees();
        let x_axis = cam_err.rotation * Vector3::x();
        let error = TaskError {
            cross_track_mm: m_to_mm(cam_err.translation.vector.y),
            along_track_mm: m_to_mm(cam_err.translation.vector.x),
            standoff_mm: -m_to_mm(cam_err.translation.vector.z),
            yaw_deg: x_axis.y.atan2(x_axis.x).to_degrees(),
            pose_pos_mm: pos_mm,
            pose_rot_deg: rot_deg,
            progress_frac: if pos_mm <= spec.tolerance.pos_mm && rot_deg <= spec.tolerance.rot_deg {
                1.0
            } else {
                0.0
            },
        };
        if project_target_points_with_calib(
            &true_eih_model,
            resolution,
            &poses.world_se3_cam_eih,
            &true_world_se3_part,
            &task.feature_points_m,
            0.0,
        )
        .is_none()
        {
            fov_exit_steps += 1;
        }

        let manip = cell.robot().manipulability(&q);
        let act = act_state.step(
            cell.robot(),
            &cfg.actuator,
            &q,
            &q_dot,
            &command.joint_vel_rad_s,
            cfg.dt_s,
            &mut rng,
        );

        let assumed_tcp_now = cell.robot().tcp_pose(&q);
        steps.push(StepRecord {
            step: step_idx,
            sim_time_s: t_sim,
            wall_step_ms: step_wall_start.elapsed_ms(),
            q: q.clone(),
            q_dot: q_dot.clone(),
            true_world_se3_tcp: poses.world_se3_tcp,
            true_world_se3_cam: poses.world_se3_cam_eih,
            true_world_se3_object: true_world_se3_part,
            assumed_world_se3_tcp: Some(assumed_tcp_now),
            assumed_world_se3_cam: Some(assumed_cam_now),
            has_ground_truth_poses: true,
            observation: obs_summary,
            assumed_calibration_version: assumed.inner().version.clone(),
            command,
            actuator_saturated: act.saturated,
            manipulability: manip,
            min_joint_margin_rad: act.min_joint_margin_rad,
            error,
            nees: None,
            recovery_event: None,
            overlay,
            profile_3d_world_m: Vec::new(),
            estimated_normal_world: None,
            groove_area_mm2: None,
            commanded_feed_mm_s: None,
            cross_sensor_residual_px: None,
        });

        q = act.q;
        true_q = act.true_q;
        q_dot = act.q_dot;
    }

    let metrics = score_run(
        &steps,
        &spec.tolerance,
        lost_frames,
        total_frames,
        fov_exit_steps,
    );
    let total_wall_time_ms = run_start.elapsed_ms();
    let mut summary = summarize_run(&steps, total_wall_time_ms, &cfg.gate);
    for reason in &metrics.failure_reasons {
        if !summary.failure_reasons.contains(reason) {
            summary.failure_reasons.push(reason.clone());
        }
    }
    summary.success = summary.failure_reasons.is_empty();
    summary.settling_time_s = metrics.time_to_converge_s;

    let report = PoseReachReport {
        scenario: cfg.id.slug().to_owned(),
        fidelity: cfg.fidelity,
        seed: cfg.seed,
        law: spec.law,
        law_label: spec.law.label().to_owned(),
        use_estimator: spec.use_estimator,
        estimator_applied: spec.estimator_applied(),
        part_se3_cam_goal: task.part_se3_cam_goal,
        true_world_se3_cam_goal: true_goal_at_start.unwrap_or_else(Isometry3::identity),
        tolerance: spec.tolerance,
        feature_points_m: task.feature_points_m.clone(),
        goal_pixels,
        part_outline_mm: part_model.outline_mm,
        draw,
        detection: detection_stats(&detections),
        metrics,
        time_s: steps.iter().map(|s| s.sim_time_s).collect(),
        pos_err_mm: steps.iter().map(|s| s.error.pose_pos_mm).collect(),
        rot_err_deg: steps.iter().map(|s| s.error.pose_rot_deg).collect(),
    };

    let log = ExperimentLog {
        schema_version: 1,
        scenario_id: cfg.id.slug().to_owned(),
        fidelity: cfg.fidelity,
        seed: cfg.seed,
        upstream_pins: UPSTREAM_PINS.to_owned(),
        config: serde_json::to_value(cfg)?,
        steps,
        summary,
        planned_path_world_m: Vec::new(),
    };
    Ok(PoseReachOutcome { log, report })
}

fn detection_stats(d: &[PartDetection]) -> DetectionStats {
    if d.is_empty() {
        return DetectionStats::default();
    }
    let n = d.len() as f64;
    DetectionStats {
        count: d.len(),
        first: d.first().cloned(),
        last: d.last().cloned(),
        pos_err_rms_mm: (d.iter().map(|x| x.pos_err_mm.powi(2)).sum::<f64>() / n).sqrt(),
        pos_err_max_mm: d.iter().map(|x| x.pos_err_mm).fold(0.0, f64::max),
        yaw_err_rms_deg: (d.iter().map(|x| x.yaw_err_deg.powi(2)).sum::<f64>() / n).sqrt(),
        yaw_err_max_deg: d.iter().map(|x| x.yaw_err_deg).fold(0.0, f64::max),
    }
}

fn score_run(
    steps: &[StepRecord],
    tol: &PoseTolerance,
    lost_frames: usize,
    total_frames: usize,
    fov_exit_steps: usize,
) -> PoseReachMetrics {
    let within =
        |s: &StepRecord| s.error.pose_pos_mm <= tol.pos_mm && s.error.pose_rot_deg <= tol.rot_deg;
    let (final_pos, final_rot) = steps.last().map_or((f64::INFINITY, f64::INFINITY), |s| {
        (s.error.pose_pos_mm, s.error.pose_rot_deg)
    });
    let success = steps.last().is_some_and(within);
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
    if final_pos > tol.pos_mm {
        failure_reasons.push(format!(
            "final position error {final_pos:.3} mm > tolerance {:.3} mm",
            tol.pos_mm
        ));
    }
    if final_rot > tol.rot_deg {
        failure_reasons.push(format!(
            "final orientation error {final_rot:.3} deg > tolerance {:.3} deg",
            tol.rot_deg
        ));
    }
    if stopped {
        failure_reasons.push("controller latched a safe stop (target lost)".to_owned());
    }

    PoseReachMetrics {
        final_pos_err_mm: final_pos,
        final_rot_err_deg: final_rot,
        success,
        time_to_converge_s: settled,
        path_length_mm: m_to_mm(path_m),
        start_distance_mm: steps.first().map_or(0.0, |s| s.error.pose_pos_mm),
        peak_speed_mm_s: m_to_mm(peak_m_s),
        fov_exit: fov_exit_steps > 0,
        fov_exit_steps,
        lost_frames,
        total_frames,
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
    /// Fraction of steps with joint-limit saturation.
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
    let rank = |p: f64| v[(((v.len() as f64) * p).ceil() as usize).clamp(1, v.len()) - 1];
    Some(Quantiles {
        p50: rank(0.5),
        p95: rank(0.95),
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
    /// Trials with at least one saturated step.
    pub saturation_trials: usize,
    /// Mean fraction of saturated steps.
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
            (0.5 * p.exposure_s + p.readout_transfer_s + p.inference_mean_s + p.transport_s) * 1e3,
            p.inference_jitter_s * 1e3
        )
    } else {
        format!(
            "delay {:.0} ms ± {:.0} ms",
            cfg.timing.delay_s * 1e3,
            cfg.timing.jitter_s * 1e3
        )
    };
    let sensing = if cfg.fidelity == FidelityTier::SyntheticImage {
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
    let spec = base_cfg
        .pose_reach
        .as_ref()
        .context("scenario has no pose-reach specification")?;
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
                loop {
                    let i = next.fetch_add(1, Ordering::Relaxed);
                    let Some(&(trial, variant)) = jobs.get(i) else {
                        break;
                    };
                    let seed = base_seed.wrapping_add(trial as u64);
                    let mut cfg = base_cfg.clone();
                    cfg.seed = seed;
                    if let Some(pr) = cfg.pose_reach.as_mut() {
                        pr.law = variant.law;
                        pr.use_estimator = variant.use_estimator;
                    }
                    let res =
                        run_pose_reach(&cfg).map(|o| trial_record(trial, seed, variant, &o.report));
                    *slots[i].lock().expect("slot lock") = Some(res);
                }
            });
        }
    });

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
        fidelity: base_cfg.fidelity,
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

    #[test]
    fn quantiles_use_nearest_rank() {
        let q = quantiles(&[5.0, 1.0, 3.0, 2.0, 4.0]).unwrap();
        assert_eq!((q.p50, q.p95, q.max), (3.0, 5.0, 5.0));
        assert!(quantiles(&[]).is_none());
    }
}
