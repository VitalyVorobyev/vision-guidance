//! What a run is worth, judged with the truth. Nothing here reaches the guide.

use nalgebra::{Isometry3, Vector3};
use serde::{Deserialize, Serialize};
use vg_control::GuidanceLawKind;
use vg_core::frames::{m_to_mm, wrap_angle_rad};
use vg_core::{
    ControllerStatus, ExperimentLog, FidelityTier, JointLimitsSummary, Pose2D, StepRecord,
};

use super::draw::PoseReachDraw;
use super::spec::PoseTolerance;
use crate::joint_limits::{joint_limit_failure, joint_limits};
use crate::metrics::exceeds;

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
    pub(super) fn new(
        capture_time_s: f64,
        detected: &Isometry3<f64>,
        truth: &Isometry3<f64>,
    ) -> Self {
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

/// `None` for a run without a usable measurement.
pub(super) fn detection_stats(d: &[PartDetection]) -> Option<DetectionStats> {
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

pub(super) fn score_run(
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
