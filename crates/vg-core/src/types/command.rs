//! What a controller asks of the robot, and its status.

use serde::{Deserialize, Serialize};

/// Controller operational state.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ControllerStatus {
    /// Actively tracking visual feedback.
    Tracking,
    /// Performing wrist-only blind search sweep for seam lock-on.
    Searching,
    /// Overhead-guided coarse approach toward workspace seam start.
    Approaching,
    /// Target error within convergence tolerance.
    Converged,
    /// Conservative zero-velocity hold due to stale/lost observation.
    Hold,
    /// Latched safe stop after prolonged observation loss or kinematic failure.
    Stopped,
    /// Commanded velocity was scaled down to respect a joint or Cartesian speed limit.
    LimitSaturated,
    /// Adaptive Jacobian damping active near kinematic singularity.
    SingularityGuard,
}

impl ControllerStatus {
    /// Whether the robot follows its target: the command is the one the control law asked for,
    /// at most slowed down to respect a speed limit. `SingularityGuard` is not: damping changes
    /// the direction of the motion.
    #[must_use]
    pub const fn is_following(self) -> bool {
        matches!(self, Self::Tracking | Self::LimitSaturated)
    }
}

/// Why a controller latched [`ControllerStatus::Stopped`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum StopCause {
    /// No usable observation for too long: lost, too old, too uncertain, of another camera, or one
    /// that led to no motion that the robot can make.
    ObservationLost,
    /// No present joint angles of the robot for too long: none came, or the newest are too old.
    RobotStateLost,
    /// Two sensors disagree, so a calibration must be wrong.
    CalibrationFault,
    /// The target was not found in time.
    AcquisitionTimeout,
    /// The control clock or the time stamps of the observations cannot be trusted.
    ClockFault,
    /// There is no path to follow.
    NoPath,
}

impl StopCause {
    /// Name for a sentence such as "stopped because of …".
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::ObservationLost => "lost observations",
            Self::RobotStateLost => "lost robot states",
            Self::CalibrationFault => "a calibration fault",
            Self::AcquisitionTimeout => "a target that was not found",
            Self::ClockFault => "a clock fault",
            Self::NoPath => "a missing path",
        }
    }
}

/// Command emitted by a visual controller at one simulation step.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RobotCommand {
    /// Commanded joint velocities (rad/s, length = robot DOF).
    pub joint_vel_rad_s: Vec<f64>,
    /// Requested TCP twist `[vx, vy, vz, wx, wy, wz]` in robot base frame (m/s, rad/s).
    pub tcp_twist_base: [f64; 6],
    /// Resulting controller status.
    pub status: ControllerStatus,
    /// Human-readable reason when holding, stopped, or saturated.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
    /// Kind of the reason in every step with status `Stopped`, otherwise absent.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stop_cause: Option<StopCause>,
}
