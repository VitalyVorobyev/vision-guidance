//! What a session refuses.

use thiserror::Error;

/// Why a call was refused. What it brought is not used, and there is no command.
///
/// Nothing else changes, except where the time itself is at fault: after [`Self::ControlTime`], and
/// after a [`Self::RobotState`] whose time goes back or is not finite, the following commands hold and
/// then stop. The time of a [`Self::Control`] error counts as a hold.
#[derive(Debug, Error)]
#[non_exhaustive]
pub enum RuntimeError {
    /// The calibration does not have what the task needs.
    #[error(transparent)]
    MissingRole(#[from] vg_core::MissingRole),

    /// A setting that the caller gave is out of range.
    #[error("invalid setting: {0}")]
    InvalidSetting(String),

    /// A robot state that does not fit the robot, or a time at which the robot's pose is not known.
    #[error("robot state: {0}")]
    RobotState(String),

    /// A robot state came a little after a newer one. That is harmless: report it and go on.
    #[error("robot state overtaken: {0}")]
    Overtaken(String),

    /// The time of a command is not a time.
    #[error("control time: {0}")]
    ControlTime(String),

    /// An image, its time stamp or its camera pose cannot be used.
    #[error("camera frame: {0}")]
    Frame(String),

    /// The perception cannot run with the calibration or the settings, or the path was not found.
    #[error(transparent)]
    Perception(#[from] vg_perception::PerceptionError),

    /// The controller found no command.
    #[error(transparent)]
    Control(#[from] vg_control::ControlError),
}

/// Result alias for `vg-runtime`.
pub type Result<T> = std::result::Result<T, RuntimeError>;
