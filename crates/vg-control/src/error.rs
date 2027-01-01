//! Typed errors for `vg-control`.

use etendue_kinematics::RobotModel;
use thiserror::Error;

/// Errors returned by visual controllers or Jacobian resolution.
#[derive(Debug, Error)]
pub enum ControlError {
    /// Core unit/camera bridge error.
    #[error("core bridge error: {0}")]
    Core(#[from] vg_core::CoreError),

    /// The calibration does not have what the function needs.
    #[error(transparent)]
    MissingRole(#[from] vg_core::MissingRole),

    /// Metrology operator error (e.g., degenerate rigid fit).
    #[error("metrology error: {0}")]
    Metrology(#[from] vision_metrology::Error),

    /// Joint angles or velocities that do not fit the robot: a wrong number of them, or one that is
    /// not finite. No command was computed, so the caller must stop the arm.
    #[error("invalid control input: {0}")]
    InvalidInput(String),
}

/// Result alias for `vg-control`.
pub type Result<T> = std::result::Result<T, ControlError>;

/// Refuse `values` unless there is one for each active joint of `model` and all of them are finite.
/// The kinematics panics on a wrong number and answers NaN with NaN. `what` names the values.
pub(crate) fn check_per_joint(model: &RobotModel, values: &[f64], what: &str) -> Result<()> {
    let (n, dof) = (values.len(), model.dof());
    if n != dof {
        return Err(ControlError::InvalidInput(format!(
            "{n} {what} for a robot with {dof} joints"
        )));
    }
    match values.iter().position(|v| !v.is_finite()) {
        Some(i) => Err(ControlError::InvalidInput(format!(
            "non-finite value ({}) for joint {} in the {what}",
            values[i],
            i + 1
        ))),
        None => Ok(()),
    }
}

/// [`check_per_joint`] for the joint angles `q` (rad).
pub(crate) fn check_joints(model: &RobotModel, q: &[f64]) -> Result<()> {
    check_per_joint(model, q, "joint angles")
}
