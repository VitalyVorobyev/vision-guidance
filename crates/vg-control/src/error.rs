//! Typed errors for `vg-control`.

use thiserror::Error;

/// Errors returned by visual controllers or Jacobian resolution.
#[derive(Debug, Error)]
pub enum ControlError {
    /// Core unit/camera bridge error.
    #[error("core bridge error: {0}")]
    Core(#[from] vg_core::CoreError),

    /// Metrology operator error (e.g., degenerate rigid fit).
    #[error("metrology error: {0}")]
    Metrology(#[from] vision_metrology::Error),

    /// Invalid joint dimension or configuration.
    #[error("invalid control input: {0}")]
    InvalidInput(String),
}

/// Result alias for `vg-control`.
pub type Result<T> = std::result::Result<T, ControlError>;
