//! Typed error definitions for `vg-core`.

use thiserror::Error;

/// Errors returned by `vg-core` conversions and validation.
#[derive(Debug, Error)]
pub enum CoreError {
    /// Camera model variant cannot be represented losslessly by `vision-metrology`.
    #[error("unsupported camera model for metrology bridge: {0}")]
    UnsupportedCameraModel(String),

    /// Upstream `vision-calibration-core` camera construction error.
    #[error("camera model build failed: {0}")]
    CalibrationCamera(#[from] etendue_core::calibration::Error),

    /// Degenerate geometric input (e.g., non-finite pose or zero-length vector).
    #[error("degenerate geometry: {0}")]
    DegenerateGeometry(String),

    /// The calibration does not have what the function needs.
    #[error(transparent)]
    MissingRole(#[from] crate::types::MissingRole),

    /// A calibration export that cannot be used.
    #[error("calibration export: {0}")]
    Calibration(String),

    /// Names of the parameters whose uncertainty is not known. Its absence never counts as zero.
    #[error("the uncertainty is not known of {}", .0.join(", "))]
    MissingUncertainty(Vec<String>),

    /// Unknown, invalid or unreadable workpiece (`WorkpieceRef` / `WorkpieceLibrary`). The
    /// message names the slug, never a filesystem path.
    #[error("{0}")]
    Workpiece(String),
}

/// Result alias for `vg-core`.
pub type Result<T> = std::result::Result<T, CoreError>;
