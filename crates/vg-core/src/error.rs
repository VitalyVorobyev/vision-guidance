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
}

/// Result alias for `vg-core`.
pub type Result<T> = std::result::Result<T, CoreError>;
