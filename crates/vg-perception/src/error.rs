//! Typed errors for `vg-perception`.

use thiserror::Error;

/// Errors returned by image-driven perception operators.
#[derive(Debug, Error)]
pub enum PerceptionError {
    /// Core camera or unit bridge failure.
    #[error("core bridge error: {0}")]
    Core(#[from] vg_core::CoreError),

    /// The calibration does not have what the function needs.
    #[error(transparent)]
    MissingRole(#[from] vg_core::MissingRole),

    /// Upstream `vision-metrology` operator failure.
    #[error("metrology error: {0}")]
    Metrology(#[from] vision_metrology::Error),

    /// No valid unclipped contour or line could be extracted from the image.
    #[error("perception failed: {0}")]
    NoValidFeature(String),

    /// The target is only partly inside the image (its contour is clipped by the border).
    #[error("target out of view: {0}")]
    OutOfView(String),
}

/// Result alias for `vg-perception`.
pub type Result<T> = std::result::Result<T, PerceptionError>;
