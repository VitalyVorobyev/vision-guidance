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

impl PerceptionError {
    /// Whether the function could not run with this calibration or these settings, whatever the
    /// image shows. `false` for an image in which it found nothing that it can use, which the
    /// next image may change.
    #[must_use]
    pub const fn is_wrong_setup(&self) -> bool {
        use vision_metrology::Error;
        match self {
            Self::Core(_) | Self::MissingRole(_) | Self::Metrology(Error::InvalidConfig(_)) => true,
            Self::Metrology(_) | Self::NoValidFeature(_) | Self::OutOfView(_) => false,
        }
    }
}

/// Result alias for `vg-perception`.
pub type Result<T> = std::result::Result<T, PerceptionError>;
