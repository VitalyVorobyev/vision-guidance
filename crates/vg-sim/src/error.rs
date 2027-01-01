//! Typed errors for `vg-sim`.

use thiserror::Error;

/// Simulation setup and stepping errors.
#[derive(Debug, Error)]
pub enum SimError {
    /// Failed to parse or validate robot manifest / URDF.
    #[error("robot model error: {0}")]
    Robot(#[from] etendue_kinematics::Error),

    /// Scene validation or frame-graph construction error.
    #[error("scene validation error: {0}")]
    Scene(#[from] etendue_scene::ValidationError),

    /// A cell file, or the robot it names, cannot be used.
    #[error("cell file {file}: {error}")]
    Cell {
        /// The cell file.
        file: String,
        /// Every problem found, each with the path of its field.
        error: etendue_scene::ValidationError,
    },

    /// A valid cell that the simulator cannot run. Nothing is filled in or ignored instead.
    #[error("the simulator cannot run this cell: {0}")]
    UnsupportedCell(etendue_scene::ValidationError),

    /// JSON parsing failure for bundled robot manifest.
    #[error("manifest JSON error: {0}")]
    Json(#[from] serde_json::Error),

    /// Core conversion or camera model error.
    #[error("core error: {0}")]
    Core(#[from] vg_core::CoreError),

    /// The calibration does not have what the function needs.
    #[error(transparent)]
    MissingRole(#[from] vg_core::MissingRole),

    /// Metrology operator error.
    #[error("metrology error: {0}")]
    Metrology(#[from] vision_metrology::Error),

    /// A renderer was asked for a model or setting it does not implement.
    #[error("unsupported: {0}")]
    Unsupported(String),

    /// An invalid simulation setting.
    #[error("invalid configuration: {0}")]
    InvalidConfig(String),
}

impl SimError {
    /// The refusal of a scenario that needs the items `fields` of a cell file, which this cell
    /// does not have.
    #[must_use]
    pub fn cell_lacks(fields: &[&str]) -> Self {
        let why = "the scenario needs it, but the cell does not have it";
        Self::unsupported_cell(fields.iter().map(|field| (*field, why.to_owned())))
    }

    /// The refusal of a cell for `problems`, each with its field in the cell file.
    #[must_use]
    pub fn unsupported_cell<'a>(problems: impl IntoIterator<Item = (&'a str, String)>) -> Self {
        let issue = |(field, message): (&str, String)| etendue_scene::Issue {
            path: field.to_owned(),
            message,
        };
        Self::UnsupportedCell(etendue_scene::ValidationError {
            issues: problems.into_iter().map(issue).collect(),
        })
    }
}

/// Result alias for `vg-sim`.
pub type Result<T> = std::result::Result<T, SimError>;
