//! The provider interface: task prompt, coarse proposal with provenance, and the
//! [`RegionPriorProvider`] trait.

use serde::{Deserialize, Serialize};
use vision_metrology::Image;

use crate::error::Result;

fn default_true() -> bool {
    true
}

/// High-level task prompt passed to a [`RegionPriorProvider`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TaskPrompt {
    /// Human/semantic target description (e.g. `"primary metallic bracket edge"`).
    pub label: String,
    /// Optional `[u, v]` pixel hint inside or near the target region.
    #[serde(default)]
    pub reference_hint_px: Option<[f32; 2]>,
    /// Whether a closed boundary contour is expected.
    #[serde(default = "default_true")]
    pub target_closed: bool,
}

impl Default for TaskPrompt {
    fn default() -> Self {
        Self {
            label: "primary_workpiece".to_owned(),
            reference_hint_px: None,
            target_closed: true,
        }
    }
}

/// Coarse pixel-space boundary proposal emitted by a learned, simulated or classical provider.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PriorProposal {
    /// Provider identifier (e.g. `"classical_otsu"`, `"truth_perturbed_sim"`). Must name
    /// what actually produced the boundary; a learned-model name is only valid on output
    /// that a learned model produced.
    pub provider: String,
    /// Model / algorithm version tag.
    pub model_version: String,
    /// License identifier of the model or algorithm for auditability (`"n/a"` for the
    /// simulated provider, which uses no model).
    pub license: String,
    /// Wall-clock inference time in milliseconds.
    pub wall_ms: f64,
    /// Confidence score in `[0.0, 1.0]`.
    pub confidence: f32,
    /// Ordered coarse polygon vertices `[u, v]` in image pixel coordinates.
    pub boundary_px: Vec<[f32; 2]>,
    /// Whether `boundary_px` represents a closed loop.
    pub closed: bool,
}

impl PriorProposal {
    /// Human-readable deterministic provenance badge string (excludes wall-clock timing).
    #[must_use]
    pub fn provenance_label(&self) -> String {
        format!(
            "{} · {} · {}",
            self.provider, self.model_version, self.license
        )
    }
}

/// Pluggable interface for coarse boundary prior providers.
pub trait RegionPriorProvider {
    /// Unique provider name.
    fn name(&self) -> &str;
    /// Propose a coarse pixel boundary for `image` given `prompt`.
    fn propose(&self, image: &Image<u8>, prompt: &TaskPrompt) -> Result<PriorProposal>;
}
