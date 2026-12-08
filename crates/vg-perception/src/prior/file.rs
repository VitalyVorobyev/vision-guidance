//! Frozen-file replay of a stored [`PriorProposal`].

use std::path::Path;

use vision_metrology::Image;

use crate::error::{PerceptionError, Result};

use super::provider::{PriorProposal, RegionPriorProvider, TaskPrompt};

/// Offline frozen JSON prior provider for deterministic CI & regression playback without Python.
///
/// The provenance fields are whatever the file declares. Unknown JSON fields are ignored, so
/// files written before `semantic_anchor_px` was removed from [`PriorProposal`] still load.
#[derive(Clone, Debug)]
pub struct JsonFilePriorProvider {
    proposal: PriorProposal,
}

impl JsonFilePriorProvider {
    /// Load a frozen [`PriorProposal`] from a JSON file path.
    pub fn from_path(path: impl AsRef<Path>) -> Result<Self> {
        let text = std::fs::read_to_string(path.as_ref()).map_err(|e| {
            PerceptionError::NoValidFeature(format!(
                "failed to read frozen prior JSON {}: {e}",
                path.as_ref().display()
            ))
        })?;
        Self::from_json_str(&text)
    }

    /// Parse a frozen [`PriorProposal`] from a JSON string.
    pub fn from_json_str(json: &str) -> Result<Self> {
        let proposal: PriorProposal = serde_json::from_str(json).map_err(|e| {
            PerceptionError::NoValidFeature(format!("invalid frozen prior JSON: {e}"))
        })?;
        Ok(Self { proposal })
    }
}

impl RegionPriorProvider for JsonFilePriorProvider {
    fn name(&self) -> &str {
        &self.proposal.provider
    }

    fn propose(&self, _image: &Image<u8>, _prompt: &TaskPrompt) -> Result<PriorProposal> {
        Ok(self.proposal.clone())
    }
}
