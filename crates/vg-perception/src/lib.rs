//! Image-driven perception pipelines composed over `vision-metrology` and
//! `AssumedCalibration`. Ground truth never enters this crate.

pub mod error;
pub mod external;
pub mod eye_in_hand;

pub use error::{PerceptionError, Result};
pub use external::{
    ContourDiagnostics, ContourExtractConfig, ExtractedContour, ExtractedLine, extract_line_lsd,
    extract_unknown_contour,
};
pub use eye_in_hand::{LocalTrackOutcome, LocalTrackerConfig, track_local_edge};
