//! Following the outline of a part on a plane.

mod guide;
mod path;
mod perceiver;
mod update;

pub use guide::ContourGuide;
pub use path::{FoundContour, LINE_PATH_SHARE, PlannedPath, find_contour, find_contour_in_pair};
pub use perceiver::{
    ContourFrame, ContourPerceiver, ContourPerceptionConfig, ContourSearch, ProposalCheck,
    ProposalOutcome, WristEyes, WristImages,
};
pub use update::{ContourNotice, ContourUpdate};
