//! Following a seam in space with a laser line on the wrist.

mod guide;
mod perceiver;
mod start;
mod update;

pub use guide::SeamGuide;
pub use perceiver::{
    MAX_OVERHEAD_GAP_S, OverheadCheck, SeamFrame, SeamPerceiver, SeamPerceptionConfig, Stripe,
    StripeSensor,
};
pub use start::{FoundSeam, SeamStart, find_seam, find_seam_in_pair};
pub use update::SeamUpdate;
