//! The online part of guidance, without input or output: images, time stamps and robot states go in,
//! commands come out. A simulator, a replay of recorded images and the program at a robot are hosts of
//! the same code.

#![deny(missing_docs)]

mod contour;
mod error;
mod newest;
mod robot;

pub use contour::{FoundContour, LINE_PATH_SHARE, PlannedPath, find_contour, find_contour_in_pair};
pub use error::{Result, RuntimeError};
pub use newest::{NewestObservation, status_at};
pub use robot::{JointHistory, MAX_EXTRAPOLATION_S, RobotState};
