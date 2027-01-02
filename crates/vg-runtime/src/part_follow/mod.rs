//! Following a part in space with the wrist camera, and bringing a tool or a held part to it with a
//! fixed camera.

mod goal;
mod guide;
mod overlay;
mod perceiver;
mod update;

pub use goal::{ArmMask, HeldBox, LinkCapsule, PartGoal};
pub use guide::{GoalError, PartFollowGuide};
pub use perceiver::{PartCamera, PartFollowConfig, PartFollowFrame, PartFollowPerceiver};
pub use update::{ExpectedPart, PartFollowUpdate, PartView};
