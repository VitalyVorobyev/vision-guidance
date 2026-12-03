//! Visual servoing controllers (PBVS, IBVS, planar contour follower, open-loop baseline)
//! with adaptive damped-least-squares Jacobian velocity resolution and explicit safety states.

pub mod active_view;
pub mod contour;
pub mod error;
pub mod estimator;
pub mod ibvs;
pub mod jacobian;
pub mod pbvs;
pub mod safety;
pub mod surface3d;
pub mod uncertainty;

pub use active_view::{ActiveViewpointConfig, ActiveViewpointOptimizer};
pub use contour::{
    ContourControlConfig, ContourFollowerController, OpenLoopPathController,
    desired_downward_camera_rotation,
};
pub use error::{ControlError, Result};
pub use estimator::{EdgeStateEstimator, EkfConfig, EstimatedEdgeState};
pub use ibvs::{IbvsConfig, IbvsController};
pub use jacobian::{DlsConfig, DlsVelocityResolver, camera_twist_to_tcp_base_twist};
pub use pbvs::{PbvsConfig, PbvsController};
pub use safety::{SafetyConfig, SafetyMonitor};
pub use surface3d::{Surface3dControlConfig, Surface3dController, desired_surface_camera_rotation};
pub use uncertainty::{InnovationGate, UncertaintyDecision, UncertaintyPolicy};
