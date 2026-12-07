//! Visual servoing controllers (PBVS, IBVS, planar contour follower, open-loop baseline)
//! with adaptive damped-least-squares Jacobian velocity resolution and explicit safety states.

pub mod active_view;
pub mod adaptive_ibvs;
pub mod contour;
pub mod error;
pub mod estimator;
pub mod governor;
pub mod guidance;
pub mod hybrid25d;
pub mod ibvs;
pub mod jacobian;
pub mod pbvs;
pub mod safety;
pub mod surface3d;
pub mod target_estimator;
pub mod uncertainty;

pub use active_view::{ActiveViewpointConfig, GlareTiltController};
pub use adaptive_ibvs::{AdaptiveIbvsConfig, AdaptiveIbvsController};
pub use contour::{
    ContourControlConfig, ContourFollowerController, OpenLoopPathController,
    desired_downward_camera_rotation,
};
pub use error::{ControlError, Result};
pub use estimator::{EdgeFilterConfig, EdgeStateEstimator, EstimatedEdgeState};
pub use governor::{
    BoundMpcConfig, BoundMpcGovernor, BoundMpcOutput, FovGovernorConfig, FovReferenceGovernor,
};
pub use guidance::{
    GuidanceConfig, GuidanceLaw, GuidanceLawKind, LookThenMoveConfig, LookThenMoveController,
    PoseReachTask, build_guidance_law,
};
pub use hybrid25d::{Hybrid25dConfig, Hybrid25dController};
pub use ibvs::{IbvsConfig, IbvsController};
pub use jacobian::{DlsConfig, DlsVelocityResolver, camera_twist_to_tcp_base_twist};
pub use pbvs::{PbvsConfig, PbvsController, cartesian_pose_twist, estimate_world_se3_object};
pub use safety::{SafetyConfig, SafetyMonitor};
pub use surface3d::{
    LaserGuidancePhase, Surface3dControlConfig, Surface3dController,
    desired_surface_camera_rotation,
};
pub use target_estimator::{TargetFilterConfig, TargetPoseFilter};
pub use uncertainty::{MeasurementConsistencyGate, UncertaintyDecision, UncertaintyPolicy};
