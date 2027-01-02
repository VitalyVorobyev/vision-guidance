//! Guidance laws for reaching a pose (look-then-move, PBVS, IBVS, hybrid 2.5D) and followers
//! for planar contours, laser seams and moving objects, with an open-loop baseline. All of them
//! give joint velocities, by damped least squares, and report explicit safety states.

pub mod contour;
pub mod error;
pub mod estimator;
pub mod governor;
pub mod guidance;
pub mod hybrid25d;
pub mod ibvs;
pub mod jacobian;
pub mod object_follow;
pub mod pbvs;
pub mod pose_from_pixels;
pub mod safety;
pub mod se3_filter;
pub mod surface3d;
pub mod target_estimator;

pub use contour::{
    ContourControlConfig, ContourFollowerController, DEFAULT_STANDOFF_M, GuidedPoint,
    OpenLoopPathController, desired_downward_camera_rotation,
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
pub use object_follow::{
    ObjectFollowConfig, ObjectFollowController, ObjectFollowStepInfo, ObjectFollowTask,
};
pub use pbvs::{
    CameraPoseError, PbvsConfig, PbvsController, cartesian_pose_error_cam,
    cartesian_pose_error_frame, cartesian_pose_twist, estimate_world_se3_object,
};
pub use pose_from_pixels::part_pose_from_pixels;
pub use safety::{Halt, MAX_CAPTURE_LEAD_S, SafetyConfig, SafetyMonitor};
pub use se3_filter::{
    CHI2_6_999, MIN_REINIT_SPAN_S, Se3CvFilter, Se3Estimate, Se3FilterConfig, Se3Measurement,
    Se3UpdateOutcome, covariance_camera_to_world,
};
pub use surface3d::{
    LaserGuidancePhase, Surface3dControlConfig, Surface3dController,
    desired_surface_camera_rotation,
};
pub use target_estimator::{TargetFilterConfig, TargetPoseFilter, face_normal_cam};
