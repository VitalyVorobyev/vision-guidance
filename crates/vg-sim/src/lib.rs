//! Incremental UR5e workcell simulator, bounded kinematic actuator, dynamic
//! object disturbances, and timestamped observation pipelines.

pub mod actuator;
pub mod disturbance;
pub mod error;
pub mod observer;
pub mod raster;
pub mod shapes;
pub mod surface;
pub mod workcell;

pub use actuator::{ActuatorLimits, ActuatorState, ActuatorStep, KinematicActuator};
pub use disturbance::{
    BurstDropModel, CalibrationMismatch, LaserCalibrationMismatch, ObjectMotion,
    PipelineLatencyModel, TimingPerturbations,
};
pub use error::{Result, SimError};
pub use observer::{
    ObservationQueue, observe_local_edge_mode_a, observe_point_set_mode_a,
    project_target_points_with_calib,
};
pub use raster::{
    GlareSpot, RayCache, RenderConfig, render_planar_image, render_planar_image_with_motion,
};
pub use shapes::{PlanarShape, SceneShapeSpec, ShapeOutline};
pub use surface::{SeamFrame3D, Surface3D, render_laser_stripe_image};
pub use workcell::{
    LinkPose, UR5E_MANIFEST_JSON, UR5E_ROBOT_ID, Workcell, default_assumed_calibration,
    default_camera_params,
};
