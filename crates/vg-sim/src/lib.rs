//! Incremental UR5e workcell simulator, bounded kinematic actuator, dynamic
//! object disturbances, and timestamped observation pipelines.

pub mod actuator;
pub mod disturbance;
pub mod error;
pub mod observer;
pub mod raster;
pub mod shapes;
pub mod workcell;

pub use actuator::{ActuatorLimits, ActuatorStep, KinematicActuator};
pub use disturbance::{CalibrationMismatch, ObjectMotion, TimingPerturbations};
pub use error::{Result, SimError};
pub use observer::{
    ObservationQueue, observe_local_edge_mode_a, observe_point_set_mode_a,
    project_target_points_with_calib,
};
pub use raster::{RayCache, RenderConfig, render_planar_image};
pub use shapes::{PlanarShape, SceneShapeSpec};
pub use workcell::{LinkPose, Workcell, default_assumed_calibration, default_camera_params};
