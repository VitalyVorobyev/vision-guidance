//! Incremental simulator of a robot cell, bounded kinematic actuator, dynamic
//! object disturbances, and timestamped observation pipelines.

pub mod actuator;
pub mod appearance;
pub mod cell;
pub mod disturbance;
pub mod error;
pub mod lighting;
pub mod mesh_occluders;
pub mod mesh_render;
pub mod observer;
pub mod photometric;
pub mod raster;
pub mod shapes;
pub mod surface;
pub mod workcell;

pub use actuator::{ActuatorLimits, ActuatorState, ActuatorStep, KinematicActuator};
pub use appearance::{AreaLight, CellAppearance, PartMaterial, TableMaterial};
pub use cell::{
    BUILT_IN_CELL_JSON, BUILT_IN_ROBOT_JSON, CELL_FORMAT, CameraUncertainty, CapsuleSpec, Cell,
    CellFolder, CellRoles, CellSpec, CellUncertainty, FIXED_CAMERA_CELL, GRAZING_LASER_CELL,
    StereoRole, StereoUncertainty, TipView, ToolSpec, ToolUncertainty, pixel_in_view,
};
pub use disturbance::{
    BurstDropModel, CalibrationMismatch, LaserCalibrationMismatch, Motion6Dof,
    MotionValidationError, ObjectMotion, PipelineLatencyModel, PlatformSpec,
    StereoCalibrationMismatch, TimingPerturbations,
};
pub use error::{Result, SimError};
pub use lighting::{AlbedoRaster, CellRenderContext, TABLE_TEXEL_MM};
pub use mesh_occluders::{
    HeldBox, HeldPlateSpec, OccluderSurface, RobotOccluders, box_mesh, capsule_mesh,
    robot_occluders,
};
pub use mesh_render::{
    MeshInstance, MeshRenderConfig, MeshScene, StripeMarking, look_at, render_mesh_scene,
    render_mesh_scene_blurred,
};
pub use observer::{
    ObservationQueue, observe_local_edge_mode_a, observe_point_set_mode_a,
    project_target_points_with_calib,
};
pub use photometric::{
    ArmCapsule, PhotometricConfig, PhotometricFrameDiagnostics, PhotometricLightRig,
    PhotometricMaterialPreset, PhotometricPolarization, arm_capsules, arm_capsules_for,
    render_planar_image_photometric_with_diagnostics,
};
pub use raster::{
    GlareSpot, MAX_CELL_PIXELS, MAX_SUPERSAMPLE, RayCache, RenderConfig, Shading,
    render_planar_image, render_planar_image_with_occluders, subpixel_offset,
};
pub use shapes::{PartRenderStyle, PlanarShape, SceneShapeSpec, ShapeOutline};
pub use surface::{
    LaserRenderHazards, SeamFrame3D, Surface3D, SurfaceMesh3D,
    render_laser_stripe_image_with_hazards, render_surface_overhead_image,
    render_surface_stereo_view,
};
pub use workcell::{
    CellDeviations, ExternalCameraOverride, LinkPose, Workcell, default_camera_params,
};
