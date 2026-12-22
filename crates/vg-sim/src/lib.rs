//! Incremental UR5e workcell simulator, bounded kinematic actuator, dynamic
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
    CELL_FORMAT, CapsuleSpec, Cell, CellRoles, CellSpec, CellUncertainty, StereoRole,
    StereoUncertainty, UR5E_BENCH_CELL_JSON,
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
    PhotometricMaterialPreset, PhotometricPolarization, arm_capsules_for, build_ur5e_arm_capsules,
    render_planar_image_photometric_with_diagnostics,
};
pub use raster::{
    GlareSpot, MAX_SUPERSAMPLE, RayCache, RenderConfig, Shading, render_planar_image,
    render_planar_image_with_occluders, subpixel_offset,
};
pub use shapes::{PartRenderStyle, PlanarShape, SceneShapeSpec, ShapeOutline};
pub use surface::{
    LaserRenderHazards, SeamFrame3D, Surface3D, SurfaceMesh3D, render_laser_stripe_image,
    render_laser_stripe_image_with_hazards, render_surface_overhead_image,
    render_surface_stereo_view,
};
pub use workcell::{
    CEILING_STEREO_BASELINE_M, CellDeviations, ExternalCameraOverride, FLOOR_Z_WORLD_M, LinkPose,
    PEDESTAL_SIZE_M, TABLE_TOP_SIZE_M, UR5E_MANIFEST_JSON, UR5E_ROBOT_ID, WRIST_STEREO_BASELINE_M,
    Workcell, default_assumed_calibration, default_camera_params, default_stereo_rig_layout,
};
