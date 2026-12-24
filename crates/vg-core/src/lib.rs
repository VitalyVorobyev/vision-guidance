//! Core types, frame conventions, unit/model bridges, calibration isolation,
//! deterministic RNG, and experiment log schema for `vision-guidance`.

pub mod bridge;
pub mod calibration_covariance;
pub mod cell_id;
pub mod error;
pub mod frames;
pub mod handeye;
mod log_version;
pub mod mesh_contour;
pub mod mesh_raster;
pub mod model_edges;
pub mod object_model;
pub mod occluder;
pub mod projection;
pub mod proposal;
pub mod rng;
pub mod stats;
pub mod types;
pub mod workpiece;

pub use bridge::CalibrationBridge;
pub use calibration_covariance::{
    CalibrationCovariance, ConstantError, FlangeBasis, Jacobian, Observer, RobotError,
    RobotUncertainty, Source, camera_parameters, point_effect, pose_effect,
};
pub use cell_id::{CellId, FileContent, content_hash, fnv1a64};
pub use error::{CoreError, Result};
pub use frames::{Pose2D, cross_track_and_yaw_error, m_to_mm, mm_to_m, wrap_angle_rad};
pub use handeye::{HandEyeCalibration, perturb_right};
pub use mesh_contour::{CONTOUR_GRAZING_DEG, ContourEdge, ContourEdges};
pub use mesh_raster::{DepthRaster, RasterIntrinsics, ray_triangle_normalized};
pub use model_edges::{ModelEdgeSample, visible_model_edge_samples};
pub use object_model::{
    BrightSide, EdgeChain, EdgeKind, ObjectMaterial, ObjectModel, ObjectPrimitive, ObjectSymmetry,
    RenderMesh, WorkpieceAssetId,
};
pub use occluder::{LINE_OF_SIGHT_END_CLEARANCE_M, OccluderBox, OccluderCapsule, Occluders};
pub use projection::CameraProjection;
pub use proposal::{
    AppearanceRecord, AppearanceScores, ObjectProposal, ProposalRecord, ProposalVerdict,
    SceneUnderstandingRecord, UnderstandOutcome,
};
pub use rng::DeterministicRng;
pub use types::{
    AssumedCalibration, CalibrationSet, CalibrationUncertainty, CameraCalibration, CameraId,
    ControllerStatus, ExperimentLog, FidelityTier, JointAtLimit, JointLimitsStep,
    JointLimitsSummary, LaserJointKind, LaserPlaneCalibration, LaserStepExt, LaserSummaryExt,
    LocalEdgeObservation, LocalSurfaceSeamObservation, NeesScale, ObjectDetectCandidate,
    ObjectDetectEvidence, ObjectDetectRefusal, ObjectPoseObservation, ObjectPoseStep,
    ObjectPoseUpdate, ObjectTrackState, ObservationEnvelope, ObservationStatus, ObservationSummary,
    ObservationTimings, OverlayPoint2D, OverlayPolyline2D, OverlaySnapshot2D, Point2Mm,
    PointSetObservation, RecoveryEvent, RecoveryEventKind, RobotCommand, RunSummary, SeamDirection,
    SeamDirectionSource, SeamFrame, SeamPoint, SeamPointBasis, StageWallMs, StaticViewStep,
    StepRecord, StereoDiagnostics, StereoEyeMode, StereoPitchVerdict, StereoPlaneEstimate,
    StereoPoint3D, StereoRigCalibration, StereoRigMode, StereoStepExt, StereoSummaryExt, StopCause,
    TaskCovariance2D, TaskError, TimingStepExt, TimingSummaryExt, TrueCalibration,
};
pub use workpiece::{
    LOCAL_WORKPIECES_DIR_ENV, LocalWorkpieceSlug, WorkpieceEntry, WorkpieceLibrary, WorkpieceRef,
};
