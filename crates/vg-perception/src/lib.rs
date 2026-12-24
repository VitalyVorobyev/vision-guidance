//! Image-driven perception pipelines composed over `vision-metrology` and
//! `AssumedCalibration`. Ground truth never enters this crate.

pub mod appearance;
pub mod error;
pub mod external;
pub mod eye_in_hand;
pub mod keypoints;
pub mod laser3d;
pub mod object_pose;
pub mod part_pose;
pub mod prior;
pub mod reacquire;
pub mod scene_understanding;
mod segment;
pub mod stereo;
mod util;

pub use appearance::{
    AppearanceCheckConfig, AppearanceGate, AppearanceMode, AppearanceSignature, AppearanceVerdict,
    MaterialAppearance, appearance_signature, appearance_signature_in, compare_appearance,
};
pub use error::{PerceptionError, Result};
pub use external::{
    ContourDiagnostics, ContourExtractConfig, ExtractedContour, ExtractedLine, extract_line_lsd,
    extract_unknown_contour,
};
pub use eye_in_hand::{LocalTrackOutcome, LocalTrackerConfig, track_local_edge};
pub use keypoints::{
    EdgePeak, SnappedKeypoints, extract_subpixel_edge_peaks, snap_transferred_keypoints,
};
pub use laser3d::{
    CrossSensorWatchdogReading, LaserSeamTracker, LaserSeamTrackerConfig, LaserTrackOutcome,
    OverheadSeamPrior, check_overhead_stripe_consistency, localize_surface_from_overhead,
};
pub use object_pose::{
    DETECT_CANDIDATES, DetectHypothesis, NoBetterView, ObjectDetectOutcome, ObjectPoseOverlay,
    ObjectSearchResult, ObjectTrackOutcome, ObjectTrackerConfig, OcclusionMask,
    REFERENCE_PX_PER_MM, SupportPlaneHint, covariance_about_object_origin, detect_object_pose,
    detect_object_pose_in, detect_object_pose_in_proposal, detect_object_pose_masked_in,
    occluder_outlines_px, refine_and_verify_object_pose, refine_and_verify_object_pose_filtered,
    refine_and_verify_object_pose_filtered_in, refine_and_verify_object_pose_in,
    search_object_hypotheses, search_object_hypotheses_in, track_object_pose, track_object_pose_in,
    track_object_pose_masked_in, view_of_whole_part,
};
pub use part_pose::{PartModel, PartPoseConfig, PartPoseMeasurement, measure_part_pose};
pub use prior::{
    ClassicalOtsuProvider, FlattenConfig, GlareSuppressConfig, HybridAcquisitionOutcome,
    HybridPriorConfig, JsonFilePriorProvider, OutlineMatchPriorProvider, PriorProposal,
    RegionPriorProvider, ShapeDescriptor, ShapeSelectOtsuProvider, TaskPrompt,
    extract_contour_from_prior, lift_coarse_prior_only,
};
pub use reacquire::{
    GlobalContourModel, GlobalPoseProposal, GlobalVerifyOutcome, HierarchicalTrackOutcome,
    ReacquireConfig, build_global_contour_model, find_global_proposal, shift_curve_table_mm,
    track_hierarchical_edge, verify_global_proposal,
};
pub use scene_understanding::{
    SceneUnderstanding, understand_with_proposals, understand_without_proposals,
};
pub use stereo::{
    CalibratedStereoPair, StereoContourAcquisition, StereoEdgeConfig, StereoEdgeTrackOutcome,
    StereoEdgeTracker, StereoOverheadSeamPrior, StereoPartPoseConfig, StereoPartPoseMeasurement,
    StereoPitchCheckConfig, StereoPitchMonitor, StereoPitchReading, acquire_stereo_contour,
    localize_surface_from_stereo_overhead, measure_stereo_part_pose, triangulate_pixel_pair,
};
