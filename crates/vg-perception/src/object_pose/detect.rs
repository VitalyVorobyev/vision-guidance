//! The cold start end to end: the chamfer search, then refinement and verification of its
//! best hypotheses.

use nalgebra::Isometry3;
use vg_core::{AssumedCalibration, CameraCalibration, ObjectModel, ObjectProposal};
use vision_metrology::Image;

use super::search::{search_hypotheses, search_object_hypotheses_in};
use super::verify::{refine_and_verify, refine_and_verify_object_pose_in};
use super::{
    DetectFrame, ObjectDetectOutcome, ObjectTrackerConfig, OcclusionMask, SupportPlaneHint,
};
use crate::error::Result;

/// Cold-start pose search in the eye-in-hand image `img` (see the module docs). Uses only
/// the `assumed` eye-in-hand camera calibration.
///
/// `world_se3_camera` is the *assumed* camera pose at capture; the returned pose is
/// `camera_se3_object`. Equivalent to [`search_object_hypotheses`](super::search_object_hypotheses) over the whole hint area
/// followed by [`refine_and_verify_object_pose`](super::refine_and_verify_object_pose).
///
/// # Errors
/// [`PerceptionError::MissingRole`](crate::PerceptionError::MissingRole) without a
/// wrist camera, and camera-model construction errors.
pub fn detect_object_pose(
    img: &Image<u8>,
    assumed: &AssumedCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    cfg: &ObjectTrackerConfig,
) -> Result<ObjectDetectOutcome> {
    detect_object_pose_in(
        img,
        assumed.wrist_camera()?,
        model,
        world_se3_camera,
        hint,
        cfg,
    )
}

/// [`detect_object_pose`] for an arbitrary camera (see [`track_object_pose_in`](super::track_object_pose_in)).
/// `world_se3_camera` is the assumed pose of that camera at capture.
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn detect_object_pose_in(
    img: &Image<u8>,
    camera: &CameraCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    cfg: &ObjectTrackerConfig,
) -> Result<ObjectDetectOutcome> {
    let search =
        search_object_hypotheses_in(img, camera, model, world_se3_camera, hint, None, cfg)?;
    refine_and_verify_object_pose_in(img, camera, model, world_se3_camera, &search, cfg)
}

/// [`detect_object_pose_in`] with predicted occluders (G8, ADR 0018): the chamfer search skips
/// the samples the occluders hide at each hypothesis, every seed is refined by the masked
/// tracker and verified on its unmasked samples, and a refined pose the occluders make blind is
/// dropped. A cold re-search therefore neither scores nor verifies against the edges of the
/// predicted arm or the plate it holds. With no occluder in `mask` it equals
/// [`detect_object_pose_in`].
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn detect_object_pose_masked_in(
    img: &Image<u8>,
    camera: &CameraCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    cfg: &ObjectTrackerConfig,
    mask: &OcclusionMask,
) -> Result<ObjectDetectOutcome> {
    let frame = DetectFrame::new(img, camera, model, world_se3_camera, cfg, Some(mask))?;
    let search = search_hypotheses(&frame, hint, None);
    Ok(refine_and_verify(&frame, &search, &mut |_| true))
}

/// Cold start restricted to an externally supplied image region (ADR 0017): the chamfer
/// search runs only over support-plane positions whose projected model centre lies inside
/// `proposal` (and inside the hint area), then goes through the same refinement, dense
/// verification and ambiguity verdict as [`detect_object_pose`]. A proposal never yields a
/// pose by itself: if nothing in it verifies, the outcome has no winner.
///
/// # Errors
/// [`PerceptionError::MissingRole`](crate::PerceptionError::MissingRole) without a
/// wrist camera, and camera-model construction errors.
pub fn detect_object_pose_in_proposal(
    img: &Image<u8>,
    assumed: &AssumedCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    proposal: &ObjectProposal,
    cfg: &ObjectTrackerConfig,
) -> Result<ObjectDetectOutcome> {
    let camera = assumed.wrist_camera()?;
    let search = search_object_hypotheses_in(
        img,
        camera,
        model,
        world_se3_camera,
        hint,
        Some(proposal),
        cfg,
    )?;
    refine_and_verify_object_pose_in(img, camera, model, world_se3_camera, &search, cfg)
}
