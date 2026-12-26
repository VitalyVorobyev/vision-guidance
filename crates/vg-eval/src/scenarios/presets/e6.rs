//! E6: acquisition guided by a part prior, then closed-loop offset-path following.

use vg_core::Pose2D;
use vg_sim::ObjectMotion;

use super::{MIN_CONTOUR_PROGRESS, e4, planar};
use crate::scenarios::{
    AcceptanceGate, ExternalPriorMode, ScenarioConfig, ScenarioId, ShapePreset,
};

/// The milestone preset on a static plate-family part with a `-2.5 mm` offset path.
fn offset_path_on(
    id: ScenarioId,
    seed: u64,
    shape_preset: ShapePreset,
    initial_object_pose: Pose2D,
    external_prior_mode: ExternalPriorMode,
    max_cross_track_rms_mm: f64,
) -> ScenarioConfig {
    let mut cfg = e4::eye_in_hand_contour_follow();
    cfg.id = id;
    cfg.seed = seed;
    cfg.duration_s = 3.5;
    cfg.object_motion = ObjectMotion::Static;
    let task = planar(&mut cfg);
    task.shape_preset = shape_preset;
    task.initial_object_pose = initial_object_pose;
    task.contour_offset_mm = -2.5;
    task.contour.desired_lateral_offset_mm = -2.5;
    task.external_prior_mode = external_prior_mode;
    cfg.gate = AcceptanceGate {
        max_cross_track_rms_mm: Some(max_cross_track_rms_mm),
        max_yaw_rms_deg: Some(4.0),
        max_tilt_rms_deg: Some(3.5),
        min_progress_frac: Some(MIN_CONTOUR_PROGRESS),
        ..AcceptanceGate::NONE
    };
    cfg
}

pub(crate) fn prior_guided_acquisition_moved() -> ScenarioConfig {
    offset_path_on(
        ScenarioId::E6PriorGuidedAcquisitionMoved,
        601,
        ShapePreset::Plate,
        Pose2D::from_mm_deg(18.0, -12.0, 14.0),
        ExternalPriorMode::HybridSubpixelFromPrior,
        0.55,
    )
}

pub(crate) fn prior_guided_acquisition_scaled() -> ScenarioConfig {
    offset_path_on(
        ScenarioId::E6PriorGuidedAcquisitionScaled,
        602,
        ShapePreset::PlateVariant,
        Pose2D::from_mm_deg(-6.0, 8.0, -9.0),
        ExternalPriorMode::FrozenJsonPrior {
            path: "assets/priors/e6_variant_prior.json".to_owned(),
        },
        0.60,
    )
}
