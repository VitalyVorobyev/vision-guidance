//! A program that has only some of the sensors runs the functions for them, and every other
//! function names what the calibration does not have.

use std::f64::consts::PI;

use etendue_core::calibration::{
    CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
};
use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use vg_core::{
    AssumedCalibration, CalibrationRole, CalibrationSet, CalibrationUncertainty, CameraCalibration,
    LaserPlaneCalibration, ObservationStatus,
};
use vg_perception::{
    ContourExtractConfig, GlobalPoseProposal, LaserSeamTracker, LaserSeamTrackerConfig,
    LocalTrackerConfig, PerceptionError, PriorProposal, ReacquireConfig,
    build_global_contour_model, check_overhead_stripe_consistency, extract_line_lsd,
    extract_unknown_contour, lift_coarse_prior_only, localize_surface_from_overhead,
    track_local_edge, verify_global_proposal,
};
use vision_metrology::curve::Curve;
use vision_metrology::{Image, Point2f};

const SIZE: [usize; 2] = [320, 240];
/// Height of the camera over the table (m).
const HEIGHT_M: f64 = 0.35;

fn camera() -> CameraCalibration {
    CameraCalibration {
        params: CameraParams::new(
            ProjectionParams::Pinhole,
            DistortionParams::None,
            SensorParams::Identity,
            FxFyCxCy {
                fx: 1000.0,
                fy: 1000.0,
                cx: 160.0,
                cy: 120.0,
            },
        ),
        resolution: [SIZE[0] as u32, SIZE[1] as u32],
        parent_se3_camera: Isometry3::identity(),
    }
}

fn nothing() -> CalibrationSet {
    CalibrationSet::new("test", CalibrationUncertainty::default())
}

fn wrist_and_table() -> CalibrationSet {
    nothing()
        .with_wrist_camera(camera())
        .with_table(Isometry3::identity())
}

/// The camera over the origin of the table, looking straight down.
fn world_se3_cam() -> Isometry3<f64> {
    Isometry3::from_parts(
        Translation3::new(0.0, 0.0, HEIGHT_M),
        UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI),
    )
}

/// The x axis of the table is an edge: bright on its left (`y > 0`), dark on its right.
fn edge_image() -> Image<u8> {
    let [w, h] = SIZE;
    let data = (0..w * h).map(|i| if i / w <= 120 { 190 } else { 40 });
    Image::from_vec(w, h, data.collect()).unwrap()
}

/// The edge as it was drawn (mm on the table).
fn prior_mm() -> Curve {
    Curve::open(vec![Point2f::new(-60.0, 0.0), Point2f::new(60.0, 0.0)]).unwrap()
}

/// What `result` says is missing.
fn missing<T>(name: &str, result: vg_perception::Result<T>) -> CalibrationRole {
    match result {
        Err(PerceptionError::MissingRole(missing)) => missing.role,
        Err(other) => panic!("{name}: {other}"),
        Ok(_) => panic!("{name} ran without the role"),
    }
}

#[test]
fn a_wrist_camera_and_a_table_are_enough_for_the_wrist_tracker() {
    let out = track_local_edge(
        &edge_image(),
        &AssumedCalibration::new(wrist_and_table()),
        &world_se3_cam(),
        &prior_mm(),
        60.0,
        None,
        &LocalTrackerConfig::default(),
    )
    .unwrap();
    assert_eq!(out.status, ObservationStatus::Valid);
    // One pixel is 0.35 mm on the table; the edge lies between two rows of pixels.
    let y_mm = out.observation.unwrap().edge_point_world_m[1] * 1000.0;
    assert!(y_mm.abs() < 0.35, "{y_mm} mm");
}

#[test]
fn a_function_of_the_external_camera_names_it() {
    let (image, pose) = (edge_image(), world_se3_cam());
    let assumed = AssumedCalibration::new(wrist_and_table());
    let prior = PriorProposal {
        provider: "test".to_owned(),
        model_version: "v0".to_owned(),
        license: "n/a".to_owned(),
        wall_ms: 0.0,
        confidence: 1.0,
        boundary_px: vec![[140.0, 100.0], [180.0, 100.0], [180.0, 140.0]],
        closed: true,
    };
    let contour = ContourExtractConfig::default();
    let line = extract_line_lsd(&image, &assumed, &pose);
    let free = extract_unknown_contour(&image, &assumed, &pose, None, 0.0, &contour);
    let lifted = lift_coarse_prior_only(&image, &assumed, &pose, &prior, 0.0);
    let model = build_global_contour_model(&image, &prior_mm(), &assumed, &pose);
    let surface = localize_surface_from_overhead(&image, &assumed, 0.0);
    let stripe = check_overhead_stripe_consistency(&image, &assumed, &[], 3.0);
    for (name, role) in [
        ("line", missing("line", line)),
        ("contour", missing("contour", free)),
        ("prior", missing("prior", lifted)),
        ("model", missing("model", model)),
        ("surface", missing("surface", surface)),
        ("stripe", missing("stripe", stripe)),
    ] {
        assert_eq!(role, CalibrationRole::ExternalCamera, "{name}");
    }
}

#[test]
fn a_function_of_the_wrist_camera_names_it() {
    let (image, pose) = (edge_image(), world_se3_cam());
    let assumed = AssumedCalibration::new(
        nothing()
            .with_external_camera(camera())
            .with_laser_plane(LaserPlaneCalibration {
                normal_cam: [0.0, 1.0, 0.0],
                offset_m: 0.05,
            })
            .with_table(Isometry3::identity()),
    );
    let cfg = LocalTrackerConfig::default();
    let tracked = track_local_edge(&image, &assumed, &pose, &prior_mm(), 60.0, None, &cfg);
    assert_eq!(missing("tracker", tracked), CalibrationRole::WristCamera);
    let laser = LaserSeamTracker::new(LaserSeamTrackerConfig::default()).extract(
        &image,
        &assumed,
        &pose,
        [1.0, 0.0, 0.0],
    );
    assert_eq!(missing("laser", laser), CalibrationRole::WristCamera);
    let proposal = GlobalPoseProposal {
        // Too low to be used: the answer must not depend on it.
        score: 0.0,
        proposed_contour_table_mm: prior_mm(),
        shift_table_mm: [0.0, 0.0],
    };
    let cfg = ReacquireConfig::default();
    let verified = verify_global_proposal(&image, &assumed, &pose, &proposal, None, &cfg);
    assert_eq!(missing("proposal", verified), CalibrationRole::WristCamera);
}

#[test]
fn the_laser_tracker_names_the_laser_plane() {
    let result = LaserSeamTracker::new(LaserSeamTrackerConfig::default()).extract(
        &edge_image(),
        &AssumedCalibration::new(wrist_and_table()),
        &world_se3_cam(),
        [1.0, 0.0, 0.0],
    );
    assert_eq!(missing("laser", result), CalibrationRole::LaserPlane);
}

#[test]
fn a_function_that_measures_on_the_table_names_it() {
    let (image, pose) = (edge_image(), world_se3_cam());
    let assumed = AssumedCalibration::new(
        nothing()
            .with_wrist_camera(camera())
            .with_external_camera(camera()),
    );
    let cfg = LocalTrackerConfig::default();
    let tracked = track_local_edge(&image, &assumed, &pose, &prior_mm(), 60.0, None, &cfg);
    assert_eq!(missing("tracker", tracked), CalibrationRole::Table);
    let line = extract_line_lsd(&image, &assumed, &pose);
    assert_eq!(missing("line", line), CalibrationRole::Table);
}
