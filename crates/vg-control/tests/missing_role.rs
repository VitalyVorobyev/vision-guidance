//! A program with one camera on the wrist and a table runs the contour law, and a law that needs
//! something else says what the calibration does not have.

use etendue_core::calibration::{
    CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
};
use etendue_kinematics::RobotModel;
use nalgebra::{Isometry3, Vector3};
use vg_control::{
    ContourControlConfig, ContourFollowerController, ControlError, GuidanceConfig, GuidanceLawKind,
    GuidedPoint, ObjectFollowConfig, ObjectFollowController, ObjectFollowTask,
    OpenLoopPathController, PoseReachTask, Surface3dControlConfig, Surface3dController,
    build_guidance_law,
};
use vg_core::{
    AssumedCalibration, CalibrationRole, CalibrationSet, CalibrationUncertainty, CameraCalibration,
    CameraId, ControllerStatus, LocalEdgeObservation, ObservationEnvelope, ObservationStatus,
    ObservationTimings, RobotCommand,
};

/// Joint angles of the arm over the table (rad).
const Q: [f64; 6] = [0.1, -1.5, 1.5, -1.5, -1.5, 0.2];
/// Distance of the camera to the edge (m).
const STANDOFF_M: f64 = 0.35;

fn robot() -> RobotModel {
    let manifest: etendue_scene::RobotManifest =
        serde_json::from_str(include_str!("../../../assets/robots/ur5e/robot.json")).unwrap();
    RobotModel::from_urdf_str(
        include_str!("../../../assets/robots/ur5e/robot.urdf"),
        &manifest,
    )
    .unwrap()
}

fn camera() -> CameraCalibration {
    CameraCalibration {
        params: CameraParams::new(
            ProjectionParams::Pinhole,
            DistortionParams::None,
            SensorParams::Identity,
            FxFyCxCy {
                fx: 520.0,
                fy: 520.0,
                cx: 160.0,
                cy: 120.0,
            },
        ),
        resolution: [320, 240],
        parent_se3_camera: Isometry3::identity(),
    }
}

fn nothing() -> CalibrationSet {
    CalibrationSet::new("test", CalibrationUncertainty::default())
}

fn step_contour(set: CalibrationSet) -> Result<RobotCommand, ControlError> {
    let point = GuidedPoint::Camera {
        standoff_m: STANDOFF_M,
    };
    let edge = ObservationEnvelope {
        seq: 1,
        camera_id: CameraId::EyeInHand,
        capture_time_s: 0.0,
        arrival_time_s: 0.0,
        frame_id: "world".to_owned(),
        assumed_world_se3_camera_at_capture: Isometry3::identity(),
        quality: 1.0,
        status: ObservationStatus::Valid,
        timings: ObservationTimings::default(),
        payload: Some(LocalEdgeObservation {
            edge_point_world_m: [0.4, 0.0, 0.0],
            tangent_world: [1.0, 0.0],
            normal_world: [0.0, 1.0],
            lateral_error_mm: 0.0,
            curvature_inv_mm: 0.0,
            support: 0.95,
            residual_rms_px: 0.2,
            covariance: None,
            overlay: None,
            stereo: None,
        }),
    };
    ContourFollowerController::new(ContourControlConfig::default(), point).step(
        0.01,
        &robot(),
        &Q,
        &AssumedCalibration::new(set),
        Some(&edge),
    )
}

fn missing(name: &str, result: Result<RobotCommand, ControlError>) -> CalibrationRole {
    match result {
        Err(ControlError::MissingRole(missing)) => missing.role,
        other => panic!("{name}: {other:?}"),
    }
}

#[test]
fn a_wrist_camera_and_a_table_are_enough_for_the_contour_law() {
    let set = nothing()
        .with_wrist_camera(camera())
        .with_table(Isometry3::identity());
    let command = step_contour(set).unwrap();
    assert!(
        matches!(
            command.status,
            ControllerStatus::Tracking | ControllerStatus::LimitSaturated
        ),
        "{command:?}"
    );
    assert!(command.joint_vel_rad_s.iter().any(|v| *v != 0.0));
}

#[test]
fn a_law_that_guides_the_wrist_camera_names_it() {
    let set = || {
        nothing()
            .with_external_camera(camera())
            .with_table(Isometry3::identity())
    };
    let assumed = AssumedCalibration::new(set());
    let (robot, goal) = (robot(), Isometry3::translation(0.0, 0.0, -STANDOFF_M));
    let contour = missing("contour", step_contour(set()));
    assert_eq!(contour, CalibrationRole::WristCamera);
    let task = PoseReachTask {
        part_se3_cam_goal: goal,
        feature_points_m: vec![[0.0; 3]; 4],
    };
    // Without an observation: the answer does not wait for the first image.
    for kind in GuidanceLawKind::ALL {
        let mut law = build_guidance_law(kind, &task, &GuidanceConfig::default());
        let name = format!("{kind:?}");
        let role = missing(&name, law.step(0.0, &robot, &Q, &assumed, None));
        assert_eq!(role, CalibrationRole::WristCamera, "{name}");
    }
    let surface = Surface3dController::new(Surface3dControlConfig::default())
        .step(0.0, &robot, &Q, &assumed, &goal, None);
    assert_eq!(missing("surface", surface), CalibrationRole::WristCamera);
    let task = ObjectFollowTask {
        object_se3_cam_goal: goal,
        symmetry: Vec::new(),
        fov_points_obj_m: vec![Vector3::zeros()],
        tool0_se3_controlled: None,
    };
    let follow = ObjectFollowController::new(ObjectFollowConfig::default(), task)
        .step(0.0, &robot, &Q, &assumed, None);
    assert_eq!(missing("object", follow), CalibrationRole::WristCamera);
}

#[test]
fn the_taught_path_names_the_table_that_it_lies_on() {
    let point = GuidedPoint::Camera {
        standoff_m: STANDOFF_M,
    };
    let path = (vec![[0.4, 0.0, 0.0]; 2], vec![[1.0, 0.0]; 2]);
    let assumed = AssumedCalibration::new(nothing().with_wrist_camera(camera()));
    let result =
        OpenLoopPathController::new(ContourControlConfig::default(), point, path.0, path.1).step(
            &robot(),
            &Q,
            &assumed,
        );
    assert_eq!(missing("taught path", result), CalibrationRole::Table);
}
