//! Every function that takes joint angles refuses those that do not fit the robot: a wrong number of
//! them, or one that is not finite. It must not panic, because the caller drives a real arm.

use etendue_core::calibration::{
    CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
};
use etendue_kinematics::RobotModel;
use nalgebra::{Isometry3, Vector3};
use vg_control::{
    BoundMpcConfig, ContourControlConfig, ContourFollowerController, ControlError, DlsConfig,
    DlsVelocityResolver, FovGovernorConfig, FovReferenceGovernor, GuidanceConfig, GuidanceLawKind,
    GuidedPoint, ObjectFollowConfig, ObjectFollowController, ObjectFollowTask,
    OpenLoopPathController, PoseReachTask, Surface3dControlConfig, Surface3dController,
    build_guidance_law, cartesian_pose_error_cam, cartesian_pose_error_frame, cartesian_pose_twist,
};
use vg_core::{
    AssumedCalibration, CalibrationSet, CalibrationUncertainty, CameraCalibration, ControllerStatus,
};

fn robot() -> RobotModel {
    let manifest: etendue_scene::RobotManifest =
        serde_json::from_str(include_str!("../../../assets/robots/ur5e/robot.json")).unwrap();
    RobotModel::from_urdf_str(
        include_str!("../../../assets/robots/ur5e/robot.urdf"),
        &manifest,
    )
    .unwrap()
}

fn assumed() -> AssumedCalibration {
    let camera = CameraCalibration {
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
    };
    AssumedCalibration::new(CalibrationSet {
        eye_in_hand: camera.clone(),
        external: camera,
        stereo_eih: None,
        stereo_ext: None,
        world_se3_table: Isometry3::identity(),
        uncertainty: CalibrationUncertainty::default(),
        calibration_covariance: None,
        robot_uncertainty: None,
        laser_plane: None,
        version: "test".to_owned(),
    })
}

/// Call every entry point with the joint angles `q`, and name each with what it returned.
fn every_entry(q: &[f64]) -> Vec<(String, Result<(), ControlError>)> {
    let (robot, assumed) = (robot(), assumed());
    let goal = Isometry3::translation(0.0, 0.0, -0.35);
    let task = PoseReachTask {
        part_se3_cam_goal: goal,
        feature_points_m: vec![[0.0; 3]; 4],
    };
    let point = GuidedPoint::Camera { standoff_m: 0.35 };
    let cfg = ContourControlConfig {
        bound_mpc: BoundMpcConfig::default(),
        ..ContourControlConfig::default()
    };
    let mut out = Vec::new();
    for kind in GuidanceLawKind::ALL {
        let mut law = build_guidance_law(kind, &task, &GuidanceConfig::default());
        let result = law.step(0.0, &robot, q, &assumed, None).map(drop);
        out.push((format!("{kind:?}"), result));
    }
    let mut add = |name: &str, result| out.push((name.to_owned(), result));
    add(
        "contour follower",
        ContourFollowerController::new(cfg, point)
            .step(0.0, &robot, q, &assumed, None)
            .map(drop),
    );
    add(
        "open-loop path",
        OpenLoopPathController::new(cfg, point, vec![[0.4, 0.0, 0.0]; 2], vec![[1.0, 0.0]; 2])
            .step(&robot, q, &assumed)
            .map(drop),
    );
    add(
        "surface follower",
        Surface3dController::new(Surface3dControlConfig::default())
            .step(0.0, &robot, q, &assumed, &goal, None)
            .map(drop),
    );
    let task = ObjectFollowTask {
        object_se3_cam_goal: goal,
        symmetry: Vec::new(),
        fov_points_obj_m: vec![Vector3::zeros()],
        tool0_se3_controlled: None,
    };
    add(
        "object follower",
        ObjectFollowController::new(ObjectFollowConfig::default(), task)
            .step(0.0, &robot, q, &assumed, None)
            .map(drop),
    );
    add(
        "resolver",
        DlsVelocityResolver::new(DlsConfig::default())
            .resolve(&robot, q, [0.01; 6], ControllerStatus::Tracking, None)
            .map(drop),
    );
    let governor = FovReferenceGovernor::new(FovGovernorConfig {
        enabled: true,
        ..FovGovernorConfig::default()
    });
    let moves = || {
        let mut cmd = DlsVelocityResolver::zero_command(6, ControllerStatus::Tracking, "moves");
        cmd.joint_vel_rad_s[0] = 0.1;
        cmd
    };
    add(
        "governor without an observation",
        governor
            .govern(&robot, q, &assumed, None, moves())
            .map(drop),
    );
    add(
        "governor on pixels",
        governor
            .govern_pixels(&robot, q, &assumed, &[[310.0, 120.0]], None, moves())
            .map(drop),
    );
    add(
        "pose error of the camera",
        cartesian_pose_error_cam(&robot, q, &assumed, &goal).map(drop),
    );
    add(
        "pose error of a frame",
        cartesian_pose_error_frame(&robot, q, &Isometry3::identity(), &goal).map(drop),
    );
    add(
        "pose twist",
        cartesian_pose_twist(&robot, q, &assumed, &goal, 1.0, 1.0).map(drop),
    );
    out
}

#[test]
fn joint_angles_that_do_not_fit_the_robot_are_an_error() {
    // Six angles fit the arm (rad).
    let fits = [0.1, -1.5, 1.5, -1.5, -1.5, 0.2];
    for (name, result) in every_entry(&fits) {
        assert!(result.is_ok(), "{name}: {result:?}");
    }
    let seven = [fits.as_slice(), &[0.0]].concat();
    let mut not_a_number = fits;
    not_a_number[2] = f64::NAN;
    let mut infinite = fits;
    infinite[5] = f64::INFINITY;
    for (q, named) in [
        (&[][..], "0 joint angles"),
        (&fits[..5], "5 joint angles"),
        (&seven, "7 joint angles"),
        (&not_a_number, "joint 3"),
        (&infinite, "joint 6"),
    ] {
        for (name, result) in every_entry(q) {
            match result {
                Err(ControlError::InvalidInput(why)) => {
                    assert!(why.contains(named), "{name}: {why}");
                }
                other => panic!("{name} with {q:?}: {other:?}"),
            }
        }
    }
}

/// The governor also multiplies the joint velocities of the command that it gets.
#[test]
fn a_command_for_another_robot_is_an_error() {
    let governor = FovReferenceGovernor::new(FovGovernorConfig {
        enabled: true,
        ..FovGovernorConfig::default()
    });
    let q = [0.1, -1.5, 1.5, -1.5, -1.5, 0.2];
    let cmd = DlsVelocityResolver::zero_command(7, ControllerStatus::Tracking, "seven joints");
    let result = governor.govern_pixels(&robot(), &q, &assumed(), &[[310.0, 120.0]], None, cmd);
    assert!(
        matches!(result, Err(ControlError::InvalidInput(_))),
        "{result:?}"
    );
}
