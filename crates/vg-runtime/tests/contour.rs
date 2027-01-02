//! The contour task as a host calls it: what each object does with good and with bad input.

use std::f64::consts::{FRAC_PI_2, PI};

use etendue_core::calibration::{
    CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
};
use etendue_kinematics::RobotModel;
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use vg_control::{ContourControlConfig, GuidedPoint};
use vg_core::{
    AssumedCalibration, CalibrationSet, CalibrationUncertainty, CameraCalibration, CameraId,
    ControllerStatus, LocalEdgeObservation, ObservationEnvelope, ObservationStatus,
    ObservationTimings, StopCause,
};
use vg_perception::{GlobalPoseProposal, LocalTrackerConfig, ReacquireConfig};
use vg_runtime::{
    ContourFrame, ContourGuide, ContourNotice, ContourPerceiver, ContourPerceptionConfig,
    ContourSearch, ContourUpdate, GuideCommand, MAX_EXTRAPOLATION_S, ProposalCheck,
    ProposalOutcome, RobotState, RuntimeError, WristEyes, WristImages,
};
use vision_metrology::curve::Curve;
use vision_metrology::{Image, Point2f};

/// A bent arm, away from the singular poses, with the camera looking straight down (rad).
const Q: [f64; 6] = [0.0, -1.2, 1.4, -0.2 - FRAC_PI_2, -FRAC_PI_2, 0.0];
const POINT: GuidedPoint = GuidedPoint::Camera { standoff_m: 0.35 };
/// Half the side of the square part (mm). The camera sees 215 mm of a side, without a corner.
const HALF_MM: f64 = 150.0;
/// Period of the control (s).
const DT_S: f64 = 0.01;

fn robot() -> RobotModel {
    let manifest: etendue_scene::RobotManifest =
        serde_json::from_str(include_str!("../../../assets/robots/ur5e/robot.json")).unwrap();
    let urdf = include_str!("../../../assets/robots/ur5e/robot.urdf");
    RobotModel::from_urdf_str(urdf, &manifest).unwrap()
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

/// The table is 350 mm in front of the camera at [`Q`]. The camera is over the middle of the side
/// y = 150 mm of the part, along which the arm goes towards +x.
fn calibration() -> CalibrationSet {
    let camera_se3_table = Isometry3::from_parts(
        Translation3::new(0.0, mm(HALF_MM), 0.35),
        UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI),
    );
    CalibrationSet::new("test", CalibrationUncertainty::default())
        .with_wrist_camera(camera())
        .with_table(robot().tcp_pose(&Q) * camera_se3_table)
}

fn assumed() -> AssumedCalibration {
    AssumedCalibration::new(calibration())
}

fn mm(mm: f64) -> f64 {
    mm * 1e-3
}

/// The part as the camera at `world_se3_camera` sees it, if it has moved by `shift_mm` on the table.
fn view(world_se3_camera: &Isometry3<f64>, shift_mm: [f64; 2]) -> Image<u8> {
    let set = calibration();
    let table_se3_camera = set.world_se3_table().unwrap().inverse() * world_se3_camera;
    let centre = Point3::from(table_se3_camera.translation.vector);
    let mut data = Vec::new();
    for v in 0..240 {
        for u in 0..320 {
            // Mean of 4 x 4 rays, so that the edge has its place between the pixels.
            let mut sum = 0.0;
            for i in 0..16 {
                let at = |k: i32| f64::from(k) / 4.0 - 0.375;
                let (du, dv) = (at(i % 4), at(i / 4));
                let x = (f64::from(u) + du - 160.0) / 520.0;
                let y = (f64::from(v) + dv - 120.0) / 520.0;
                let ray = table_se3_camera * Vector3::new(x, y, 1.0);
                let p = centre - ray * (centre.z / ray.z);
                let inside = (p.x - mm(shift_mm[0])).abs() < mm(HALF_MM)
                    && (p.y - mm(shift_mm[1])).abs() < mm(HALF_MM);
                sum += if inside { 190.0 } else { 40.0 };
            }
            data.push((sum / 16.0_f64).round() as u8);
        }
    }
    Image::from_vec(320, 240, data).unwrap()
}

fn grey() -> Image<u8> {
    Image::from_vec(320, 240, vec![60; 320 * 240]).unwrap()
}

/// The outline of the part, clockwise from above, from the point under the camera.
fn contour() -> Curve {
    let h = HALF_MM as f32;
    let corners = [[0.0, h], [h, h], [h, -h], [-h, -h], [-h, h]];
    Curve::closed(corners.map(|[x, y]| Point2f::new(x, y)).to_vec()).unwrap()
}

fn perception(proposals: bool) -> ContourPerceptionConfig {
    ContourPerceptionConfig {
        eyes: WristEyes::One,
        point: POINT,
        follow_part: false,
        tracker: LocalTrackerConfig::default(),
        proposals: proposals.then(|| ProposalCheck {
            frame_period_s: 0.04,
            max_frame_age_s: 0.25,
            gate: ReacquireConfig::default(),
        }),
    }
}

fn perceiver() -> ContourPerceiver {
    ContourPerceiver::new(assumed(), contour(), perception(true)).unwrap()
}

fn guide() -> ContourGuide {
    let control = ContourControlConfig::default();
    ContourGuide::new(robot(), assumed(), POINT, control, 0.05).unwrap()
}

fn state(t_s: f64) -> RobotState {
    RobotState { t_s, q: Q.to_vec() }
}

/// Frame of `image` at `t_s`, taken at [`Q`].
fn frame(t_s: f64, image: &Image<u8>) -> ContourFrame<'_> {
    ContourFrame {
        capture_time_s: t_s,
        world_se3_camera: robot().tcp_pose(&Q),
        images: WristImages::One(image),
    }
}

/// An update with the number `seq` from a frame stamped `t_s` that shows the edge under the camera.
fn seen(seq: u64, t_s: f64) -> ContourUpdate {
    let camera = robot().tcp_pose(&Q);
    let edge = camera * Point3::new(0.0, 0.0, 0.35);
    let along = camera * Vector3::x();
    ContourUpdate::new(ObservationEnvelope {
        seq,
        camera_id: CameraId::EyeInHand,
        capture_time_s: t_s,
        arrival_time_s: t_s,
        frame_id: "world".to_owned(),
        assumed_world_se3_camera_at_capture: camera,
        quality: 1.0,
        status: ObservationStatus::Valid,
        timings: ObservationTimings::default(),
        payload: Some(LocalEdgeObservation {
            edge_point_world_m: [edge.x, edge.y, edge.z],
            tangent_world: [along.x, along.y],
            normal_world: [-along.y, along.x],
            lateral_error_mm: 0.0,
            curvature_inv_mm: 0.0,
            support: 1.0,
            residual_rms_px: 0.0,
            covariance: None,
            stereo: None,
            overlay: None,
        }),
    })
}

fn lost(seq: u64, t_s: f64) -> ContourUpdate {
    let mut update = seen(seq, t_s);
    update.observation.status = ObservationStatus::Lost;
    update.observation.payload = None;
    update
}

fn reason(command: &GuideCommand) -> &str {
    command.command.reason.as_deref().unwrap_or_default()
}

/// Commands at 100 Hz from `from_s` until the arm stops, with a good robot state if `states`. Returns
/// the time of the stop and the command.
fn until_stop(guide: &mut ContourGuide, from_s: f64, states: bool) -> (f64, GuideCommand) {
    for i in 0..200 {
        let t_s = from_s + f64::from(i) * DT_S;
        if states {
            let _ = guide.push_robot_state(state(t_s));
        }
        let command = guide.command(t_s).unwrap();
        match command.command.status {
            ControllerStatus::Hold => {}
            ControllerStatus::Stopped => return (t_s, command),
            other => panic!("{other:?} at {t_s} s"),
        }
    }
    panic!("no stop within 2 s");
}

#[test]
fn a_host_gets_from_an_image_to_a_command() {
    let (mut perceiver, mut guide) = (perceiver(), guide());
    let image = view(&robot().tcp_pose(&Q), [0.0, 0.0]);
    guide.push_robot_state(state(1.0)).unwrap();
    let live = ContourFrame {
        capture_time_s: 1.0,
        world_se3_camera: guide.camera_pose_at(1.0).unwrap().value,
        images: WristImages::One(&image),
    };
    let update = perceiver.perceive(&live).unwrap();
    let edge = update.observation.payload.as_ref().unwrap();
    // The camera is over the edge.
    assert!(
        edge.lateral_error_mm.abs() < 0.1,
        "{}",
        edge.lateral_error_mm
    );
    guide.push_robot_state(state(1.02)).unwrap();
    guide.push_update(1.02, update).unwrap();
    let command = guide.command(1.02).unwrap();
    assert_eq!(command.command.status, ControllerStatus::Tracking);
    assert!((command.issued_at_s, command.valid_until_s) == (1.02, 1.02 + 0.05));
    assert_eq!(guide.newest_observation().unwrap().arrival_time_s, 1.02);
}

#[test]
fn both_objects_can_move_to_other_threads() {
    fn can_move<T: Send + 'static>() {}
    can_move::<ContourPerceiver>();
    can_move::<ContourSearch>();
    can_move::<ContourGuide>();
    can_move::<ContourUpdate>();
}

#[test]
fn a_missing_role_or_a_bad_setting_is_refused_at_the_start() {
    let control = ContourControlConfig::default();
    let guide = |set: CalibrationSet, point, validity_s| {
        ContourGuide::new(
            robot(),
            AssumedCalibration::new(set),
            point,
            control,
            validity_s,
        )
    };
    let empty = || CalibrationSet::new("test", CalibrationUncertainty::default());
    let missing = |error: RuntimeError, role: &str| {
        assert!(matches!(error, RuntimeError::MissingRole(_)), "{error}");
        assert!(error.to_string().contains(role), "{error}");
    };
    missing(guide(empty(), POINT, 0.05).unwrap_err(), "wrist camera");
    for validity_s in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let error = guide(calibration(), POINT, validity_s).unwrap_err();
        assert!(matches!(error, RuntimeError::InvalidSetting(_)), "{error}");
    }

    let perceiver = |set: CalibrationSet, eyes| {
        let cfg = ContourPerceptionConfig {
            eyes,
            ..perception(false)
        };
        ContourPerceiver::new(AssumedCalibration::new(set), contour(), cfg)
    };
    let no_table = empty().with_wrist_camera(camera());
    missing(perceiver(no_table, WristEyes::One).unwrap_err(), "table");
    let pair = WristEyes::Pair {
        world_se3_plane: Isometry3::identity(),
    };
    missing(perceiver(calibration(), pair).unwrap_err(), "stereo");
}

/// Default limits: a stop after 0.5 s on hold.
#[test]
fn without_a_current_robot_state_the_arm_holds_and_then_stops() {
    let mut guide_without = guide();
    let (at_s, stop) = until_stop(&mut guide_without, 1.0, false);
    assert!((at_s - 1.5).abs() < 1e-9, "{at_s}");
    assert!(
        reason(&stop).contains("no robot state has arrived yet"),
        "{}",
        reason(&stop)
    );
    assert_eq!(stop.command.stop_cause, Some(StopCause::RobotStateLost));

    // The robot interface goes silent at 1.0 s while the camera shows the edge.
    let mut guide = guide();
    guide.push_robot_state(state(1.0)).unwrap();
    for i in 0..30 {
        let t_s = 1.0 + f64::from(i) * DT_S;
        guide.push_update(t_s, seen(1 + i as u64, t_s)).unwrap();
        let command = guide.command(t_s).unwrap();
        let moves = command.command.status == ControllerStatus::Tracking;
        assert_eq!(moves, t_s - 1.0 <= MAX_EXTRAPOLATION_S + 1e-9, "{t_s} s");
        if !moves {
            assert!(reason(&command).contains("robot state stale"));
        }
    }
    let (_, stop) = until_stop(&mut guide, 1.3, false);
    assert_eq!(stop.command.stop_cause, Some(StopCause::RobotStateLost));
}

#[test]
fn a_refused_robot_state_changes_nothing() {
    let (mut with, mut without) = (guide(), guide());
    for guide in [&mut with, &mut without] {
        guide.push_robot_state(state(1.0)).unwrap();
        guide.push_update(1.0, seen(1, 1.0)).unwrap();
    }
    for q in [vec![0.0; 5], vec![0.0; 7], vec![f64::NAN; 6]] {
        // The time is good and would have been the newest.
        let error = with.push_robot_state(RobotState { t_s: 1.01, q });
        assert!(matches!(error, Err(RuntimeError::RobotState(_))));
    }
    let [a, b] = [&mut with, &mut without].map(|guide| guide.command(1.01).unwrap());
    assert_eq!(a.command.status, ControllerStatus::Tracking);
    assert_eq!(format!("{a:?}"), format!("{b:?}"));
}

#[test]
fn a_fault_of_a_clock_stops_the_arm_until_a_restart() {
    // The robot states go back by 0.5 s, the control time goes back by 0.5 s, and the robot states are
    // 1 s ahead of the control time.
    type Fault = (&'static str, fn(&mut ContourGuide));
    let faults: [Fault; 3] = [
        ("before the newest one", |guide| {
            guide.push_robot_state(state(0.5)).unwrap_err();
        }),
        ("control clock jumped back", |guide| {
            guide.command(0.5).unwrap();
        }),
        ("ahead of the control clock", |guide| {
            guide.push_robot_state(state(2.02)).unwrap();
        }),
    ];
    for (what, fault) in faults {
        let mut guide = guide();
        guide.push_robot_state(state(1.0)).unwrap();
        guide.push_update(1.0, seen(1, 1.0)).unwrap();
        let good = guide.command(1.0).unwrap();
        assert_eq!(good.command.status, ControllerStatus::Tracking);
        fault(&mut guide);
        let (_, stop) = until_stop(&mut guide, 1.01, false);
        assert!(reason(&stop).contains(what), "{what}: {}", reason(&stop));
        assert_eq!(stop.command.stop_cause, Some(StopCause::ClockFault));

        // A new time base, which begins earlier.
        guide.restart();
        assert!(guide.newest_observation().is_none());
        guide.push_robot_state(state(0.1)).unwrap();
        guide.push_update(0.1, seen(2, 0.1)).unwrap();
        let command = guide.command(0.1).unwrap();
        assert_eq!(command.command.status, ControllerStatus::Tracking, "{what}");
    }
}

/// One state came 0.1 ms too late, another one 10.1 ms.
#[test]
fn a_robot_state_that_was_overtaken_is_no_fault_of_the_clock() {
    for (back_s, status) in [
        (0.0001, ControllerStatus::Tracking),
        (0.0101, ControllerStatus::Hold),
    ] {
        let mut guide = guide();
        guide.push_robot_state(state(1.0)).unwrap();
        guide.push_update(1.0, seen(1, 1.0)).unwrap();
        let error = guide.push_robot_state(state(1.0 - back_s)).unwrap_err();
        let harmless = matches!(error, RuntimeError::Overtaken(_));
        assert_eq!(harmless, status == ControllerStatus::Tracking, "{error}");
        assert_eq!(guide.command(1.0).unwrap().command.status, status);
    }
}

#[test]
fn a_control_time_that_is_not_finite_gives_no_command() {
    for t_s in [f64::NAN, f64::INFINITY] {
        let mut guide = guide();
        guide.push_robot_state(state(1.0)).unwrap();
        guide.push_update(1.0, seen(1, 1.0)).unwrap();
        let error = guide.command(t_s).unwrap_err();
        assert!(matches!(error, RuntimeError::ControlTime(_)), "{error}");
        let (at_s, stop) = until_stop(&mut guide, 1.0, true);
        assert!((at_s - 1.5).abs() < 1e-9, "{at_s}");
        assert_eq!(stop.command.stop_cause, Some(StopCause::ClockFault));
    }
}

/// The images come at 25 Hz until 1.0 s, and then no update comes at all, not even a `Lost`. The
/// limits are the default ones: a hold when the newest image is older than 0.25 s, and a stop after
/// 0.5 s on hold.
#[test]
fn without_any_update_the_arm_goes_on_until_the_newest_image_is_too_old() {
    let mut guide = guide();
    let mut first_hold_s = None;
    for i in 0..200 {
        let t_s = 0.8 + f64::from(i) * DT_S;
        guide.push_robot_state(state(t_s)).unwrap();
        if i % 4 == 0 && i <= 20 {
            guide.push_update(t_s, seen(1, t_s)).unwrap();
        }
        let command = guide.command(t_s).unwrap();
        match command.command.status {
            ControllerStatus::Hold => {
                first_hold_s.get_or_insert(t_s);
            }
            ControllerStatus::Stopped => {
                assert!((first_hold_s.unwrap() - 1.26).abs() < 1e-9);
                assert!((t_s - 1.76).abs() < 1e-9, "{t_s}");
                assert_eq!(command.command.stop_cause, Some(StopCause::ObservationLost));
                return;
            }
            _ => assert!(first_hold_s.is_none()),
        }
    }
    panic!("no stop");
}

#[test]
fn an_observation_from_the_future_or_too_old_does_not_move_the_arm() {
    // 41 ms ahead of a limit of 40 ms; 260 ms old with a limit of 250 ms.
    for (stamp_s, what) in [(1.041, "ahead of the control clock"), (0.74, "stale")] {
        let mut guide = guide();
        guide.push_robot_state(state(1.0)).unwrap();
        guide.push_update(1.0, seen(1, stamp_s)).unwrap();
        assert_eq!(
            guide.observation_status(1.0),
            Some(ObservationStatus::Stale)
        );
        // Also later, when the stamp is no longer ahead.
        for t_s in [1.0, 1.01, 1.05] {
            let command = guide.command(t_s).unwrap();
            assert_eq!(command.command.status, ControllerStatus::Hold);
            assert!(reason(&command).contains(what), "{}", reason(&command));
        }
    }
}

/// The observation arrives 41 ms early, and the next command comes 5 ms later.
#[test]
fn the_time_stamp_is_judged_when_the_observation_arrives() {
    let mut guide = guide();
    guide.push_robot_state(state(1.0)).unwrap();
    guide.push_update(1.0, seen(1, 1.041)).unwrap();
    let command = guide.command(1.005).unwrap();
    assert_eq!(command.command.status, ControllerStatus::Hold);
}

/// The result of the image of 0.8 s comes after that of 1.0 s, with the higher number.
#[test]
fn an_image_from_before_the_newest_one_is_refused() {
    let (mut with, mut without) = (guide(), guide());
    for guide in [&mut with, &mut without] {
        guide.push_robot_state(state(1.0)).unwrap();
        guide.push_update(1.0, seen(1, 1.0)).unwrap();
    }
    let mut older = seen(2, 0.8);
    older.observation.payload.as_mut().unwrap().lateral_error_mm = 5.0;
    older.track = 7;
    older.notices.push(ContourNotice::CalibrationFault {
        detail: String::new(),
        limit_px: 0.4,
    });
    let error = with.push_update(1.01, older).unwrap_err();
    assert!(matches!(error, RuntimeError::Frame(_)), "{error}");
    assert!(with.push_update(f64::NAN, seen(3, 1.0)).is_err());
    assert_eq!(format!("{with:?}"), format!("{without:?}"));

    // A proposal is accepted in the image that was measured last, with the same time stamp.
    with.push_update(1.01, seen(1, 1.0)).unwrap();
}

/// The image of 1.10 s arrives at 1.02 s, which is refused. It must not open the way for the image of
/// 0.90 s, which is older than the good one of 1.00 s.
#[test]
fn a_stamp_from_the_future_does_not_hide_the_newest_good_one() {
    let mut guide = guide();
    guide.push_update(1.0, seen(1, 1.0)).unwrap();
    guide.push_update(1.02, seen(2, 1.1)).unwrap();
    assert!(guide.push_update(1.03, seen(3, 0.9)).is_err());
    guide.push_update(1.04, seen(4, 1.04)).unwrap();
}

/// The same update comes at 1.00 s, 50 ms before its time stamp, and again at 1.05 s.
#[test]
fn an_observation_from_the_future_stays_refused_when_it_comes_again() {
    let mut guide = guide();
    for t_s in [1.0, 1.05] {
        guide.push_robot_state(state(t_s)).unwrap();
        guide.push_update(t_s, seen(1, 1.05)).unwrap();
        let command = guide.command(t_s).unwrap();
        assert_eq!(command.command.status, ControllerStatus::Hold, "{t_s} s");
        assert_eq!(
            guide.observation_status(t_s),
            Some(ObservationStatus::Stale)
        );
    }
}

/// The part was moved by 12 mm. The filter takes such a step for a wrong measurement, unless the
/// perceiver says that it took up the edge anew. That holds also if the update with the notice is lost.
#[test]
fn a_new_start_of_the_track_reaches_the_filter_when_updates_are_lost() {
    for (new_track, predicted) in [(1, true), (2, false)] {
        let control = ContourControlConfig {
            use_delay_filter: true,
            ..ContourControlConfig::default()
        };
        let mut guide = ContourGuide::new(robot(), assumed(), POINT, control, 0.05).unwrap();
        for i in 0..=10 {
            let t_s = 1.0 + f64::from(i) * 0.04;
            let mut update = seen(1 + i as u64, t_s);
            update.track = 1;
            if i == 10 {
                update.track = new_track;
                let edge = update.observation.payload.as_mut().unwrap();
                for (at, normal) in edge.edge_point_world_m.iter_mut().zip(edge.normal_world) {
                    *at += mm(12.0) * normal;
                }
            }
            guide.push_robot_state(state(t_s)).unwrap();
            guide.push_update(t_s, update).unwrap();
            guide.command(t_s).unwrap();
        }
        assert_eq!(guide.last_command_was_predicted(), predicted, "{new_track}");
    }
}

/// The old perceiver has measured 1000 images when a new one takes its place and counts from 1.
#[test]
fn a_new_perceiver_goes_on_behind_a_running_guide() {
    for (stamp_s, what) in [
        (1.0, "a good one"),
        (3600.0, "one with a time stamp of 1 h"),
    ] {
        let mut guide = guide();
        guide.push_robot_state(state(1.0)).unwrap();
        guide.push_update(1.0, seen(1000, stamp_s)).unwrap();
        guide.push_robot_state(state(1.04)).unwrap();
        guide.push_update(1.04, seen(1, 1.04)).expect(what);
        let command = guide.command(1.04).unwrap();
        assert_eq!(command.command.status, ControllerStatus::Tracking, "{what}");
    }
}

/// The time stamp of an image is 41 ms ahead, which is refused. A later image has the same number,
/// because its perceiver is a new one.
#[test]
fn a_number_that_comes_again_is_another_observation() {
    let mut guide = guide();
    guide.push_robot_state(state(1.0)).unwrap();
    guide.push_update(1.0, seen(1, 1.041)).unwrap();
    assert_eq!(
        guide.command(1.0).unwrap().command.status,
        ControllerStatus::Hold
    );
    guide.push_robot_state(state(1.08)).unwrap();
    guide.push_update(1.08, seen(1, 1.08)).unwrap();
    let command = guide.command(1.08).unwrap();
    assert_eq!(command.command.status, ControllerStatus::Tracking);
}

#[test]
fn a_calibration_fault_stops_the_arm_at_once() {
    let mut guide = guide();
    guide.push_robot_state(state(1.0)).unwrap();
    let mut update = seen(1, 1.0);
    update.notices.push(ContourNotice::CalibrationFault {
        detail: "the eyes differ by 3.8 px".to_owned(),
        limit_px: 0.4,
    });
    guide.push_update(1.0, update).unwrap();
    let command = guide.command(1.0).unwrap();
    assert_eq!(command.command.status, ControllerStatus::Stopped);
    assert_eq!(
        command.command.stop_cause,
        Some(StopCause::CalibrationFault)
    );
}

/// The camera has 520 px of focal length and 320 x 240 px: a point 100 mm beside its axis at 350 mm is
/// 149 px from the centre, and one at 120 mm is outside.
#[test]
fn a_stop_says_where_the_edge_was_expected_when_it_was_lost() {
    let (set, pose) = (calibration(), Isometry3::identity());
    let cameras = [(set.wrist_camera().unwrap(), pose)];
    let mut guide = guide();
    let inside = lost(1, 1.0).expecting(&Point3::new(0.10, 0.0, 0.35), &cameras);
    let outside = lost(2, 1.01).expecting(&Point3::new(0.12, 0.0, 0.35), &cameras);
    guide.push_robot_state(state(1.0)).unwrap();
    guide.push_update(1.0, inside).unwrap();
    let hold = guide.command(1.0).unwrap();
    assert!(
        reason(&hold).contains("px, inside the image"),
        "{}",
        reason(&hold)
    );

    guide.push_update(1.01, outside).unwrap();
    let (at_s, stop) = until_stop(&mut guide, 1.01, true);
    let why = reason(&stop).to_owned();
    assert!(
        why.contains("expected outside the image: it is at"),
        "{why}"
    );

    // What comes after the stop is not its cause.
    guide.push_update(at_s, seen(3, at_s)).unwrap();
    assert_eq!(reason(&guide.command(at_s).unwrap()), why);
}

#[test]
fn a_refused_frame_changes_nothing() {
    let (mut with, mut without) = (perceiver(), perceiver());
    let image = view(&robot().tcp_pose(&Q), [0.0, 0.0]);
    let small = Image::from_vec(4, 4, vec![0; 16]).unwrap();
    let mut no_pose = frame(1.0, &image);
    no_pose.world_se3_camera.translation.x = f64::NAN;
    let pair = ContourFrame {
        images: WristImages::Pair {
            left: &image,
            right: &image,
            world_se3_eyes: [Isometry3::identity(); 2],
        },
        ..frame(1.0, &image)
    };
    for bad in [frame(1.0, &small), frame(f64::NAN, &image), no_pose, pair] {
        let error = with.perceive(&bad).unwrap_err();
        assert!(matches!(error, RuntimeError::Frame(_)), "{error}");
    }
    let [a, b] = [&mut with, &mut without].map(|p| p.perceive(&frame(1.0, &image)).unwrap());
    assert!(a.observation.status.is_usable());
    assert_eq!(format!("{a:?}"), format!("{b:?}"));
}

/// The part moves by 16 mm across the edge while the camera sees nothing for two images.
#[test]
fn a_part_that_moved_while_it_was_covered_is_found_again() {
    let mut perceiver = perceiver();
    let camera = robot().tcp_pose(&Q);
    let first = perceiver
        .perceive(&frame(1.0, &view(&camera, [0.0, 0.0])))
        .unwrap();
    assert!(first.observation.status.is_usable());
    for t_s in [1.04, 1.08] {
        let covered = perceiver.perceive(&frame(t_s, &grey())).unwrap();
        assert!(!covered.observation.status.is_usable());
        assert!(covered.observation.payload.is_none() && covered.notices.is_empty());
    }
    let found = perceiver
        .perceive(&frame(1.12, &view(&camera, [0.0, 16.0])))
        .unwrap();
    assert_eq!(found.notices, [ContourNotice::FoundAgain]);
    let edge = found.observation.payload.unwrap();
    assert!(
        (edge.lateral_error_mm.abs() - 16.0).abs() < 0.3,
        "{}",
        edge.lateral_error_mm
    );
    assert_eq!(found.observation.seq, 4);
}

/// The part has moved by 12 mm along the edge and across it, out of the search of the wrist camera.
#[test]
fn a_proposal_counts_only_if_a_recent_wrist_image_agrees() {
    let proposal = |shift_mm: [f64; 2]| GlobalPoseProposal {
        score: 0.9,
        proposed_contour_table_mm: Curve::closed(
            contour()
                .points()
                .iter()
                .map(|p| Point2f::new(p.x + shift_mm[0] as f32, p.y + shift_mm[1] as f32))
                .collect(),
        )
        .unwrap(),
        shift_table_mm: shift_mm,
    };
    let moved = [0.0, 12.0];
    let mut perceiver = perceiver();
    let none = perceiver.check_proposal(1.0, 1.0, &proposal(moved));
    assert!(matches!(none, Ok(ProposalOutcome::NotChecked)));

    let image = view(&robot().tcp_pose(&Q), moved);
    let before = perceiver.perceive(&frame(1.0, &image)).unwrap();
    let mut another = ContourPerceiver::new(assumed(), contour(), perception(true)).unwrap();
    let elsewhere = another.perceive(&frame(0.96, &image)).unwrap();
    assert_ne!(elsewhere.track, before.track);
    // A wrist image that is older than the proposal, too old now, or from the future.
    for (t_now_s, proposed_at_s) in [(1.1, 1.05), (1.26, 1.0), (0.95, 0.95)] {
        let outcome = perceiver.check_proposal(t_now_s, proposed_at_s, &proposal(moved));
        assert!(matches!(outcome, Ok(ProposalOutcome::NotChecked)));
    }
    let wrong = perceiver.check_proposal(1.02, 1.0, &proposal([0.0, 25.0]));
    assert!(matches!(wrong, Ok(ProposalOutcome::Rejected { .. })));

    let right = perceiver.check_proposal(1.02, 1.0, &proposal(moved));
    let Ok(ProposalOutcome::Accepted(update)) = right else {
        panic!("{right:?}");
    };
    let [ContourNotice::Relocalized { shift_mm, .. }] = update.notices[..] else {
        panic!("{:?}", update.notices);
    };
    assert!((shift_mm - 12.0).abs() < 1e-3, "{shift_mm}");
    assert_eq!(update.observation.capture_time_s, 1.0);
    let next = perceiver.perceive(&frame(1.04, &image)).unwrap();
    assert!(next.notices.is_empty());
    assert_eq!(next.track, update.track);
    assert_ne!(next.track, before.track);
    let again = perceiver.check_proposal(1.02, 1.0, &proposal(moved));
    assert!(matches!(again, Ok(ProposalOutcome::Known)));
}

/// A wrong setting would otherwise look as if the part were not in the image.
#[test]
fn a_search_that_cannot_run_is_an_error_and_an_empty_image_is_none() {
    // The fixed camera hangs 1.2 m above the table and sees 740 mm of it.
    let world_se3_table = *calibration().world_se3_table().unwrap();
    let down = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI);
    let above = Isometry3::from_parts(Translation3::new(0.0, 0.0, 1.2), down);
    let fixed = CameraCalibration {
        parent_se3_camera: world_se3_table * above,
        ..camera()
    };
    let image = view(&fixed.parent_se3_camera, [0.0, 0.0]);
    let assumed = AssumedCalibration::new(calibration().with_external_camera(fixed));
    let outline = contour().resample(5.0).unwrap();
    let search = |min_shape_score| {
        let gate = ReacquireConfig {
            min_shape_score,
            ..ReacquireConfig::default()
        };
        ContourSearch::new(assumed.clone(), &image, &outline, gate).unwrap()
    };
    let good = search(ReacquireConfig::default().min_shape_score);
    assert!(good.find(&image).unwrap().is_some());
    assert!(good.find(&grey()).unwrap().is_none());
    // A score is at most 1.
    let error = search(2.0).find(&image).unwrap_err();
    assert!(error.to_string().contains("min_score"), "{error}");
}

/// An open contour that leaves the image of the camera to the right: only its first point is in view.
fn first_point_in_view() -> (Curve, Isometry3<f64>) {
    let contour = Curve::open(vec![
        Point2f::new(0.0, HALF_MM as f32),
        Point2f::new(HALF_MM as f32, HALF_MM as f32),
    ])
    .unwrap();
    // The point is half a pixel inside the margin of the tracker.
    let margin_px = LocalTrackerConfig::default().margin_px;
    let u_px = 320.0 - margin_px - 0.5;
    let aside = Translation3::new(-(u_px - 160.0) / 520.0 * 0.35, 0.0, 0.0);
    (contour, robot().tcp_pose(&Q) * aside)
}

#[test]
fn a_tracker_that_cannot_run_is_refused_and_an_unusable_image_is_a_loss() {
    let mut cfg = perception(false);
    cfg.tracker.min_support = 2.0; // a share, at most 1
    let wrong = ContourPerceiver::new(assumed(), contour(), cfg);
    is_refused(&wrong, "min_support");

    let grey = perceiver().perceive(&frame(1.0, &grey())).unwrap();
    assert_eq!(grey.observation.status, ObservationStatus::Lost);

    // The tracker itself fails here, because one point has no direction.
    let (contour, beside) = first_point_in_view();
    let mut perceiver = ContourPerceiver::new(assumed(), contour, perception(false)).unwrap();
    let image = view(&beside, [0.0, 0.0]);
    let at_the_end = ContourFrame {
        world_se3_camera: beside,
        ..frame(1.0, &image)
    };
    let update = perceiver.perceive(&at_the_end).unwrap();
    assert_eq!(update.observation.status, ObservationStatus::Lost);
    assert!(update.observation.payload.is_none());
    assert!(update.loss.is_some());
}

#[test]
fn a_check_that_cannot_run_is_refused_and_an_unusable_image_rejects_the_proposal() {
    let check = |gate: ReacquireConfig, contour: Curve, pose: Isometry3<f64>, image: &Image<u8>| {
        let mut cfg = perception(true);
        cfg.proposals.as_mut().unwrap().gate = gate;
        let mut perceiver = ContourPerceiver::new(assumed(), self::contour(), cfg).unwrap();
        let taken = ContourFrame {
            world_se3_camera: pose,
            ..frame(1.0, image)
        };
        perceiver.perceive(&taken).unwrap();
        let proposal = GlobalPoseProposal {
            score: 0.9,
            proposed_contour_table_mm: contour,
            shift_table_mm: [0.0, 0.0],
        };
        perceiver.check_proposal(1.0, 1.0, &proposal)
    };
    let (camera, gate) = (robot().tcp_pose(&Q), ReacquireConfig::default());
    let mut wrong = perception(true);
    wrong.proposals.as_mut().unwrap().gate.gate_min_support = 2.0; // a share, at most 1
    let wrong = ContourPerceiver::new(assumed(), contour(), wrong);
    is_refused(&wrong, "gate_min_support");

    let rejected = |outcome: vg_runtime::Result<ProposalOutcome>| {
        assert!(matches!(outcome, Ok(ProposalOutcome::Rejected { .. })));
    };
    rejected(check(gate, contour(), camera, &grey()));
    // The check itself fails here, because one point has no direction.
    let far = ReacquireConfig {
        gate_max_jump_mm: 200.0,
        ..gate
    };
    let (contour, beside) = first_point_in_view();
    rejected(check(far, contour, beside, &view(&beside, [0.0, 0.0])));
}

/// Values that no time, speed or limit can have.
const BAD: [f64; 3] = [f64::NAN, f64::INFINITY, -1.0];

fn is_refused<T>(made: &Result<T, RuntimeError>, setting: &str) {
    match made {
        Err(RuntimeError::InvalidSetting(why)) => assert!(why.contains(setting), "{why}"),
        Err(other) => panic!("{setting}: {other}"),
        Ok(_) => panic!("{setting} is accepted"),
    }
}

/// The camera would go into the part or away from it.
#[test]
fn a_height_that_is_none_is_refused() {
    for standoff_m in BAD.into_iter().chain([0.0]) {
        let control = ContourControlConfig::default();
        let point = GuidedPoint::Camera { standoff_m };
        let made = ContourGuide::new(robot(), assumed(), point, control, 0.05);
        is_refused(&made, "standoff_m");
    }
}

/// With a limit that is not a number, the arm moves on an old image or never stops.
#[test]
fn a_setting_that_switches_a_guard_off_is_refused() {
    type Change = fn(&mut ContourControlConfig, f64);
    let settings: [(&str, Change); 12] = [
        ("max_stale_s", |c, v| c.safety.max_stale_s = v),
        ("max_dropout_s", |c, v| c.safety.max_dropout_s = v),
        ("stale_clear_margin_s", |c, v| {
            c.safety.stale_clear_margin_s = v;
        }),
        ("min_hold_s", |c, v| c.safety.min_hold_s = v),
        ("velocity_scale", |c, v| c.dls.velocity_scale = v),
        ("max_linear_speed_m_s", |c, v| {
            c.dls.max_linear_speed_m_s = v;
        }),
        ("max_angular_speed_rad_s", |c, v| {
            c.dls.max_angular_speed_rad_s = v;
        }),
        ("manipulability_threshold", |c, v| {
            c.dls.manipulability_threshold = v;
        }),
        ("gain_lateral", |c, v| c.gain_lateral = v),
        ("max_predict_s", |c, v| c.delay_filter.max_predict_s = v),
        ("chi2_gate", |c, v| c.delay_filter.chi2_gate = v),
        ("integral_clamp_mm", |c, v| {
            c.bound_mpc.integral_clamp_mm = v;
        }),
    ];
    let made = |control| ContourGuide::new(robot(), assumed(), POINT, control, 0.05);
    for (name, change) in settings {
        for value in BAD {
            let mut control = ContourControlConfig::default();
            (control.use_delay_filter, control.bound_mpc.enabled) = (true, true);
            assert!(made(control).is_ok());
            change(&mut control, value);
            is_refused(&made(control), name);
        }
    }
    // The longest times that are accepted, and a little more.
    for (stale_s, dropout_s, name) in [
        (1.0, 5.0, None),
        (1.01, 5.0, Some("max_stale_s")),
        (1.0, 5.01, Some("max_dropout_s")),
        (0.0, 0.5, Some("max_stale_s")),
    ] {
        let mut control = ContourControlConfig::default();
        (control.safety.max_stale_s, control.safety.max_dropout_s) = (stale_s, dropout_s);
        match name {
            None => assert!(made(control).is_ok()),
            Some(name) => is_refused(&made(control), name),
        }
    }

    type TrackerChange = fn(&mut ContourPerceptionConfig, f64);
    let of_tracker: [(&str, TrackerChange); 5] = [
        ("min_support", |c, v| c.tracker.min_support = v as f32),
        ("max_residual_rms_px", |c, v| {
            c.tracker.max_residual_rms_px = v as f32;
        }),
        ("max_frame_age_s", |c, v| {
            c.proposals.as_mut().unwrap().max_frame_age_s = v;
        }),
        ("gate_max_jump_mm", |c, v| {
            c.proposals.as_mut().unwrap().gate.gate_max_jump_mm = v;
        }),
        ("gate_min_support", |c, v| {
            c.proposals.as_mut().unwrap().gate.gate_min_support = v as f32;
        }),
    ];
    for (name, change) in of_tracker {
        for value in BAD {
            let mut cfg = perception(true);
            change(&mut cfg, value);
            is_refused(&ContourPerceiver::new(assumed(), contour(), cfg), name);
        }
    }
}
