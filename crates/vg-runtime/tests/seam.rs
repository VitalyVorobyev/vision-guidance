//! The seam task as a host calls it: what each object does with good and with bad input.

use std::f64::consts::{FRAC_PI_2, PI};

use etendue_core::calibration::{
    CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
};
use etendue_kinematics::RobotModel;
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use vg_control::{LaserGuidancePhase, Surface3dControlConfig};
use vg_core::{
    AssumedCalibration, CalibrationSet, CalibrationUncertainty, CameraCalibration, CameraId,
    ControllerStatus, LaserJointKind, LaserPlaneCalibration, ObservationStatus, StopCause,
};
use vg_perception::LaserSeamTrackerConfig;
use vg_runtime::{
    GuideCommand, MAX_EXTRAPOLATION_S, OverheadCheck, RobotState, RuntimeError, SeamFrame,
    SeamGuide, SeamPerceiver, SeamPerceptionConfig, SeamStart, SeamUpdate, Stripe, StripeSensor,
    find_seam, find_seam_in_pair,
};
use vision_metrology::Image;

/// A bent arm, away from the singular poses, with the camera looking straight down (rad).
const Q: [f64; 6] = [0.0, -1.2, 1.4, -0.2 - FRAC_PI_2, -FRAC_PI_2, 0.0];
/// Distance of the camera from the surface (m).
const STANDOFF_M: f64 = 0.35;
/// Period of the control (s).
const DT_S: f64 = 0.01;
/// A new profile comes in every fourth period.
const FRAME_STEPS: u32 = 4;
/// Limits of the overhead check in these tests.
const CHECK: OverheadCheck = OverheadCheck {
    max_residual_px: 3.0,
    fault_images: 3,
};

fn robot() -> RobotModel {
    let manifest: etendue_scene::RobotManifest =
        serde_json::from_str(include_str!("../../../assets/robots/ur5e/robot.json")).unwrap();
    let urdf = include_str!("../../../assets/robots/ur5e/robot.urdf");
    RobotModel::from_urdf_str(urdf, &manifest).unwrap()
}

fn camera(f_px: f64, [w, h]: [u32; 2], parent_se3_camera: Isometry3<f64>) -> CameraCalibration {
    CameraCalibration {
        params: CameraParams::new(
            ProjectionParams::Pinhole,
            DistortionParams::None,
            SensorParams::Identity,
            FxFyCxCy {
                fx: f_px,
                fy: f_px,
                cx: f64::from(w) / 2.0,
                cy: f64::from(h) / 2.0,
            },
        ),
        resolution: [w, h],
        parent_se3_camera,
    }
}

fn down() -> UnitQuaternion<f64> {
    UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI)
}

/// The surface 350 mm under the camera at [`Q`]: x along the seam, z up. The seam is its x axis.
fn world_se3_surface() -> Isometry3<f64> {
    robot().tcp_pose(&Q) * Isometry3::from_parts(Translation3::new(0.0, 0.0, STANDOFF_M), down())
}

/// The fixed camera looks down from 700 mm above the surface.
fn calibration() -> CalibrationSet {
    let above = Isometry3::from_parts(Translation3::new(0.0, 0.0, 0.7), down());
    CalibrationSet::new("test", CalibrationUncertainty::default())
        .with_wrist_camera(camera(520.0, [320, 240], Isometry3::identity()))
        .with_external_camera(camera(950.0, [640, 480], world_se3_surface() * above))
        .with_laser_plane(LaserPlaneCalibration::default())
        .with_table(world_se3_surface())
}

fn assumed() -> AssumedCalibration {
    AssumedCalibration::new(calibration())
}

/// Height of the surface beside the seam (m): a V-groove, 3.5 mm deep and 11 mm wide.
fn groove(y_m: f64) -> f64 {
    -0.0035 * (1.0 - y_m.abs() / 0.0055).max(0.0)
}

/// What a profile sensor at `world_se3_camera` measures of the surface: nothing with the light nearly
/// along the seam, and otherwise 161 points, 0.5 mm apart, on the
/// light sheet of the calibration, in the frame of the camera (m).
fn profile(world_se3_camera: &Isometry3<f64>) -> Vec<[f64; 3]> {
    profile_of(world_se3_surface(), world_se3_camera)
}

/// [`profile`] of a seam along the x axis of `world_se3_seam`.
fn profile_of(world_se3_seam: Isometry3<f64>, world_se3_camera: &Isometry3<f64>) -> Vec<[f64; 3]> {
    let sheet = LaserPlaneCalibration::default();
    let normal = Vector3::from(sheet.normal_cam);
    let camera_se3_surface = world_se3_camera.inverse() * world_se3_seam;
    // A sheet along the seam does not cut it.
    if normal.dot(&(camera_se3_surface * Vector3::x())).abs() < 0.3 {
        return Vec::new();
    }
    let side_m = -(world_se3_seam.inverse() * world_se3_camera)
        .translation
        .vector
        .y;
    (-80..=80)
        .map(|i| {
            // Along the y axis of the camera, which is that of the surface turned over.
            let y_m = -side_m - f64::from(i) * 5e-4;
            let p = camera_se3_surface * Point3::new(0.0, y_m, groove(y_m));
            let along = camera_se3_surface * Vector3::x();
            let gap_m = normal.dot(&p.coords) + sheet.offset_m;
            let p = p - along * (gap_m / normal.dot(&along));
            [p.x, p.y, p.z]
        })
        .collect()
}

/// The image of the wrist camera with the line of [`profile`].
fn line_image(points_m: &[[f64; 3]]) -> Image<u8> {
    let pixels: Vec<[f64; 2]> = points_m
        .iter()
        .map(|[x, y, z]| [160.0 + 520.0 * x / z, 120.0 + 520.0 * y / z])
        .collect();
    let mut data = vec![20_u8; 320 * 240];
    for (row, line) in data.chunks_mut(320).enumerate() {
        let v = row as f64;
        let between = |w: &&[[f64; 2]]| (w[0][1] - v) * (w[1][1] - v) <= 0.0;
        let Some(w) = pixels.windows(2).find(between) else {
            continue;
        };
        let u = w[0][0] + (w[1][0] - w[0][0]) * (v - w[0][1]) / (w[1][1] - w[0][1]);
        for (column, pixel) in line.iter_mut().enumerate() {
            let du = (column as f64 - u) / 1.2;
            *pixel = (20.0 + 210.0 * (-0.5 * du * du).exp()).round() as u8;
        }
    }
    Image::from_vec(320, 240, data).unwrap()
}

/// The image of the fixed camera with the line, moved by `shift_px` along the seam.
fn overhead_image(world_se3_camera: &Isometry3<f64>, shift_px: f64) -> Image<u8> {
    let set = calibration();
    let fixed = set.external_camera().unwrap().parent_se3_camera;
    let mut data = vec![40_u8; 640 * 480];
    for p in profile(world_se3_camera) {
        let p = fixed.inverse() * world_se3_camera * Point3::from(p);
        let u = (320.0 + 950.0 * p.x / p.z + shift_px).round() as usize;
        let v = (240.0 + 950.0 * p.y / p.z).round() as usize;
        for column in u - 1..=u + 1 {
            data[v * 640 + column] = 250;
        }
    }
    Image::from_vec(640, 480, data).unwrap()
}

const PROFILE: StripeSensor = StripeSensor::Profile {
    point_sigma_mm: 0.02,
};

fn perception(sensor: StripeSensor) -> SeamPerceptionConfig {
    SeamPerceptionConfig {
        sensor,
        tracker: LaserSeamTrackerConfig::default(),
        overhead_check: Some(CHECK),
    }
}

fn perceiver(sensor: StripeSensor) -> SeamPerceiver {
    SeamPerceiver::new(assumed(), perception(sensor)).unwrap()
}

fn guide(control: Surface3dControlConfig) -> SeamGuide {
    SeamGuide::new(robot(), assumed(), control, 0.05).unwrap()
}

fn searching() -> Surface3dControlConfig {
    Surface3dControlConfig {
        search_enabled: true,
        ..Surface3dControlConfig::default()
    }
}

fn frame<'a>(
    t_s: f64,
    world_se3_camera: Isometry3<f64>,
    points_m: &'a [[f64; 3]],
) -> SeamFrame<'a> {
    SeamFrame {
        capture_time_s: t_s,
        world_se3_camera,
        stripe: Stripe::Points(points_m),
    }
}

/// An arm that does what it is told, with a profile sensor.
struct Cell {
    guide: SeamGuide,
    perceiver: SeamPerceiver,
    q: Vec<f64>,
    step: u32,
    /// Period of the control (s), and the number of periods from one profile to the next.
    dt_s: f64,
    frame_steps: u32,
    /// The seam bends to the left with the radius [`BEND_M`].
    is_bent: bool,
    /// What a detector of the host makes of the measurement.
    detector: fn(&mut SeamUpdate),
}

impl Cell {
    fn new(control: Surface3dControlConfig, start: Isometry3<f64>) -> Self {
        let pose = robot().tcp_pose(&Q) * start;
        let ik = robot().ik(&pose, &Q, &etendue_kinematics::IkOptions::default());
        Self {
            guide: guide(control),
            perceiver: perceiver(PROFILE),
            q: ik.unwrap().q,
            step: 0,
            dt_s: DT_S,
            frame_steps: FRAME_STEPS,
            is_bent: false,
            detector: |_| {},
        }
    }

    fn t_s(&self) -> f64 {
        f64::from(self.step) * self.dt_s
    }

    /// One period. `line` says whether the laser line is on the part.
    fn period(&mut self, line: bool) -> GuideCommand {
        let t_s = self.t_s();
        let q = self.q.clone();
        self.guide.push_robot_state(RobotState { t_s, q }).unwrap();
        if self.step.is_multiple_of(self.frame_steps) {
            let pose = self.guide.camera_pose_at(t_s).unwrap().value;
            let points_m = match line {
                true => profile_of(self.world_se3_seam(&pose), &pose),
                false => Vec::new(),
            };
            let update = self.perceiver.perceive(&frame(t_s, pose, &points_m));
            let mut update = update.unwrap();
            if line {
                (self.detector)(&mut update);
            }
            self.guide.push_update(t_s, update).unwrap();
        }
        let command = self.guide.command(t_s).unwrap();
        for (q, v) in self.q.iter_mut().zip(&command.command.joint_vel_rad_s) {
            *q += v * self.dt_s;
        }
        self.step += 1;
        command
    }

    /// Periods for `duration_s` or until the arm stops, and the last command.
    fn run(&mut self, duration_s: f64) -> GuideCommand {
        let end_s = self.t_s() + duration_s;
        loop {
            let command = self.period(true);
            if command.command.status == ControllerStatus::Stopped || self.t_s() >= end_s {
                return command;
            }
        }
    }

    /// The frame on the surface whose x axis is the seam near the camera at `world_se3_camera`.
    fn world_se3_seam(&self, world_se3_camera: &Isometry3<f64>) -> Isometry3<f64> {
        let on_surface = world_se3_surface().inverse() * world_se3_camera;
        let turn = match self.is_bent {
            true => bend_rad(&on_surface.translation.vector),
            false => 0.0,
        };
        let centre = Translation3::new(0.0, BEND_M, 0.0);
        let turned = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), turn);
        world_se3_surface() * centre * turned * centre.inverse()
    }

    /// Camera on the surface (m).
    fn place(&self) -> Vector3<f64> {
        self.surface_se3_camera().translation.vector
    }

    /// Turn the camera about its axis by hand.
    fn turn_by_hand(&mut self, turn_deg: f64) {
        let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), turn_deg.to_radians());
        let pose = robot().tcp_pose(&self.q) * turn;
        let ik = robot().ik(&pose, &self.q, &etendue_kinematics::IkOptions::default());
        self.q = ik.unwrap().q;
    }

    /// Camera in the frame of the surface.
    fn surface_se3_camera(&self) -> Isometry3<f64> {
        world_se3_surface().inverse() * robot().tcp_pose(&self.q)
    }

    /// How far the camera is from its place over the seam, across it and in height (mm).
    fn error_mm(&self) -> f64 {
        let p = self.surface_se3_camera().translation.vector;
        p.y.hypot(p.z - STANDOFF_M) * 1e3
    }
}

/// The result of a profile that was measured at [`Q`], on the seam.
fn seen(t_s: f64) -> SeamUpdate {
    let pose = robot().tcp_pose(&Q);
    let points_m = profile(&pose);
    let update = perceiver(PROFILE).perceive(&frame(t_s, pose, &points_m));
    let mut update = update.unwrap();
    assert_eq!(update.observation.status, ObservationStatus::Valid);
    update.track = 0;
    update
}

fn state(t_s: f64) -> RobotState {
    RobotState { t_s, q: Q.to_vec() }
}

fn reason(command: &GuideCommand) -> &str {
    command.command.reason.as_deref().unwrap_or_default()
}

/// Commands at 100 Hz from `from_s` until the arm stops, with a good robot state if `states`. Returns
/// the time of the stop and the command.
fn until_stop(guide: &mut SeamGuide, from_s: f64, states: bool) -> (f64, GuideCommand) {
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

/// From 3 mm beside the seam and 4 mm too high, turned by 3 degrees, with points of a profile sensor and
/// nothing else.
#[test]
fn a_host_gets_from_the_points_of_a_sensor_to_commands() {
    let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 3_f64.to_radians());
    let start = Isometry3::from_parts(Translation3::new(0.0, 0.003, -0.004), turn);
    let mut cell = Cell::new(Surface3dControlConfig::default(), start);
    for _ in 0..300 {
        let command = cell.period(true);
        let status = command.command.status;
        assert!(status.is_following(), "{status:?}: {}", reason(&command));
    }
    let error_mm = cell.error_mm();
    assert!(error_mm < 0.1, "{error_mm:.3} mm from the seam");
    // 3 s at 32 mm/s.
    let travel_m = cell.surface_se3_camera().translation.vector.x;
    assert!((0.090..0.098).contains(&travel_m), "{travel_m} m along it");
    assert_eq!(cell.guide.feed_m_s(), 0.032);
}

/// The same line, as an image of the wrist camera and as points.
#[test]
fn an_image_and_a_profile_give_the_same_seam() {
    let beside = Isometry3::translation(0.0, 0.004, 0.0);
    let pose = robot().tcp_pose(&Q) * beside;
    let points_m = profile(&pose);
    let image = line_image(&points_m);
    let by_points = perceiver(PROFILE).perceive(&frame(0.0, pose, &points_m));
    let by_image = perceiver(StripeSensor::Camera).perceive(&SeamFrame {
        stripe: Stripe::Image(&image),
        ..frame(0.0, pose, &[])
    });
    let [by_points, by_image] = [by_points, by_image].map(Result::unwrap);
    assert!(by_points.overlay.is_none() && by_image.overlay.is_some());
    let [a, b] = [&by_points, &by_image].map(|u| u.observation.payload.as_ref().unwrap());
    let to_surface = world_se3_surface().inverse();
    for (seam, limit_mm) in [(a, 0.01), (b, 0.15)] {
        let p = to_surface * Point3::from(seam.seam_point_world_m);
        let off_mm = p.y.hypot(p.z) * 1e3;
        assert!(off_mm < limit_mm, "{off_mm:.3} mm from the seam");
        let up = to_surface * Vector3::from(seam.normal_world);
        assert!(up.z > 0.9999, "{up}");
    }
}

/// An exposure that the host hands over three times is one measurement. The lock needs three.
#[test]
fn one_exposure_does_not_lock_the_seam() {
    for (period_s, phase) in [
        (0.0, LaserGuidancePhase::Searching),
        (0.01, LaserGuidancePhase::Tracking),
    ] {
        let mut guide = guide(searching());
        for i in 0..3 {
            let t_s = f64::from(i) * DT_S;
            guide.push_robot_state(state(t_s)).unwrap();
            guide
                .push_update(t_s, seen(f64::from(i) * period_s))
                .unwrap();
            guide.command(t_s).unwrap();
        }
        assert_eq!(guide.phase(), phase, "an exposure every {period_s} s");
    }
}

/// What the documentation of [`SeamGuide`] says of the time until the lock, with the default settings: the
/// camera stands over the seam, each exposure arrives in the first control period after it, and a period
/// is 10 ms.
#[test]
fn the_lock_takes_two_exposure_periods() {
    for (rate_hz, lock_s) in [(60.0, 0.04), (25.0, 0.08), (10.0, 0.20)] {
        let mut guide = guide(searching());
        let mut exposures = (0..).map(|i| f64::from(i) / rate_hz).peekable();
        let locked_s = (0..100).map(|i| f64::from(i) * DT_S).find(|&t_s| {
            guide.push_robot_state(state(t_s)).unwrap();
            while let Some(exposed_s) = exposures.next_if(|&exposed_s| exposed_s <= t_s + 1e-9) {
                guide.push_update(t_s, seen(exposed_s)).unwrap();
            }
            guide.command(t_s).unwrap();
            guide.phase() == LaserGuidancePhase::Tracking
        });
        let locked_s = locked_s.expect("a lock within a second");
        assert!(
            (locked_s - lock_s).abs() < 1e-9,
            "{rate_hz} Hz: {locked_s} s"
        );
    }
}

/// The documentation of [`StripeSensor::Profile`] says that the lens and the resolution of the camera that
/// stands in for the sensor are not used.
#[test]
fn a_profile_needs_no_true_lens() {
    let pose = robot().tcp_pose(&Q);
    let run = |lens: CameraCalibration| {
        let assumed = AssumedCalibration::new(calibration().with_wrist_camera(lens));
        let mut perceiver = SeamPerceiver::new(assumed.clone(), perception(PROFILE)).unwrap();
        let control = Surface3dControlConfig::default();
        let mut guide = SeamGuide::new(robot(), assumed, control, 0.03).unwrap();
        guide.push_robot_state(state(0.0)).unwrap();
        let update = perceiver.perceive(&frame(0.0, pose, &profile(&pose)));
        let update = update.unwrap();
        let text = format!("{update:?}");
        guide.push_update(0.0, update).unwrap();
        let command = guide.command(0.0).unwrap();
        assert_eq!(command.command.status, ControllerStatus::Tracking);
        format!("{text} {command:?}")
    };
    let on_flange = Isometry3::identity();
    assert_eq!(
        run(camera(520.0, [320, 240], on_flange)),
        run(camera(1.0, [1, 1], on_flange))
    );
}

/// The arm starts 30 mm beside the seam, where the line does not show it well enough to lock.
#[test]
fn a_search_finds_the_seam_and_follows_it() {
    let mut cell = Cell::new(searching(), Isometry3::translation(0.0, 0.03, 0.0));
    let mut phases = Vec::new();
    for _ in 0..500 {
        cell.period(true);
        phases.push(cell.guide.phase());
    }
    phases.dedup();
    let expected = [LaserGuidancePhase::Searching, LaserGuidancePhase::Tracking];
    assert_eq!(phases, expected);
    assert!(cell.error_mm() < 0.1, "{} mm", cell.error_mm());
}

/// From 60 mm beside the start that the host gives.
#[test]
fn an_approach_goes_to_the_start_that_the_host_gives() {
    let [point, tangent, normal] = [
        (world_se3_surface() * Point3::new(0.02, 0.0, 0.0)).coords,
        world_se3_surface() * Vector3::x(),
        world_se3_surface() * Vector3::z(),
    ];
    let start = SeamStart {
        point_world_m: point.into(),
        tangent_world: (tangent * 2.0).into(),
        normal_world: normal.into(),
    };
    let mut cell = Cell::new(
        Surface3dControlConfig::default(),
        Isometry3::translation(-0.02, 0.06, 0.0),
    );
    for bad in [
        SeamStart {
            point_world_m: [f64::NAN, 0.0, 0.0],
            ..start
        },
        SeamStart {
            tangent_world: [0.0; 3],
            ..start
        },
        SeamStart {
            normal_world: start.tangent_world,
            ..start
        },
    ] {
        let refused = cell.guide.approach(&bad);
        let is_setting = matches!(refused, Err(RuntimeError::InvalidSetting(_)));
        assert!(is_setting, "{bad:?}: {refused:?}");
        assert_eq!(cell.guide.phase(), LaserGuidancePhase::Tracking);
    }
    cell.guide.approach(&start).unwrap();
    // The line does not show the seam until the camera is near the start.
    let mut first = true;
    while cell.surface_se3_camera().translation.vector.y.abs() > 0.02 {
        let command = cell.period(false);
        assert_eq!(command.command.status, ControllerStatus::Approaching);
        assert!(first || cell.guide.feed_m_s() > 0.0);
        first = false;
    }
    for _ in 0..200 {
        cell.period(true);
    }
    assert_eq!(cell.guide.phase(), LaserGuidancePhase::Tracking);
    assert!(cell.error_mm() < 0.1, "{} mm", cell.error_mm());
}

/// A start at `x_m` on the seam, with the direction of travel turned by `turn_deg` from its x axis.
fn start(x_m: f64, turn_deg: f64) -> SeamStart {
    let turn = turn_deg.to_radians();
    let tangent = Vector3::new(turn.cos(), turn.sin(), 0.0);
    SeamStart {
        point_world_m: (world_se3_surface() * Point3::new(x_m, 0.0, 0.0))
            .coords
            .into(),
        tangent_world: (world_se3_surface() * tangent).into(),
        normal_world: (world_se3_surface() * Vector3::z()).into(),
    }
}

/// The start says where to go. The camera stands over the seam and looks along +x at first.
#[test]
fn the_seam_is_followed_in_the_direction_of_the_start() {
    let control = Surface3dControlConfig {
        search_timeout_s: 8.0,
        ..Surface3dControlConfig::default()
    };
    let mut cell = Cell::new(control, Isometry3::identity());
    cell.guide.approach(&start(0.0, 180.0)).unwrap();
    for _ in 0..1000 {
        cell.period(true);
    }
    assert_eq!(cell.guide.phase(), LaserGuidancePhase::Tracking);
    let travel_m = cell.surface_se3_camera().translation.vector.x;
    assert!(travel_m < -0.05, "{travel_m} m along the seam");
    assert!(cell.error_mm() < 0.1, "{} mm", cell.error_mm());

    // And back, with the same perceiver.
    cell.guide.approach(&start(travel_m, 0.0)).unwrap();
    for _ in 0..1000 {
        cell.period(true);
    }
    assert_eq!(cell.guide.phase(), LaserGuidancePhase::Tracking);
    let back_m = cell.surface_se3_camera().translation.vector.x;
    assert!(back_m > travel_m + 0.05, "{travel_m} m, then {back_m} m");
    assert!(cell.error_mm() < 0.1, "{} mm", cell.error_mm());
}

/// The camera is over the start already, and has to turn. It does that before it searches. A seam that it
/// sees may lock when 10 degrees are left, and the rest is done while it is followed.
#[test]
fn an_approach_ends_when_the_camera_is_turned_too() {
    for turn_deg in [30.0_f64, 90.0, 180.0] {
        for line in [false, true] {
            let control = Surface3dControlConfig {
                search_timeout_s: 8.0,
                ..Surface3dControlConfig::default()
            };
            // The seam lies in the direction of the start.
            let turned = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), turn_deg.to_radians());
            let mut cell = Cell::new(
                control,
                Isometry3::from_parts(Translation3::identity(), turned),
            );
            cell.guide.approach(&start(0.0, 0.0)).unwrap();
            while cell.guide.phase() == LaserGuidancePhase::Approaching {
                let command = cell.period(line);
                let status = command.command.status;
                assert_ne!(status, ControllerStatus::Stopped, "{}", reason(&command));
                if cell.t_s() > 8.0 {
                    break;
                }
            }
            let left_deg = cell
                .surface_se3_camera()
                .rotation
                .angle_to(&down())
                .to_degrees();
            assert!(
                left_deg < if line { 10.0 } else { 3.0 },
                "{turn_deg} deg, {line}: {left_deg:.1} deg left"
            );
        }
    }
}

/// With the default settings, as the documentation of `SeamGuide::approach` says.
#[test]
fn half_a_turn_takes_longer_than_the_default_search_timeout() {
    for (turn_deg, expected) in [
        (160.0_f64, ControllerStatus::Searching),
        (180.0, ControllerStatus::Stopped),
    ] {
        let turned = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), turn_deg.to_radians());
        let from = Isometry3::from_parts(Translation3::identity(), turned);
        let mut cell = Cell::new(Surface3dControlConfig::default(), from);
        cell.guide.approach(&start(0.0, 0.0)).unwrap();
        let end = loop {
            let status = cell.period(false).command.status;
            if status != ControllerStatus::Approaching {
                break status;
            }
        };
        assert_eq!(end, expected, "{turn_deg} deg");
    }
}

/// The start says 45 degrees to the seam, so another one is meant. While the camera comes sideways, the
/// light stays on one point of the seam. Its direction shows 14 mm after the lock.
#[test]
fn a_seam_in_another_direction_than_the_start_is_not_followed() {
    let turned = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), -45_f64.to_radians());
    let beside = Isometry3::from_parts(Translation3::new(-0.03, 0.03, 0.0), turned);
    let mut cell = Cell::new(Surface3dControlConfig::default(), beside);
    cell.guide.approach(&start(0.0, 45.0)).unwrap();
    let mut locked_at = None;
    let stop = loop {
        let command = cell.period(true);
        if cell.guide.phase() == LaserGuidancePhase::Tracking {
            locked_at.get_or_insert(cell.surface_se3_camera().translation.vector);
        }
        if command.command.status == ControllerStatus::Stopped || cell.t_s() > 10.0 {
            break command;
        }
    };
    assert_eq!(stop.command.stop_cause, Some(StopCause::ObservationLost));
    let why = reason(&stop);
    assert!(
        why.contains("direction of the seam differs by 45 deg"),
        "{why}"
    );
    let end = cell.surface_se3_camera().translation.vector;
    let way_mm = (end - locked_at.unwrap()).norm() * 1e3;
    assert!(way_mm < 20.0, "{way_mm:.1} mm after the lock");
}

/// A cell with the camera over the seam, on the way to a start at 45 degrees to it.
fn askew(control: Surface3dControlConfig) -> Cell {
    let turned = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), -45_f64.to_radians());
    let over = Isometry3::from_parts(Translation3::identity(), turned);
    let mut cell = Cell::new(control, over);
    cell.guide.approach(&start(0.0, 45.0)).unwrap();
    cell
}

/// The seam stays the wrong one after a restart of the guide and the perceiver, and after one of the
/// perceiver alone during the hold. Each time the arm goes the 14 mm that it needs to see that.
#[test]
fn a_restart_does_not_accept_a_seam_in_another_direction() {
    for both in [true, false] {
        let mut cell = askew(Surface3dControlConfig::default());
        while cell.period(true).command.status != ControllerStatus::Hold {
            assert!(cell.t_s() < 10.0);
        }
        if both {
            cell.run(1.0);
            cell.guide.restart();
            cell.step = 0;
        }
        cell.perceiver.restart();
        let from = cell.place();
        let stop = cell.run(4.0);
        let way_mm = (cell.place() - from).norm() * 1e3;
        assert!(way_mm < 20.0, "{way_mm:.1} mm after the restart, {both}");
        assert_eq!(stop.command.status, ControllerStatus::Stopped);
        assert!(
            reason(&stop).contains("differs by 45 deg"),
            "{}",
            reason(&stop)
        );
    }
}

/// Somebody turns the camera during a stop. Turned a little it goes on. Turned far, it has to turn back
/// over the direction in which the light lies along the seam, sees nothing there, and stops.
#[test]
fn a_restart_keeps_the_direction_of_the_start() {
    for (turn_deg, goes_on) in [(45.0, true), (180.0, false)] {
        let mut cell = Cell::new(Surface3dControlConfig::default(), Isometry3::identity());
        cell.guide.approach(&start(0.0, 0.0)).unwrap();
        cell.run(2.0);
        assert_eq!(cell.guide.phase(), LaserGuidancePhase::Tracking);
        cell.turn_by_hand(turn_deg);
        cell.guide.restart();
        cell.perceiver.restart();
        cell.step = 0;
        let from_m = cell.place().x;
        let mut back_m = 0.0_f64;
        let end = loop {
            let command = cell.period(true);
            back_m = back_m.max(from_m - cell.place().x);
            if command.command.status == ControllerStatus::Stopped || cell.t_s() > 4.0 {
                break command;
            }
        };
        assert!(back_m < 0.001, "{back_m} m against the start");
        let status = end.command.status;
        assert_eq!(status.is_following(), goes_on, "{turn_deg}: {status:?}");
    }
}

/// Exposures so dense that 120 of them span less than 14 mm.
#[test]
fn a_seam_in_another_direction_is_seen_with_dense_exposures_too() {
    for (dt_s, nominal_speed_m_s) in [(0.002, 0.032), (0.01, 0.005)] {
        let mut cell = askew(Surface3dControlConfig {
            nominal_speed_m_s,
            ..Surface3dControlConfig::default()
        });
        (cell.dt_s, cell.frame_steps) = (dt_s, 1);
        while cell.guide.phase() != LaserGuidancePhase::Tracking {
            cell.period(true);
            assert!(cell.t_s() < 10.0);
        }
        let from = cell.place();
        let stop = cell.run(14.0);
        let way_mm = (cell.place() - from).norm() * 1e3;
        assert!(way_mm < 20.0, "{way_mm:.1} mm with {dt_s} s");
        assert_eq!(stop.command.status, ControllerStatus::Stopped);
    }
}

/// A detector of the host may give the tangent of the seam with any sign.
#[test]
fn the_sign_of_the_tangent_comes_from_the_start() {
    let mut cell = Cell::new(Surface3dControlConfig::default(), Isometry3::identity());
    cell.detector = |update| {
        let tangent = &mut seam(update).tangent_world;
        *tangent = tangent.map(|v| -v);
    };
    cell.guide.approach(&start(0.0, 0.0)).unwrap();
    cell.run(1.5);
    assert_eq!(cell.guide.phase(), LaserGuidancePhase::Tracking);
    let travel_m = cell.place().x;
    assert!(travel_m > 0.03, "{travel_m} m along the seam");
    assert!(cell.error_mm() < 0.1, "{} mm", cell.error_mm());
}

/// Radius of a seam that bends to the left on the surface, from the x axis (m).
const BEND_M: f64 = 0.15;

/// The place on the bent seam nearest to `p`, as the angle by which the seam has turned there (rad).
fn bend_rad(p: &Vector3<f64>) -> f64 {
    p.x.atan2(BEND_M - p.y)
}

/// A seam that has turned by 50 degrees from its start is still the same one after a stop.
#[test]
fn a_bent_seam_goes_on_after_a_restart() {
    let mut cell = Cell::new(Surface3dControlConfig::default(), Isometry3::identity());
    cell.is_bent = true;
    cell.guide.approach(&start(0.0, 0.0)).unwrap();
    while bend_rad(&cell.place()) < 50_f64.to_radians() {
        let command = cell.period(true);
        assert!(cell.t_s() < 10.0, "{}", reason(&command));
    }
    while cell.period(false).command.status != ControllerStatus::Stopped {}
    cell.guide.restart();
    cell.perceiver.restart();
    cell.step = 0;
    let from_rad = bend_rad(&cell.place());
    let end = cell.run(2.0);
    assert!(end.command.status.is_following(), "{}", reason(&end));
    let way_m = (bend_rad(&cell.place()) - from_rad) * BEND_M;
    assert!(way_m > 0.05, "{way_m} m");
}

/// Starts that lead the camera or the tool into the part, or out of reach.
fn wrong_starts() -> [(&'static str, Isometry3<f64>, SeamStart); 3] {
    let good = start(0.02, 0.0);
    let inverted = SeamStart {
        normal_world: good.normal_world.map(|v| -v),
        ..good
    };
    let in_millimetres = SeamStart {
        point_world_m: good.point_world_m.map(|v| v * 1e3),
        ..good
    };
    // 250 mm above the surface and tilted by 50 degrees: the tip is 25 mm above it. On the way of 350 mm
    // the camera turns upright long before it is up at the stand-off.
    let tilt = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), 50_f64.to_radians());
    let tilted = Isometry3::from_parts(Translation3::new(0.0, 0.0, 0.1), tilt);
    [
        ("normal", Isometry3::identity(), inverted),
        ("m away", Isometry3::identity(), in_millimetres),
        ("under the surface", tilted, start(0.35, 0.0)),
    ]
}

#[test]
fn a_start_that_leads_into_the_part_is_refused() {
    for (why, from, wrong) in wrong_starts() {
        let mut cell = Cell::new(searching(), from);
        let (t_s, q) = (0.0, cell.q.clone());
        cell.guide.push_robot_state(RobotState { t_s, q }).unwrap();
        match cell.guide.approach(&wrong) {
            Err(RuntimeError::InvalidSetting(text)) => assert!(text.contains(why), "{text}"),
            other => panic!("{why}: {other:?}"),
        }
        assert_eq!(cell.guide.phase(), LaserGuidancePhase::Searching);
    }
}

/// A level camera 350 mm over a tilted panel: while it goes to the side and turns, the tip dips into the
/// panel. From farther up it does not.
#[test]
fn over_a_tilted_panel_the_arm_has_to_come_from_farther_up() {
    for (up_m, tilt_deg, is_accepted) in [
        (0.0, 19.0, true),
        (0.0, 21.0, false),
        (0.05, 21.0, true),
        (0.05, 30.0, true),
    ] {
        for axis in [Vector3::x_axis(), Vector3::y_axis()] {
            let tilt = UnitQuaternion::from_axis_angle(&axis, f64::to_radians(tilt_deg));
            let on_panel = |v: Vector3<f64>| (world_se3_surface() * (tilt * v)).into();
            let start = SeamStart {
                normal_world: on_panel(Vector3::z()),
                tangent_world: on_panel(Vector3::x()),
                ..start(0.0, 0.0)
            };
            let above = Isometry3::translation(0.0, 0.0, -up_m);
            let mut cell = Cell::new(Surface3dControlConfig::default(), above);
            let (t_s, q) = (0.0, cell.q.clone());
            cell.guide.push_robot_state(RobotState { t_s, q }).unwrap();
            let made = cell.guide.approach(&start);
            assert_eq!(
                made.is_ok(),
                is_accepted,
                "{tilt_deg} deg, {up_m} m: {made:?}"
            );
        }
    }
}

/// Without a robot state the guide cannot judge the start yet. It does so before the first motion.
#[test]
fn a_start_is_judged_before_the_arm_moves() {
    for (why, from, wrong) in wrong_starts() {
        let mut cell = Cell::new(searching(), from);
        cell.guide.approach(&wrong).unwrap();
        let mut errors = 0;
        let stop = loop {
            let (t_s, q) = (cell.t_s(), cell.q.clone());
            cell.guide.push_robot_state(RobotState { t_s, q }).unwrap();
            cell.step += 1;
            match cell.guide.command(t_s) {
                Err(RuntimeError::Control(error)) => {
                    assert!(error.to_string().contains(why), "{error}");
                    errors += 1;
                }
                Ok(command) => break command,
                Err(other) => panic!("{why}: {other}"),
            }
        };
        assert_eq!(stop.command.status, ControllerStatus::Stopped, "{why}");
        assert!(reason(&stop).contains(why), "{}", reason(&stop));
        assert!(
            (45..=55).contains(&errors),
            "{errors} periods until the stop"
        );
        // The same start again, for which the arm still stands in the wrong place.
        cell.guide.restart();
        cell.step = 0;
        let (t_s, q) = (0.0, cell.q.clone());
        cell.guide.push_robot_state(RobotState { t_s, q }).unwrap();
        assert!(cell.guide.command(0.0).is_err(), "{why}");
        if from == Isometry3::identity() {
            cell.guide.approach(&start(0.0, 0.0)).unwrap();
            let command = cell.guide.command(0.0).unwrap();
            assert_eq!(command.command.status, ControllerStatus::Approaching);
        }
    }
}

/// The line leaves the part. The arm holds at the next profile and stops 0.5 s later. To the guide that
/// is a loss like every other, and the tool is still behind the line by the look-ahead.
#[test]
fn at_the_end_of_the_seam_the_arm_holds_and_stops() {
    let control = Surface3dControlConfig {
        tool_lookahead_m: Some(0.02),
        ..Surface3dControlConfig::default()
    };
    let mut cell = Cell::new(control, Isometry3::identity());
    for _ in 0..100 {
        cell.period(true);
    }
    let end_s = cell.t_s();
    let mut statuses = Vec::new();
    let stop = loop {
        let command = cell.period(false);
        statuses.push(command.command.status);
        if command.command.status == ControllerStatus::Stopped {
            break command;
        }
    };
    statuses.dedup();
    assert_eq!(
        statuses,
        [ControllerStatus::Hold, ControllerStatus::Stopped]
    );
    assert!((stop.issued_at_s - end_s - 0.5).abs() < 1.5 * DT_S);
    assert_eq!(stop.command.stop_cause, Some(StopCause::ObservationLost));
    assert_eq!(cell.guide.feed_m_s(), 0.0);
}

#[test]
fn both_objects_can_move_to_other_threads() {
    fn can_move<T: Send + 'static>() {}
    can_move::<SeamPerceiver>();
    can_move::<SeamGuide>();
    can_move::<SeamUpdate>();
}

#[test]
fn a_missing_role_or_a_bad_setting_is_refused_at_the_start() {
    let without = |remove: fn(&mut CalibrationSet)| {
        let mut set = calibration();
        remove(&mut set);
        AssumedCalibration::new(set)
    };
    let no_camera = without(|set| set.wrist_camera = None);
    let no_plane = without(|set| set.laser_plane = None);
    let no_overhead = without(|set| set.external_camera = None);
    let plain = |sensor, joint_kind| SeamPerceptionConfig {
        tracker: LaserSeamTrackerConfig {
            joint_kind,
            ..LaserSeamTrackerConfig::default()
        },
        overhead_check: None,
        ..perception(sensor)
    };
    let (groove, fillet) = (LaserJointKind::VGroove, LaserJointKind::FilletCorner);
    for (assumed, cfg, is_missing) in [
        (&no_camera, plain(PROFILE, groove), true),
        (&no_plane, plain(StripeSensor::Camera, groove), true),
        (&no_plane, plain(PROFILE, fillet), true),
        (&no_plane, plain(PROFILE, groove), false),
        (&no_overhead, perception(PROFILE), true),
        (&no_overhead, plain(PROFILE, groove), false),
    ] {
        match SeamPerceiver::new(assumed.clone(), cfg) {
            Err(RuntimeError::MissingRole(_)) => assert!(is_missing, "{cfg:?}"),
            result => assert!(result.is_ok() && !is_missing, "{cfg:?}: {result:?}"),
        }
    }
    let control = Surface3dControlConfig::default();
    let made = SeamGuide::new(robot(), no_camera, control, 0.05);
    assert!(matches!(made, Err(RuntimeError::MissingRole(_))));

    let is_setting = |made: Result<(), RuntimeError>, what: &str| {
        assert!(
            matches!(made, Err(RuntimeError::InvalidSetting(_))),
            "{what}"
        );
    };
    for point_sigma_mm in [0.0, -1.0, f64::NAN] {
        let cfg = perception(StripeSensor::Profile { point_sigma_mm });
        let made = SeamPerceiver::new(assumed(), cfg);
        is_setting(made.map(drop), &format!("{point_sigma_mm} mm"));
    }
    for (max_residual_px, fault_images) in [(0.0, 3), (f64::NAN, 3), (3.0, 0)] {
        let cfg = SeamPerceptionConfig {
            overhead_check: Some(OverheadCheck {
                max_residual_px,
                fault_images,
            }),
            ..perception(PROFILE)
        };
        let made = SeamPerceiver::new(assumed(), cfg);
        is_setting(
            made.map(drop),
            &format!("{max_residual_px} px, {fault_images}"),
        );
    }
    for validity_s in [0.0, f64::NAN] {
        let made = SeamGuide::new(robot(), assumed(), control, validity_s);
        is_setting(made.map(drop), &format!("{validity_s} s"));
    }
    for (what, control) in [
        (
            "no stand-off",
            Surface3dControlConfig {
                desired_standoff_m: Some(0.0),
                ..control
            },
        ),
        (
            "a speed that is not a number",
            Surface3dControlConfig {
                nominal_speed_m_s: f64::NAN,
                ..control
            },
        ),
        (
            "speeds the wrong way round",
            Surface3dControlConfig {
                adaptive_speed_enabled: true,
                min_speed_m_s: 0.05,
                max_speed_m_s: 0.01,
                ..control
            },
        ),
    ] {
        is_setting(
            SeamGuide::new(robot(), assumed(), control, 0.05).map(drop),
            what,
        );
    }
}

/// Input of a profile sensor that cannot be right. The perceiver says so and measures the next exposure
/// as if it had not come.
#[test]
fn a_refused_exposure_changes_nothing() {
    let pose = robot().tcp_pose(&Q);
    let good = profile(&pose);
    let mut not_a_number = good.clone();
    not_a_number[40][1] = f64::NAN;
    let mut not_measured = good.clone();
    not_measured[40] = [0.0; 3];
    let millimetres: Vec<_> = good.iter().map(|p| p.map(|v| v * 1e3)).collect();
    // Steps of 64 points through the 161.
    let mixed_up: Vec<_> = (0..good.len()).map(|i| good[i * 64 % good.len()]).collect();
    let mut lost_pose = pose;
    lost_pose.translation.vector.x = f64::NAN;
    let image = line_image(&good);
    let small = Image::from_vec(4, 4, vec![0; 16]).unwrap();

    let points = |points_m| frame(0.04, pose, points_m);
    let of_image = |image| SeamFrame {
        stripe: Stripe::Image(image),
        ..frame(0.04, pose, &[])
    };
    let mut by_points = perceiver(PROFILE);
    let mut by_image = perceiver(StripeSensor::Camera);
    by_points.perceive(&frame(0.0, pose, &good)).unwrap();
    let first_image = SeamFrame {
        capture_time_s: 0.0,
        ..of_image(&image)
    };
    by_image.perceive(&first_image).unwrap();
    let mut undisturbed = [by_points.clone(), by_image.clone()];
    for (perceiver, bad, why) in [
        (0, points(&not_a_number), "not finite"),
        (0, points(&not_measured), "not in front of the sensor"),
        (0, points(&millimetres), "have to be in metres"),
        (0, points(&mixed_up), "not in order"),
        (0, frame(f64::NAN, pose, &good), "time stamp"),
        (0, frame(0.0, pose, &good), "not newer"),
        (0, frame(-0.04, pose, &good), "not newer"),
        (0, frame(0.04, lost_pose, &good), "pose is not finite"),
        (0, of_image(&image), "not the sensor"),
        (1, points(&good), "not the sensor"),
        (1, of_image(&small), "4 x 4 px"),
    ] {
        let perceiver = [&mut by_points, &mut by_image][perceiver].perceive(&bad);
        let Err(RuntimeError::Frame(text)) = perceiver else {
            panic!("{why}: {perceiver:?}");
        };
        assert!(text.contains(why), "{text}");
    }
    let next = [
        by_points.perceive(&points(&good)),
        by_image.perceive(&of_image(&image)),
    ];
    let [a, b] = &mut undisturbed;
    let expected = [a.perceive(&points(&good)), b.perceive(&of_image(&image))];
    assert_eq!(format!("{next:?}"), format!("{expected:?}"));
}

/// What a sensor does not see is no error: nothing, too few points, or a surface without a seam. The
/// stop says which it was.
#[test]
fn a_line_without_a_seam_is_a_loss_that_stops_the_arm() {
    let pose = robot().tcp_pose(&Q);
    let good = profile(&pose);
    let flat: Vec<_> = (-80..=80)
        .map(|i| [0.018, f64::from(i) * 5e-4, STANDOFF_M])
        .collect();
    for (points_m, why) in [
        (&[][..], "0 usable points"),
        (&good[..10], "10 usable points"),
        (&flat, "no VGroove"),
    ] {
        let update = perceiver(PROFILE).perceive(&frame(0.0, pose, points_m));
        let update = update.unwrap();
        assert_eq!(update.observation.status, ObservationStatus::Lost);
        assert!(update.observation.payload.is_none());
        let mut guide = guide(Surface3dControlConfig::default());
        guide.push_robot_state(state(0.0)).unwrap();
        guide.push_update(0.0, update).unwrap();
        let (stop_s, stop) = until_stop(&mut guide, 0.0, true);
        assert!((stop_s - 0.5).abs() < 1.5 * DT_S, "{stop_s} s");
        assert_eq!(stop.command.stop_cause, Some(StopCause::ObservationLost));
        assert!(reason(&stop).contains(why), "{}", reason(&stop));
    }
}

/// An observation whose numbers cannot be right never reaches the controller.
#[test]
fn an_observation_that_does_not_fit_is_refused() {
    type Change = fn(&mut SeamUpdate);
    let changes: [(&str, Change); 12] = [
        ("time stamp", |u| u.observation.capture_time_s = f64::NAN),
        ("from camera", |u| {
            u.observation.camera_id = CameraId::External;
        }),
        ("pose of the camera", |u| {
            let pose = &mut u.observation.assumed_world_se3_camera_at_capture;
            pose.translation.vector.y = f64::INFINITY;
        }),
        ("without a seam", |u| u.observation.payload = None),
        ("coordinate", |u| seam(u).seam_point_world_m[2] = f64::NAN),
        ("coordinate", |u| seam(u).tangent_world[0] = f64::NAN),
        ("coordinate", |u| {
            seam(u).profile_points_world_m[0][0] = f64::INFINITY;
        }),
        ("not a size", |u| seam(u).pos_sigma_mm[1] = f64::NAN),
        ("not a size", |u| seam(u).groove_area_mm2 = -1.0),
        ("unit vector", |u| seam(u).normal_world = [0.0; 3]),
        ("right angle", |u| {
            seam(u).normal_world = seam(u).tangent_world
        }),
        ("behind the camera", |u| {
            seam(u).seam_point_world_m[2] += 1.0
        }),
    ];
    for (why, change) in changes {
        let mut guide = guide(Surface3dControlConfig::default());
        guide.push_robot_state(state(0.0)).unwrap();
        guide.push_update(0.0, seen(0.0)).unwrap();
        let mut undisturbed = guide.clone();
        let mut bad = seen(0.01);
        change(&mut bad);
        let refused = guide.push_update(0.01, bad);
        let Err(RuntimeError::Frame(text)) = refused else {
            panic!("{why}: {refused:?}");
        };
        assert!(text.contains(why), "{text}");
        let [a, b] = [&mut guide, &mut undisturbed].map(|g| g.command(0.01));
        assert_eq!(format!("{a:?}"), format!("{b:?}"));
    }
}

fn seam(update: &mut SeamUpdate) -> &mut vg_core::LocalSurfaceSeamObservation {
    update.observation.payload.as_mut().unwrap()
}

#[test]
fn an_old_exposure_does_not_win_over_a_new_one() {
    let mut guide = guide(Surface3dControlConfig::default());
    guide.push_robot_state(state(0.1)).unwrap();
    guide.push_update(0.1, seen(0.1)).unwrap();
    let refused = guide.push_update(0.11, seen(0.06));
    assert!(
        matches!(refused, Err(RuntimeError::Frame(_))),
        "{refused:?}"
    );
    let newest = guide.newest_observation().unwrap();
    assert_eq!(newest.capture_time_s, 0.1);
}

/// The stamp is 200 ms ahead of the arrival. It stays refused when its time has come.
#[test]
fn an_exposure_from_the_future_never_moves_the_arm() {
    let mut guide = guide(Surface3dControlConfig::default());
    for i in 0..=30 {
        let t_s = f64::from(i) * DT_S;
        guide.push_robot_state(state(t_s)).unwrap();
        if i == 0 || i == 20 {
            guide.push_update(t_s, seen(0.2)).unwrap();
        }
        let command = guide.command(t_s).unwrap();
        let status = command.command.status;
        assert_eq!(status, ControllerStatus::Hold, "{t_s} s");
        assert_ne!(
            guide.observation_status(t_s),
            Some(ObservationStatus::Valid)
        );
    }
}

#[test]
fn without_a_current_robot_state_the_arm_holds_and_then_stops() {
    for control in [Surface3dControlConfig::default(), searching()] {
        let mut guide = guide(control);
        guide.push_robot_state(state(0.0)).unwrap();
        guide.push_update(0.0, seen(0.0)).unwrap();
        let moving = guide.command(0.0).unwrap();
        assert_ne!(moving.command.status, ControllerStatus::Hold);
        // The newest state is too old from here on.
        let from_s = MAX_EXTRAPOLATION_S + DT_S;
        let (stop_s, stop) = until_stop(&mut guide, from_s, false);
        assert!((stop_s - from_s - 0.5).abs() < 1.5 * DT_S, "{stop_s} s");
        assert_eq!(stop.command.stop_cause, Some(StopCause::RobotStateLost));
        assert_eq!(guide.feed_m_s(), 0.0);
        // A good state does not end the stop.
        guide.push_robot_state(state(stop_s + DT_S)).unwrap();
        let later = guide.command(stop_s + DT_S).unwrap();
        assert_eq!(later.command.status, ControllerStatus::Stopped);
    }
}

#[test]
fn a_control_time_that_is_not_a_time_gives_no_command_and_ends_in_a_stop() {
    let mut guide = guide(searching());
    guide.push_robot_state(state(0.0)).unwrap();
    guide.command(0.0).unwrap();
    let refused = guide.command(f64::NAN);
    assert!(matches!(refused, Err(RuntimeError::ControlTime(_))));
    let (stop_s, stop) = until_stop(&mut guide, DT_S, true);
    assert!((stop_s - 0.5).abs() < 2.5 * DT_S, "{stop_s} s");
    assert_eq!(stop.command.stop_cause, Some(StopCause::ClockFault));
}

/// The part was moved by 50 mm during a stop. Perceiver and guide begin anew, in a time base that begins
/// at 0 again, and give what new objects give.
#[test]
fn a_restart_forgets_the_seam_from_before() {
    let control = Surface3dControlConfig::default();
    let mut cell = Cell::new(control, Isometry3::identity());
    for _ in 0..100 {
        cell.period(true);
    }
    while cell.period(false).command.status != ControllerStatus::Stopped {}
    let first_track = {
        let pose = cell.guide.camera_pose_at(cell.t_s() - DT_S).unwrap().value;
        let t_s = cell.t_s();
        let update = cell.perceiver.perceive(&frame(t_s, pose, &[])).unwrap();
        update.track
    };
    cell.guide.restart();
    cell.perceiver.restart();
    let start = Isometry3::translation(0.0, 0.003, 0.0);
    let mut fresh = Cell::new(control, start);
    (cell.q, cell.step) = (fresh.q.clone(), 0);
    for i in 0..50 {
        let [a, b] = [&mut cell, &mut fresh].map(|c| c.period(true).command);
        assert_eq!(a.joint_vel_rad_s, b.joint_vel_rad_s, "period {i}");
    }
    let pose = robot().tcp_pose(&Q);
    let update = cell.perceiver.perceive(&frame(1.0, pose, &[])).unwrap();
    assert_ne!(update.track, first_track);
}

/// The first updates of a new track are lost on the way; every later one says it too. The seam of the new
/// track lies 50 mm beside the old one.
#[test]
fn a_new_track_does_not_go_on_with_the_old_seam() {
    let beside = |t_s: f64, track: u64| {
        let mut update = seen(t_s);
        let aside = world_se3_surface() * Vector3::y() * 0.05;
        let p = Vector3::from(seam(&mut update).seam_point_world_m) + aside;
        seam(&mut update).seam_point_world_m = p.into();
        update.track = track;
        update
    };
    let command_after = |old: u32, track: u64| {
        let mut guide = guide(Surface3dControlConfig::default());
        for i in 0..old {
            let t_s = f64::from(i) * DT_S;
            guide.push_robot_state(state(t_s)).unwrap();
            guide.push_update(t_s, seen(t_s)).unwrap();
            guide.command(t_s).unwrap();
        }
        guide.push_robot_state(state(0.1)).unwrap();
        guide.push_update(0.1, beside(0.1, track)).unwrap();
        guide.command(0.1).unwrap().command.tcp_twist_base
    };
    let fresh = command_after(0, 1);
    assert_eq!(command_after(5, 1), fresh);
    assert_ne!(command_after(5, 0), fresh, "the same track goes on");
}

/// Checks of the overhead image in succession: the shift of the line in it (px), `None` without a line.
fn overhead_faults(shifts_px: &[Option<f64>]) -> Vec<bool> {
    let pose = robot().tcp_pose(&Q);
    let points_m = profile(&pose);
    let mut perceiver = perceiver(PROFILE);
    let mut faults = Vec::new();
    for (i, shift_px) in (0_u32..).zip(shifts_px) {
        let t_s = f64::from(i) * 0.04;
        let mut update = perceiver.perceive(&frame(t_s, pose, &points_m)).unwrap();
        let image = match shift_px {
            Some(shift_px) => overhead_image(&pose, *shift_px),
            None => Image::from_vec(640, 480, vec![40; 640 * 480]).unwrap(),
        };
        perceiver
            .check_overhead(&mut update, t_s + 0.005, &image)
            .unwrap();
        let reading = update.overhead.unwrap();
        assert_eq!(reading.evaluated, shift_px.is_some());
        faults.push(update.calibration_fault.is_some());
    }
    faults
}

/// Three images in a row, 12 px beside the line, are a fault. One without the line neither counts nor
/// starts the count again; a good one ends the fault.
#[test]
fn the_overhead_camera_finds_a_wrong_calibration() {
    let (good, bad, blind) = (Some(0.0), Some(12.0), None);
    for (images, faults) in [
        (
            &[bad, bad, bad, blind, good][..],
            &[false, false, true, true, false][..],
        ),
        (&[bad, blind, bad, bad], &[false, false, false, true]),
        (&[bad, bad, good, bad, bad], &[false; 5]),
    ] {
        assert_eq!(overhead_faults(images), faults, "{images:?}");
    }
}

#[test]
fn an_overhead_image_that_does_not_fit_is_refused_and_not_counted() {
    let pose = robot().tcp_pose(&Q);
    let points_m = profile(&pose);
    let mut perceiver = perceiver(PROFILE);
    let bad = overhead_image(&pose, 12.0);
    let small = Image::from_vec(4, 4, vec![0; 16]).unwrap();
    let mut update = perceiver.perceive(&frame(1.0, pose, &points_m)).unwrap();
    perceiver.check_overhead(&mut update, 1.0, &bad).unwrap();
    for (t_s, image, why) in [
        (1.0, &bad, "not newer"),
        (0.995, &bad, "not newer"),
        (1.011, &bad, "11.0 ms apart"),
        (f64::NAN, &bad, "time stamp"),
        (1.005, &small, "4 x 4 px"),
    ] {
        for _ in 0..3 {
            let refused = perceiver.check_overhead(&mut update, t_s, image);
            let Err(RuntimeError::Frame(text)) = refused else {
                panic!("{why}: {refused:?}");
            };
            assert!(text.contains(why), "{text}");
        }
    }
    assert!(update.calibration_fault.is_none());

    let mut without = SeamPerceiver::new(
        assumed(),
        SeamPerceptionConfig {
            overhead_check: None,
            ..perception(PROFILE)
        },
    )
    .unwrap();
    let refused = without.check_overhead(&mut update, 1.005, &bad);
    assert!(matches!(refused, Err(RuntimeError::InvalidSetting(_))));
}

/// The first updates with the fault are lost on the way. A restart of the guide alone does not help: the
/// next update says it again.
#[test]
fn a_calibration_fault_stops_the_arm_at_once() {
    let mut guide = guide(Surface3dControlConfig::default());
    let faulty = |t_s| {
        let mut update = seen(t_s);
        update.calibration_fault = Some("the line is 12 px off".to_owned());
        update
    };
    for from_s in [0.0, 5.0] {
        guide.push_robot_state(state(from_s)).unwrap();
        guide.push_update(from_s, faulty(from_s)).unwrap();
        let stop = guide.command(from_s).unwrap();
        assert_eq!(stop.command.status, ControllerStatus::Stopped);
        assert_eq!(stop.command.stop_cause, Some(StopCause::CalibrationFault));
        assert!(reason(&stop).contains("12 px off"), "{}", reason(&stop));
        guide.restart();
    }
}

/// A panel of 280 x 130 mm under the fixed camera, turned by 5 degrees, with its middle at x = 30 mm,
/// y = 0.
#[test]
fn the_overhead_view_gives_the_start_of_the_seam() {
    let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 5_f64.to_radians());
    let mut data = vec![40_u8; 640 * 480];
    for (i, pixel) in data.iter_mut().enumerate() {
        let (u, v) = ((i % 640) as f64, (i / 640) as f64);
        // The y axis of the surface points up in the image.
        let on_surface = Vector3::new(u - 320.0, 240.0 - v, 0.0) * (0.7 / 950.0);
        let p = turn.inverse() * (on_surface - Vector3::x() * 0.03);
        if p.x.abs() < 0.14 && p.y.abs() < 0.065 {
            *pixel = 150;
        }
    }
    let image = Image::from_vec(640, 480, data).unwrap();
    let found = find_seam(&image, &assumed(), 0.0).unwrap();
    let to_surface = world_se3_surface().inverse();
    assert!((found.panel_length_m - 0.28).abs() < 0.002);
    let inset_m = 0.16 * 0.28;
    for (point, along_m) in [
        (found.start.point_world_m, inset_m - 0.14),
        (found.end_world_m, 0.14 - inset_m),
    ] {
        let p = to_surface * Point3::from(point);
        let expected = Vector3::x() * 0.03 + turn * Vector3::x() * along_m;
        let off_mm = (p.coords - expected).norm() * 1e3;
        assert!(off_mm < 1.5, "{off_mm} mm");
    }
    let along = to_surface * Vector3::from(found.start.tangent_world);
    let up = to_surface * Vector3::from(found.start.normal_world);
    assert!(
        along.dot(&(turn * Vector3::x())) > 0.9998 && up.z > 0.9999,
        "{along} {up}"
    );

    let refused = find_seam(&image, &assumed(), f64::NAN);
    assert!(matches!(refused, Err(RuntimeError::InvalidSetting(_))));
    let dark = Image::from_vec(640, 480, vec![40; 640 * 480]).unwrap();
    let nothing = find_seam(&dark, &assumed(), 0.0);
    assert!(matches!(nothing, Err(RuntimeError::Perception(_))));
    let small = Image::from_vec(4, 4, vec![0; 16]).unwrap();
    let refused = find_seam(&small, &assumed(), 0.0);
    assert!(matches!(refused, Err(RuntimeError::Frame(_))));
    let no_pair = find_seam_in_pair(&image, &image, &assumed());
    assert!(matches!(no_pair, Err(RuntimeError::MissingRole(_))));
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

/// With a limit that is not a number, the arm moves on an old exposure, never stops, or sees a seam in a
/// flat line.
#[test]
fn a_setting_that_switches_a_guard_off_is_refused() {
    type Change = fn(&mut Surface3dControlConfig, f64);
    let settings: [(&str, Change); 7] = [
        ("max_stale_s", |c, v| c.safety.max_stale_s = v),
        ("max_dropout_s", |c, v| c.safety.max_dropout_s = v),
        ("max_linear_speed_m_s", |c, v| {
            c.dls.max_linear_speed_m_s = v;
        }),
        ("max_linear_m_s", |c, v| c.max_linear_m_s = v),
        ("max_pos_sigma_mm", |c, v| c.max_pos_sigma_mm = v),
        ("search_timeout_s", |c, v| c.search_timeout_s = v),
        ("gain_pos", |c, v| c.gain_pos = v),
    ];
    let made = |control, valid_s| SeamGuide::new(robot(), assumed(), control, valid_s);
    for (name, change) in settings {
        for value in BAD {
            let mut control = Surface3dControlConfig::default();
            change(&mut control, value);
            is_refused(&made(control, 0.05), name);
        }
    }
    let control = Surface3dControlConfig {
        lock_frames_required: 0,
        ..Surface3dControlConfig::default()
    };
    is_refused(&made(control, 0.05), "lock_frames_required");
    for valid_s in [f64::NAN, f64::INFINITY, 0.0, 1.01] {
        let made = made(Surface3dControlConfig::default(), valid_s);
        is_refused(&made, "valid");
    }

    type TrackerChange = fn(&mut LaserSeamTrackerConfig, f64);
    let of_tracker: [(&str, TrackerChange); 6] = [
        ("min_seam_prominence_m", |c, v| c.min_seam_prominence_m = v),
        ("max_profile_jump_m", |c, v| c.max_profile_jump_m = v),
        ("max_grazing_fraction", |c, v| c.max_grazing_fraction = v),
        ("min_incidence_deg", |c, v| c.min_incidence_deg = v as f32),
        ("pixel_sigma_px", |c, v| c.pixel_sigma_px = v),
        ("min_score", |c, v| c.min_score = v as f32),
    ];
    let made = |change: &dyn Fn(&mut LaserSeamTrackerConfig)| {
        let mut cfg = perception(PROFILE);
        change(&mut cfg.tracker);
        SeamPerceiver::new(assumed(), cfg)
    };
    for (name, change) in of_tracker {
        for value in BAD {
            is_refused(&made(&|c| change(c, value)), name);
        }
    }
    is_refused(
        &made(&|c| c.min_seam_prominence_m = 0.0),
        "min_seam_prominence_m",
    );
    is_refused(&made(&|c| c.min_valid_points = 0), "min_valid_points");
    // At 0 the extraction still refuses a ray along the light sheet. At 90 it refuses every image.
    is_refused(&made(&|c| c.min_incidence_deg = 90.0), "min_incidence_deg");
    made(&|c| c.min_incidence_deg = 0.0).unwrap();
}

/// Nothing tells the guide that the y axis of the sensor points the wrong way. From 0.5 mm beside the
/// seam the arm goes away from it, until the line does not show the seam any more. The documentation of
/// `StripeSensor::Profile` has these numbers.
#[test]
fn a_mirrored_sensor_frame_drives_the_arm_aside() {
    let beside = Isometry3::translation(0.0, 0.0005, 0.0);
    let mut cell = Cell::new(Surface3dControlConfig::default(), beside);
    let hold = loop {
        let (t_s, q) = (cell.t_s(), cell.q.clone());
        cell.guide.push_robot_state(RobotState { t_s, q }).unwrap();
        if cell.step.is_multiple_of(FRAME_STEPS) {
            let pose = cell.guide.camera_pose_at(t_s).unwrap().value;
            let mut mirrored = profile(&pose);
            mirrored.iter_mut().for_each(|[_, y, _]| *y = -*y);
            let update = cell.perceiver.perceive(&frame(t_s, pose, &mirrored));
            cell.guide.push_update(t_s, update.unwrap()).unwrap();
        }
        let command = cell.guide.command(t_s).unwrap();
        if !command.command.status.is_following() {
            break command;
        }
        for (q, v) in cell.q.iter_mut().zip(&command.command.joint_vel_rad_s) {
            *q += v * DT_S;
        }
        cell.step += 1;
    };
    assert_eq!(hold.command.status, ControllerStatus::Hold);
    let aside_mm = cell.surface_se3_camera().translation.vector.y.abs() * 1e3;
    assert!((25.0..27.0).contains(&aside_mm), "{aside_mm:.1} mm");
    assert!((2.3..2.5).contains(&cell.t_s()), "{} s", cell.t_s());
}
