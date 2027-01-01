//! The pose-reach task as a host calls it: what each object does with good and with bad input.

use std::f64::consts::{FRAC_PI_2, PI};

use etendue_core::calibration::{
    CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
};
use etendue_kinematics::RobotModel;
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use vg_control::{
    FovGovernorConfig, GuidanceConfig, GuidanceLawKind, PoseReachTask, TargetFilterConfig,
};
use vg_core::{
    AssumedCalibration, CalibrationSet, CalibrationUncertainty, CameraCalibration,
    ControllerStatus, ObservationStatus, StereoRigCalibration, StopCause,
};
use vg_perception::{PartModel, PartPoseConfig};
use vg_runtime::{
    GuideCommand, PartImages, PoseReachControl, PoseReachFrame, PoseReachGuide, PoseReachPerceiver,
    PoseReachUpdate, Reached, RobotState, RuntimeError, WristImages,
};
use vision_metrology::Image;

/// A bent arm, away from the singular poses, with the camera looking straight down (rad).
const Q: [f64; 6] = [0.0, -1.2, 1.4, -0.2 - FRAC_PI_2, -FRAC_PI_2, 0.0];
/// Period of the control (s).
const DT_S: f64 = 0.01;
/// Time between two images in control periods, 25 images per second.
const IMAGE_STEPS: u32 = 4;
/// Half the sides of the rectangular part (m).
const HALF_M: [f64; 2] = [0.04, 0.03];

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

/// Where the part lies, on the table: 20 mm beside the goal for the camera at [`Q`], and turned by 5
/// degrees.
fn world_se3_part() -> Isometry3<f64> {
    let turned = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 5.0_f64.to_radians());
    world_se3_table() * Isometry3::from_parts(Translation3::new(0.02, 0.0, 0.0), turned)
}

fn world_se3_table() -> Isometry3<f64> {
    robot().tcp_pose(&Q) * part_se3_cam_goal().inverse()
}

/// 350 mm above the part, looking straight down.
fn part_se3_cam_goal() -> Isometry3<f64> {
    Isometry3::from_parts(
        Translation3::new(0.0, 0.0, 0.35),
        UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI),
    )
}

fn calibration() -> CalibrationSet {
    CalibrationSet::new("test", CalibrationUncertainty::default())
        .with_wrist_camera(camera())
        .with_table(world_se3_table())
}

fn corners_m() -> Vec<[f64; 3]> {
    let [x, y] = HALF_M;
    vec![[-x, -y, 0.0], [x, -y, 0.0], [x, y, 0.0], [-x, y, 0.0]]
}

fn task() -> PoseReachTask {
    PoseReachTask {
        part_se3_cam_goal: part_se3_cam_goal(),
        feature_points_m: corners_m(),
    }
}

fn control(law: GuidanceLawKind, filtered: bool) -> PoseReachControl {
    PoseReachControl {
        law,
        laws: GuidanceConfig::default(),
        filter: filtered.then(TargetFilterConfig::default),
        fov_governor: FovGovernorConfig::default(),
    }
}

fn guide_with(
    set: CalibrationSet,
    control: PoseReachControl,
) -> vg_runtime::Result<PoseReachGuide> {
    PoseReachGuide::new(robot(), AssumedCalibration::new(set), task(), control, 0.05)
}

fn guide(law: GuidanceLawKind, filtered: bool) -> PoseReachGuide {
    guide_with(calibration(), control(law, filtered)).unwrap()
}

/// What a camera at `world_se3_camera` sees of points of the part (px), with their distances (m).
fn project(world_se3_camera: &Isometry3<f64>, points_m: &[[f64; 3]]) -> (Vec<[f64; 2]>, Vec<f64>) {
    let camera_se3_part = world_se3_camera.inverse() * world_se3_part();
    let see = |p: &[f64; 3]| {
        let p = camera_se3_part * Point3::from(*p);
        let pixel = [160.0 + 520.0 * p.x / p.z, 120.0 + 520.0 * p.y / p.z];
        (pixel, p.z)
    };
    points_m.iter().map(see).unzip()
}

/// The measurement of an exposure at `t_s`, from the pose that the guide has for it.
fn seen(guide: &PoseReachGuide, t_s: f64, points_m: &[[f64; 3]]) -> PoseReachUpdate {
    let pose = guide.camera_pose_at(t_s).unwrap().value;
    let (pixels, _) = project(&pose, points_m);
    PoseReachUpdate::measured(t_s, pose, points_m.to_vec(), pixels)
}

fn lost(guide: &PoseReachGuide, t_s: f64) -> PoseReachUpdate {
    let pose = guide.camera_pose_at(t_s).unwrap().value;
    let why = "a hand covers the part".to_owned();
    PoseReachUpdate::not_measured(t_s, pose, ObservationStatus::Lost, why)
}

/// An arm that does what it is told, one period after the other.
struct Cell {
    guide: PoseReachGuide,
    q: Vec<f64>,
    step: u32,
}

impl Cell {
    fn new(guide: PoseReachGuide) -> Self {
        let (q, step) = (Q.to_vec(), 0);
        Self { guide, q, step }
    }

    fn t_s(&self) -> f64 {
        f64::from(self.step) * DT_S
    }

    /// One period. `update` gives the result of an image if there is a new one.
    fn period(&mut self, update: Option<PoseReachUpdate>) -> GuideCommand {
        let t_s = self.t_s();
        if let Some(update) = update {
            self.guide.push_update(t_s, update).unwrap();
        }
        let command = self.guide.command(t_s).unwrap();
        for (q, v) in self.q.iter_mut().zip(&command.command.joint_vel_rad_s) {
            *q += v * DT_S;
        }
        self.step += 1;
        command
    }

    /// The robot reports its state, and an image of every fourth period shows `points_m`.
    fn look(&mut self, points_m: &[[f64; 3]]) -> GuideCommand {
        self.report();
        let is_image = self.step.is_multiple_of(IMAGE_STEPS);
        let update = is_image.then(|| seen(&self.guide, self.t_s(), points_m));
        self.period(update)
    }

    fn report(&mut self) {
        let (t_s, q) = (self.t_s(), self.q.clone());
        self.guide.push_robot_state(RobotState { t_s, q }).unwrap();
    }

    /// How far the camera is from the goal (mm, deg).
    fn error(&self) -> (f64, f64) {
        let goal = world_se3_part() * part_se3_cam_goal();
        let error = goal.inverse() * robot().tcp_pose(&self.q);
        let pos_mm = error.translation.vector.norm() * 1e3;
        (pos_mm, error.rotation.angle().to_degrees())
    }

    /// How far the points of the task are from their places in the image (px, rms of the coordinates).
    fn error_px(&self) -> f64 {
        let (pixels, _) = project(&robot().tcp_pose(&self.q), &corners_m());
        let pairs = pixels.iter().zip(self.guide.goal_pixels());
        let sum: f64 = pairs
            .map(|(p, goal)| (p[0] - goal[0]).powi(2) + (p[1] - goal[1]).powi(2))
            .sum();
        (sum / 8.0).sqrt()
    }

    fn until_reached(&mut self, points_m: &[[f64; 3]]) -> Reached {
        while self.step < 600 {
            self.look(points_m);
            if let Some(reached) = self.guide.goal_reached() {
                return reached;
            }
        }
        panic!("the goal was not reached in 6 s: {:?}", self.error());
    }
}

fn reason(command: &GuideCommand) -> &str {
    command.command.reason.as_deref().unwrap_or("")
}

/// Every law, with points that the host measures. The guide says itself that the camera is there. From
/// 0.35 m, 0.5 px are 0.34 mm. IBVS knows the points only: here a shift of the camera by 1.8 mm with a
/// tilt of 0.26 degrees changes their pixel coordinates by less than 0.5 px (rms).
#[test]
fn every_law_reaches_the_goal_and_says_so() {
    for law in GuidanceLawKind::ALL {
        for filtered in [false, true] {
            if filtered && !law.supports_estimator() {
                continue;
            }
            let mut cell = Cell::new(guide(law, filtered));
            assert!(cell.error().0 > 19.0);
            let first = cell.look(&corners_m());
            assert_eq!(first.command.status, ControllerStatus::Tracking);
            assert_eq!(cell.guide.goal_reached(), None);
            let reached = cell.until_reached(&corners_m());
            let (pos_mm, rot_deg) = cell.error();
            let what = format!("{law:?}, filter {filtered}: {pos_mm} mm, {rot_deg} deg");
            if law == GuidanceLawKind::Ibvs {
                assert!(cell.error_px() < 0.5 && pos_mm < 2.0, "{what}");
            } else {
                assert!(pos_mm < 0.4 && rot_deg < 0.25, "{what}");
            }
            let by_joints = law == GuidanceLawKind::LookThenMove;
            assert_eq!(reached == Reached::ByJointAngles, by_joints, "{what}");
        }
    }
}

/// A cell with six printed markers in the plane of the part. Each image shows other four of them, and
/// none is a point of the task.
#[test]
fn the_points_may_be_others_in_every_image() {
    let markers = [
        [-0.05, -0.02, 0.0],
        [0.0, -0.04, 0.0],
        [0.05, -0.02, 0.0],
        [0.05, 0.03, 0.0],
        [0.0, 0.04, 0.0],
        [-0.05, 0.03, 0.0],
    ];
    for law in [GuidanceLawKind::Ibvs, GuidanceLawKind::Hybrid25d] {
        let mut cell = Cell::new(guide(law, false));
        while cell.guide.goal_reached().is_none() {
            assert!(cell.step < 600, "{law:?}: {:?}", cell.error());
            let first = (cell.step / IMAGE_STEPS) as usize;
            let four: Vec<_> = (0..4).map(|i| markers[(first + i) % 6]).collect();
            cell.look(&four);
        }
        assert!(cell.error_px() < 0.5, "{law:?}: {:?}", cell.error());
    }
}

/// Three images in succession have to agree, and asking again about the same image does not count.
#[test]
fn one_good_image_is_not_the_goal() {
    let mut cell = Cell::new(guide(GuidanceLawKind::Pbvs, true));
    cell.until_reached(&corners_m());
    // The filter bridges a lost image, and the arm stays where it is. The count begins again.
    while !cell.step.is_multiple_of(IMAGE_STEPS) {
        cell.look(&corners_m());
    }
    cell.report();
    let bridged = cell.period(Some(lost(&cell.guide, cell.t_s())));
    assert_eq!(bridged.command.status, ControllerStatus::Converged);
    assert_eq!(cell.guide.goal_reached(), None);
    let mut images = 0;
    while cell.guide.goal_reached().is_none() {
        images += u32::from(cell.step.is_multiple_of(IMAGE_STEPS));
        let command = cell.look(&corners_m());
        assert_eq!(command.command.status, ControllerStatus::Converged);
    }
    assert_eq!(images, 3);
}

/// A hold is not the goal, also where the arm stood at the goal before.
#[test]
fn a_hold_or_a_stop_is_never_the_goal() {
    for law in [GuidanceLawKind::Ibvs, GuidanceLawKind::LookThenMove] {
        let mut cell = Cell::new(guide(law, false));
        cell.until_reached(&corners_m());
        // No robot state comes any more.
        let mut statuses = Vec::new();
        for _ in 0..100 {
            let command = cell.period(None);
            let is_zero = command.command.joint_vel_rad_s.iter().all(|v| *v == 0.0);
            if is_zero {
                assert_eq!(cell.guide.goal_reached(), None, "{law:?}");
            }
            statuses.push((command.command.status, command.command.stop_cause));
        }
        assert!(statuses.iter().any(|(s, _)| *s == ControllerStatus::Hold));
        let stop = (ControllerStatus::Stopped, Some(StopCause::RobotStateLost));
        assert_eq!(*statuses.last().unwrap(), stop, "{law:?}");
    }
}

#[test]
fn a_hold_says_why_the_part_was_not_measured() {
    let mut cell = Cell::new(guide(GuidanceLawKind::Ibvs, false));
    cell.look(&corners_m());
    cell.report();
    let held = cell.period(Some(lost(&cell.guide, cell.t_s())));
    assert_eq!(held.command.status, ControllerStatus::Hold);
    assert!(reason(&held).contains("a hand covers the part"), "{held:?}");
}

#[test]
fn a_wrong_setup_is_refused_at_the_start() {
    use GuidanceLawKind::{Hybrid25d, LookThenMove, Pbvs};
    let nothing = CalibrationSet::new("test", CalibrationUncertainty::default());
    let error = guide_with(nothing.clone(), control(Pbvs, false)).unwrap_err();
    assert_eq!(error.to_string(), "the calibration has no wrist camera");

    let error = guide_with(calibration(), control(LookThenMove, true)).unwrap_err();
    assert!(matches!(error, RuntimeError::InvalidSetting(_)), "{error}");

    let with_task = |task, law| {
        let assumed = AssumedCalibration::new(calibration());
        PoseReachGuide::new(robot(), assumed, task, control(law, false), 0.05)
    };
    let looks_away = PoseReachTask {
        part_se3_cam_goal: Isometry3::translation(0.0, 0.0, 0.35),
        ..task()
    };
    let error = with_task(looks_away, Pbvs).unwrap_err().to_string();
    assert!(error.contains("does not see the part"), "{error}");
    let mut with_a_pin = task();
    with_a_pin.feature_points_m[2][2] = 0.01;
    let error = with_task(with_a_pin, Hybrid25d).unwrap_err().to_string();
    assert!(error.contains("10.000 mm off the plane"), "{error}");

    let model = PartModel {
        outline_mm: Vec::new(),
        feature_points_m: corners_m(),
    };
    let assumed = AssumedCalibration::new(nothing);
    let error = PoseReachPerceiver::new(assumed, model, PartPoseConfig::default()).unwrap_err();
    assert_eq!(error.to_string(), "the calibration has no wrist camera");
}

/// A point 10 mm above the face, for example the top of a pin. The pose of a flat part would be wrong,
/// without a word. IBVS does not need the plane, and with measured distances PBVS does not either.
#[test]
fn points_off_the_plane_are_refused_where_the_part_is_taken_as_flat() {
    use GuidanceLawKind::{Hybrid25d, Ibvs, LookThenMove, Pbvs};
    let mut points_m = corners_m();
    points_m[2][2] = 0.01;
    for (law, filtered, with_depths, fits) in [
        (Pbvs, false, false, false),
        (LookThenMove, false, false, false),
        (Ibvs, true, false, false),
        (Hybrid25d, false, true, false),
        (Ibvs, false, false, true),
        (Pbvs, false, true, true),
        (Ibvs, true, true, true),
    ] {
        let mut guide = guide(law, filtered);
        let q = Q.to_vec();
        guide.push_robot_state(RobotState { t_s: 0.0, q }).unwrap();
        let mut update = seen(&guide, 0.0, &points_m);
        let pose = update.observation.assumed_world_se3_camera_at_capture;
        update
            .observation
            .payload
            .as_mut()
            .unwrap()
            .feature_depths_m = with_depths.then(|| project(&pose, &points_m).1);
        let result = guide.push_update(0.0, update);
        let what = format!("{law:?}, filter {filtered}, depths {with_depths}: {result:?}");
        assert_eq!(result.is_ok(), fits, "{what}");
        let command = guide.command(0.0).unwrap().command;
        let moves = command.status == ControllerStatus::Tracking;
        assert_eq!(moves, fits, "{what}, {command:?}");
    }
}

/// From pixels alone the pose of the part needs the table. The step that finds no command is in the
/// law, or in the filter before it, where the law does not hear of it. The time counts as a hold.
#[test]
fn errors_without_end_become_a_stop() {
    for filtered in [false, true] {
        let set = CalibrationSet::new("test", CalibrationUncertainty::default())
            .with_wrist_camera(camera());
        let guide = guide_with(set, control(GuidanceLawKind::Pbvs, filtered)).unwrap();
        let mut cell = Cell::new(guide);
        for _ in 0..60 {
            cell.report();
            let t_s = cell.t_s();
            let update = seen(&cell.guide, t_s, &corners_m());
            cell.guide.push_update(t_s, update).unwrap();
            let error = cell.guide.command(t_s).unwrap_err().to_string();
            assert!(error.contains("no table"), "{error}");
            cell.step += 1;
        }
        // With measured distances no table is needed, and only the stop keeps the arm from moving.
        cell.report();
        let mut update = seen(&cell.guide, cell.t_s(), &corners_m());
        let pose = update.observation.assumed_world_se3_camera_at_capture;
        update
            .observation
            .payload
            .as_mut()
            .unwrap()
            .feature_depths_m = Some(project(&pose, &corners_m()).1);
        let command = cell.period(Some(update));
        assert_eq!(command.command.status, ControllerStatus::Stopped);
        assert!(reason(&command).contains("no table"), "{command:?}");
    }
}

/// After a restart look-then-move looks again. The clock of the new base begins at 0.
#[test]
fn a_restart_forgets_the_look_and_the_filter() {
    for (law, filtered) in [
        (GuidanceLawKind::LookThenMove, false),
        (GuidanceLawKind::Pbvs, true),
    ] {
        let mut cell = Cell::new(guide(law, filtered));
        cell.until_reached(&corners_m());
        let q = cell.q.clone();
        cell.guide.restart();
        assert_eq!(cell.guide.goal_reached(), None);
        assert!(cell.guide.newest_observation().is_none());
        assert!(cell.guide.filtered_observation().is_none());
        cell.step = 0;
        cell.report();
        // No image yet: the goal of before does not count any more.
        let held = cell.period(None);
        assert_eq!(held.command.status, ControllerStatus::Hold, "{law:?}");
        assert_eq!(cell.q, q);
        cell.until_reached(&corners_m());
    }
}

/// The part as the camera at `world_se3_camera` sees it, with the grey values of a bright part on a
/// dark table.
fn view(world_se3_camera: &Isometry3<f64>, [cx, cy]: [f64; 2]) -> Image<u8> {
    let part_se3_camera = world_se3_part().inverse() * world_se3_camera;
    let centre = part_se3_camera.translation.vector;
    let mut data = Vec::new();
    for v in 0..240 {
        for u in 0..320 {
            // Mean of 4 x 4 rays, so that the edge has its place between the pixels.
            let mut sum = 0.0;
            for i in 0..16 {
                let at = |k: i32| f64::from(k) / 4.0 - 0.375;
                let (du, dv) = (at(i % 4), at(i / 4));
                let x = (f64::from(u) + du - cx) / 520.0;
                let y = (f64::from(v) + dv - cy) / 520.0;
                let ray = part_se3_camera * Vector3::new(x, y, 1.0);
                let p = centre - ray * (centre.z / ray.z);
                let inside = p.x.abs() < HALF_M[0] && p.y.abs() < HALF_M[1];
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

fn perceiver(set: CalibrationSet, cfg: PartPoseConfig) -> PoseReachPerceiver {
    let [x, y] = HALF_M.map(|half| half * 1e3);
    let model = PartModel {
        outline_mm: vec![[-x, -y], [x, -y], [x, y], [-x, y]],
        feature_points_m: corners_m(),
    };
    PoseReachPerceiver::new(AssumedCalibration::new(set), model, cfg).unwrap()
}

fn frame(images: PartImages<'_>) -> PoseReachFrame<'_> {
    PoseReachFrame {
        capture_time_s: 0.0,
        world_se3_camera: robot().tcp_pose(&Q),
        images,
    }
}

/// From an image to a command.
#[test]
fn the_part_is_measured_in_an_image_of_the_wrist_camera() {
    let pose = robot().tcp_pose(&Q);
    let image = view(&pose, [160.0, 120.0]);
    let perceiver = perceiver(calibration(), PartPoseConfig::default());
    let images = PartImages::Wrist(WristImages::One(&image));
    let update = perceiver.perceive(&frame(images)).unwrap();
    assert_eq!(update.observation.status, ObservationStatus::Valid);
    let points = update.observation.payload.as_ref().unwrap();
    // The rectangle looks the same after half a turn.
    let (expected, _) = project(&pose, &corners_m());
    for turn in [0, 2] {
        let off = |i: usize| {
            let ([u, v], [a, b]) = (points.observed_pixels[(i + turn) % 4], expected[i]);
            (u - a).hypot(v - b)
        };
        let worst = (0..4).map(off).fold(0.0, f64::max);
        if worst < 1.0 {
            let mut guide = guide(GuidanceLawKind::Ibvs, false);
            let q = Q.to_vec();
            guide.push_robot_state(RobotState { t_s: 0.0, q }).unwrap();
            guide.push_update(0.0, update).unwrap();
            let command = guide.command(0.0).unwrap();
            assert_eq!(command.command.status, ControllerStatus::Tracking);
            return;
        }
    }
    panic!("{:?} and not {expected:?}", points.observed_pixels);
}

/// What the image does not show is a status with a reason. What the calibration lacks, a wrong setting
/// and a wrong image are errors.
#[test]
fn only_what_the_image_does_not_show_is_a_status() {
    let image = grey();
    let one = PartImages::Wrist(WristImages::One(&image));
    let plain = perceiver(calibration(), PartPoseConfig::default());
    let update = plain.perceive(&frame(one)).unwrap();
    assert_eq!(update.observation.status, ObservationStatus::Lost);
    assert!(update.observation.payload.is_none() && update.loss.is_some());

    let no_table =
        CalibrationSet::new("test", CalibrationUncertainty::default()).with_wrist_camera(camera());
    let pair = PartImages::Wrist(WristImages::Pair {
        left: &image,
        right: &image,
        world_se3_eyes: [Isometry3::identity(); 2],
    });
    let fixed = PartImages::FixedPair {
        left: &image,
        right: &image,
    };
    for (set, images, role) in [
        (no_table, one, "table"),
        (calibration(), pair, "wrist stereo pair"),
        (calibration(), fixed, "external stereo pair"),
    ] {
        let perceiver = perceiver(set, PartPoseConfig::default());
        let error = perceiver.perceive(&frame(images)).unwrap_err();
        assert!(matches!(error, RuntimeError::MissingRole(_)), "{error}");
        assert!(error.to_string().contains(role), "{role}: {error}");
    }

    let small = Image::from_vec(32, 24, vec![60; 32 * 24]).unwrap();
    let small = PartImages::Wrist(WristImages::One(&small));
    let mut without_time = frame(one);
    without_time.capture_time_s = f64::NAN;
    let mut without_pose = frame(one);
    without_pose.world_se3_camera.translation.vector.x = f64::NAN;
    for bad in [frame(small), without_time, without_pose] {
        let error = plain.perceive(&bad).unwrap_err();
        assert!(matches!(error, RuntimeError::Frame(_)), "{error}");
    }

    let wrong = PartPoseConfig {
        rdp_eps_px: f32::NAN,
        ..PartPoseConfig::default()
    };
    let image = view(&robot().tcp_pose(&Q), [160.0, 120.0]);
    let images = PartImages::Wrist(WristImages::One(&image));
    let error = perceiver(calibration(), wrong)
        .perceive(&frame(images))
        .unwrap_err();
    assert!(matches!(error, RuntimeError::Perception(_)), "{error}");
}

/// Both pairs measure the same part, 30 mm above the table of the calibration. They give the points as
/// the wrist camera sees them, with their distances. The fixed pair hangs 0.4 m above the part.
#[test]
fn a_pair_measures_the_part_in_the_view_of_the_wrist_camera() {
    let pose = robot().tcp_pose(&Q);
    let eye = |x_m: f64| {
        let turned = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), -x_m / 0.35);
        Isometry3::from_parts(Translation3::new(x_m, 0.0, 0.0), turned)
    };
    let (left_eye, right_eye) = (eye(-0.03), eye(0.03));
    let rig = |mount: &Isometry3<f64>| {
        let camera = |parent_se3_camera| CameraCalibration {
            parent_se3_camera,
            ..camera()
        };
        StereoRigCalibration {
            left: camera(mount * left_eye),
            right: camera(mount * right_eye),
            left_se3_right: left_eye.inverse() * right_eye,
            baseline_sigma_mm: 0.05,
            vergence_sigma_deg: 0.01,
        }
    };
    let above = pose * Isometry3::translation(0.01, 0.0, -0.05);
    let mut low_table = calibration()
        .with_wrist_stereo(rig(&Isometry3::identity()))
        .with_external_stereo(rig(&above));
    low_table.world_se3_table = Some(world_se3_table() * Isometry3::translation(0.0, 0.0, -0.03));
    let perceiver = perceiver(low_table, PartPoseConfig::default());
    let (_, depths_m) = project(&pose, &corners_m());

    let eyes = [pose * left_eye, pose * right_eye];
    let fixed = [above * left_eye, above * right_eye];
    let views = [eyes, fixed].map(|pair| pair.map(|eye| view(&eye, [160.0, 120.0])));
    let wrist = PartImages::Wrist(WristImages::Pair {
        left: &views[0][0],
        right: &views[0][1],
        world_se3_eyes: eyes,
    });
    let above = PartImages::FixedPair {
        left: &views[1][0],
        right: &views[1][1],
    };
    for (name, images) in [("wrist", wrist), ("fixed", above)] {
        let update = perceiver.perceive(&frame(images)).unwrap();
        assert!(update.stereo.is_some(), "{name}: {:?}", update.loss);
        let points = update.observation.payload.unwrap();
        let measured = points.feature_depths_m.unwrap();
        let mean = |d: &[f64]| d.iter().sum::<f64>() / 4.0;
        let error_mm = 1e3 * (mean(&measured) - mean(&depths_m));
        assert!(error_mm.abs() < 1.0, "{name}: {error_mm} mm");
        assert!(points.surface_normal_cam.unwrap()[2] < -0.99, "{name}");
    }
}
