//! Part following as a host calls it: what each object does with good and with bad input.

use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::Arc;

use etendue_core::calibration::{
    CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
};
use etendue_kinematics::RobotModel;
use nalgebra::{Isometry3, Matrix6, Point3, Rotation3, Translation3, UnitQuaternion, Vector3};
use vg_control::{ObjectFollowConfig, Se3FilterConfig, Se3UpdateOutcome};
use vg_core::{
    AssumedCalibration, CalibrationSet, CalibrationUncertainty, CameraCalibration, CameraId,
    ControllerStatus, ObjectModel, ObjectSymmetry, ObservationStatus, StopCause, WorkpieceAssetId,
};
use vg_perception::{ObjectTrackerConfig, SupportPlaneHint};
use vg_runtime::{
    ArmMask, GuideCommand, HeldBox, LinkCapsule, MAX_EXTRAPOLATION_S, PartCamera, PartFollowConfig,
    PartFollowFrame, PartFollowGuide, PartFollowPerceiver, PartFollowUpdate, PartGoal, PartView,
    RobotState, RuntimeError,
};
use vision_metrology::Image;

/// A bent arm, away from the singular poses, with the wrist camera looking straight down (rad).
const Q: [f64; 6] = [0.0, -1.2, 1.4, -0.2 - FRAC_PI_2, -FRAC_PI_2, 0.0];
/// Distance of the wrist camera from the middle of the part (m).
const STANDOFF_M: f64 = 0.32;
/// Period of the control (s).
const DT_S: f64 = 0.01;
/// Size of the images (px), and the focal length of both cameras (px).
const SIZE: [u32; 2] = [640, 480];
const FOCAL_PX: f64 = 1040.0;

fn robot() -> RobotModel {
    let manifest: etendue_scene::RobotManifest =
        serde_json::from_str(include_str!("../../../assets/robots/ur5e/robot.json")).unwrap();
    let urdf = include_str!("../../../assets/robots/ur5e/robot.urdf");
    RobotModel::from_urdf_str(urdf, &manifest).unwrap()
}

fn model() -> Arc<ObjectModel> {
    ObjectModel::builtin_arc(WorkpieceAssetId::DomeFixture)
}

fn down() -> UnitQuaternion<f64> {
    UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI)
}

fn part_se3_camera() -> Isometry3<f64> {
    let over = model().center_obj_m().coords + Vector3::z() * STANDOFF_M;
    Isometry3::from_parts(over.into(), down())
}

/// The part lies under the wrist camera at [`Q`], where that is at its goal.
fn world_se3_part() -> Isometry3<f64> {
    robot().tcp_pose(&Q) * part_se3_camera().inverse()
}

fn camera(parent_se3_camera: Isometry3<f64>) -> CameraCalibration {
    let [w, h] = SIZE.map(f64::from);
    CameraCalibration {
        params: CameraParams::new(
            ProjectionParams::Pinhole,
            DistortionParams::None,
            SensorParams::Identity,
            FxFyCxCy {
                fx: FOCAL_PX,
                fy: FOCAL_PX,
                cx: w / 2.0,
                cy: h / 2.0,
            },
        ),
        resolution: SIZE,
        parent_se3_camera,
    }
}

/// The fixed camera looks at the part from 0.45 m away, 50 degrees above the support.
fn world_se3_fixed_camera() -> Isometry3<f64> {
    let middle = world_se3_part() * model().center_obj_m();
    let away = Vector3::new(0.0, -50_f64.to_radians().cos(), 50_f64.to_radians().sin());
    let (z, x) = (-away, Vector3::x());
    let axes = nalgebra::Matrix3::from_columns(&[x, z.cross(&x), z]);
    Isometry3::from_parts(
        Translation3::from(middle.coords + away * 0.45),
        UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(axes)),
    )
}

fn wrist_only() -> AssumedCalibration {
    let set = CalibrationSet::new("test", CalibrationUncertainty::default());
    AssumedCalibration::new(set.with_wrist_camera(camera(Isometry3::identity())))
}

fn fixed_only() -> AssumedCalibration {
    let set = CalibrationSet::new("test", CalibrationUncertainty::default());
    AssumedCalibration::new(set.with_external_camera(camera(world_se3_fixed_camera())))
}

fn control() -> ObjectFollowConfig {
    ObjectFollowConfig::default()
}

/// For a part that stands still while the arm hides it, as the scenarios with a fixed camera have it.
fn standing_still() -> ObjectFollowConfig {
    ObjectFollowConfig {
        max_coast_s: 60.0,
        max_dropout_s: 60.0,
        filter: Se3FilterConfig {
            accel_psd: 1e-5_f64.powi(2),
            ang_accel_psd: 1e-4_f64.powi(2),
            init_vel_sigma_m_s: 2e-4,
            init_ang_vel_sigma_rad_s: 2e-3,
            extra_pos_sigma_m: 0.0,
            extra_rot_sigma_rad: 0.0,
            ..Se3FilterConfig::default()
        },
        ..control()
    }
}

const fn watch(part_se3_camera: Isometry3<f64>) -> PartGoal {
    PartGoal::Camera { part_se3_camera }
}

/// 150 mm of tool under the flange.
fn flange_se3_tool() -> Isometry3<f64> {
    Isometry3::translation(0.0, 0.0, 0.15)
}

/// The tool ends 50 mm over the top of the part, and points down.
fn part_se3_tool() -> Isometry3<f64> {
    let top = model().bounds().1.z;
    Isometry3::from_parts(Translation3::new(0.0, 0.0, top + 0.05), down())
}

fn place(arm: Option<ArmMask>) -> PartGoal {
    PartGoal::Tool {
        flange_se3_tool: flange_se3_tool(),
        part_se3_tool: part_se3_tool(),
        arm,
    }
}

fn try_guide(
    assumed: AssumedCalibration,
    goal: PartGoal,
    control: ObjectFollowConfig,
) -> vg_runtime::Result<PartFollowGuide> {
    PartFollowGuide::new(robot(), assumed, &model(), goal, control, 0.05)
}

fn guide() -> PartFollowGuide {
    try_guide(wrist_only(), watch(part_se3_camera()), control()).unwrap()
}

/// 0.2 mm and 0.1 degrees in every direction.
fn covariance() -> Matrix6<f64> {
    let (p, r) = (0.2e-3_f64.powi(2), 0.1_f64.to_radians().powi(2));
    Matrix6::from_diagonal(&[p, p, p, r, r, r].into())
}

/// A measurement of the part at `world_se3_part`, without an error.
fn seen(t_s: f64, view: &PartView, world_se3_part: &Isometry3<f64>) -> PartFollowUpdate {
    let camera_se3_part = view.world_se3_camera.inverse() * world_se3_part;
    PartFollowUpdate::measured(t_s, view, camera_se3_part, Some(covariance()))
}

fn state(t_s: f64) -> RobotState {
    RobotState { t_s, q: Q.to_vec() }
}

/// The robot reports that it has stood at [`Q`] from `from_s` to `to_s`.
fn stand(guide: &mut PartFollowGuide, from_s: f64, to_s: f64) {
    let n = ((to_s - from_s) / DT_S).round() as u32;
    for i in 0..=n {
        guide
            .push_robot_state(state(from_s + f64::from(i) * DT_S))
            .unwrap();
    }
}

fn reason(command: &GuideCommand) -> &str {
    command.command.reason.as_deref().unwrap_or_default()
}

fn moves(command: &GuideCommand) -> bool {
    command.command.joint_vel_rad_s.iter().any(|v| *v != 0.0)
}

fn shifted(pose: &Isometry3<f64>, x_m: f64, y_m: f64) -> Isometry3<f64> {
    Translation3::new(x_m, y_m, 0.0) * pose
}

/// An arm that does what it is told, over a part that goes along y.
struct Cell {
    guide: PartFollowGuide,
    q: Vec<f64>,
    step: u32,
    dt_s: f64,
    /// Number of periods from one exposure to the next, and from an exposure to its result.
    frame_steps: u32,
    delay_steps: u32,
    speed_m_s: f64,
    /// At this time (s) the part jumps by so much along x (m).
    jump: (f64, f64),
    on_the_way: Vec<(u32, PartFollowUpdate)>,
}

impl Cell {
    fn new(guide: PartFollowGuide) -> Self {
        Self {
            guide,
            q: Q.to_vec(),
            step: 0,
            dt_s: DT_S,
            frame_steps: 3,
            delay_steps: 3,
            speed_m_s: 0.02,
            jump: (f64::INFINITY, 0.0),
            on_the_way: Vec::new(),
        }
    }

    fn t_s(&self) -> f64 {
        f64::from(self.step) * self.dt_s
    }

    fn part(&self, t_s: f64) -> Isometry3<f64> {
        let (at_s, jump_m) = self.jump;
        let x_m = if t_s >= at_s { jump_m } else { 0.0 };
        shifted(&world_se3_part(), x_m, self.speed_m_s * t_s)
    }

    fn period(&mut self) -> GuideCommand {
        let t_s = self.t_s();
        let q = self.q.clone();
        self.guide.push_robot_state(RobotState { t_s, q }).unwrap();
        if self.step.is_multiple_of(self.frame_steps) {
            let view = self.guide.view_at(t_s).unwrap().value;
            let update = seen(t_s, &view, &self.part(t_s));
            self.on_the_way.push((self.step + self.delay_steps, update));
        }
        while self
            .on_the_way
            .first()
            .is_some_and(|(at, _)| *at <= self.step)
        {
            let (_, update) = self.on_the_way.remove(0);
            self.guide.push_update(t_s, update).unwrap();
        }
        let command = self.guide.command(t_s).unwrap();
        let moved = self.q.iter_mut().zip(&command.command.joint_vel_rad_s);
        moved.for_each(|(q, v)| *q += v * self.dt_s);
        self.step += 1;
        command
    }

    fn run(&mut self, duration_s: f64) -> Vec<GuideCommand> {
        let n = (duration_s / self.dt_s).round() as u32;
        (0..n).map(|_| self.period()).collect()
    }

    /// Distance of the moved frame from its goal at the real part (mm).
    fn error_mm(&self, flange_se3_moved: &Isometry3<f64>, goal: &Isometry3<f64>) -> f64 {
        let at = robot().tcp_pose(&self.q) * flange_se3_moved;
        let to = self.part(self.t_s()) * goal;
        (at.translation.vector - to.translation.vector).norm() * 1e3
    }
}

/// With a few images per second and with very many, and the result 30 ms after the exposure.
#[test]
fn a_moving_part_is_followed_with_slow_and_with_dense_exposures() {
    for (dt_s, frame_steps) in [(0.01, 3), (0.01, 20), (0.002, 1)] {
        let mut cell = Cell::new(guide());
        (cell.dt_s, cell.frame_steps) = (dt_s, frame_steps);
        cell.delay_steps = (0.03 / dt_s).round() as u32;
        let commands = cell.run(4.0);
        let first = commands.iter().position(moves).unwrap();
        let held = commands[first..].iter().find(|c| !moves(c));
        assert!(held.is_none(), "{dt_s} s, {frame_steps}: {held:?}");
        let error_mm = cell.error_mm(&Isometry3::identity(), &part_se3_camera());
        assert!(
            error_mm < 0.3,
            "{dt_s} s, {frame_steps} steps: {error_mm} mm"
        );
    }
}

/// The calibration names the fixed camera and no other.
#[test]
fn a_tool_is_brought_to_a_part_without_a_wrist_camera() {
    let guide = try_guide(fixed_only(), place(None), control()).unwrap();
    let mut cell = Cell::new(guide);
    cell.speed_m_s = 0.0;
    assert!(cell.guide.goal_error().is_none());
    cell.run(4.0);
    let error_mm = cell.error_mm(&flange_se3_tool(), &part_se3_tool());
    assert!(error_mm < 0.1, "{error_mm} mm");
    let told = cell.guide.goal_error().unwrap();
    assert!(
        (told.pos_mm - error_mm).abs() < 0.05 && told.unseen_s < 0.1,
        "{told:?}"
    );
}

/// A cell with the fixed camera and the settings for a part that stands still. The result of an image
/// takes 30 ms.
fn still_cell(images_per_s: u32) -> Cell {
    let guide = try_guide(fixed_only(), place(None), standing_still()).unwrap();
    let mut cell = Cell::new(guide);
    let dt_s = (1.0 / f64::from(images_per_s)).min(DT_S);
    (cell.dt_s, cell.speed_m_s) = (dt_s, 0.0);
    cell.frame_steps = (1.0 / (f64::from(images_per_s) * dt_s)).round() as u32;
    cell.delay_steps = (0.03 / dt_s).round() as u32;
    cell
}

/// The settings say that the part stands still, and it lies on a belt. Every image shows it. The arm must
/// not move to a place that the part has left: it holds, says why, and stops.
#[test]
fn a_part_that_moves_against_the_settings_does_not_leave_the_arm_behind() {
    let mut left_behind = Vec::new();
    for (speed_mm_s, images_per_s) in [
        (20.0, 15),
        (20.0, 100),
        (20.0, 500),
        (60.0, 15),
        (60.0, 100),
        (60.0, 500),
    ] {
        let case = format!("{speed_mm_s} mm/s, {images_per_s} images/s");
        let mut cell = still_cell(images_per_s);
        cell.speed_m_s = speed_mm_s * 1e-3;
        let (mut worst_mm, mut last) = (0.0_f64, None);
        for _ in 0..(9.0 / cell.dt_s).round() as u32 {
            let t_s = cell.t_s();
            let command = cell.period();
            if let Some(estimate) = &cell.guide.last_step().estimate
                && moves(&command)
            {
                let (is, by) = (cell.part(t_s), estimate.world_se3_object);
                let off_m = (is.translation.vector - by.translation.vector).norm();
                worst_mm = worst_mm.max(off_m * 1e3);
            }
            last = Some(command);
        }
        let last = last.unwrap();
        let stopped = last.command.status == ControllerStatus::Stopped;
        assert_eq!(stopped, !moves(&last), "{case}");
        assert!(
            !stopped || reason(&last).contains("the part is seen, but"),
            "{case}"
        );
        // The way of the part in 30 ms and five images, or in 30 ms and 100 ms.
        let limit_mm = speed_mm_s * (0.03 + (5.0 / f64::from(images_per_s)).max(0.1));
        if worst_mm > limit_mm {
            left_behind.push(format!("{case}: {worst_mm:.1} mm"));
        }
    }
    assert!(left_behind.is_empty(), "{left_behind:?}");
}

/// The part is moved once and then lies still. The arm goes there, and does not stop.
#[test]
fn a_part_that_was_moved_once_is_found_again() {
    for (jump_mm, images_per_s) in [10.0, 50.0]
        .into_iter()
        .flat_map(|jump| [15, 100, 500].map(|rate| (jump, rate)))
    {
        let mut cell = still_cell(images_per_s);
        cell.jump = (2.0, jump_mm * 1e-3);
        cell.run(6.0);
        let error_mm = cell.error_mm(&flange_se3_tool(), &part_se3_tool());
        let case = format!("{jump_mm} mm, {images_per_s} images/s");
        assert!(error_mm < 0.3, "{case}: {error_mm} mm");
    }
}

#[test]
fn a_missing_camera_is_named_and_the_other_one_is_not_asked_for() {
    let role = |made: vg_runtime::Result<PartFollowGuide>| match made {
        Err(RuntimeError::MissingRole(role)) => role.to_string(),
        other => panic!("{other:?}"),
    };
    let watching = try_guide(fixed_only(), watch(part_se3_camera()), control());
    assert!(role(watching).contains("wrist camera"));
    let placing = try_guide(wrist_only(), place(None), control());
    assert!(role(placing).contains("external camera"));
    for (assumed, camera) in [
        (fixed_only(), PartCamera::Wrist),
        (wrist_only(), PartCamera::Fixed),
    ] {
        let made = PartFollowPerceiver::new(&assumed, model(), perception(camera));
        assert!(
            matches!(made, Err(RuntimeError::MissingRole(_))),
            "{made:?}"
        );
    }
}

/// The first joint turns at 0.5 rad/s, and the robot reports every 20 ms.
#[test]
fn the_tool_and_the_arm_are_those_of_the_exposure() {
    let at = |t_s: f64| {
        let mut q = Q.to_vec();
        q[0] += 0.5 * t_s;
        q
    };
    let arm = arm_mask();
    let mut guide = try_guide(fixed_only(), place(Some(arm)), control()).unwrap();
    for i in 0..=10 {
        let t_s = f64::from(i) * 0.02;
        guide
            .push_robot_state(RobotState { t_s, q: at(t_s) })
            .unwrap();
    }
    let world_se3_camera = world_se3_fixed_camera();
    for (t_s, extrapolated_s, gap_s) in [(0.1, 0.0, 0.0), (0.11, 0.0, 0.02), (0.3, 0.1, 0.0)] {
        let pose = guide.tool_pose_at(t_s).unwrap();
        let expected = robot().tcp_pose(&at(t_s)) * flange_se3_tool();
        let off = (pose.value.inverse() * expected).translation.vector.norm();
        assert!(off < 1e-9, "{t_s} s: {off} m");
        let view = guide.view_at(t_s).unwrap();
        for [extrapolated, gap] in [
            [pose.extrapolated_s, pose.gap_s],
            [view.extrapolated_s, view.gap_s],
        ] {
            assert!((extrapolated - extrapolated_s).abs() < 1e-12 && (gap - gap_s).abs() < 1e-12);
        }
        assert_eq!(view.value.world_se3_camera, world_se3_camera);
        let mask = view.value.arm.unwrap();
        let held = world_se3_camera * mask.occluders.boxes[0].frame_se3_box;
        let expected = robot().tcp_pose(&at(t_s)) * held_box().flange_se3_box;
        let off = (held.inverse() * expected).translation.vector.norm();
        assert!(off < 1e-9, "{t_s} s: {off} m");
    }
    // The same limits as for a pose of the wrist camera.
    for t_s in [-0.01, 0.2 + MAX_EXTRAPOLATION_S + 0.01, f64::NAN] {
        assert!(matches!(
            guide.view_at(t_s),
            Err(RuntimeError::RobotState(_))
        ));
        assert!(matches!(
            guide.tool_pose_at(t_s),
            Err(RuntimeError::RobotState(_))
        ));
    }
    guide
        .push_robot_state(RobotState {
            t_s: 0.5,
            q: at(0.5),
        })
        .unwrap();
    let why = guide.view_at(0.4).unwrap_err().to_string();
    assert!(why.contains("300.0 ms"), "{why}");
}

fn held_box() -> HeldBox {
    HeldBox {
        half_extents_m: [0.08, 0.08, 0.003],
        flange_se3_box: Isometry3::translation(0.0, 0.0, 0.15),
    }
}

fn arm_mask() -> ArmMask {
    ArmMask {
        capsules: vec![LinkCapsule {
            from_link: "forearm_link".to_owned(),
            to_link: "wrist_1_link".to_owned(),
            radius_m: 0.05,
        }],
        held: Some(held_box()),
        margin_m: 0.005,
        margin_px: 24.0,
        min_visible_fraction: 0.4,
    }
}

fn is_refused<T: std::fmt::Debug>(made: vg_runtime::Result<T>, says: &str) {
    match made {
        Err(RuntimeError::InvalidSetting(why)) => assert!(why.contains(says), "{says}: {why}"),
        other => panic!("{says}: {other:?}"),
    }
}

#[test]
fn a_goal_that_nobody_can_have_meant_is_refused() {
    let good = part_se3_camera();
    let moved = |change: &dyn Fn(&mut Isometry3<f64>)| {
        let mut pose = good;
        change(&mut pose);
        watch(pose)
    };
    let watching = [
        (moved(&|p| p.translation.vector *= 1000.0), "in metres"),
        (moved(&|p| p.translation.x = f64::NAN), "not finite"),
        (moved(&|p| p.translation.z = -0.3), "below the underside"),
        // The camera looks up, and beside the part.
        (moved(&|p| p.rotation = UnitQuaternion::identity()), "see"),
        (moved(&|p| p.translation.x += 0.3), "see"),
    ];
    for (goal, says) in watching {
        is_refused(try_guide(wrist_only(), goal, control()), says);
    }

    let tool = |flange_se3_tool, part_se3_tool| PartGoal::Tool {
        flange_se3_tool,
        part_se3_tool,
        arm: None,
    };
    let in_mm = |mut pose: Isometry3<f64>| {
        pose.translation.vector *= 1000.0;
        pose
    };
    let mut up = part_se3_tool();
    up.rotation = UnitQuaternion::identity();
    let under = Translation3::new(0.0, 0.0, -0.2) * part_se3_tool();
    let (flange, goal) = (flange_se3_tool(), part_se3_tool());
    for (goal, says) in [
        (tool(in_mm(flange), goal), "tool in the flange"),
        (tool(flange, in_mm(goal)), "goal of the tool"),
        (tool(flange, under), "goal of the tool is"),
        // The tool points up, so the arm would come through the table.
        (tool(flange, up), "the flange would be"),
    ] {
        is_refused(try_guide(fixed_only(), goal, control()), says);
    }
}

#[test]
fn a_shape_of_the_arm_that_is_none_is_refused() {
    let with = |change: &dyn Fn(&mut ArmMask)| {
        let mut arm = arm_mask();
        change(&mut arm);
        try_guide(fixed_only(), place(Some(arm)), control())
    };
    with(&|_| ()).unwrap();
    is_refused(
        with(&|a| a.capsules[0].to_link = "hand".to_owned()),
        "no link `hand`",
    );
    is_refused(with(&|a| a.capsules[0].radius_m = 50.0), "radius_m");
    is_refused(with(&|a| a.capsules[0].radius_m = f64::NAN), "radius_m");
    is_refused(
        with(&|a| a.held.as_mut().unwrap().half_extents_m[1] = 80.0),
        "half_extents_m",
    );
    is_refused(
        with(&|a| a.held.as_mut().unwrap().flange_se3_box.translation.z = f64::NAN),
        "held",
    );
    is_refused(with(&|a| a.margin_m = f64::NAN), "margin_m");
    is_refused(with(&|a| a.margin_px = f64::INFINITY), "margin_px");
    is_refused(
        with(&|a| a.min_visible_fraction = 40.0),
        "min_visible_fraction",
    );
    is_refused(
        with(&|a| (a.capsules, a.held) = (Vec::new(), None)),
        "no body",
    );
}

#[test]
fn a_setting_that_switches_a_guard_off_is_refused() {
    type Change = fn(&mut ObjectFollowConfig);
    let changes: [(&str, Change); 14] = [
        ("max_coast_s", |c| c.max_coast_s = f64::NAN),
        ("max_coast_s", |c| c.max_coast_s = 30.0),
        ("max_dropout_s", |c| c.max_dropout_s = f64::INFINITY),
        ("max_dropout_s", |c| c.max_dropout_s = 30.0),
        ("gain_pos", |c| c.gain_pos = -1.0),
        ("gain_rot", |c| c.gain_rot = f64::NAN),
        ("lookahead_s", |c| c.lookahead_s = 5.0),
        ("degraded_cov_inflation", |c| c.degraded_cov_inflation = 0.0),
        ("nis_gate", |c| c.filter.nis_gate = f64::NAN),
        ("nis_gate", |c| c.filter.nis_gate = f64::INFINITY),
        ("reinit_after_rejects", |c| {
            c.filter.reinit_after_rejects = 1;
        }),
        ("accel_psd", |c| c.filter.accel_psd = f64::NAN),
        ("fallback_depth_m", |c| c.fov.fallback_depth_m = 0.0),
        ("max_linear_speed_m_s", |c| {
            c.dls.max_linear_speed_m_s = f64::NAN;
        }),
    ];
    for (name, change) in changes {
        let mut control = control();
        change(&mut control);
        is_refused(
            try_guide(wrist_only(), watch(part_se3_camera()), control),
            name,
        );
    }
    // The arm may hide a part that it goes to, so a fixed camera may take longer.
    try_guide(fixed_only(), place(None), standing_still()).unwrap();
    for validity_s in [0.0, 2.0, f64::NAN] {
        let goal = watch(part_se3_camera());
        let made =
            PartFollowGuide::new(robot(), wrist_only(), &model(), goal, control(), validity_s);
        is_refused(made, "valid for");
    }
}

/// While the part is hidden the arm goes by the prediction. For more than a second that is good only for a
/// part of which the filter knows that it stands still: the prediction may be 20 mm off (one sigma).
#[test]
fn a_part_that_may_move_cannot_be_hidden_for_long() {
    type Change = fn(&mut ObjectFollowConfig);
    let made = |change: Change| {
        let mut control = standing_still();
        change(&mut control);
        try_guide(fixed_only(), place(None), control)
    };
    let refused: [Change; 4] = [
        |c| c.filter = Se3FilterConfig::default(),
        // 0.05 m/s for 1.01 s.
        |c| (c.max_coast_s, c.filter) = (1.01, Se3FilterConfig::default()),
        // 20.4 mm after 60 s.
        |c| c.filter.init_vel_sigma_m_s = 3.4e-4,
        // 26.8 mm after 60 s.
        |c| c.filter.accel_psd = 1e-4_f64.powi(2),
    ];
    for change in refused {
        is_refused(made(change), "max_coast_s");
    }
    let taken: [Change; 3] = [
        |c| (c.max_coast_s, c.filter) = (1.0, Se3FilterConfig::default()),
        // 19.8 mm after 60 s.
        |c| {
            (c.filter.init_vel_sigma_m_s, c.filter.accel_psd) = (3.3e-4, 0.0);
        },
        |_| (),
    ];
    for change in taken {
        made(change).unwrap();
    }
}

fn area(camera: PartCamera) -> SupportPlaneHint {
    let part = world_se3_part().translation;
    SupportPlaneHint {
        world_z_m: part.z,
        search_center_m: [part.x, part.y],
        search_half_extent_m: match camera {
            PartCamera::Wrist => [0.012; 2],
            PartCamera::Fixed => [0.02; 2],
        },
        axes_yaw_rad: 0.0,
    }
}

fn perception(camera: PartCamera) -> PartFollowConfig {
    PartFollowConfig {
        camera,
        search: area(camera),
        tracker: ObjectTrackerConfig::default(),
        redetect_after_lost: 3,
    }
}

fn perceiver() -> PartFollowPerceiver {
    PartFollowPerceiver::new(&wrist_only(), model(), perception(PartCamera::Wrist)).unwrap()
}

#[test]
fn a_perceiver_refuses_what_its_checks_cannot_work_with() {
    type Change = fn(&mut PartFollowConfig);
    let changes: [(&str, Change); 15] = [
        ("search_center_m", |c| c.search.search_center_m[0] = 450.0),
        ("search_center_m", |c| {
            c.search.search_center_m[1] = f64::NAN;
        }),
        ("world_z_m", |c| c.search.world_z_m = 40.0),
        ("search_half_extent_m", |c| {
            c.search.search_half_extent_m[0] = 40.0;
        }),
        ("search_half_extent_m", |c| {
            c.search.search_half_extent_m[1] = 0.0;
        }),
        ("axes_yaw_rad", |c| c.search.axes_yaw_rad = f64::NAN),
        ("detect_step_m", |c| c.tracker.detect_step_m = 0.0),
        ("positions", |c| c.tracker.detect_step_m = 1e-5),
        ("detect_yaw_steps", |c| c.tracker.detect_yaw_steps = 0),
        ("min_choice_log10_odds", |c| {
            c.tracker.min_choice_log10_odds = f64::NAN;
        }),
        ("lost_inlier_ratio", |c| {
            c.tracker.lost_inlier_ratio = f64::NAN;
        }),
        ("lost_in_view_ratio", |c| {
            c.tracker.lost_in_view_ratio = f64::NAN;
        }),
        ("degraded_residual_px", |c| {
            c.tracker.degraded_residual_px = f64::INFINITY;
        }),
        ("min_samples", |c| c.tracker.min_samples = 0),
        ("covariance_scale", |c| c.tracker.covariance_scale = 0.0),
    ];
    for (name, change) in changes {
        let mut cfg = perception(PartCamera::Wrist);
        change(&mut cfg);
        let made = PartFollowPerceiver::new(&wrist_only(), model(), cfg);
        is_refused(made, name);
    }
    let mut beside = perception(PartCamera::Fixed);
    beside.search.search_center_m[0] += 0.5;
    let made = PartFollowPerceiver::new(&fixed_only(), model(), beside);
    is_refused(made, "does not see");
}

/// Everything about the track after the guide got good views until `1.0 s`.
fn tracking() -> PartFollowGuide {
    let mut guide = guide();
    for i in 0..=100_u32 {
        let t_s = f64::from(i) * DT_S;
        guide.push_robot_state(state(t_s)).unwrap();
        if i.is_multiple_of(5) {
            let view = guide.view_at(t_s).unwrap().value;
            guide
                .push_update(t_s, seen(t_s, &view, &world_se3_part()))
                .unwrap();
        }
        guide.command(t_s).unwrap();
    }
    guide
}

/// Where the guide has the part beside its place (mm).
fn off_mm(guide: &PartFollowGuide) -> f64 {
    let part = guide.last_step().estimate.unwrap().world_se3_object;
    (part.translation.vector - world_se3_part().translation.vector).norm() * 1e3
}

/// The view after the good ones puts the part 20 mm aside. It comes once, or ten times.
#[test]
fn one_wrong_view_does_not_move_the_arm_aside() {
    for times in [1, 10] {
        let mut guide = tracking();
        let wrong_s = 1.01;
        guide.push_robot_state(state(wrong_s)).unwrap();
        let view = guide.view_at(wrong_s).unwrap().value;
        let wrong = seen(wrong_s, &view, &shifted(&world_se3_part(), 0.02, 0.0));
        for i in 0..times {
            let t_s = wrong_s + f64::from(i) * DT_S;
            guide.push_robot_state(state(t_s)).unwrap();
            guide.push_update(t_s, wrong.clone()).unwrap();
            guide.command(t_s).unwrap();
            assert!(off_mm(&guide) < 0.1, "{} mm", off_mm(&guide));
            let update = guide.last_step().update;
            assert!(matches!(update, Some(Se3UpdateOutcome::Rejected { .. })) == (i == 0));
        }
    }
}

/// Three views in 100 ms put the part 30 mm to one side, to the other and back. No place follows from
/// them, so the arm holds and says so. The next view fits again, and the arm goes on.
#[test]
fn views_that_contradict_each_other_hold_the_arm_until_one_fits() {
    let mut guide = tracking();
    for (i, x_m) in [0.03, -0.03, 0.03, 0.0].into_iter().enumerate() {
        let t_s = 1.05 + 0.05 * i as f64;
        guide.push_robot_state(state(t_s)).unwrap();
        let view = guide.view_at(t_s).unwrap().value;
        let update = seen(t_s, &view, &shifted(&world_se3_part(), x_m, 0.0));
        guide.push_update(t_s, update).unwrap();
        let command = guide.command(t_s).unwrap();
        let held = command.command.status == ControllerStatus::Hold;
        assert_eq!(held, i == 2, "view {i}: {command:?}");
        assert_eq!(reason(&command).contains("seen, but 30 mm"), held);
        assert_eq!(guide.goal_error().is_none(), held);
    }
}

#[test]
fn an_old_image_does_not_win_over_a_new_one() {
    let mut guide = tracking();
    let before = guide.newest_observation().unwrap().seq;
    let view = guide.view_at(0.98).unwrap().value;
    let old = seen(0.98, &view, &shifted(&world_se3_part(), 0.02, 0.0));
    let why = guide.push_update(1.0, old).unwrap_err();
    assert!(
        matches!(&why, RuntimeError::Frame(why) if why.contains("20.0 ms older")),
        "{why}"
    );
    assert_eq!(guide.newest_observation().unwrap().seq, before);
}

#[test]
fn an_exposure_from_the_future_never_moves_the_arm() {
    let mut guide = guide();
    stand(&mut guide, 0.0, 0.1);
    let view = guide.view_at(0.2).unwrap().value;
    let ahead = seen(0.2, &view, &shifted(&world_se3_part(), 0.01, 0.0));
    for i in 10..30 {
        let t_s = f64::from(i) * DT_S;
        guide.push_robot_state(state(t_s)).unwrap();
        guide.push_update(t_s, ahead.clone()).unwrap();
        let command = guide.command(t_s).unwrap();
        assert!(!moves(&command) && reason(&command).contains("ahead"));
    }
}

/// The states stop, come 200 ms late, or go back in time.
#[test]
fn without_a_current_robot_state_the_arm_holds_and_then_stops() {
    type Report = fn(f64) -> Option<f64>;
    let faults: [(Report, StopCause); 3] = [
        (|_| None, StopCause::RobotStateLost),
        (
            |t_s| (t_s > 1.21).then_some(t_s - 0.2),
            StopCause::RobotStateLost,
        ),
        (|t_s| Some(t_s - 0.5), StopCause::ClockFault),
    ];
    for (report, cause) in faults {
        let mut guide = tracking();
        let mut last = None;
        for i in 101..=300 {
            let t_s = f64::from(i) * DT_S;
            if let Some(stamp_s) = report(t_s) {
                let _ = guide.push_robot_state(state(stamp_s));
            }
            let command = guide.command(t_s).unwrap();
            if t_s > 1.0 + MAX_EXTRAPOLATION_S + 1e-6 {
                assert!(!moves(&command), "{t_s} s: {command:?}");
                assert!(guide.goal_error().is_none(), "nothing is known of the goal");
            }
            last = Some(command.command);
        }
        let last = last.unwrap();
        assert_eq!(last.status, ControllerStatus::Stopped);
        assert_eq!(last.stop_cause, Some(cause), "{:?}", last.reason);
    }
}

/// Images without the part, with what the host says of them.
#[test]
fn a_lost_part_ends_in_a_hold_and_then_in_a_stop_with_the_reason() {
    let mut guide = tracking();
    let mut held = None;
    let mut stopped = None;
    for i in 101..=260_u32 {
        let t_s = f64::from(i) * DT_S;
        guide.push_robot_state(state(t_s)).unwrap();
        let view = guide.view_at(t_s).unwrap().value;
        let status = ObservationStatus::Lost;
        let why = "the light is off".to_owned();
        let lost = PartFollowUpdate::not_measured(t_s, &view, status, why);
        guide.push_update(t_s, lost).unwrap();
        let command = guide.command(t_s).unwrap();
        match command.command.status {
            ControllerStatus::Hold => held.get_or_insert((i, command)),
            ControllerStatus::Stopped => stopped.get_or_insert((i, command)),
            _ => continue,
        };
    }
    let ((held_at, held), (stopped_at, stop)) = (held.unwrap(), stopped.unwrap());
    // 0.3 s and 1 s after the last view.
    assert!((130..=132).contains(&held_at), "{held_at}");
    assert!((200..=202).contains(&stopped_at), "{stopped_at}");
    assert_eq!(stop.command.stop_cause, Some(StopCause::ObservationLost));
    assert!(reason(&held).contains("the light is off"));
    assert!(reason(&stop).contains("the light is off"));
}

#[test]
fn a_control_time_that_is_not_a_time_gives_no_command_and_ends_in_a_stop() {
    let mut guide = tracking();
    assert!(matches!(
        guide.command(f64::NAN),
        Err(RuntimeError::ControlTime(_))
    ));
    let commands: Vec<_> = (101..=230)
        .map(|i| {
            let t_s = f64::from(i) * DT_S;
            guide.push_robot_state(state(t_s)).unwrap();
            guide.command(t_s).unwrap()
        })
        .collect();
    assert!(!commands.iter().any(moves));
    let last = &commands.last().unwrap().command;
    assert_eq!(last.stop_cause, Some(StopCause::ClockFault));
}

/// A new time base begins with every restart. The guide must be as careful as at its first start.
#[test]
fn a_restart_ends_the_stop_and_every_check_applies_again() {
    let mut guide = tracking();
    for i in 101..=300 {
        let _ = guide.command(f64::from(i) * DT_S).unwrap();
    }
    stand(&mut guide, 1.01, 3.0);
    let stopped = guide.command(3.01).unwrap();
    assert_eq!(stopped.command.status, ControllerStatus::Stopped);

    guide.restart();
    assert!(guide.newest_observation().is_none());
    let none = guide.command(0.0).unwrap();
    assert!(reason(&none).contains("no robot state"), "{none:?}");
    stand(&mut guide, 0.0, 0.05);
    let waiting = guide.command(0.05).unwrap();
    assert!(!moves(&waiting) && reason(&waiting).contains("acquiring"));
    assert!(guide.view_at(0.05).unwrap().value.expected.is_none());

    // Five good views, and then a wrong one.
    for i in 6..=11 {
        let t_s = f64::from(i) * DT_S;
        guide.push_robot_state(state(t_s)).unwrap();
        let view = guide.view_at(t_s).unwrap().value;
        let aside_m = if i == 11 { 0.02 } else { 0.0 };
        let update = seen(t_s, &view, &shifted(&world_se3_part(), aside_m, 0.0));
        guide.push_update(t_s, update).unwrap();
        guide.command(t_s).unwrap();
    }
    assert!(off_mm(&guide) < 0.1, "{} mm", off_mm(&guide));

    // A part far away from the arm, as with a wrong calibration.
    guide.restart();
    stand(&mut guide, 0.0, 0.05);
    let view = guide.view_at(0.05).unwrap().value;
    let far = view.world_se3_camera * Isometry3::translation(0.0, 0.0, 3.0);
    guide.push_update(0.05, seen(0.05, &view, &far)).unwrap();
    let command = guide.command(0.05).unwrap();
    assert!(!moves(&command) && reason(&command).contains("away from the goal"));
}

/// The next part lies 30 mm beside the last one. The update with the new number may be any one.
#[test]
fn a_new_track_does_not_go_on_with_the_old_part() {
    let mut guide = tracking();
    guide.push_robot_state(state(1.01)).unwrap();
    let view = guide.view_at(1.01).unwrap().value;
    let next = shifted(&world_se3_part(), 0.03, 0.0);
    let mut update = seen(1.01, &view, &next);
    update.track = 7;
    guide.push_update(1.01, update).unwrap();
    guide.command(1.01).unwrap();
    assert_eq!(
        guide.last_step().update,
        Some(Se3UpdateOutcome::Initialized)
    );
    assert!((off_mm(&guide) - 30.0).abs() < 0.1);
    // Long after the first command: the wait for the new track has its own time.
    let view = guide.view_at(1.01).unwrap().value;
    assert_eq!(view.expected.unwrap().track, 7);
    stand(&mut guide, 1.02, 1.05);
    let mut lost = PartFollowUpdate::not_measured(
        1.05,
        &view,
        ObservationStatus::Lost,
        "not there".to_owned(),
    );
    lost.track = 8;
    guide.push_update(1.05, lost).unwrap();
    let command = guide.command(1.05).unwrap();
    assert_eq!(
        command.command.status,
        ControllerStatus::Hold,
        "{command:?}"
    );
    assert!(guide.view_at(1.05).unwrap().value.expected.is_none());
}

/// The turn of a round part cannot be measured, so its pose has no covariance. The arm must not move on
/// the turn that the image seems to show.
#[test]
fn a_pose_whose_turn_is_not_measured_does_not_move_the_arm() {
    let mut guide = guide();
    let mut last = None;
    for i in 0..=102 {
        let t_s = f64::from(i) * DT_S;
        guide.push_robot_state(state(t_s)).unwrap();
        let view = guide.view_at(t_s).unwrap().value;
        let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 0.3 * f64::from(i));
        let camera_se3_part = view.world_se3_camera.inverse() * world_se3_part() * turn;
        let update = PartFollowUpdate::measured(t_s, &view, camera_se3_part, None);
        guide.push_update(t_s, update).unwrap();
        let command = guide.command(t_s).unwrap();
        assert!(!moves(&command));
        assert!(
            reason(&command).contains("does not fix the pose"),
            "{command:?}"
        );
        last = Some(command.command.status);
    }
    assert_eq!(last, Some(ControllerStatus::Stopped));
}

/// A part that is the same after every sixth of a turn. Each view may give another of the six poses.
#[test]
fn equal_poses_of_a_symmetric_part_do_not_turn_the_arm() {
    let mut model = ObjectModel::builtin(WorkpieceAssetId::BeadSnowflake).clone();
    model.symmetry = ObjectSymmetry::Cyclic { n: 6 };
    let copies = model.symmetry_transforms();
    assert_eq!(copies.len(), 6);
    let over = model.center_obj_m().coords + Vector3::z() * STANDOFF_M;
    let goal = Isometry3::from_parts(over.into(), down());
    let mut guide =
        PartFollowGuide::new(robot(), wrist_only(), &model, watch(goal), control(), 0.05).unwrap();
    let part = robot().tcp_pose(&Q) * goal.inverse();
    for i in 0..60_usize {
        let t_s = i as f64 * DT_S;
        guide.push_robot_state(state(t_s)).unwrap();
        let view = guide.view_at(t_s).unwrap().value;
        let update = seen(t_s, &view, &(part * copies[(5 * i + 2) % 6]));
        guide.push_update(t_s, update).unwrap();
        guide.command(t_s).unwrap();
        let error = guide.goal_error().unwrap();
        assert!(
            error.rot_deg < 0.01 && error.pos_mm < 0.01,
            "{i}: {error:?}"
        );
    }
}

#[test]
fn an_update_that_does_not_fit_is_refused() {
    let mut guide = tracking();
    let view = guide.view_at(1.0).unwrap().value;
    let before = guide.newest_observation().unwrap().seq;
    type Change = fn(&mut PartFollowUpdate);
    let changes: [(&str, Change); 9] = [
        ("time stamp", |u| u.observation.capture_time_s = f64::NAN),
        ("camera External", |u| {
            u.observation.camera_id = CameraId::External;
        }),
        ("pose of the camera", |u| {
            let camera = &mut u.observation.assumed_world_se3_camera_at_capture;
            camera.translation.x = f64::NAN;
        }),
        ("without a pose", |u| u.observation.payload = None),
        ("the guide follows", |u| {
            let other = WorkpieceAssetId::TurnedHousing.into();
            u.observation.payload.as_mut().unwrap().object_id = other;
        }),
        ("pose of the part", |u| {
            let seen = u.observation.payload.as_mut().unwrap();
            seen.camera_se3_object.translation.y = f64::INFINITY;
        }),
        ("behind the camera", |u| {
            let seen = u.observation.payload.as_mut().unwrap();
            seen.camera_se3_object.translation.z = -0.3;
        }),
        ("covariance", |u| {
            let seen = u.observation.payload.as_mut().unwrap();
            seen.covariance.as_mut().unwrap()[(2, 2)] = -1e-8;
        }),
        ("covariance", |u| {
            let seen = u.observation.payload.as_mut().unwrap();
            seen.covariance.as_mut().unwrap()[(2, 3)] = f64::NAN;
        }),
    ];
    for (says, change) in changes {
        let mut update = seen(1.0, &view, &world_se3_part());
        change(&mut update);
        let why = guide.push_update(1.0, update).unwrap_err();
        assert!(
            matches!(&why, RuntimeError::Frame(why) if why.contains(says)),
            "{says}: {why}"
        );
    }
    let good = seen(1.0, &view, &world_se3_part());
    assert!(guide.push_update(f64::NAN, good).is_err());
    assert_eq!(guide.newest_observation().unwrap().seq, before);

    // The fixed camera was moved, and only one of the two programs knows it.
    let mut guide = try_guide(fixed_only(), place(None), control()).unwrap();
    stand(&mut guide, 0.0, 0.05);
    let mut view = guide.view_at(0.05).unwrap().value;
    view.world_se3_camera.translation.x += 0.01;
    let moved = seen(0.05, &view, &world_se3_part());
    let why = guide.push_update(0.05, moved).unwrap_err().to_string();
    assert!(why.contains("calibration"), "{why}");
}

/// The part as a camera at `world_se3_camera` sees it, lit from above, with four rays per pixel. The
/// surface under it is dark.
fn image_of(world_se3_part: &Isometry3<f64>, world_se3_camera: &Isometry3<f64>) -> Image<u8> {
    const RAYS: usize = 2;
    let model = model();
    let [w, h] = SIZE.map(|n| n as usize * RAYS);
    let scale = RAYS as f64;
    let camera_se3_part = world_se3_camera.inverse() * world_se3_part;
    let light = Vector3::new(0.25, 0.35, 1.0).normalize();
    let mut near = vec![f64::INFINITY; w * h];
    let mut shade = vec![35.0; w * h];
    for triangle in &model.triangles {
        let part = triangle.map(|i| model.positions_obj_m[i as usize]);
        let normal = (part[1] - part[0]).cross(&(part[2] - part[0]));
        let Some(normal) = normal.try_normalize(1e-15) else {
            continue;
        };
        let brightness = 60.0 + 170.0 * normal.dot(&light).max(0.0);
        let p = part.map(|p| camera_se3_part * Point3::from(p));
        // A ray hits column u where x / z = (u - cx) / f.
        let [cx, cy] = SIZE.map(|n| f64::from(n) / 2.0);
        let px = p.map(|p| {
            let u = (FOCAL_PX * p.x / p.z + cx + 0.5) * scale - 0.5;
            let v = (FOCAL_PX * p.y / p.z + cy + 0.5) * scale - 0.5;
            [u, v]
        });
        let area = (px[1][0] - px[0][0]) * (px[2][1] - px[0][1])
            - (px[1][1] - px[0][1]) * (px[2][0] - px[0][0]);
        if area.abs() < 1e-12 {
            continue;
        }
        let range = |axis: usize, n: usize| {
            let values = px.map(|p| p[axis]);
            let lo = values.iter().copied().fold(f64::INFINITY, f64::min);
            let hi = values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let last = (hi.floor() + 1.0).clamp(0.0, n as f64) as usize;
            lo.ceil().max(0.0) as usize..last
        };
        for v in range(1, h) {
            for u in range(0, w) {
                let at = [u as f64, v as f64];
                let edge = |a: [f64; 2], b: [f64; 2]| {
                    ((b[0] - a[0]) * (at[1] - a[1]) - (b[1] - a[1]) * (at[0] - a[0])) / area
                };
                let share = [edge(px[1], px[2]), edge(px[2], px[0]), edge(px[0], px[1])];
                if share.iter().any(|s| *s < 0.0) {
                    continue;
                }
                let depth = 1.0 / share.iter().zip(&p).map(|(s, p)| s / p.z).sum::<f64>();
                if depth < near[v * w + u] {
                    near[v * w + u] = depth;
                    shade[v * w + u] = brightness;
                }
            }
        }
    }
    let [columns, rows] = SIZE.map(|n| n as usize);
    Image::from_fn(columns, rows, |u, v| {
        let rays = (0..RAYS).flat_map(|dv| (0..RAYS).map(move |du| (du, dv)));
        let sum: f64 = rays
            .map(|(du, dv)| shade[(v * RAYS + dv) * w + u * RAYS + du])
            .sum();
        (sum / (RAYS * RAYS) as f64).round() as u8
    })
}

fn frame<'a>(t_s: f64, view: &'a PartView, image: &'a Image<u8>) -> PartFollowFrame<'a> {
    PartFollowFrame {
        capture_time_s: t_s,
        view,
        image,
    }
}

/// The part lies 6 mm aside of the place that the host gave. The first image is searched, and those
/// after it are tracked from where the guide expects the part, until three in a row do not show it.
#[test]
fn images_lead_to_commands() {
    let part = shifted(&world_se3_part(), 0.005, -0.003);
    let (mut guide, mut perceiver) = (guide(), perceiver());
    let empty = Image::from_fn(SIZE[0] as usize, SIZE[1] as usize, |_, _| 35);
    let world_se3_camera = robot().tcp_pose(&Q);
    let image = image_of(&part, &world_se3_camera);
    let mut searched = Vec::new();
    for i in 0..9_u32 {
        let t_s = f64::from(i) * 0.03;
        guide.push_robot_state(state(t_s)).unwrap();
        let view = guide.view_at(t_s).unwrap().value;
        let shown = if (3..7).contains(&i) { &empty } else { &image };
        let update = perceiver.perceive(&frame(t_s, &view, shown)).unwrap();
        searched.push(update.search.is_some());
        let status = update.observation.status;
        assert_eq!(status.is_usable(), !(3..7).contains(&i), "{i}: {status:?}");
        if let Some(pose) = &update.observation.payload
            && status.is_usable()
        {
            let world_se3_found = view.world_se3_camera * pose.camera_se3_object;
            let off = world_se3_found.translation.vector - part.translation.vector;
            assert!(off.norm() < 1e-3, "{i}: {off:?}");
            assert!(pose.covariance.is_some() && update.overlay.is_some());
        }
        guide.push_update(t_s, update).unwrap();
        let command = guide.command(t_s).unwrap();
        assert!(moves(&command), "{i}: {command:?}");
    }
    assert_eq!(
        searched,
        [true, false, false, false, false, false, true, true, false]
    );
}

/// The perceiver begins anew while the guide still has the last part. It must not look there.
#[test]
fn a_perceiver_that_begins_anew_does_not_look_where_the_last_part_was() {
    let (mut guide, mut perceiver) = (guide(), perceiver());
    let world_se3_camera = robot().tcp_pose(&Q);
    let image = image_of(&world_se3_part(), &world_se3_camera);
    guide.push_robot_state(state(0.0)).unwrap();
    let view = guide.view_at(0.0).unwrap().value;
    let first = perceiver.perceive(&frame(0.0, &view, &image)).unwrap();
    guide.push_update(0.0, first.clone()).unwrap();
    guide.command(0.0).unwrap();

    perceiver.restart();
    guide.push_robot_state(state(0.03)).unwrap();
    let mut view = guide.view_at(0.03).unwrap().value;
    let expected = view.expected.as_mut().unwrap();
    assert_eq!(expected.track, first.track);
    // So far away that a search there would find nothing.
    expected.world_se3_part.translation.x += 0.3;
    let next = perceiver.perceive(&frame(0.03, &view, &image)).unwrap();
    assert!(next.search.is_some() && next.observation.status.is_usable());
    assert_ne!(next.track, first.track);
}

#[test]
fn an_image_that_does_not_fit_is_refused_and_changes_nothing() {
    let (mut guide, mut perceiver) = (guide(), perceiver());
    let world_se3_camera = robot().tcp_pose(&Q);
    let image = image_of(&world_se3_part(), &world_se3_camera);
    guide.push_robot_state(state(1.0)).unwrap();
    let view = guide.view_at(1.0).unwrap().value;
    let first = perceiver.perceive(&frame(1.0, &view, &image)).unwrap();
    assert!(first.observation.status.is_usable());

    let small = Image::from_fn(320, 240, |_, _| 35);
    let (mut lost_pose, mut other_camera) = (view.clone(), view.clone());
    lost_pose.world_se3_camera.translation.x = f64::NAN;
    other_camera.camera = CameraId::External;
    let mut other_part = view.clone();
    other_part.part = WorkpieceAssetId::TurnedHousing.into();
    for (bad, says) in [
        (frame(1.0, &view, &image), "not newer"),
        (frame(0.9, &view, &image), "not newer"),
        (frame(f64::NAN, &view, &image), "time stamp"),
        (frame(1.1, &view, &small), "320 x 240"),
        (frame(1.1, &lost_pose, &image), "not finite"),
        (frame(1.1, &other_camera, &image), "camera"),
        (frame(1.1, &other_part, &image), "the perceiver looks for"),
    ] {
        let mut same = perceiver.clone();
        let why = same.perceive(&bad).unwrap_err();
        assert!(
            matches!(&why, RuntimeError::Frame(why) if why.contains(says)),
            "{says}: {why}"
        );
        assert_eq!(format!("{same:?}"), format!("{perceiver:?}"));
    }
}

/// The fixed camera sees the part until the box that the arm holds is between them. That is a loss with a
/// name, and no reason to search.
#[test]
fn the_arm_hides_the_part_from_the_fixed_camera() {
    let cfg = perception(PartCamera::Fixed);
    let mut perceiver = PartFollowPerceiver::new(&fixed_only(), model(), cfg).unwrap();
    let mut guide = try_guide(fixed_only(), place(Some(arm_mask())), control()).unwrap();
    let image = image_of(&world_se3_part(), &world_se3_fixed_camera());
    stand(&mut guide, 0.0, 0.03);
    // The box is beside the line of sight, and then halfway on it.
    let mut free = guide.view_at(0.0).unwrap().value;
    let mut hidden = free.clone();
    for (view, x_m) in [(&mut free, 0.5), (&mut hidden, 0.0)] {
        let arm = view.arm.as_mut().unwrap();
        arm.occluders.capsules.clear();
        arm.occluders.boxes[0].frame_se3_box = Isometry3::translation(x_m, 0.0, 0.2);
    }
    let first = perceiver.perceive(&frame(0.0, &free, &image)).unwrap();
    assert!(
        first.observation.status.is_usable(),
        "{:?}",
        first.observation
    );
    assert!(!first.hidden_by_arm && first.visible_fraction == Some(1.0));
    guide.push_update(0.0, first).unwrap();
    guide.command(0.0).unwrap();
    hidden.expected = guide.view_at(0.0).unwrap().value.expected;
    for i in 1..=6 {
        let t_s = f64::from(i) * 0.03;
        let update = perceiver.perceive(&frame(t_s, &hidden, &image)).unwrap();
        assert!(update.hidden_by_arm && update.search.is_none());
        assert_eq!(update.observation.status, ObservationStatus::Lost);
    }
}

/// A search that finds the part only behind the arm is a part that the arm hides. One that finds nothing
/// with nothing in the way is a part that is not there.
#[test]
fn a_search_behind_the_arm_is_not_a_plain_miss() {
    let cfg = perception(PartCamera::Fixed);
    let mut guide = try_guide(fixed_only(), place(Some(arm_mask())), control()).unwrap();
    stand(&mut guide, 0.0, 0.03);
    let mut view = guide.view_at(0.0).unwrap().value;
    let arm = view.arm.as_mut().unwrap();
    arm.occluders.capsules.clear();
    // Wide enough to cover the whole image.
    arm.occluders.boxes[0].frame_se3_box = Isometry3::translation(0.0, 0.0, 0.2);
    arm.occluders.boxes[0].half_extents_m = [1.0, 1.0, 0.003];
    let empty = Image::from_fn(SIZE[0] as usize, SIZE[1] as usize, |_, _| 90);
    for is_covered in [true, false] {
        if !is_covered {
            view.arm.as_mut().unwrap().occluders.boxes.clear();
        }
        let mut perceiver = PartFollowPerceiver::new(&fixed_only(), model(), cfg).unwrap();
        let update = perceiver.perceive(&frame(0.0, &view, &empty)).unwrap();
        assert!(update.search.is_some() && !update.observation.status.is_usable());
        assert_eq!(update.hidden_by_arm, is_covered);
    }
}

/// A host that searches itself says both that it found the part and that it did not, and it stays one
/// track.
#[test]
fn a_host_can_search_itself() {
    let (mut guide, mut perceiver) = (guide(), perceiver());
    let world_se3_camera = robot().tcp_pose(&Q);
    let image = image_of(&world_se3_part(), &world_se3_camera);
    stand(&mut guide, 0.0, 0.1);
    let view = guide.view_at(0.0).unwrap().value;
    let why = Some("two parts alike".to_owned());
    let status = ObservationStatus::Ambiguous;
    let none = perceiver
        .not_found(&frame(0.0, &view, &image), status, why)
        .unwrap();
    assert_eq!(none.observation.status, status);
    let track = none.track;
    guide.push_update(0.1, none).unwrap();
    let held = guide.command(0.1).unwrap();
    assert!(reason(&held).contains("two parts alike"), "{held:?}");

    // 2 mm beside the place where it is.
    let near = world_se3_camera.inverse() * shifted(&world_se3_part(), 0.002, 0.0);
    let later = frame(0.03, &view, &image);
    let found = perceiver.perceive_from(&later, &near).unwrap();
    assert!(found.observation.status.is_usable() && found.search.is_none());
    assert_eq!(found.track, track);
    assert!(
        perceiver.perceive_from(&later, &near).is_err(),
        "a repetition"
    );
}

#[test]
fn both_objects_can_move_to_other_threads() {
    fn can_move<T: Send + 'static>() {}
    can_move::<PartFollowPerceiver>();
    can_move::<PartFollowGuide>();
    can_move::<PartView>();
}
