//! Scenario dispatch ([`run_scenario`]), the analytical E0 loop and parameter sweeps.

use anyhow::{Context, Result};
use etendue_kinematics::IkOptions;
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector2, Vector3};
use vg_control::{
    ContourControlConfig, GuidanceConfig, GuidanceLaw, GuidedPoint, OpenLoopPathController,
    PoseReachTask, build_guidance_law,
};
use vg_core::frames::{cross_track_and_yaw_error, m_to_mm, mm_to_m, wrap_angle_rad};
use vg_core::{
    CalibrationBridge, CameraId, ControllerStatus, DeterministicRng, ExperimentLog,
    ObservationEnvelope, ObservationTimings, PointSetObservation, RobotCommand, StepRecord,
    TaskError,
};
use vg_runtime::ContourUpdate;
use vg_sim::workcell::ResolvedCellPoses;
use vg_sim::{
    Cell, Workcell, observe_local_edge_mode_a, observe_point_set_mode_a,
    project_target_points_with_calib,
};

use crate::contour_host::ContourHost;
use crate::contour_travel::{PartJump, followed};
use crate::frame_sink::{CancelFlag, EihFrameSink, RunOptions};
use crate::laser_runner::{
    initial_wrist_camera_pose, panel_base_delta_iso, seam_surface, surface_for_scenario,
};
use crate::metrics::{SweepPoint, compute_2d_nees, summarize_contour};
use crate::pose_reach::sample_draw;
use crate::run_files::RunFiles;
use crate::scenarios::{PlanarContourSpec, ScenarioConfig, SeamKind, Task};
use crate::sim_loop::{
    Capture, LoopKernel, LoopMode, ObsChannel, StepCtx, StepExtras, run_loop, solve_camera_ik,
};
use crate::tip::{Tip, camera_height_m, guided_point};
use crate::wall_clock::WallClock;
use crate::workcell::scenario_workcell;
use vg_core::Pose2D;
use vg_sim::Surface3D;

/// Upstream versions recorded inside every [`ExperimentLog`] (`upstream_pins`): the short
/// revision of each entry of [`UPSTREAM_GIT_PINS`] and the version of each of
/// [`UPSTREAM_CRATE_PINS`].
pub const UPSTREAM_PINS: &str = "etendue@6105807,vision-metrology@0.5.0,calib-light@ad97eff";

/// Every Git dependency pinned in the root `Cargo.toml`, as `(repository, full revision)`.
///
/// `tests/upstream_pins.rs` checks these lists, and [`UPSTREAM_PINS`], against `Cargo.lock`.
pub const UPSTREAM_GIT_PINS: [(&str, &str); 2] = [
    ("etendue", "6105807a0fc18e206cc1e018c1b960cbc558c80c"),
    ("calib-light", "ad97effce4576f1f0342a9e2154e8155a4c162ad"),
];

/// Upstream measurement crates taken from crates.io at an exact version.
pub const UPSTREAM_CRATE_PINS: [(&str, &str); 1] = [("vision-metrology", "0.5.0")];

fn setpoint_target_points_m() -> Vec<[f64; 3]> {
    vec![
        [-0.04, -0.04, 0.0],
        [0.04, -0.04, 0.0],
        [0.04, 0.04, 0.0],
        [-0.04, 0.04, 0.0],
    ]
}

/// Pose at `height_m` above the part that points straight down at it.
fn straight_down(height_m: f64) -> Isometry3<f64> {
    Isometry3::from_parts(
        Translation3::new(0.0, 0.0, height_m),
        UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
    )
}

/// Pose of the wrist camera in the part at the goal of a contour or a set-point run without a tool:
/// straight above the edge or the target.
fn object_se3_cam_goal(cfg: &ScenarioConfig) -> Isometry3<f64> {
    straight_down(camera_height_m(cfg))
}

/// Joints at which a contour or a set-point run starts. `object_on` gives the pose of the part for a pose of the
/// table.
///
/// With a tool, the tip starts where the robot program has the edge: it knows the declared table
/// and the declared tool. Without one, the true wrist camera starts at its goal.
fn initial_q(
    cell: &Workcell,
    cfg: &ScenarioConfig,
    object_on: impl Fn(&Isometry3<f64>) -> Isometry3<f64>,
) -> Result<Vec<f64>> {
    let [x_mm, y_mm, z_mm, yaw_deg] = match (cfg.planar(), cfg.set_point()) {
        (Some(run), _) => run.initial_offset_mm_deg,
        (_, Some(run)) => run.initial_offset_mm_deg,
        (None, None) => [0.0; 4],
    };
    let offset = Isometry3::from_parts(
        Translation3::new(mm_to_m(x_mm), mm_to_m(y_mm), mm_to_m(z_mm)),
        UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw_deg.to_radians()),
    );
    let [assumed, truth] = [
        cell.assumed_calibration().inner(),
        cell.true_calibration().inner(),
    ];
    let (start, tool0_se3_point) = match guided_point(cell.cell(), cfg) {
        GuidedPoint::Tip {
            tool0_se3_tip,
            gap_m,
        } => (
            object_on(assumed.world_se3_table()?) * offset * straight_down(gap_m),
            tool0_se3_tip,
        ),
        GuidedPoint::Camera { .. } => (
            object_on(truth.world_se3_table()?) * offset * object_se3_cam_goal(cfg),
            truth.wrist_camera()?.parent_se3_camera,
        ),
    };
    solve_camera_ik(
        cell,
        &start,
        &tool0_se3_point,
        cell.home_q(),
        "failed to solve initial IK pose for scenario",
    )
}

/// Initial `t = 0` workcell scene geometry and joint configuration for preview or startup.
#[derive(Clone, Debug)]
pub struct InitialSceneState {
    /// Encoder-side initial joint angles `q0` (rad).
    pub q0: Vec<f64>,
    /// True object pose in world frame at `t = 0`.
    pub world_se3_object: Isometry3<f64>,
    /// The panel with the seam of a laser run.
    pub surface_3d: Option<Surface3D>,
    /// Non-fatal warning if the start pose IK fell back to the cell's home pose.
    pub ik_warning: Option<String>,
}

/// The preset of `id` with its geometry written out ([`with_editable_fields`]), so that an editor and
/// an exported file show every setting.
pub fn editable_preset(cell: &Cell, id: crate::scenarios::ScenarioId) -> Result<ScenarioConfig> {
    with_editable_fields(cell, crate::tip::preset_in(cell, id))
}

/// `cfg` with the geometry its runner would otherwise choose written out: the `surface_3d` of a laser
/// run that states only a `seam_kind`, which then says nothing more and is left out. The run in
/// `cell` is the same with and without it.
pub fn with_editable_fields(cell: &Cell, mut cfg: ScenarioConfig) -> Result<ScenarioConfig> {
    let without = cfg.seam().filter(|seam| seam.surface_3d.is_none());
    let panel = match without.and_then(|seam| seam.seam_kind) {
        Some(kind) => {
            let cell = scenario_workcell(cell, &cfg)?;
            Some(seam_surface(kind, cell.nominal_world_se3_table()))
        }
        None => None,
    };
    if let Some(seam) = cfg.seam_mut() {
        seam.surface_3d = seam.surface_3d.take().or(panel);
        // A contradiction stays, so that `validate` can name it.
        if seam.surface_3d.as_ref().map(SeamKind::of) == seam.seam_kind {
            seam.seam_kind = None;
        }
    }
    Ok(cfg)
}

/// Resolve the `t = 0` object pose, optional 3D surface, and IK start configuration for `cfg`.
/// An object-follow scenario resolves its workpiece through `workpieces`.
#[must_use]
pub fn resolve_initial_scene(
    cell: &Workcell,
    cfg: &ScenarioConfig,
    workpieces: &vg_core::WorkpieceLibrary,
) -> InitialSceneState {
    let mut ik_warning = None;
    let kind = runner_kind(cfg);

    if let Some(seam) = cfg.seam() {
        let surf = match surface_for_scenario(seam, cell.nominal_world_se3_table()) {
            Ok(surf) => surf,
            Err(err) => {
                return InitialSceneState {
                    q0: cell.home_q().to_vec(),
                    world_se3_object: *cell.true_world_se3_table(),
                    surface_3d: None,
                    ik_warning: Some(format!("There is no panel to draw: {err}")),
                };
            }
        };
        let desired_cam_start = initial_wrist_camera_pose(seam, &surf);
        let base_se3_tool0 = desired_cam_start * cell.assumed_tcp_se3_cam_eih().inverse();
        let q0 = match cell
            .robot()
            .ik(&base_se3_tool0, cell.home_q(), &IkOptions::default())
        {
            Ok(sol) => sol.q,
            Err(err) => {
                ik_warning = Some(format!("Start pose IK fell back to home: {err}"));
                cell.home_q().to_vec()
            }
        };
        let world_se3_object = panel_base_delta_iso(seam, &surf)
            * surf.world_se3_origin()
            * cfg.object_motion.table_se3_object(&Pose2D::identity(), 0.0);
        return InitialSceneState {
            q0,
            world_se3_object,
            surface_3d: Some(surf),
            ik_warning,
        };
    }

    if kind == RunnerKind::ObjectFollow {
        let world_se3_object = crate::object_follow::object_follow_true_pose(cfg, cell, 0.0)
            .unwrap_or(*cell.true_world_se3_table());
        return match crate::object_follow::object_follow_start_q(cfg, cell, workpieces) {
            Ok(q0) => InitialSceneState {
                q0,
                world_se3_object,
                surface_3d: None,
                ik_warning: None,
            },
            Err(err) => InitialSceneState {
                q0: cell.home_q().to_vec(),
                world_se3_object,
                surface_3d: None,
                ik_warning: Some(format!("Start pose IK fell back to home: {err}")),
            },
        };
    }

    let part_plane = cfg.table_se3_part_plane();
    if let (RunnerKind::PoseReach, Some(pr)) = (kind, cfg.pose_reach()) {
        return match sample_draw(pr, cfg.seed, cell) {
            Ok(draw) => {
                let part_pose = Pose2D::from_mm_deg(
                    draw.part_pose_mm_deg[0],
                    draw.part_pose_mm_deg[1],
                    draw.part_pose_mm_deg[2],
                );
                let world_se3_object =
                    cell.true_world_se3_table() * part_plane * part_pose.to_isometry();
                InitialSceneState {
                    q0: draw.initial_q,
                    world_se3_object,
                    surface_3d: None,
                    ik_warning: None,
                }
            }
            Err(err) => InitialSceneState {
                q0: cell.home_q().to_vec(),
                world_se3_object: cell.true_world_se3_table() * part_plane,
                surface_3d: None,
                ik_warning: Some(format!("Pose-reach draw fell back to home: {err}")),
            },
        };
    }

    let start = cfg.initial_object_pose().unwrap_or_else(Pose2D::identity);
    let object_on = |world_se3_table: &Isometry3<f64>| {
        world_se3_table * part_plane * cfg.object_motion.table_se3_object(&start, 0.0)
    };
    let world_se3_object = object_on(cell.true_world_se3_table());
    let q0 = match initial_q(cell, cfg, object_on) {
        Ok(q) => q,
        Err(err) => {
            ik_warning = Some(format!("Start pose IK fell back to home: {err}"));
            cell.home_q().to_vec()
        }
    };
    InitialSceneState {
        q0,
        world_se3_object,
        surface_3d: None,
        ik_warning,
    }
}

/// Which headless runner executes a configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RunnerKind {
    /// G7 object following (`crate::object_follow`), tier B mesh renders.
    ObjectFollow,
    /// G1 pose reach (`crate::pose_reach`), tier A or B.
    PoseReach,
    /// E5 laser-stripe surface following (`crate::laser_runner`).
    Laser,
    /// Tier B image-driven contour runs (`crate::image_runner`).
    Image,
    /// Tier A analytical E0 loop.
    Analytical,
}

/// The runner of `cfg`, by its task and its fidelity. Everything that depends on the kind of run
/// asks here.
#[must_use]
pub fn runner_kind(cfg: &ScenarioConfig) -> RunnerKind {
    match &cfg.task {
        Task::PartFollowing(_) => RunnerKind::ObjectFollow,
        Task::Seam(_) => RunnerKind::Laser,
        Task::PoseReach(_) => RunnerKind::PoseReach,
        Task::PlanarContour(run) if run.fidelity == vg_core::FidelityTier::SyntheticImage => {
            RunnerKind::Image
        }
        Task::PlanarContour(_) | Task::SetPoint(_) => RunnerKind::Analytical,
    }
}

/// Run a deterministic simulation from `cfg` in the cell that it names
/// ([`ScenarioConfig::own_cell`]) and return a complete [`ExperimentLog`].
pub fn run_scenario(cfg: &ScenarioConfig) -> Result<ExperimentLog> {
    run_scenario_with(cfg.own_cell()?, cfg, RunOptions::default())
}

/// Same as [`run_scenario`] in `cell` and with [`RunOptions`] (e.g. a passive frame sink).
pub fn run_scenario_with(
    cell: &Cell,
    cfg: &ScenarioConfig,
    opts: RunOptions<'_>,
) -> Result<ExperimentLog> {
    let cfg = &cfg.clone().with_stereo_height_limit();
    match runner_kind(cfg) {
        RunnerKind::Laser => Ok(crate::laser_runner::run_laser_scenario_with(cell, cfg, opts)?.log),
        RunnerKind::PoseReach => Ok(crate::pose_reach::run_pose_reach_with(cell, cfg, opts)?.log),
        RunnerKind::ObjectFollow => {
            Ok(crate::object_follow::run_object_follow_with(cell, cfg, opts)?.log)
        }
        RunnerKind::Image => crate::image_runner::run_image_scenario(cell, cfg, opts),
        RunnerKind::Analytical => run_analytical_scenario(cell, cfg, opts),
    }
}

fn run_analytical_scenario(
    cell: &Cell,
    cfg: &ScenarioConfig,
    opts: RunOptions<'_>,
) -> Result<ExperimentLog> {
    let run_clock = WallClock::start();
    let files = RunFiles::for_run(cfg, opts.files, opts.workpieces)?;
    let cell = scenario_workcell(cell, cfg)?;
    let rng = DeterministicRng::new(cfg.seed);
    let (mode, q0) = AnalyticalMode::new(cfg, &cell)?;
    run_loop(
        LoopKernel::new(cfg, &cell, files, rng, q0, run_clock),
        mode,
        None,
        opts.step_sink,
    )
}

/// Length of the line that an E0 contour run follows (m).
const LINE_LENGTH_M: f64 = 0.16;

/// Where that line starts, along x in the object frame (m).
const LINE_START_X_M: f64 = -0.08;

/// Height of the tool link above the part against its height at the goal pose of a planar contour
/// run without a tool (mm). At that pose the camera looks straight down from `standoff_m`, and the tool link follows through the assumed hand-eye calibration, which is all the robot
/// program knows.
pub(crate) fn tool_height_error_mm(cell: &Workcell, standoff_m: f64, tool_height_m: f64) -> f64 {
    let object_se3_cam = Isometry3::from_parts(
        Translation3::new(0.0, 0.0, standoff_m),
        UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
    );
    let goal = object_se3_cam * cell.assumed_tcp_se3_cam_eih().inverse();
    m_to_mm(tool_height_m - goal.translation.vector.z)
}

/// How far the tool leans (deg) along the path and across it: the angle between its axis and the
/// normal of the part. The axis is that of the true tip in a run with a tool, and of the tool link
/// in one without. Positive values: the upper end leans forwards, and to the left.
/// A yaw error does not count as tilt.
pub(crate) fn tool_tilt_deg(
    object_r_tool: &UnitQuaternion<f64>,
    path_direction: Vector2<f64>,
) -> [f64; 2] {
    let up = -(object_r_tool * Vector3::z());
    let t = path_direction.normalize();
    [t.x * up.x + t.y * up.y, t.x * up.y - t.y * up.x].map(|lean| lean.atan2(up.z).to_degrees())
}

/// Add to `summary` how far the tool ends from a goal given in coordinates of the part. The robot
/// program would place the tool for that goal through the assumed hand-eye calibration. The
/// distance is measured at the process point: on the declared optical axis, as far from the camera
/// as the part's origin is at the goal.
pub(crate) fn add_tool_miss(
    summary: &mut vg_core::RunSummary,
    cell: &Workcell,
    object_se3_cam_goal: &Isometry3<f64>,
    steps: &[StepRecord],
) {
    let Some(last) = steps.last() else { return };
    let goal = last.true_world_se3_object * object_se3_cam_goal;
    let reached = last.true_world_se3_tcp * cell.assumed_tcp_se3_cam_eih();
    let depth_m = (object_se3_cam_goal.inverse() * Point3::origin()).z;
    let process_point = Point3::new(0.0, 0.0, depth_m);
    summary.tool_miss_if_goal_from_part_mm = Some(m_to_mm(
        (reached * process_point - goal * process_point).norm(),
    ));
    summary.tool_miss_if_goal_from_part_deg =
        Some(goal.rotation.angle_to(&reached.rotation).to_degrees());
}

/// The E0 tier A loop: exact feature projections (PBVS/IBVS set-point) or local edge
/// observations (contour following, open-loop baseline) through the true camera.
struct AnalyticalMode {
    /// Pose of the part on the table at the start.
    initial_object_pose: Pose2D,
    /// The settings of a contour run. A set-point run has a [`Self::law`] and never uses them.
    contour: ContourControlConfig,
    /// Age from which the log of a set-point run calls the points too old (s).
    points_max_stale_s: f64,
    table_z_m: f64,
    object_se3_cam_goal: Isometry3<f64>,
    target_pts: Vec<[f64; 3]>,
    goal_pixels: Vec<[f64; 2]>,
    /// The set-point guidance law (E0 PBVS / IBVS); `None` for the planar modes.
    law: Option<Box<dyn GuidanceLaw>>,
    /// The tool that a contour run brings to the edge.
    tip: Option<Tip>,
    /// What a contour run brings over the edge.
    point: GuidedPoint,
    /// A point of the edge where the program expects it (world, m), and its direction.
    expected_edge: (Point3<f64>, Vector3<f64>),
    open_loop_ctrl: OpenLoopPathController,
    pt: ObsChannel<PointSetObservation>,
    /// The guide of a contour run, which sees the edge also if the arm does not follow it.
    edge: ContourHost,
    /// Number of observations of the edge so far.
    edge_seq: u64,
    /// Lowest position of the tool on the line so far, from which the progress counts (m). The way
    /// before the start of the line is no progress.
    lowest_x_m: f64,
    part_jump: PartJump,
    /// The stretches of the line that the tool followed before each jump of the part (m).
    before_jumps: Vec<[f64; 2]>,
}

impl AnalyticalMode {
    /// Mode and start configuration `q0`.
    fn new(cfg: &ScenarioConfig, cell: &Workcell) -> Result<(Self, Vec<f64>)> {
        let table_z_m = cell.table_centre_world_m()[2];
        let set_point = cfg.set_point();
        let initial_object_pose = cfg.initial_object_pose().unwrap_or_else(Pose2D::identity);
        let initial_table_se3_obj = initial_object_pose.to_isometry();
        let initial_world_se3_obj =
            cell.true_calibration().inner().world_se3_table()? * initial_table_se3_obj;

        let object_se3_cam_goal = object_se3_cam_goal(cfg);

        let q0 = initial_q(cell, cfg, |table| table * initial_table_se3_obj)?;

        let target_pts = setpoint_target_points_m();
        let goal_pixels = if set_point.is_some() {
            let true_eih = cell.true_calibration().inner().wrist_camera()?;
            let true_eih_model = CalibrationBridge::to_calib_camera(&true_eih.params)?;
            let goal_cam_world = initial_world_se3_obj * object_se3_cam_goal;
            project_target_points_with_calib(
                &true_eih_model,
                true_eih.resolution,
                &goal_cam_world,
                &initial_world_se3_obj,
                &target_pts,
                2.0,
            )
            .context("goal pixels must be visible inside eye-in-hand camera")?
        } else {
            Vec::new()
        };
        let point = guided_point(cell.cell(), cfg);

        // Open-loop nominal waypoints along the initial t = 0 object X axis (assuming table frame).
        let assumed_world_se3_obj_init =
            cell.assumed_calibration().inner().world_se3_table()? * initial_table_se3_obj;
        let (ol_wps, ol_tans): (Vec<[f64; 3]>, Vec<[f64; 2]>) = (0..=80)
            .map(|i| {
                let x_m = LINE_START_X_M + i as f64 * 0.004;
                let p_w = assumed_world_se3_obj_init * Point3::new(x_m, 0.0, point.height_m());
                let dir_w = assumed_world_se3_obj_init.rotation * Vector3::x();
                ([p_w.x, p_w.y, p_w.z], [dir_w.x, dir_w.y])
            })
            .unzip();

        // E0 set-point modes build their law like G1 does (`build_guidance_law`).
        let law = set_point.map(|run| {
            let task = PoseReachTask {
                part_se3_cam_goal: object_se3_cam_goal,
                feature_points_m: target_pts.clone(),
            };
            build_guidance_law(
                run.controller.into(),
                &task,
                &GuidanceConfig {
                    pbvs: run.pbvs,
                    ibvs: run.ibvs,
                    ..GuidanceConfig::default()
                },
            )
        });

        let contour = cfg.planar().map(|run| run.contour).unwrap_or_default();
        let mode = Self {
            initial_object_pose,
            contour,
            // The one of `pbvs` for both laws.
            points_max_stale_s: set_point.map_or(0.0, |run| run.pbvs.safety.max_stale_s),
            table_z_m,
            object_se3_cam_goal,
            target_pts,
            goal_pixels,
            law,
            tip: Tip::of(cell.cell(), cfg),
            point,
            expected_edge: (
                Point3::from(assumed_world_se3_obj_init.translation.vector),
                assumed_world_se3_obj_init.rotation * Vector3::x(),
            ),
            open_loop_ctrl: OpenLoopPathController::new(contour, point, ol_wps, ol_tans),
            pt: ObsChannel::new(),
            edge: ContourHost::new(cell, cfg.dt_s, &q0, point, contour, None)?,
            edge_seq: 0,
            lowest_x_m: f64::INFINITY,
            part_jump: PartJump::default(),
            before_jumps: Vec::new(),
        };
        Ok((mode, q0))
    }

    /// Observation summary and perception NEES of the local edge stream.
    fn edge_summary(
        &self,
        cfg: &ScenarioConfig,
        s: &StepCtx,
    ) -> (vg_core::ObservationSummary, Option<f64>) {
        let t_sim = s.t_sim;
        let latest = self.edge.guide().newest_observation();
        let mut summary = self.edge.summary(t_sim);
        summary.is_predicted = self.edge.guide().last_command_was_predicted();
        let Some(env) = latest else {
            return (summary, None);
        };
        let cov = env.payload.as_ref().and_then(|p| p.covariance);
        let mut nees = None;
        if summary.status.is_usable()
            && let (Some(obs), Some(cov)) = (env.payload.as_ref(), cov)
        {
            let obj_cap = s.poses.world_se3_table
                * cfg
                    .object_motion
                    .table_se3_object(&self.initial_object_pose, env.capture_time_s);
            let p_obj = obj_cap.inverse() * Point3::from(obs.edge_point_world_m);
            let est_lat = m_to_mm(p_obj.y);
            let t_true_w = obj_cap.rotation * Vector3::x();
            let est_yaw_deg = wrap_angle_rad(
                obs.tangent_world[1].atan2(obs.tangent_world[0]) - t_true_w.y.atan2(t_true_w.x),
            )
            .to_degrees();
            summary.perception_lat_err_mm = Some(est_lat);
            summary.perception_yaw_err_deg = Some(est_yaw_deg);
            nees = Some(compute_2d_nees(est_lat, est_yaw_deg, &cov));
        }
        summary.observed_lateral_mm = env.payload.as_ref().map(|p| p.lateral_error_mm);
        summary.sigma_lat_mm = cov.map(|c| c.var_lat_mm2.sqrt());
        summary.sigma_yaw_deg = cov.map(|c| c.var_yaw_deg2.sqrt());
        if let Some(tip) = &self.tip {
            tip.state_sigma(&mut summary);
        }
        (summary, nees)
    }

    /// Ground-truth task error of this step.
    fn truth_error(
        &mut self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        command: &RobotCommand,
    ) -> TaskError {
        let (cfg, cell) = (k.cfg, k.cell);
        let poses = &s.poses;
        let true_world_se3_obj = &s.true_world_se3_object;
        let table_z_m = self.table_z_m;
        if self.law.is_some() {
            let desired_true_cam = true_world_se3_obj * self.object_se3_cam_goal;
            let cam_err = desired_true_cam.inverse() * poses.world_se3_cam_eih;
            let pos_mm = m_to_mm(cam_err.translation.vector.norm());
            let rot_deg = cam_err.rotation.angle().to_degrees();
            let desired_yaw_dir = desired_true_cam.rotation * Vector3::x();
            let actual_yaw_dir = poses.world_se3_cam_eih.rotation * Vector3::x();
            let (ct_mm, yaw_deg) = cross_track_and_yaw_error(
                nalgebra::Point2::new(
                    poses.world_se3_cam_eih.translation.vector.x,
                    poses.world_se3_cam_eih.translation.vector.y,
                ),
                Vector2::new(actual_yaw_dir.x, actual_yaw_dir.y),
                nalgebra::Point2::new(
                    desired_true_cam.translation.vector.x,
                    desired_true_cam.translation.vector.y,
                ),
                Vector2::new(desired_yaw_dir.x, desired_yaw_dir.y),
            );
            TaskError {
                cross_track_mm: Some(ct_mm),
                along_track_mm: m_to_mm(cam_err.translation.vector.x),
                standoff_mm: Some(m_to_mm(
                    (poses.world_se3_cam_eih.translation.vector.z - table_z_m)
                        - camera_height_m(cfg),
                )),
                yaw_deg: Some(yaw_deg),
                pose_pos_mm: Some(pos_mm),
                pose_rot_deg: Some(rot_deg),
                tilt_along_deg: None,
                tilt_across_deg: None,
                progress_frac: Some(if command.status == ControllerStatus::Converged {
                    1.0
                } else {
                    0.0
                }),
            }
        } else {
            let link_in_obj = true_world_se3_obj.inverse() * poses.world_se3_tcp;
            let tcp_in_obj = self
                .tip
                .map_or(link_in_obj, |tip| tip.real_at(&link_in_obj));
            let tcp_x_in_obj = tcp_in_obj.rotation * Vector3::x();
            let ct_mm =
                m_to_mm(tcp_in_obj.translation.vector.y) - self.contour.desired_lateral_offset_mm;
            let yaw_deg = wrap_angle_rad(tcp_x_in_obj.y.atan2(tcp_x_in_obj.x)).to_degrees();
            let standoff_mm = match &self.tip {
                Some(tip) => tip.height_error_mm(&tcp_in_obj),
                None => {
                    let height_m = tcp_in_obj.translation.vector.z;
                    tool_height_error_mm(cell, camera_height_m(cfg), height_m)
                }
            };
            // The line lies along x of the object.
            let [along_deg, across_deg] = tool_tilt_deg(&tcp_in_obj.rotation, Vector2::x());
            let position = Point3::from(tcp_in_obj.translation.vector);
            let jump = self.part_jump.since_last_step(&cfg.object_motion, s);
            if let Some(before_se3_now) = jump {
                let before_x_m = (before_se3_now * position).x;
                self.before_jumps.push([self.lowest_x_m, before_x_m]);
                self.lowest_x_m = position.x;
            }
            self.lowest_x_m = self.lowest_x_m.min(position.x).max(LINE_START_X_M);
            let followed_m = if self.before_jumps.is_empty() {
                position.x - self.lowest_x_m
            } else {
                let now = [self.lowest_x_m, position.x];
                let stretches = self.before_jumps.iter().copied().chain([now]);
                let line = [LINE_START_X_M, LINE_START_X_M + LINE_LENGTH_M];
                followed(stretches, line, |from, to| to - from)
            };
            let progress_frac = (followed_m / LINE_LENGTH_M).clamp(0.0, 1.0);
            TaskError {
                cross_track_mm: Some(ct_mm),
                along_track_mm: m_to_mm(tcp_in_obj.translation.vector.x),
                standoff_mm: Some(standoff_mm),
                yaw_deg: Some(yaw_deg),
                pose_pos_mm: Some(ct_mm.hypot(standoff_mm)),
                pose_rot_deg: Some(yaw_deg.abs()),
                tilt_along_deg: Some(along_deg),
                tilt_across_deg: Some(across_deg),
                progress_frac: Some(progress_frac),
            }
        }
    }
}

impl LoopMode for AnalyticalMode {
    type Outcome = ExperimentLog;

    fn true_world_se3_object(
        &self,
        k: &LoopKernel<'_>,
        poses: &ResolvedCellPoses,
        t_sim: f64,
    ) -> Isometry3<f64> {
        let true_table_se3_obj = k
            .cfg
            .object_motion
            .table_se3_object(&self.initial_object_pose, t_sim);
        poses.world_se3_table * true_table_se3_obj
    }

    fn begin_step(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
        self.edge.push_robot_state(s.t_sim, &k.q)
    }

    fn capture(
        &mut self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        _sink: Option<&mut dyn EihFrameSink>,
    ) -> Result<()> {
        let cell = k.cell;
        let noise_px = k.cfg.timing.pixel_noise_std_px;
        if self.law.is_some() {
            let (status, quality, payload) = observe_point_set_mode_a(
                cell.true_calibration(),
                &s.poses.world_se3_cam_eih,
                &s.true_world_se3_object,
                &self.target_pts,
                &self.goal_pixels,
                noise_px,
                &mut k.rng,
            )?;
            k.push(&mut self.pt, Capture::eih(s, status, quality, payload));
        } else {
            let (link, assumed) = (&s.poses.world_se3_tcp, cell.assumed_calibration());
            // The edge that is seen must not depend on where the tip really is.
            let above_edge = self.tip.map_or(*link, |tip| tip.stated_at(link));
            let near = self.point.tip_seen_from(&s.assumed_cam_cap, assumed)?;
            let (status, quality, payload) = observe_local_edge_mode_a(
                cell.true_calibration(),
                assumed,
                &s.poses.world_se3_cam_eih,
                &s.assumed_cam_cap,
                &Point3::from(above_edge.translation.vector),
                near.as_ref(),
                &s.true_world_se3_object,
                noise_px,
                &mut k.rng,
            )?;
            self.edge_seq += 1;
            let seen = ObservationEnvelope {
                seq: self.edge_seq,
                camera_id: CameraId::EyeInHand,
                capture_time_s: s.cap_stamp_s,
                arrival_time_s: s.cap_stamp_s,
                frame_id: "world".to_owned(),
                assumed_world_se3_camera_at_capture: s.assumed_cam_cap,
                quality,
                status,
                timings: ObservationTimings::default(),
                payload,
            };
            let mut update = ContourUpdate::new(seen);
            if let Some(near) = near.filter(|_| !status.is_usable()) {
                let (origin, along) = &self.expected_edge;
                let edge = origin + along * (near - origin).dot(along);
                update = update.expecting(&edge, &[(assumed.wrist_camera()?, s.assumed_cam_cap)]);
            }
            self.edge.send(s.t_sim, &k.cfg.timing, &mut k.rng, update);
        }
        Ok(())
    }

    fn deliver(&mut self, _k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
        // Deliver ready observations whose arrival_time_s <= t_sim.
        if self.law.is_some() {
            self.pt.poll(s.t_sim);
        } else {
            self.edge.deliver(s.t_sim)?;
        }
        Ok(())
    }

    fn control(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<RobotCommand> {
        // Controller command strictly from AssumedCalibration & ObservationEnvelope.
        let (robot, assumed) = (k.cell.robot(), k.cell.assumed_calibration());
        let t_sim = s.t_sim;
        let closed_loop = k
            .cfg
            .planar()
            .is_some_and(PlanarContourSpec::is_closed_loop);
        Ok(match self.law.as_mut() {
            Some(law) => law.step(t_sim, robot, &k.q, assumed, self.pt.latest())?,
            None if closed_loop => self.edge.command(t_sim)?,
            None => self.open_loop_ctrl.step(robot, &k.q, assumed)?,
        })
    }

    fn score(
        &mut self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        command: &RobotCommand,
    ) -> Result<StepExtras> {
        let cfg = k.cfg;
        let (observation, nees) = if self.law.is_some() {
            (self.pt.summary(s.t_sim, self.points_max_stale_s), None)
        } else {
            self.edge_summary(cfg, s)
        };

        // Independent ground-truth evaluation (never visible to controller).
        let error = self.truth_error(k, s, command);
        let overlay = self
            .edge
            .guide()
            .newest_observation()
            .and_then(|e| e.payload.as_ref())
            .and_then(|p| p.overlay.clone());
        Ok(StepExtras {
            nees,
            overlay,
            ..StepExtras::new(observation, error)
        })
    }

    fn finish(self, k: LoopKernel<'_>, steps: Vec<StepRecord>) -> Result<ExperimentLog> {
        let mut summary = summarize_contour(
            &steps,
            k.total_wall_ms(),
            k.cfg,
            self.tip.as_ref().map(Tip::link_se3_real),
        );
        if self.law.is_some() {
            add_tool_miss(&mut summary, k.cell, &self.object_se3_cam_goal, &steps);
        }
        if let Some(tip) = &self.tip {
            tip.judge(&steps, &mut summary);
        }
        k.experiment_log(steps, summary, Vec::new())
    }
}

/// Run a parameter sweep over observation delay (ms) on `base_cfg` in the cell that it names.
pub fn run_sweep(base_cfg: &ScenarioConfig, delays_ms: &[f64]) -> Result<Vec<SweepPoint>> {
    run_sweep_with(base_cfg, delays_ms, &CancelFlag::default())
}

/// [`run_sweep`] that ends early, with the error [`RunCancelled`](crate::RunCancelled), when
/// `cancel` is set.
pub fn run_sweep_with(
    base_cfg: &ScenarioConfig,
    delays_ms: &[f64],
    cancel: &CancelFlag,
) -> Result<Vec<SweepPoint>> {
    let mut points = Vec::with_capacity(delays_ms.len());
    for &delay_ms in delays_ms {
        let mut cfg = base_cfg.clone();
        cfg.timing.set_delay(delay_ms * 1e-3);
        let mut cancel = cancel.clone();
        let opts = RunOptions::with_step_sink(&mut cancel);
        let log = run_scenario_with(cfg.own_cell()?, &cfg, opts)?;
        let last = log.steps.last().filter(|_| cfg.guides_to_pose());
        points.push(SweepPoint {
            param_name: "delay_ms".to_owned(),
            param_value: delay_ms,
            cross_track_rms_mm: log.summary.cross_track_rms_mm,
            cross_track_max_mm: log.summary.cross_track_max_mm,
            yaw_rms_deg: log.summary.yaw_rms_deg,
            final_pose_pos_mm: last.and_then(|s| s.error.pose_pos_mm),
            final_pose_rot_deg: last.and_then(|s| s.error.pose_rot_deg),
            success: log.summary.success,
            failure_reasons: log.summary.failure_reasons,
            stop_not_judged: log.summary.stop_not_judged,
            wall_time_ms: log.summary.total_wall_time_ms,
        });
    }
    Ok(points)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenarios::ScenarioId;

    #[test]
    fn a_sweep_has_the_pose_error_of_a_run_to_a_pose_and_the_contour_errors_of_the_others() {
        let mut failed = 0;
        for (id, seconds, to_pose) in [
            (ScenarioId::E0PbvsConverge, None, true),
            (ScenarioId::G1PoseReachNominal, Some(0.3), true),
            (ScenarioId::G7DomeConveyorWobble, Some(0.3), true),
            (ScenarioId::E0LineFollowDisturbance, None, false),
            (ScenarioId::E4EyeInHandContourFollow, Some(0.3), false),
            (ScenarioId::E5TiltedPlaneLaser, Some(0.3), false),
        ] {
            let mut cfg = ScenarioConfig::preset(id);
            cfg.duration_s = seconds.unwrap_or(cfg.duration_s);
            cfg.timing.set_delay(0.04);
            let log = run_scenario(&cfg).unwrap();
            let last = &log.steps.last().unwrap().error;
            let point = run_sweep(&cfg, &[40.0]).unwrap().remove(0);
            let pose = [point.final_pose_pos_mm, point.final_pose_rot_deg];
            let expected = [last.pose_pos_mm, last.pose_rot_deg];
            assert_eq!(pose, if to_pose { expected } else { [None; 2] }, "{id:?}");
            assert_eq!(pose[0].is_some(), to_pose, "{id:?}");
            assert_eq!(point.cross_track_rms_mm, log.summary.cross_track_rms_mm);
            assert_eq!(point.failure_reasons, log.summary.failure_reasons, "{id:?}");
            assert_eq!(point.failure_reasons.is_empty(), point.success, "{id:?}");
            failed += usize::from(!point.success);
        }
        assert!(failed > 0, "a run of 0.3 s does not reach its goal");
    }

    #[test]
    fn the_tilt_has_two_signed_parts_and_does_not_count_the_yaw() {
        let down = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI);
        // The path runs along y, so its left is -x. A turn about -x brings the top forwards.
        let path = Vector2::y();
        for yaw in [0.0, 0.7, -2.5] {
            let turned = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw);
            for (axis, expected) in [
                (-Vector3::x_axis(), [2.0, 0.0]),
                (-Vector3::y_axis(), [0.0, 2.0]),
                (Vector3::z_axis(), [0.0, 0.0]),
            ] {
                let lean = UnitQuaternion::from_axis_angle(&axis, 2.0_f64.to_radians());
                let tool = lean * turned * down;
                let tilt = tool_tilt_deg(&tool, path);
                for (got, want) in tilt.iter().zip(expected) {
                    assert!((got - want).abs() < 1e-9, "{yaw}: {tilt:?} {expected:?}");
                }
            }
        }
    }
}
