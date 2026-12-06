//! Deterministic closed-loop runner for E0 experiments and parameter sweeps.

use std::time::Instant;

use anyhow::{Context, Result};
use etendue_kinematics::IkOptions;
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector2, Vector3};
use vg_control::{
    ContourFollowerController, IbvsController, OpenLoopPathController, PbvsController,
};
use vg_core::frames::{cross_track_and_yaw_error, m_to_mm, mm_to_m, wrap_angle_rad};
use vg_core::{
    CalibrationBridge, CameraId, ControllerStatus, DeterministicRng, ExperimentLog,
    LocalEdgeObservation, ObservationEnvelope, ObservationStatus, ObservationSummary,
    PointSetObservation, StepRecord, TaskError,
};
use vg_sim::workcell::DEFAULT_INITIAL_Q;
use vg_sim::{
    ActuatorLimits, ActuatorState, ObservationQueue, Workcell, observe_local_edge_mode_a,
    observe_point_set_mode_a, project_target_points_with_calib,
};

use crate::frame_sink::EihFrameSink;
use crate::laser_runner::{initial_wrist_camera_pose, panel_base_delta_iso, surface_for_scenario};
use crate::metrics::{SweepPoint, compute_2d_nees, summarize_run};
use crate::pose_reach::sample_draw;
use crate::scenarios::{ControllerMode, ScenarioConfig};
use vg_core::Pose2D;
use vg_sim::Surface3D;

/// Pinned upstream revisions recorded inside every [`ExperimentLog`].
pub const UPSTREAM_PINS: &str = "etendue@c412a90,vision-metrology@74faeee";

fn setpoint_target_points_m() -> Vec<[f64; 3]> {
    vec![
        [-0.04, -0.04, 0.0],
        [0.04, -0.04, 0.0],
        [0.04, 0.04, 0.0],
        [-0.04, 0.04, 0.0],
    ]
}

pub(crate) fn apply_joint_bias(q: &[f64], limits: &ActuatorLimits) -> Vec<f64> {
    if limits.joint_bias_rad.is_empty() {
        q.to_vec()
    } else {
        q.iter()
            .enumerate()
            .map(|(i, &qi)| qi + limits.joint_bias_rad.get(i).copied().unwrap_or(0.0))
            .collect()
    }
}

fn solve_initial_q(cell: &Workcell, desired_world_se3_cam: &Isometry3<f64>) -> Result<Vec<f64>> {
    let tool0_se3_cam = cell
        .true_calibration()
        .inner()
        .eye_in_hand
        .parent_se3_camera;
    let base_se3_tool0 = desired_world_se3_cam * tool0_se3_cam.inverse();
    let sol = cell
        .robot()
        .ik(&base_se3_tool0, &DEFAULT_INITIAL_Q, &IkOptions::default())
        .context("failed to solve initial IK pose for scenario")?;
    Ok(sol.q)
}

/// Initial `t = 0` workcell scene geometry and joint configuration for preview or startup.
#[derive(Clone, Debug)]
pub struct InitialSceneState {
    /// Encoder-side initial joint angles `q0` (rad).
    pub q0: Vec<f64>,
    /// True object pose in world frame at `t = 0`.
    pub world_se3_object: Isometry3<f64>,
    /// Active 3D surface when `cfg.id.is_e5_laser()`.
    pub surface_3d: Option<Surface3D>,
    /// Non-fatal warning if the start pose IK fell back to `DEFAULT_INITIAL_Q`.
    pub ik_warning: Option<String>,
}

/// Construct the canonical preset config for `id`, populating editable geometry fields
/// such as `surface_3d` (E5 laser) so UI editors and CLI exports expose all tunable fields.
pub fn editable_preset(id: crate::scenarios::ScenarioId) -> Result<ScenarioConfig> {
    let mut cfg = ScenarioConfig::preset(id);
    if id.is_e5_laser() {
        let cell = Workcell::new_with_laser(&cfg.calibration_mismatch, &cfg.laser_mismatch)?;
        cfg.surface_3d = Some(surface_for_scenario(&cfg, cell.table_centre_world_m()));
    }
    Ok(cfg)
}

/// Resolve the `t = 0` object pose, optional 3D surface, and IK start configuration for `cfg`.
#[must_use]
pub fn resolve_initial_scene(cell: &Workcell, cfg: &ScenarioConfig) -> InitialSceneState {
    let true_cal = cell.true_calibration().inner();
    let assumed_cal = cell.assumed_calibration().inner();
    let mut ik_warning = None;

    if cfg.id.is_e5_laser() {
        let surf = surface_for_scenario(cfg, cell.table_centre_world_m());
        let origin = surf.origin_world_m();
        let panel_delta_0 = panel_base_delta_iso(cfg, origin)
            * Isometry3::translation(origin[0], origin[1], origin[2])
            * cfg.object_motion.table_se3_object(&Pose2D::identity(), 0.0)
            * Isometry3::translation(-origin[0], -origin[1], -origin[2]);
        let desired_cam_start = initial_wrist_camera_pose(cfg, &surf, &panel_delta_0);
        let base_se3_tool0 =
            desired_cam_start * assumed_cal.eye_in_hand.parent_se3_camera.inverse();
        let q0 = match cell
            .robot()
            .ik(&base_se3_tool0, &DEFAULT_INITIAL_Q, &IkOptions::default())
        {
            Ok(sol) => sol.q,
            Err(err) => {
                ik_warning = Some(format!("Start pose IK fell back to home: {err}"));
                DEFAULT_INITIAL_Q.to_vec()
            }
        };
        let world_se3_object =
            panel_delta_0 * Isometry3::translation(origin[0], origin[1], origin[2]);
        return InitialSceneState {
            q0,
            world_se3_object,
            surface_3d: Some(surf),
            ik_warning,
        };
    }

    let part_plane = cfg.table_se3_part_plane();
    if let Some(pr) = cfg.pose_reach.as_ref() {
        return match sample_draw(pr, cfg.seed, cell) {
            Ok(draw) => {
                let part_pose = Pose2D::from_mm_deg(
                    draw.part_pose_mm_deg[0],
                    draw.part_pose_mm_deg[1],
                    draw.part_pose_mm_deg[2],
                );
                let world_se3_object =
                    true_cal.world_se3_table * part_plane * part_pose.to_isometry();
                InitialSceneState {
                    q0: draw.initial_q,
                    world_se3_object,
                    surface_3d: None,
                    ik_warning: None,
                }
            }
            Err(err) => InitialSceneState {
                q0: DEFAULT_INITIAL_Q.to_vec(),
                world_se3_object: true_cal.world_se3_table
                    * part_plane
                    * cfg.initial_object_pose.to_isometry(),
                surface_3d: None,
                ik_warning: Some(format!("Pose-reach draw fell back to home: {err}")),
            },
        };
    }

    let world_se3_object = true_cal.world_se3_table
        * part_plane
        * cfg
            .object_motion
            .table_se3_object(&cfg.initial_object_pose, 0.0);
    let object_se3_cam_goal = Isometry3::from_parts(
        Translation3::new(0.0, 0.0, cfg.contour.desired_standoff_m),
        UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
    );
    let initial_cam_offset = Isometry3::from_parts(
        Translation3::new(
            mm_to_m(cfg.initial_offset_mm_deg[0]),
            mm_to_m(cfg.initial_offset_mm_deg[1]),
            mm_to_m(cfg.initial_offset_mm_deg[2]),
        ),
        UnitQuaternion::from_axis_angle(
            &Vector3::z_axis(),
            cfg.initial_offset_mm_deg[3].to_radians(),
        ),
    );
    let desired_cam = world_se3_object * initial_cam_offset * object_se3_cam_goal;
    let q0 = match solve_initial_q(cell, &desired_cam) {
        Ok(q) => q,
        Err(err) => {
            ik_warning = Some(format!("Start pose IK fell back to home: {err}"));
            DEFAULT_INITIAL_Q.to_vec()
        }
    };
    InitialSceneState {
        q0,
        world_se3_object,
        surface_3d: None,
        ik_warning,
    }
}

/// Run a deterministic simulation from `cfg` and return a complete [`ExperimentLog`].
pub fn run_scenario(cfg: &ScenarioConfig) -> Result<ExperimentLog> {
    run_scenario_with_frame_sink(cfg, None)
}

/// Same as [`run_scenario`], additionally handing every eye-in-hand image that an
/// image-based runner feeds to perception to an optional passive `frame_sink`.
///
/// The sink never influences the run; analytical scenarios render no images and
/// therefore never call it.
pub fn run_scenario_with_frame_sink(
    cfg: &ScenarioConfig,
    frame_sink: Option<&mut dyn EihFrameSink>,
) -> Result<ExperimentLog> {
    if cfg.id.is_e5_laser() {
        return Ok(crate::laser_runner::run_laser_scenario_with_sink(cfg, frame_sink)?.log);
    }
    if cfg.pose_reach.is_some() {
        return Ok(crate::pose_reach::run_pose_reach_with_sink(cfg, frame_sink)?.log);
    }
    if cfg.fidelity == vg_core::FidelityTier::SyntheticImage {
        return crate::image_runner::run_image_scenario_with_sink(cfg, frame_sink);
    }
    run_analytical_scenario(cfg)
}

fn run_analytical_scenario(cfg: &ScenarioConfig) -> Result<ExperimentLog> {
    let run_start = Instant::now();
    let cell = Workcell::new(&cfg.calibration_mismatch)?;
    let mut rng = DeterministicRng::new(cfg.seed);
    let table_z_m = cell.table_centre_world_m()[2];

    let initial_table_se3_obj = cfg.initial_object_pose.to_isometry();
    let initial_world_se3_obj =
        cell.true_calibration().inner().world_se3_table * initial_table_se3_obj;

    // Goal camera pose relative to the object (straight down at stand-off 0.35 m).
    let object_se3_cam_goal = Isometry3::from_parts(
        Translation3::new(0.0, 0.0, cfg.contour.desired_standoff_m),
        UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
    );

    let initial_cam_offset = Isometry3::from_parts(
        Translation3::new(
            mm_to_m(cfg.initial_offset_mm_deg[0]),
            mm_to_m(cfg.initial_offset_mm_deg[1]),
            mm_to_m(cfg.initial_offset_mm_deg[2]),
        ),
        UnitQuaternion::from_axis_angle(
            &Vector3::z_axis(),
            cfg.initial_offset_mm_deg[3].to_radians(),
        ),
    );
    let initial_world_se3_cam = initial_world_se3_obj * initial_cam_offset * object_se3_cam_goal;

    let mut q = solve_initial_q(&cell, &initial_world_se3_cam)?;
    let mut true_q = apply_joint_bias(&q, &cfg.actuator);
    let mut q_dot = vec![0.0_f64; cell.robot().dof()];
    let mut act_state = ActuatorState::new(cell.robot().dof());

    let target_pts = setpoint_target_points_m();
    let true_eih = &cell.true_calibration().inner().eye_in_hand;
    let true_eih_model = CalibrationBridge::to_calib_camera(&true_eih.params)?;
    let goal_cam_world = initial_world_se3_obj * object_se3_cam_goal;
    let goal_pixels = project_target_points_with_calib(
        &true_eih_model,
        true_eih.resolution,
        &goal_cam_world,
        &initial_world_se3_obj,
        &target_pts,
        2.0,
    )
    .context("goal pixels must be visible inside eye-in-hand camera")?;

    let mut pbvs = PbvsController::new(cfg.pbvs, object_se3_cam_goal);
    let mut ibvs = IbvsController::new(cfg.ibvs);
    let mut contour_ctrl = ContourFollowerController::new(cfg.contour);

    // Open-loop nominal waypoints along the initial t = 0 object X axis (assuming table frame).
    let assumed_world_se3_obj_init =
        cell.assumed_calibration().inner().world_se3_table * initial_table_se3_obj;
    let (ol_wps, ol_tans): (Vec<[f64; 3]>, Vec<[f64; 2]>) = (0..=80)
        .map(|i| {
            let x_m = -0.08 + i as f64 * 0.004;
            let p_w =
                assumed_world_se3_obj_init * Point3::new(x_m, 0.0, cfg.contour.desired_standoff_m);
            let dir_w = assumed_world_se3_obj_init.rotation * Vector3::x();
            ([p_w.x, p_w.y, p_w.z], [dir_w.x, dir_w.y])
        })
        .unzip();
    let mut open_loop_ctrl = OpenLoopPathController::new(cfg.contour, ol_wps, ol_tans);

    let mut pt_queue: ObservationQueue<PointSetObservation> = ObservationQueue::new();
    let mut edge_queue: ObservationQueue<LocalEdgeObservation> = ObservationQueue::new();
    let mut latest_pt_obs: Option<ObservationEnvelope<PointSetObservation>> = None;
    let mut latest_edge_obs: Option<ObservationEnvelope<LocalEdgeObservation>> = None;

    let n_steps = (cfg.duration_s / cfg.dt_s).round().max(1.0) as usize;
    let cam_period_s = 1.0 / cfg.timing.camera_fps.max(1.0);
    let mut next_capture_s = 0.0_f64;
    let mut steps = Vec::with_capacity(n_steps);

    let is_setpoint = matches!(cfg.controller, ControllerMode::Pbvs | ControllerMode::Ibvs);

    for step_idx in 0..n_steps {
        let step_wall_start = Instant::now();
        let t_sim = step_idx as f64 * cfg.dt_s;

        let poses = cell.resolve_true_poses(&true_q);
        let true_table_se3_obj = cfg
            .object_motion
            .table_se3_object(&cfg.initial_object_pose, t_sim);
        let true_world_se3_obj = poses.world_se3_table * true_table_se3_obj;
        let assumed_cam_pose_now = cell.assumed_world_se3_cam_eih(&q);

        // Capture frame when camera timer triggers.
        if t_sim + 1e-12 >= next_capture_s {
            next_capture_s += cam_period_s;
            if is_setpoint {
                let (status, quality, payload) = observe_point_set_mode_a(
                    cell.true_calibration(),
                    &poses.world_se3_cam_eih,
                    &true_world_se3_obj,
                    &target_pts,
                    &goal_pixels,
                    cfg.timing.pixel_noise_std_px,
                    &mut rng,
                )?;
                pt_queue.push_capture(
                    CameraId::EyeInHand,
                    t_sim,
                    assumed_cam_pose_now,
                    &cfg.timing,
                    &mut rng,
                    status,
                    quality,
                    payload,
                );
            } else {
                let (status, quality, payload) = observe_local_edge_mode_a(
                    cell.true_calibration(),
                    cell.assumed_calibration(),
                    &poses.world_se3_cam_eih,
                    &assumed_cam_pose_now,
                    &poses.world_se3_tcp,
                    &true_world_se3_obj,
                    cfg.timing.pixel_noise_std_px,
                    &mut rng,
                )?;
                edge_queue.push_capture(
                    CameraId::EyeInHand,
                    t_sim,
                    assumed_cam_pose_now,
                    &cfg.timing,
                    &mut rng,
                    status,
                    quality,
                    payload,
                );
            }
        }

        // Deliver ready observations whose arrival_time_s <= t_sim.
        if is_setpoint {
            if let Some(env) = pt_queue.poll_ready(t_sim) {
                latest_pt_obs = Some(env);
            }
        } else if let Some(env) = edge_queue.poll_ready(t_sim) {
            latest_edge_obs = Some(env);
        }

        // Compute controller command strictly from AssumedCalibration & ObservationEnvelope.
        let command = match cfg.controller {
            ControllerMode::Pbvs => pbvs.step(
                t_sim,
                cell.robot(),
                &q,
                cell.assumed_calibration(),
                latest_pt_obs.as_ref(),
            )?,
            ControllerMode::Ibvs => ibvs.step(
                t_sim,
                cell.robot(),
                &q,
                cell.assumed_calibration(),
                latest_pt_obs.as_ref(),
            )?,
            ControllerMode::ContourClosedLoop => contour_ctrl.step(
                t_sim,
                cell.robot(),
                &q,
                cell.assumed_calibration(),
                latest_edge_obs.as_ref(),
            )?,
            ControllerMode::OpenLoopBaseline => {
                open_loop_ctrl.step(cell.robot(), &q, cell.assumed_calibration())
            }
        };

        let (mut obs_summary, nees) = if is_setpoint {
            let summary = match latest_pt_obs.as_ref() {
                Some(env) => ObservationSummary {
                    seq: Some(env.seq),
                    status: effective_obs_status(t_sim, env, cfg.pbvs.safety.max_stale_s),
                    age_ms: (t_sim - env.capture_time_s).max(0.0) * 1000.0,
                    quality: env.quality,
                    observed_lateral_mm: None,
                    sigma_lat_mm: None,
                    sigma_yaw_deg: None,
                    perception_lat_err_mm: None,
                    perception_yaw_err_deg: None,
                    is_predicted: false,
                },
                None => ObservationSummary {
                    seq: None,
                    status: ObservationStatus::Lost,
                    age_ms: 0.0,
                    quality: 0.0,
                    observed_lateral_mm: None,
                    sigma_lat_mm: None,
                    sigma_yaw_deg: None,
                    perception_lat_err_mm: None,
                    perception_yaw_err_deg: None,
                    is_predicted: false,
                },
            };
            (summary, None)
        } else {
            match latest_edge_obs.as_ref() {
                Some(env) => {
                    let eff = effective_obs_status(t_sim, env, cfg.contour.safety.max_stale_s);
                    let cov = env.payload.as_ref().and_then(|p| p.covariance);
                    let mut perc_lat = None;
                    let mut perc_yaw = None;
                    let mut nees_val = None;
                    if eff.is_usable()
                        && let (Some(obs), Some(cov)) = (env.payload.as_ref(), cov)
                    {
                        let obj_cap = poses.world_se3_table
                            * cfg
                                .object_motion
                                .table_se3_object(&cfg.initial_object_pose, env.capture_time_s);
                        let p_obj = obj_cap.inverse() * Point3::from(obs.edge_point_world_m);
                        let est_lat = m_to_mm(p_obj.y);
                        let t_true_w = obj_cap.rotation * Vector3::x();
                        let est_yaw_deg = wrap_angle_rad(
                            obs.tangent_world[1].atan2(obs.tangent_world[0])
                                - t_true_w.y.atan2(t_true_w.x),
                        )
                        .to_degrees();
                        perc_lat = Some(est_lat);
                        perc_yaw = Some(est_yaw_deg);
                        nees_val = Some(compute_2d_nees(est_lat, est_yaw_deg, &cov));
                    }
                    (
                        ObservationSummary {
                            seq: Some(env.seq),
                            status: eff,
                            age_ms: (t_sim - env.capture_time_s).max(0.0) * 1000.0,
                            quality: env.quality,
                            observed_lateral_mm: env.payload.as_ref().map(|p| p.lateral_error_mm),
                            sigma_lat_mm: cov.map(|c| c.var_lat_mm2.sqrt()),
                            sigma_yaw_deg: cov.map(|c| c.var_yaw_deg2.sqrt()),
                            perception_lat_err_mm: perc_lat,
                            perception_yaw_err_deg: perc_yaw,
                            is_predicted: false,
                        },
                        nees_val,
                    )
                }
                None => (
                    ObservationSummary {
                        seq: None,
                        status: ObservationStatus::Lost,
                        age_ms: 0.0,
                        quality: 0.0,
                        observed_lateral_mm: None,
                        sigma_lat_mm: None,
                        sigma_yaw_deg: None,
                        perception_lat_err_mm: None,
                        perception_yaw_err_deg: None,
                        is_predicted: false,
                    },
                    None,
                ),
            }
        };
        obs_summary.is_predicted = contour_ctrl.last_step_was_predicted();

        // Independent ground-truth evaluation (never visible to controller).
        let error = if is_setpoint {
            let desired_true_cam = true_world_se3_obj * object_se3_cam_goal;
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
                cross_track_mm: ct_mm,
                along_track_mm: m_to_mm(cam_err.translation.vector.x),
                standoff_mm: m_to_mm(
                    (poses.world_se3_cam_eih.translation.vector.z - table_z_m)
                        - cfg.contour.desired_standoff_m,
                ),
                yaw_deg,
                pose_pos_mm: pos_mm,
                pose_rot_deg: rot_deg,
                progress_frac: if command.status == ControllerStatus::Converged {
                    1.0
                } else {
                    0.0
                },
            }
        } else {
            let tcp_in_obj = true_world_se3_obj.inverse() * poses.world_se3_tcp;
            let tcp_x_in_obj = tcp_in_obj.rotation * Vector3::x();
            let ct_mm =
                m_to_mm(tcp_in_obj.translation.vector.y) - cfg.contour.desired_lateral_offset_mm;
            let yaw_deg = wrap_angle_rad(tcp_x_in_obj.y.atan2(tcp_x_in_obj.x)).to_degrees();
            let standoff_mm = m_to_mm(
                (poses.world_se3_cam_eih.translation.vector.z - table_z_m)
                    - cfg.contour.desired_standoff_m,
            );
            let progress_frac = ((tcp_in_obj.translation.vector.x + 0.08) / 0.16).clamp(0.0, 1.0);
            TaskError {
                cross_track_mm: ct_mm,
                along_track_mm: m_to_mm(tcp_in_obj.translation.vector.x),
                standoff_mm,
                yaw_deg,
                pose_pos_mm: ct_mm.hypot(standoff_mm),
                pose_rot_deg: yaw_deg.abs(),
                progress_frac,
            }
        };

        let manip = cell.robot().manipulability(&q);
        let overlay = latest_edge_obs
            .as_ref()
            .and_then(|e| e.payload.as_ref())
            .and_then(|p| p.overlay.clone());

        // Step simulated stateful actuator toward commanded joint velocities.
        let act = act_state.step(
            cell.robot(),
            &cfg.actuator,
            &q,
            &q_dot,
            &command.joint_vel_rad_s,
            cfg.dt_s,
            &mut rng,
        );

        let wall_step_ms = step_wall_start.elapsed().as_secs_f64() * 1000.0;
        let assumed_tcp_now = cell.robot().tcp_pose(&q);
        steps.push(StepRecord {
            step: step_idx,
            sim_time_s: t_sim,
            wall_step_ms,
            q: q.clone(),
            q_dot: q_dot.clone(),
            true_world_se3_tcp: poses.world_se3_tcp,
            true_world_se3_cam: poses.world_se3_cam_eih,
            true_world_se3_object: true_world_se3_obj,
            assumed_world_se3_tcp: Some(assumed_tcp_now),
            assumed_world_se3_cam: Some(assumed_cam_pose_now),
            has_ground_truth_poses: true,
            observation: obs_summary,
            assumed_calibration_version: cell.assumed_calibration().inner().version.clone(),
            command,
            actuator_saturated: act.saturated,
            manipulability: manip,
            min_joint_margin_rad: act.min_joint_margin_rad,
            error,
            nees,
            recovery_event: None,
            overlay,
            profile_3d_world_m: Vec::new(),
            estimated_normal_world: None,
            groove_area_mm2: None,
            commanded_feed_mm_s: None,
            cross_sensor_residual_px: None,
        });

        q = act.q;
        true_q = act.true_q;
        q_dot = act.q_dot;
    }

    let total_wall_time_ms = run_start.elapsed().as_secs_f64() * 1000.0;
    let summary = summarize_run(&steps, total_wall_time_ms, &cfg.gate);

    Ok(ExperimentLog {
        schema_version: 1,
        scenario_id: cfg.id.slug().to_owned(),
        fidelity: cfg.fidelity,
        seed: cfg.seed,
        upstream_pins: UPSTREAM_PINS.to_owned(),
        config: serde_json::to_value(cfg)?,
        steps,
        summary,
        planned_path_world_m: Vec::new(),
    })
}

pub(crate) fn effective_obs_status<T>(
    t_sim: f64,
    env: &ObservationEnvelope<T>,
    max_stale_s: f64,
) -> ObservationStatus {
    if !env.status.is_usable() {
        env.status
    } else if (t_sim - env.capture_time_s) > max_stale_s + 1e-9 {
        ObservationStatus::Stale
    } else {
        env.status
    }
}

/// Run a parameter sweep over observation delay (ms) on `base_cfg`.
pub fn run_sweep(base_cfg: &ScenarioConfig, delays_ms: &[f64]) -> Result<Vec<SweepPoint>> {
    let mut points = Vec::with_capacity(delays_ms.len());
    for &delay_ms in delays_ms {
        let mut cfg = base_cfg.clone();
        cfg.timing.delay_s = delay_ms * 1e-3;
        let log = run_scenario(&cfg)?;
        points.push(SweepPoint {
            param_name: "delay_ms".to_owned(),
            param_value: delay_ms,
            cross_track_rms_mm: log.summary.cross_track_rms_mm,
            cross_track_max_mm: log.summary.cross_track_max_mm,
            yaw_rms_deg: log.summary.yaw_rms_deg,
            success: log.summary.success,
            wall_time_ms: log.summary.total_wall_time_ms,
        });
    }
    Ok(points)
}
