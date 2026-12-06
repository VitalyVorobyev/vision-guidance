//! E5 Calibrated 3D laser-stripe surface & spatial seam-following runner.

use std::time::Instant;

use anyhow::{Context, Result};
use etendue_kinematics::IkOptions;
use nalgebra::{Isometry3, Translation3, Vector3};
use vg_control::{Surface3dControlConfig, Surface3dController, desired_surface_camera_rotation};
use vg_core::frames::m_to_mm;
use vg_core::{
    CameraId, DeterministicRng, ExperimentLog, LocalSurfaceSeamObservation, ObservationEnvelope,
    ObservationStatus, ObservationSummary, Pose2D, StepRecord, TaskError,
};
use vg_perception::{LaserSeamTracker, LaserSeamTrackerConfig};
use vg_sim::workcell::DEFAULT_INITIAL_Q;
use vg_sim::{ActuatorState, ObservationQueue, Surface3D, Workcell, render_laser_stripe_image};
use vision_metrology::Image;

use crate::frame_sink::EihFrameSink;
use crate::metrics::summarize_run;
use crate::runner::{UPSTREAM_PINS, apply_joint_bias, effective_obs_status};
use crate::scenarios::{ScenarioConfig, ScenarioId};

/// Construct the [`Surface3D`] for an E5 scenario: honors an explicit `cfg.surface_3d`
/// override when provided, otherwise constructs the preset surface anchored on the worktable.
#[must_use]
pub fn surface_for_scenario(cfg: &ScenarioConfig, table_centre_world_m: [f64; 3]) -> Surface3D {
    if let Some(surf) = &cfg.surface_3d {
        return surf.clone();
    }
    let origin = [
        table_centre_world_m[0],
        table_centre_world_m[1],
        table_centre_world_m[2] + 0.015,
    ];
    match cfg.id {
        ScenarioId::E5CurvedSurfaceSeam => Surface3D::CylindricalFilletSeam {
            origin_world_m: origin,
            radius_m: 0.28,
            roll_deg: 8.0,
            seam_half_length_m: 0.14,
            groove_depth_m: 0.0035,
            groove_half_width_m: 0.0055,
        },
        _ => Surface3D::TiltedPlaneSeam {
            origin_world_m: origin,
            tilt_x_deg: 9.0,
            tilt_y_deg: -10.0,
            seam_half_length_m: 0.14,
            groove_depth_m: 0.0035,
            groove_half_width_m: 0.0055,
        },
    }
}

/// Summary report returned alongside diagnostic checks (e.g. normal flip & grazing counters).
#[derive(Clone, Debug)]
pub struct E5RunDiagnostics {
    /// Complete experiment log.
    pub log: ExperimentLog,
    /// Number of steps where estimated surface normal flipped sign against ground truth (`n_est · n_true < 0`).
    pub normal_flip_count: usize,
    /// Total scan samples rejected by `laser_line_to_profile` for `GrazingRay`.
    pub total_grazing_rejected: usize,
    /// 3D surface position RMS error (cross-track + standoff radial norm, mm).
    pub surface_pos_3d_rms_mm: f64,
}

/// Run an E5 3D laser-stripe surface following scenario deterministically.
pub fn run_laser_scenario(cfg: &ScenarioConfig) -> Result<ExperimentLog> {
    Ok(run_laser_scenario_with_diagnostics(cfg)?.log)
}

/// Run an E5 3D laser-stripe scenario and return full diagnostics (`normal_flip_count`, `grazing_rejected`).
pub fn run_laser_scenario_with_diagnostics(cfg: &ScenarioConfig) -> Result<E5RunDiagnostics> {
    run_laser_scenario_with_sink(cfg, None)
}

/// Same as [`run_laser_scenario_with_diagnostics`], additionally handing every laser-stripe
/// image fed to the tracker to an optional passive `frame_sink` (no effect on results).
pub fn run_laser_scenario_with_sink(
    cfg: &ScenarioConfig,
    mut frame_sink: Option<&mut dyn EihFrameSink>,
) -> Result<E5RunDiagnostics> {
    let run_start = Instant::now();
    let cell = Workcell::new_with_laser(&cfg.calibration_mismatch, &cfg.laser_mismatch)?;
    let mut rng = DeterministicRng::new(cfg.seed);
    let surface = surface_for_scenario(cfg, cell.table_centre_world_m());

    let u_start = -0.055_f64;
    let f0 = surface.eval_seam(u_start);
    let n0 = Vector3::new(f0.normal_world[0], f0.normal_world[1], f0.normal_world[2]);
    let t0 = Vector3::new(
        f0.tangent_world[0],
        f0.tangent_world[1],
        f0.tangent_world[2],
    );
    let p0 = Vector3::new(
        f0.point_world_m[0],
        f0.point_world_m[1],
        f0.point_world_m[2],
    );

    let surf_cfg = Surface3dControlConfig {
        safety: cfg.contour.safety,
        dls: cfg.contour.dls,
        ..Surface3dControlConfig::default()
    };

    let desired_cam_start = Isometry3::from_parts(
        Translation3::from(p0 + n0 * surf_cfg.desired_standoff_m),
        desired_surface_camera_rotation(t0, n0),
    );
    let tool0_se3_cam = cell
        .assumed_calibration()
        .inner()
        .eye_in_hand
        .parent_se3_camera;
    let base_se3_tool0 = desired_cam_start * tool0_se3_cam.inverse();
    let ik_sol = cell
        .robot()
        .ik(&base_se3_tool0, &DEFAULT_INITIAL_Q, &IkOptions::default())
        .context("IK failed for E5 initial 3D surface pose")?;

    let mut q = ik_sol.q;
    let mut true_q = apply_joint_bias(&q, &cfg.actuator);
    let mut q_dot = vec![0.0_f64; cell.robot().dof()];
    let mut act_state = ActuatorState::new(cell.robot().dof());

    let mut tracker = LaserSeamTracker::new(LaserSeamTrackerConfig::default());
    let mut controller = Surface3dController::new(surf_cfg);
    let mut obs_queue: ObservationQueue<LocalSurfaceSeamObservation> = ObservationQueue::new();
    let mut latest_obs: Option<ObservationEnvelope<LocalSurfaceSeamObservation>> = None;

    let cam_period_s = 1.0 / cfg.timing.camera_fps.max(1.0);
    let mut next_capture_s = 0.0_f64;
    let n_steps = (cfg.duration_s / cfg.dt_s).round().max(1.0) as usize;
    let mut steps = Vec::with_capacity(n_steps);

    let mut normal_flip_count = 0usize;
    let mut total_grazing_rejected = 0usize;
    let mut sum_sq_3d_mm = 0.0_f64;
    let total_travel_span_m = 0.11_f64;
    let surf_origin = surface.origin_world_m();
    let world_se3_surf_origin =
        Isometry3::translation(surf_origin[0], surf_origin[1], surf_origin[2]);

    for step_idx in 0..n_steps {
        let step_wall_start = Instant::now();
        let t_sim = step_idx as f64 * cfg.dt_s;

        let poses = cell.resolve_true_poses(&true_q);
        let assumed_cam_now = cell.assumed_world_se3_cam_eih(&q);
        let delta_local = cfg
            .object_motion
            .table_se3_object(&Pose2D::identity(), t_sim);
        let world_se3_object = world_se3_surf_origin * delta_local;
        let world_se3_surface_delta = world_se3_object * world_se3_surf_origin.inverse();
        let surface_delta_inv = world_se3_surface_delta.inverse();

        let mut step_overlay = None;
        let mut step_profile_3d: Vec<[f64; 3]> = Vec::new();
        let mut step_est_normal: Option<[f64; 3]> = None;

        if t_sim + 1e-12 >= next_capture_s {
            next_capture_s += cam_period_s;
            let true_eih = &cell.true_calibration().inner().eye_in_hand;
            let true_laser = &cell.true_calibration().inner().laser_plane;
            let occluded = cfg
                .render_occlusion_window
                .is_some_and(|(s, e)| t_sim >= s && t_sim <= e);
            let noise_dn = cfg.render.noise_std_dn.min(3.5);
            let img = if occluded {
                let w = true_eih.resolution[0] as usize;
                let h = true_eih.resolution[1] as usize;
                let mut data = vec![20u8; w * h];
                if noise_dn > 0.0 {
                    for px in &mut data {
                        *px = (20.0 + rng.normal(0.0, noise_dn)).round().clamp(0.0, 255.0) as u8;
                    }
                }
                Image::from_vec(w, h, data).expect("valid occluded image dims")
            } else {
                let cam_in_unmoved = surface_delta_inv * poses.world_se3_cam_eih;
                render_laser_stripe_image(
                    &surface,
                    &cam_in_unmoved,
                    true_eih,
                    true_laser,
                    noise_dn,
                    &mut rng,
                )
            };
            if let Some(sink) = frame_sink.as_deref_mut() {
                sink.on_eih_frame(step_idx, t_sim, &img);
            }
            let travel_hint = assumed_cam_now.rotation * Vector3::x();
            let outcome = tracker.extract(
                &img,
                cell.assumed_calibration(),
                &assumed_cam_now,
                [travel_hint.x, travel_hint.y, travel_hint.z],
            )?;
            total_grazing_rejected += outcome.grazing_rejected;
            step_overlay = Some(outcome.overlay);
            if let Some(ref obs) = outcome.observation {
                step_profile_3d = obs.profile_points_world_m.clone();
                step_est_normal = Some(obs.normal_world);
                let obs_pt_unmoved = surface_delta_inv
                    * nalgebra::Point3::new(
                        obs.seam_point_world_m[0],
                        obs.seam_point_world_m[1],
                        obs.seam_point_world_m[2],
                    );
                let tf = surface.nearest_seam_frame([
                    obs_pt_unmoved.x,
                    obs_pt_unmoved.y,
                    obs_pt_unmoved.z,
                ]);
                let tf_normal = world_se3_surface_delta.rotation
                    * Vector3::new(tf.normal_world[0], tf.normal_world[1], tf.normal_world[2]);
                let dot_n = obs.normal_world[0] * tf_normal.x
                    + obs.normal_world[1] * tf_normal.y
                    + obs.normal_world[2] * tf_normal.z;
                if dot_n < 0.0 {
                    normal_flip_count += 1;
                }
            }
            obs_queue.push_capture(
                CameraId::EyeInHand,
                t_sim,
                assumed_cam_now,
                &cfg.timing,
                &mut rng,
                outcome.status,
                outcome.quality,
                outcome.observation,
            );
        }

        if let Some(arrived) = obs_queue.poll_ready(t_sim) {
            latest_obs = Some(arrived);
        }

        let command = controller.step(
            t_sim,
            cell.robot(),
            cell.assumed_calibration(),
            &q,
            &assumed_cam_now,
            latest_obs.as_ref(),
        )?;

        let obs_summary = if let Some(ref env) = latest_obs {
            let eff_status = effective_obs_status(t_sim, env, cfg.contour.safety.max_stale_s);
            let age_ms = ((t_sim - env.capture_time_s) * 1000.0).max(0.0);
            let sigma_lat = env
                .payload
                .as_ref()
                .map(|o| o.pos_sigma_mm[0].hypot(o.pos_sigma_mm[2]));
            if step_profile_3d.is_empty()
                && let Some(ref o) = env.payload
            {
                step_profile_3d = o.profile_points_world_m.clone();
                step_est_normal = Some(o.normal_world);
            }
            ObservationSummary {
                seq: Some(env.seq),
                status: eff_status,
                age_ms,
                quality: env.quality,
                observed_lateral_mm: None,
                sigma_lat_mm: sigma_lat,
                sigma_yaw_deg: None,
                perception_lat_err_mm: None,
                is_predicted: false,
            }
        } else {
            ObservationSummary {
                seq: None,
                status: ObservationStatus::Lost,
                age_ms: 0.0,
                quality: 0.0,
                observed_lateral_mm: None,
                sigma_lat_mm: None,
                sigma_yaw_deg: None,
                perception_lat_err_mm: None,
                is_predicted: false,
            }
        };

        // Ground-truth 3D surface evaluation against `surface.nearest_seam_frame(cam_pos)`.
        let cam_p = poses.world_se3_cam_eih.translation.vector;
        let cam_p_unmoved = surface_delta_inv * nalgebra::Point3::from(cam_p);
        let true_frame =
            surface.nearest_seam_frame([cam_p_unmoved.x, cam_p_unmoved.y, cam_p_unmoved.z]);
        let true_pt = world_se3_surface_delta
            * nalgebra::Point3::new(
                true_frame.point_world_m[0],
                true_frame.point_world_m[1],
                true_frame.point_world_m[2],
            );
        let true_pt = true_pt.coords;
        let true_t = world_se3_surface_delta.rotation
            * Vector3::new(
                true_frame.tangent_world[0],
                true_frame.tangent_world[1],
                true_frame.tangent_world[2],
            );
        let true_n = world_se3_surface_delta.rotation
            * Vector3::new(
                true_frame.normal_world[0],
                true_frame.normal_world[1],
                true_frame.normal_world[2],
            );
        let true_b = world_se3_surface_delta.rotation
            * Vector3::new(
                true_frame.binormal_world[0],
                true_frame.binormal_world[1],
                true_frame.binormal_world[2],
            );

        let p_goal = true_pt + true_n * surf_cfg.desired_standoff_m;
        let diff = cam_p - p_goal;
        let cross_track_mm = m_to_mm(diff.dot(&true_b));
        let standoff_mm = m_to_mm(diff.dot(&true_n));
        let p0_moved = (world_se3_surface_delta * nalgebra::Point3::from(p0)).coords;
        let t0_moved = world_se3_surface_delta.rotation * t0;
        let along_track_mm = m_to_mm((true_pt - p0_moved).dot(&t0_moved));
        let pos_3d_mm = cross_track_mm.hypot(standoff_mm);
        sum_sq_3d_mm += pos_3d_mm * pos_3d_mm;

        let cam_view_up = -(poses.world_se3_cam_eih.rotation * Vector3::z());
        let normal_err_deg = cam_view_up
            .dot(&true_n)
            .clamp(-1.0, 1.0)
            .acos()
            .to_degrees();
        let cam_x = poses.world_se3_cam_eih.rotation * Vector3::x();
        let tan_err_deg = cam_x.dot(&true_t).clamp(-1.0, 1.0).acos().to_degrees();
        let pose_rot_deg = normal_err_deg.hypot(tan_err_deg);
        let progress_frac = ((true_pt - p0_moved).norm() / total_travel_span_m).clamp(0.0, 1.0);

        let error = TaskError {
            cross_track_mm,
            along_track_mm,
            standoff_mm,
            yaw_deg: normal_err_deg,
            pose_pos_mm: pos_3d_mm,
            pose_rot_deg,
            progress_frac,
        };

        let manip = cell.robot().manipulability(&q);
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
        steps.push(StepRecord {
            step: step_idx,
            sim_time_s: t_sim,
            wall_step_ms,
            q: q.clone(),
            q_dot: q_dot.clone(),
            true_world_se3_tcp: poses.world_se3_tcp,
            true_world_se3_cam: poses.world_se3_cam_eih,
            true_world_se3_object: world_se3_object,
            observation: obs_summary,
            assumed_calibration_version: cell.assumed_calibration().inner().version.clone(),
            command,
            actuator_saturated: act.saturated,
            manipulability: manip,
            min_joint_margin_rad: act.min_joint_margin_rad,
            error,
            nees: None,
            recovery_event: None,
            overlay: step_overlay,
            profile_3d_world_m: step_profile_3d,
            estimated_normal_world: step_est_normal,
        });

        q = act.q;
        true_q = act.true_q;
        q_dot = act.q_dot;
    }

    let total_wall_time_ms = run_start.elapsed().as_secs_f64() * 1000.0;
    let mut summary = summarize_run(&steps, total_wall_time_ms, &cfg.gate);
    let surface_pos_3d_rms_mm = (sum_sq_3d_mm / steps.len().max(1) as f64).sqrt();
    if !cfg.gate.expect_stopped && normal_flip_count > 0 {
        summary.success = false;
        summary
            .failure_reasons
            .push(format!("normal_flip_count={normal_flip_count} > 0"));
    }

    let log = ExperimentLog {
        schema_version: 1,
        scenario_id: cfg.id.slug().to_owned(),
        fidelity: cfg.fidelity,
        seed: cfg.seed,
        upstream_pins: UPSTREAM_PINS.to_owned(),
        config: serde_json::to_value(cfg)?,
        steps,
        summary,
        planned_path_world_m: Vec::new(),
    };

    Ok(E5RunDiagnostics {
        log,
        normal_flip_count,
        total_grazing_rejected,
        surface_pos_3d_rms_mm,
    })
}
