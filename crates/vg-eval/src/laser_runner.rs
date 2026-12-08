//! E5 Calibrated 3D laser-stripe surface, multi-joint & dual-sensor spatial seam-following runner.

use std::time::Instant;

use anyhow::{Context, Result};
use etendue_kinematics::IkOptions;
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use vg_control::{LaserGuidancePhase, Surface3dController, desired_surface_camera_rotation};
use vg_core::frames::{m_to_mm, mm_to_m};
use vg_core::{
    CameraId, DeterministicRng, ExperimentLog, LocalSurfaceSeamObservation, ObservationEnvelope,
    ObservationStatus, ObservationSummary, Pose2D, RecoveryEvent, RecoveryEventKind, StepRecord,
    StereoRigMode, TaskError,
};
use vg_perception::{
    LaserSeamTracker, LaserSeamTrackerConfig, check_overhead_stripe_consistency,
    localize_surface_from_overhead, localize_surface_from_stereo_overhead,
};
use vg_sim::workcell::DEFAULT_INITIAL_Q;
use vg_sim::{
    ActuatorState, ObservationQueue, Surface3D, Workcell, render_laser_stripe_image_with_hazards,
    render_surface_overhead_image, render_surface_stereo_view,
};
use vision_metrology::Image;

use crate::frame_sink::EihFrameSink;
use crate::metrics::summarize_run;
use crate::runner::UPSTREAM_PINS;
use crate::scenarios::{LaserSensorMode, ScenarioConfig, ScenarioId};
use crate::sim_loop::{apply_joint_bias, effective_obs_status};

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
        ScenarioId::E5LapJointLaser => Surface3D::LapJointSeam {
            origin_world_m: origin,
            tilt_x_deg: 7.0,
            tilt_y_deg: -8.0,
            seam_half_length_m: 0.14,
            step_height_m: 0.004,
        },
        ScenarioId::E5FilletCornerLaser => Surface3D::FilletCornerSeam {
            origin_world_m: origin,
            tilt_x_deg: 6.0,
            tilt_y_deg: -7.0,
            seam_half_length_m: 0.14,
            dihedral_deg: 100.0,
        },
        ScenarioId::E5VariableGapAdaptiveSpeed => Surface3D::CurvedVariableGapSeam {
            origin_world_m: origin,
            tilt_x_deg: 6.0,
            tilt_y_deg: -8.0,
            seam_half_length_m: 0.14,
            lateral_amp_m: 0.012,
            lateral_wavelength_m: 0.24,
            groove_depth_min_m: 0.0020,
            groove_depth_max_m: 0.0048,
            groove_half_width_min_m: 0.0038,
            groove_half_width_max_m: 0.0080,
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

/// Rigid SE(3) panel base shift around `origin` from `cfg.laser.panel_pose_offset_mm_deg`.
#[must_use]
pub fn panel_base_delta_iso(cfg: &ScenarioConfig, origin: [f64; 3]) -> Isometry3<f64> {
    let [dx_mm, dy_mm, dyaw_deg] = cfg.laser.panel_pose_offset_mm_deg;
    let world_se3_origin = Isometry3::translation(origin[0], origin[1], origin[2]);
    let local = Pose2D::from_mm_deg(dx_mm, dy_mm, dyaw_deg).to_isometry();
    world_se3_origin * local * world_se3_origin.inverse()
}

/// Compute initial wrist camera pose at `t = 0` honoring sensor mode, search offsets, and
/// trailing tool look-ahead.
#[must_use]
pub fn initial_wrist_camera_pose(
    cfg: &ScenarioConfig,
    surface: &Surface3D,
    world_se3_surface_delta_0: &Isometry3<f64>,
) -> Isometry3<f64> {
    let u_start = if cfg.laser.control.adaptive_speed_enabled {
        -0.085_f64
    } else {
        -0.055_f64
    };
    let f0_raw = surface.eval_seam(u_start);
    let p_raw = Vector3::from_row_slice(&f0_raw.point_world_m);
    let t_raw = Vector3::from_row_slice(&f0_raw.tangent_world);
    let n_raw = Vector3::from_row_slice(&f0_raw.normal_world);
    let standoff = cfg.laser.control.desired_standoff_m;

    if cfg.laser.sensor_mode == LaserSensorMode::OverheadGuided {
        // Park at nominal table seam start, blind to `panel_pose_offset_mm_deg`.
        return Isometry3::from_parts(
            Translation3::from(p_raw + n_raw * standoff),
            desired_surface_camera_rotation(t_raw, n_raw),
        );
    }

    let p0 = (world_se3_surface_delta_0 * Point3::from(p_raw)).coords;
    let t0 = (world_se3_surface_delta_0.rotation * t_raw).normalize();
    let n0 = (world_se3_surface_delta_0.rotation * n_raw).normalize();
    let b_pos = n0.cross(&t0).normalize();

    let [du_mm, dv_mm, dn_mm, dyaw_deg] = cfg.laser.initial_search_offset_mm_deg;
    let lookahead_u = if cfg.laser.control.search_enabled {
        0.0
    } else {
        cfg.laser.control.tool_lookahead_m
    };

    let cam_pos = p0
        + n0 * (standoff + mm_to_m(dn_mm))
        + t0 * (lookahead_u + mm_to_m(du_mm))
        + b_pos * mm_to_m(dv_mm);
    let base_rot = desired_surface_camera_rotation(t0, n0);
    let yaw_rot = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), dyaw_deg.to_radians());
    Isometry3::from_parts(Translation3::from(cam_pos), base_rot * yaw_rot)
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
    /// Total 3D outlier samples rejected by spatter/median filtering.
    pub total_spatter_rejected: usize,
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
    let cell = Workcell::new_with_calibration(
        &cfg.calibration_mismatch,
        &cfg.laser_mismatch,
        &cfg.stereo_mismatch,
    )?;
    let mut rng = DeterministicRng::new(cfg.seed);
    let surface = surface_for_scenario(cfg, cell.table_centre_world_m());
    let surf_origin = surface.origin_world_m();
    let world_se3_surf_origin =
        Isometry3::translation(surf_origin[0], surf_origin[1], surf_origin[2]);
    let [off_x_mm, off_y_mm, off_yaw_deg] = cfg.laser.panel_pose_offset_mm_deg;
    let panel_offset_local = Pose2D::from_mm_deg(off_x_mm, off_y_mm, off_yaw_deg).to_isometry();

    let delta_0 = cfg.object_motion.table_se3_object(&Pose2D::identity(), 0.0);
    let world_se3_object_0 = world_se3_surf_origin * panel_offset_local * delta_0;
    let world_se3_surface_delta_0 = world_se3_object_0 * world_se3_surf_origin.inverse();

    let mut surf_cfg = cfg.laser.control;
    surf_cfg.safety = cfg.contour.safety;
    surf_cfg.dls = cfg.contour.dls;

    let desired_cam_start = initial_wrist_camera_pose(cfg, &surface, &world_se3_surface_delta_0);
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

    let mut tracker = LaserSeamTracker::new(LaserSeamTrackerConfig {
        joint_kind: surface.joint_kind(),
        ..LaserSeamTrackerConfig::default()
    });
    let mut controller = Surface3dController::new(surf_cfg);
    let mut obs_queue: ObservationQueue<LocalSurfaceSeamObservation> = ObservationQueue::new();
    let mut latest_obs: Option<ObservationEnvelope<LocalSurfaceSeamObservation>> = None;

    let mut planned_path_world_m: Vec<[f64; 3]> = Vec::new();
    let mut initial_overhead_event: Option<RecoveryEvent> = None;

    if cfg.laser.sensor_mode == LaserSensorMode::OverheadGuided {
        let true_poses_0 = cell.resolve_true_poses(&true_q);
        let delta_0_inv = world_se3_surface_delta_0.inverse();
        let localized = if matches!(
            cfg.stereo_rig,
            StereoRigMode::CeilingStereo | StereoRigMode::DualStereo
        ) {
            let true_stereo_ext = cell
                .true_calibration()
                .inner()
                .stereo_ext
                .as_ref()
                .context("true calibration missing stereo_ext rig")?;
            let assumed_stereo_ext = cell
                .assumed_calibration()
                .inner()
                .stereo_ext
                .as_ref()
                .context("assumed calibration missing stereo_ext rig")?;
            let (assumed_ext_left, _) = cell.assumed_world_se3_cam_ext_stereo();
            let img_l = render_surface_stereo_view(
                &surface,
                &(delta_0_inv * true_poses_0.world_se3_cam_ext_left),
                &true_stereo_ext.left,
                cfg.render.noise_std_dn.min(2.0),
                &mut rng,
            );
            let img_r = render_surface_stereo_view(
                &surface,
                &(delta_0_inv * true_poses_0.world_se3_cam_ext_right),
                &true_stereo_ext.right,
                cfg.render.noise_std_dn.min(2.0),
                &mut rng,
            );
            localize_surface_from_stereo_overhead(
                &img_l,
                &img_r,
                assumed_stereo_ext,
                &assumed_ext_left,
            )?
            .map(|p| {
                let mut n = Vector3::from_row_slice(&p.normal_world).normalize();
                if n.z < 0.0 {
                    n = -n;
                }
                (
                    p.start_world_m,
                    p.end_world_m,
                    p.tangent_world,
                    [n.x, n.y, n.z],
                    p.panel_length_m,
                    format!(
                        "stereo overhead start=({:.3}, {:.3}, {:.3}) len={:.1} mm",
                        p.start_world_m[0],
                        p.start_world_m[1],
                        p.start_world_m[2],
                        p.panel_length_m * 1000.0
                    ),
                )
            })
        } else {
            let true_ext = &cell.true_calibration().inner().external;
            let true_laser = &cell.true_calibration().inner().laser_plane;
            let ov_img = render_surface_overhead_image(
                &surface,
                &(delta_0_inv * true_ext.parent_se3_camera),
                true_ext,
                Some(&(delta_0_inv * true_poses_0.world_se3_cam_eih)),
                Some(true_laser),
                cfg.render.noise_std_dn.min(2.0),
                &mut rng,
            );
            localize_surface_from_overhead(&ov_img, cell.assumed_calibration(), 0.015)?.map(|p| {
                (
                    p.start_world_m,
                    p.end_world_m,
                    p.tangent_world,
                    [0.0, 0.0, 1.0],
                    p.panel_length_m,
                    format!(
                        "overhead PCA start=({:.3}, {:.3}) len={:.1} mm",
                        p.start_world_m[0],
                        p.start_world_m[1],
                        p.panel_length_m * 1000.0
                    ),
                )
            })
        };

        if let Some((start_w, end_w, tan_w, norm_w, _panel_len_m, detail)) = localized {
            let tgt_t = Vector3::from_row_slice(&tan_w).normalize();
            let tgt_n = Vector3::from_row_slice(&norm_w).normalize();
            let tgt_p = Vector3::from_row_slice(&start_w)
                + tgt_n * surf_cfg.desired_standoff_m
                + tgt_t * surf_cfg.tool_lookahead_m;
            let tgt_cam = Isometry3::from_parts(
                Translation3::from(tgt_p),
                desired_surface_camera_rotation(tgt_t, tgt_n),
            );
            controller.set_approach_target(tgt_cam);
            planned_path_world_m.push(start_w);
            planned_path_world_m.push(end_w);
            initial_overhead_event = Some(RecoveryEvent {
                kind: RecoveryEventKind::OverheadCoarseLocalized,
                detail,
            });
        }
    }

    let cam_period_s = 1.0 / cfg.timing.camera_fps.max(1.0);
    let mut next_capture_s = 0.0_f64;
    let n_steps = (cfg.duration_s / cfg.dt_s).round().max(1.0) as usize;
    let mut steps = Vec::with_capacity(n_steps);

    let mut normal_flip_count = 0usize;
    let mut total_grazing_rejected = 0usize;
    let mut total_spatter_rejected = 0usize;
    let mut sum_sq_3d_mm = 0.0_f64;
    let mut consecutive_wd_faults = 0usize;
    let mut watchdog_tripped = false;
    let mut seam_lock_emitted = false;
    let total_travel_span_m = 0.11_f64;

    let f0_raw = surface.eval_seam(if cfg.laser.control.adaptive_speed_enabled {
        -0.085
    } else {
        -0.055
    });
    let p0_raw = Vector3::from_row_slice(&f0_raw.point_world_m);
    let t0_raw = Vector3::from_row_slice(&f0_raw.tangent_world);

    for step_idx in 0..n_steps {
        let step_wall_start = Instant::now();
        let t_sim = step_idx as f64 * cfg.dt_s;

        let poses = cell.resolve_true_poses(&true_q);
        let assumed_cam_now = cell.assumed_world_se3_cam_eih(&q);
        let delta_local = cfg
            .object_motion
            .table_se3_object(&Pose2D::identity(), t_sim);
        let world_se3_object = world_se3_surf_origin * panel_offset_local * delta_local;
        let world_se3_surface_delta = world_se3_object * world_se3_surf_origin.inverse();
        let surface_delta_inv = world_se3_surface_delta.inverse();

        let mut step_overlay = None;
        let mut step_profile_3d: Vec<[f64; 3]> = Vec::new();
        let mut step_est_normal: Option<[f64; 3]> = None;
        let mut step_groove_area: Option<f64> = None;
        let mut step_watchdog_residual: Option<f64> = None;
        let mut step_recovery_event: Option<RecoveryEvent> = if step_idx == 0 {
            initial_overhead_event.take()
        } else {
            None
        };

        if t_sim + 1e-12 >= next_capture_s {
            next_capture_s += cam_period_s;
            let true_eih = &cell.true_calibration().inner().eye_in_hand;
            let true_laser = &cell.true_calibration().inner().laser_plane;
            let occluded = cfg
                .render_occlusion_window
                .is_some_and(|(s, e)| t_sim >= s && t_sim <= e);
            let noise_dn = cfg.render.noise_std_dn.min(3.5);
            let cam_in_unmoved = surface_delta_inv * poses.world_se3_cam_eih;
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
                render_laser_stripe_image_with_hazards(
                    &surface,
                    &cam_in_unmoved,
                    true_eih,
                    true_laser,
                    noise_dn,
                    &cfg.laser.hazards,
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
                total_spatter_rejected += obs.spatter_rejected;
                step_profile_3d = obs.profile_points_world_m.clone();
                step_est_normal = Some(obs.normal_world);
                step_groove_area = Some(obs.groove_area_mm2);

                // Check normal sign only once tracking has locked or outside blind/overhead approach.
                let is_pre_lock = !matches!(controller.phase(), LaserGuidancePhase::Tracking);
                if !is_pre_lock {
                    let obs_pt_unmoved = surface_delta_inv
                        * Point3::new(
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
                        * Vector3::from_row_slice(&tf.normal_world);
                    let dot_n = obs.normal_world[0] * tf_normal.x
                        + obs.normal_world[1] * tf_normal.y
                        + obs.normal_world[2] * tf_normal.z;
                    if dot_n < 0.0 {
                        normal_flip_count += 1;
                    }
                }

                if cfg.laser.sensor_mode == LaserSensorMode::OverheadWatchdog && !occluded {
                    let true_ext = &cell.true_calibration().inner().external;
                    let ov_img = render_surface_overhead_image(
                        &surface,
                        &(surface_delta_inv * true_ext.parent_se3_camera),
                        true_ext,
                        Some(&cam_in_unmoved),
                        Some(true_laser),
                        cfg.render.noise_std_dn.min(2.0),
                        &mut rng,
                    );
                    let wd = check_overhead_stripe_consistency(
                        &ov_img,
                        cell.assumed_calibration(),
                        &obs.profile_points_world_m,
                        surf_cfg.watchdog_max_residual_px,
                    )?;
                    step_watchdog_residual = Some(wd.residual_px);
                    if wd.fault {
                        consecutive_wd_faults += 1;
                        if consecutive_wd_faults >= surf_cfg.watchdog_fault_frames.max(1)
                            && !watchdog_tripped
                        {
                            watchdog_tripped = true;
                            let reason = format!(
                                "cross-sensor stripe residual {:.2} px > {:.2} px",
                                wd.residual_px, surf_cfg.watchdog_max_residual_px
                            );
                            controller.report_watchdog_fault(reason.clone());
                            step_recovery_event = Some(RecoveryEvent {
                                kind: RecoveryEventKind::CrossSensorCalibrationFault,
                                detail: reason,
                            });
                        }
                    } else {
                        consecutive_wd_faults = 0;
                    }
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

        let prev_phase = controller.phase();
        let command = controller.step(
            t_sim,
            cell.robot(),
            cell.assumed_calibration(),
            &q,
            &assumed_cam_now,
            latest_obs.as_ref(),
        )?;
        let next_phase = controller.phase();
        if prev_phase != LaserGuidancePhase::Tracking
            && next_phase == LaserGuidancePhase::Tracking
            && !seam_lock_emitted
        {
            seam_lock_emitted = true;
            if step_recovery_event.is_none() {
                step_recovery_event = Some(RecoveryEvent {
                    kind: RecoveryEventKind::SeamLocked,
                    detail: format!("locked onto seam at t={t_sim:.2}s"),
                });
            }
        }
        let commanded_feed_mm_s = Some(m_to_mm(controller.last_commanded_speed_m_s()));

        let (obs_summary, nees) = if let Some(ref env) = latest_obs {
            let eff_status = effective_obs_status(t_sim, env, cfg.contour.safety.max_stale_s);
            let age_ms = ((t_sim - env.capture_time_s) * 1000.0).max(0.0);
            let mut perc_lat_err_mm = None;
            let mut nees_val = None;
            let sigma_lat = env.payload.as_ref().map(|o| o.pos_sigma_mm[1]);
            if eff_status.is_usable()
                && let Some(ref o) = env.payload
            {
                let delta_cap = cfg
                    .object_motion
                    .table_se3_object(&Pose2D::identity(), env.capture_time_s);
                let obj_cap = world_se3_surf_origin * panel_offset_local * delta_cap;
                let s_delta_cap = obj_cap * world_se3_surf_origin.inverse();
                let obs_unmoved = s_delta_cap.inverse()
                    * Point3::new(
                        o.seam_point_world_m[0],
                        o.seam_point_world_m[1],
                        o.seam_point_world_m[2],
                    );
                let tf_cap =
                    surface.nearest_seam_frame([obs_unmoved.x, obs_unmoved.y, obs_unmoved.z]);
                let true_pt_cap = (s_delta_cap
                    * Point3::from(Vector3::from_row_slice(&tf_cap.point_world_m)))
                .coords;
                let true_n_cap =
                    s_delta_cap.rotation * Vector3::from_row_slice(&tf_cap.normal_world);
                let true_b_cap =
                    s_delta_cap.rotation * Vector3::from_row_slice(&tf_cap.binormal_world);
                let err_vec_cap = Vector3::from_row_slice(&o.seam_point_world_m) - true_pt_cap;
                let err_b_mm = m_to_mm(err_vec_cap.dot(&true_b_cap));
                let err_n_mm = m_to_mm(err_vec_cap.dot(&true_n_cap));
                let sigma_b = o.pos_sigma_mm[1].max(1e-3);
                let sigma_n = o.pos_sigma_mm[2].max(1e-3);
                perc_lat_err_mm = Some(err_b_mm);
                nees_val =
                    Some(0.5 * ((err_b_mm / sigma_b).powi(2) + (err_n_mm / sigma_n).powi(2)));
            }
            if step_profile_3d.is_empty()
                && let Some(ref o) = env.payload
            {
                step_profile_3d = o.profile_points_world_m.clone();
                step_est_normal = Some(o.normal_world);
                step_groove_area = Some(o.groove_area_mm2);
            }
            (
                ObservationSummary {
                    seq: Some(env.seq),
                    status: eff_status,
                    age_ms,
                    quality: env.quality,
                    observed_lateral_mm: None,
                    sigma_lat_mm: sigma_lat,
                    sigma_yaw_deg: None,
                    perception_lat_err_mm: perc_lat_err_mm,
                    perception_yaw_err_deg: None,
                    is_predicted: false,
                },
                nees_val,
            )
        } else {
            (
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
            )
        };

        // Ground-truth 3D surface evaluation at the controlled trailing torch position.
        let cam_p = poses.world_se3_cam_eih.translation.vector;
        let cam_x = poses.world_se3_cam_eih.rotation * Vector3::x();
        let torch_p = cam_p - cam_x * surf_cfg.tool_lookahead_m;
        let torch_p_unmoved = surface_delta_inv * Point3::from(torch_p);
        let true_frame =
            surface.nearest_seam_frame([torch_p_unmoved.x, torch_p_unmoved.y, torch_p_unmoved.z]);
        let true_pt = (world_se3_surface_delta
            * Point3::from(Vector3::from_row_slice(&true_frame.point_world_m)))
        .coords;
        let true_t =
            world_se3_surface_delta.rotation * Vector3::from_row_slice(&true_frame.tangent_world);
        let true_n =
            world_se3_surface_delta.rotation * Vector3::from_row_slice(&true_frame.normal_world);
        let true_b =
            world_se3_surface_delta.rotation * Vector3::from_row_slice(&true_frame.binormal_world);

        let p_goal = true_pt + true_n * surf_cfg.desired_standoff_m;
        let diff = torch_p - p_goal;
        let cross_track_mm = m_to_mm(diff.dot(&true_b));
        let standoff_mm = m_to_mm(diff.dot(&true_n));
        let p0_moved = (world_se3_surface_delta * Point3::from(p0_raw)).coords;
        let t0_moved = world_se3_surface_delta.rotation * t0_raw;
        let along_track_mm = m_to_mm((true_pt - p0_moved).dot(&t0_moved));
        let pos_3d_mm = cross_track_mm.hypot(standoff_mm);
        if controller.phase() == LaserGuidancePhase::Tracking {
            sum_sq_3d_mm += pos_3d_mm * pos_3d_mm;
        }

        let cam_view_up = -(poses.world_se3_cam_eih.rotation * Vector3::z());
        let normal_err_deg = cam_view_up
            .dot(&true_n)
            .clamp(-1.0, 1.0)
            .acos()
            .to_degrees();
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
        let assumed_tcp_now = cell.robot().tcp_pose(&q);
        steps.push(StepRecord {
            step: step_idx,
            sim_time_s: t_sim,
            wall_step_ms,
            q: q.clone(),
            q_dot: q_dot.clone(),
            true_world_se3_tcp: poses.world_se3_tcp,
            true_world_se3_cam: poses.world_se3_cam_eih,
            true_world_se3_object: world_se3_object,
            assumed_world_se3_tcp: Some(assumed_tcp_now),
            assumed_world_se3_cam: Some(assumed_cam_now),
            has_ground_truth_poses: true,
            observation: obs_summary,
            assumed_calibration_version: cell.assumed_calibration().inner().version.clone(),
            command,
            actuator_saturated: act.saturated,
            manipulability: manip,
            min_joint_margin_rad: act.min_joint_margin_rad,
            error,
            nees,
            recovery_event: step_recovery_event,
            overlay: step_overlay,
            profile_3d_world_m: step_profile_3d,
            estimated_normal_world: step_est_normal,
            groove_area_mm2: step_groove_area,
            commanded_feed_mm_s,
            cross_sensor_residual_px: step_watchdog_residual,
        });

        q = act.q;
        true_q = act.true_q;
        q_dot = act.q_dot;
    }

    let total_wall_time_ms = run_start.elapsed().as_secs_f64() * 1000.0;
    let mut summary = summarize_run(&steps, total_wall_time_ms, &cfg.gate);
    let tracking_steps = steps
        .iter()
        .filter(|s| {
            !matches!(
                s.command.status,
                vg_core::ControllerStatus::Searching | vg_core::ControllerStatus::Approaching
            )
        })
        .count()
        .max(1);
    let surface_pos_3d_rms_mm = (sum_sq_3d_mm / tracking_steps as f64).sqrt();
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
        planned_path_world_m,
    };

    Ok(E5RunDiagnostics {
        log,
        normal_flip_count,
        total_grazing_rejected,
        total_spatter_rejected,
        surface_pos_3d_rms_mm,
    })
}
