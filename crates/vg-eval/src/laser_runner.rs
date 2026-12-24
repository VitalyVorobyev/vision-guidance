//! E5 Calibrated 3D laser-stripe surface, multi-joint & dual-sensor spatial seam-following runner.

use anyhow::{Context, Result};
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use vg_control::{
    LaserGuidancePhase, Surface3dControlConfig, Surface3dController,
    desired_surface_camera_rotation,
};
use vg_core::frames::{m_to_mm, mm_to_m};
use vg_core::{
    ControllerStatus, DeterministicRng, ExperimentLog, LocalSurfaceSeamObservation,
    ObservationSummary, OverlaySnapshot2D, Pose2D, RecoveryEvent, RecoveryEventKind, RobotCommand,
    SeamDirectionSource, SeamPointBasis, StepRecord, StereoPitchVerdict, StereoRigMode,
    StereoStepExt, TaskError,
};
use vg_perception::{
    GrooveCut, LaserSeamTracker, LaserSeamTrackerConfig, check_overhead_stripe_consistency,
    localize_surface_from_overhead, localize_surface_from_stereo_overhead,
};
use vg_sim::workcell::ResolvedCellPoses;
use vg_sim::{
    Cell, ObjectMotion, Surface3D, Workcell, render_laser_stripe_image_with_hazards,
    render_surface_overhead_image, render_surface_stereo_view,
};
use vision_metrology::Image;

use crate::calibration_fault::{fail_on, false_alarm, stripe_disagreement_px};
use crate::contour_travel::PartJump;
use crate::frame_sink::{EihFrameSink, RunOptions};
use crate::joint_limits::add_failures;
use crate::metrics::summarize_scenario;
use crate::run_files::RunFiles;
use crate::scenarios::{LaserSensorMode, ScenarioConfig, ScenarioId};
use crate::seam_travel::SeamTravel;
use crate::sim_loop::{
    Capture, LoopKernel, LoopMode, ObsChannel, StepCtx, StepExtras, run_loop, solve_camera_ik,
};
use crate::wall_clock::WallClock;
use crate::workcell::scenario_workcell;

/// Construct the [`Surface3D`] for an E5 scenario: honors an explicit `cfg.surface_3d`
/// override when provided, otherwise constructs the preset surface on the table, along its axes.
#[must_use]
pub fn surface_for_scenario(cfg: &ScenarioConfig, world_se3_table: &Isometry3<f64>) -> Surface3D {
    if let Some(surf) = &cfg.surface_3d {
        return surf.clone();
    }
    let centre = world_se3_table.translation;
    let origin = [centre.x, centre.y, centre.z + 0.015];
    // A table is level, so its turn about the vertical is its whole rotation.
    let yaw_deg = world_se3_table.rotation.euler_angles().2.to_degrees();
    match cfg.id {
        ScenarioId::E5CurvedSurfaceSeam => Surface3D::CylindricalFilletSeam {
            origin_world_m: origin,
            yaw_deg,
            radius_m: 0.28,
            roll_deg: 8.0,
            seam_half_length_m: 0.14,
            groove_depth_m: 0.0035,
            groove_half_width_m: 0.0055,
        },
        ScenarioId::E5LapJointLaser => Surface3D::LapJointSeam {
            origin_world_m: origin,
            yaw_deg,
            tilt_x_deg: 7.0,
            tilt_y_deg: -8.0,
            seam_half_length_m: 0.14,
            step_height_m: 0.004,
        },
        ScenarioId::E5FilletCornerLaser => Surface3D::FilletCornerSeam {
            origin_world_m: origin,
            yaw_deg,
            tilt_x_deg: 6.0,
            tilt_y_deg: -7.0,
            seam_half_length_m: 0.14,
            dihedral_deg: 100.0,
        },
        ScenarioId::E5VariableGapAdaptiveSpeed => Surface3D::CurvedVariableGapSeam {
            origin_world_m: origin,
            yaw_deg,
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
            yaw_deg,
            tilt_x_deg: 9.0,
            tilt_y_deg: -10.0,
            seam_half_length_m: 0.14,
            groove_depth_m: 0.0035,
            groove_half_width_m: 0.0055,
        },
    }
}

/// Rigid SE(3) panel base shift from `cfg.laser.panel_pose_offset_mm_deg`, in the panel's frame.
#[must_use]
pub(crate) fn panel_base_delta_iso(cfg: &ScenarioConfig, surface: &Surface3D) -> Isometry3<f64> {
    let [dx_mm, dy_mm, dyaw_deg] = cfg.laser.panel_pose_offset_mm_deg;
    let world_se3_origin = surface.world_se3_origin();
    let local = Pose2D::from_mm_deg(dx_mm, dy_mm, dyaw_deg).to_isometry();
    world_se3_origin * local * world_se3_origin.inverse()
}

/// Seam parameter (m) at which the path starts.
const fn path_start_u(cfg: &ScenarioConfig) -> f64 {
    if cfg.laser.control.adaptive_speed_enabled {
        -0.085
    } else {
        -0.055
    }
}

/// Initial wrist camera pose at `t = 0`: over the seam start of the drawing, with the
/// configured search offset and the look-ahead of the trailing tool.
///
/// `surface` is the panel as drawn. Where it really lies (`panel_pose_offset_mm_deg` and the
/// object motion) is not an input: the run has to find that out with its sensors.
#[must_use]
pub(crate) fn initial_wrist_camera_pose(
    cfg: &ScenarioConfig,
    surface: &Surface3D,
) -> Isometry3<f64> {
    let overhead_guided = cfg.laser.sensor_mode == LaserSensorMode::OverheadGuided;
    let [du_mm, dv_mm, dn_mm, dyaw_deg] = cfg.laser.initial_search_offset_mm_deg;
    let du_m = if overhead_guided { 0.0 } else { mm_to_m(du_mm) };
    let f0_raw = surface.eval_seam(path_start_u(cfg) + du_m);
    let p0 = Vector3::from_row_slice(&f0_raw.point_world_m);
    let t0 = Vector3::from_row_slice(&f0_raw.tangent_world);
    let n0 = Vector3::from_row_slice(&f0_raw.normal_world);
    let standoff = cfg.laser.control.camera_standoff_m();

    if overhead_guided {
        // Park right over the drawn seam start: the overhead view gives the approach target.
        return Isometry3::from_parts(
            Translation3::from(p0 + n0 * standoff),
            desired_surface_camera_rotation(t0, n0),
        );
    }

    let b_pos = n0.cross(&t0).normalize();

    let lookahead_u = if cfg.laser.control.search_enabled {
        0.0
    } else {
        cfg.laser.control.lookahead_m()
    };

    let cam_pos = p0 + n0 * (standoff + mm_to_m(dn_mm)) + t0 * lookahead_u + b_pos * mm_to_m(dv_mm);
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
    /// 3D surface position RMS error (mm): the radial norm of cross-track and stand-off, over
    /// the steps of [`vg_core::RunSummary::cross_track_rms_mm`].
    pub surface_pos_3d_rms_mm: f64,
}

/// Run an E5 3D laser-stripe surface following scenario deterministically in the built-in cell
/// and return the log with the laser diagnostics (`normal_flip_count`, `grazing_rejected`, ...).
pub fn run_laser_scenario(cfg: &ScenarioConfig) -> Result<E5RunDiagnostics> {
    run_laser_scenario_with(Cell::built_in(), cfg, RunOptions::default())
}

/// Same as [`run_laser_scenario`] in `cell` and with [`RunOptions`] (e.g. a passive frame sink for every
/// laser-stripe image fed to the tracker).
pub fn run_laser_scenario_with(
    cell: &Cell,
    cfg: &ScenarioConfig,
    opts: RunOptions<'_>,
) -> Result<E5RunDiagnostics> {
    let frame_sink = opts.frame_sink;
    let run_clock = WallClock::start();
    let files = RunFiles::for_run(cfg, opts.files, opts.workpieces)?;
    let cell = scenario_workcell(cell, cfg)?;
    let rng = DeterministicRng::new(cfg.seed);
    let (mut mode, q0) = LaserMode::new(cfg, &cell)?;
    let mut kernel = LoopKernel::new(cfg, &cell, files, rng, q0, run_clock);
    if cfg.laser.sensor_mode == LaserSensorMode::OverheadGuided {
        mode.localize_from_overhead(&mut kernel)?;
    }
    run_loop(kernel, mode, frame_sink, opts.step_sink)
}

/// Coarse seam localisation from the overhead view: start, end, tangent, normal, detail.
type OverheadSeam = ([f64; 3], [f64; 3], [f64; 3], [f64; 3], String);

/// The E5 loop: laser-stripe seam tracking on a 3D surface with the 6-DOF surface
/// controller, optional overhead coarse guidance and cross-sensor watchdog.
struct LaserMode {
    surface: Surface3D,
    world_se3_surf_origin: Isometry3<f64>,
    panel_offset_local: Isometry3<f64>,
    surf_cfg: Surface3dControlConfig,
    tracker: LaserSeamTracker,
    controller: Surface3dController,
    channel: ObsChannel<LocalSurfaceSeamObservation>,
    planned_path_world_m: Vec<[f64; 3]>,
    normal_flip_count: usize,
    total_grazing_rejected: usize,
    total_spatter_rejected: usize,
    consecutive_wd_faults: usize,
    watchdog_tripped: bool,
    /// Why the fault that the watchdog reported does not exist.
    false_alarm: Option<String>,
    seam_lock_emitted: bool,
    travel: SeamTravel,
    panel_jump: PartJump,
    p0_raw: Vector3<f64>,
    t0_raw: Vector3<f64>,
    // Per-step state.
    world_se3_surface_delta: Isometry3<f64>,
    surface_delta_inv: Isometry3<f64>,
    step_overlay: Option<OverlaySnapshot2D>,
    /// How the newest profile cuts the groove, when that is why it gives no seam point.
    groove_cut: Option<GrooveCut>,
    step_profile_3d: Vec<[f64; 3]>,
    step_est_normal: Option<[f64; 3]>,
    step_seam_basis: Option<SeamPointBasis>,
    /// Whether this step's frame had a profile but no seam point.
    step_without_seam_point: bool,
    frames_without_seam_point: usize,
    travel_without_seam_point_mm: f64,
    seam_followed_from_mm: Option<f64>,
    step_groove_area: Option<f64>,
    step_watchdog_residual: Option<f64>,
    step_watchdog_blind: bool,
    step_recovery_event: Option<RecoveryEvent>,
    step_stereo: StereoStepExt,
    commanded_feed_mm_s: Option<f64>,
}

/// Travel span along the seam that counts as full progress (m).
const TOTAL_TRAVEL_SPAN_M: f64 = 0.11;

impl LaserMode {
    /// Mode and start configuration `q0` (inverse kinematics of the initial wrist pose).
    fn new(cfg: &ScenarioConfig, cell: &Workcell) -> Result<(Self, Vec<f64>)> {
        let surface = surface_for_scenario(cfg, cell.nominal_world_se3_table());
        let world_se3_surf_origin = surface.world_se3_origin();
        let [off_x_mm, off_y_mm, off_yaw_deg] = cfg.laser.panel_pose_offset_mm_deg;
        let panel_offset_local = Pose2D::from_mm_deg(off_x_mm, off_y_mm, off_yaw_deg).to_isometry();

        let delta_0 = cfg.object_motion.table_se3_object(&Pose2D::identity(), 0.0);
        let world_se3_object_0 = world_se3_surf_origin * panel_offset_local * delta_0;
        let world_se3_surface_delta_0 = world_se3_object_0 * world_se3_surf_origin.inverse();

        let mut surf_cfg = cfg.laser.control;
        surf_cfg.safety = cfg.contour.safety;
        surf_cfg.dls = cfg.contour.dls;

        let desired_cam_start = initial_wrist_camera_pose(cfg, &surface);
        let q0 = solve_camera_ik(
            cell,
            &desired_cam_start,
            &cell
                .assumed_calibration()
                .inner()
                .eye_in_hand
                .parent_se3_camera,
            cell.home_q(),
            "IK failed for E5 initial 3D surface pose",
        )?;

        let f0_raw = surface.eval_seam(path_start_u(cfg));
        let tracker = LaserSeamTracker::new(LaserSeamTrackerConfig {
            joint_kind: surface.joint_kind(),
            pixel_sigma_px: cell
                .assumed_calibration()
                .inner()
                .uncertainty
                .pixel_noise_floor_px,
            ..LaserSeamTrackerConfig::default()
        });
        let mode = Self {
            surface,
            world_se3_surf_origin,
            panel_offset_local,
            surf_cfg,
            tracker,
            controller: Surface3dController::new(surf_cfg),
            channel: ObsChannel::new(),
            planned_path_world_m: Vec::new(),
            normal_flip_count: 0,
            total_grazing_rejected: 0,
            total_spatter_rejected: 0,
            consecutive_wd_faults: 0,
            watchdog_tripped: false,
            false_alarm: None,
            seam_lock_emitted: false,
            travel: SeamTravel::new(path_start_u(cfg), TOTAL_TRAVEL_SPAN_M),
            panel_jump: PartJump::default(),
            p0_raw: Vector3::from_row_slice(&f0_raw.point_world_m),
            t0_raw: Vector3::from_row_slice(&f0_raw.tangent_world),
            world_se3_surface_delta: world_se3_surface_delta_0,
            surface_delta_inv: world_se3_surface_delta_0.inverse(),
            step_overlay: None,
            groove_cut: None,
            step_profile_3d: Vec::new(),
            step_est_normal: None,
            step_seam_basis: None,
            step_without_seam_point: false,
            frames_without_seam_point: 0,
            travel_without_seam_point_mm: 0.0,
            seam_followed_from_mm: None,
            step_groove_area: None,
            step_watchdog_residual: None,
            step_watchdog_blind: false,
            step_recovery_event: None,
            step_stereo: StereoStepExt::default(),
            commanded_feed_mm_s: None,
        };
        Ok((mode, q0))
    }

    /// Overhead-guided start: localise the seam coarsely in the overhead (mono or stereo)
    /// image before the loop and hand the approach target to the controller. The event is
    /// logged on step 0.
    fn localize_from_overhead(&mut self, k: &mut LoopKernel<'_>) -> Result<()> {
        let cfg = k.cfg;
        let cell = k.cell;
        let true_poses_0 = cell.resolve_true_poses(&k.true_q);
        let delta_0_inv = self.surface_delta_inv;
        let ceiling_pair = matches!(
            cfg.stereo_rig,
            StereoRigMode::CeilingStereo | StereoRigMode::DualStereo
        );
        let localized: Option<OverheadSeam> = if ceiling_pair {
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
            let (assumed_ext_left, _) = cell
                .assumed_world_se3_cam_ext_stereo()
                .context("the cell has no external stereo pair")?;
            let (true_left, true_right) = true_poses_0
                .world_se3_cam_ext_stereo
                .context("the cell has no external stereo pair")?;
            let img_l = render_surface_stereo_view(
                &self.surface,
                &(delta_0_inv * true_left),
                &true_stereo_ext.left,
                cfg.render.noise_std_dn,
                &mut k.rng,
            );
            let img_r = render_surface_stereo_view(
                &self.surface,
                &(delta_0_inv * true_right),
                &true_stereo_ext.right,
                cfg.render.noise_std_dn,
                &mut k.rng,
            );
            localize_surface_from_stereo_overhead(
                &img_l,
                &img_r,
                assumed_stereo_ext,
                &assumed_ext_left,
                cell.nominal_world_se3_table(),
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
            let true_laser = cell.true_calibration().inner().laser_plane.as_ref();
            let ov_img = render_surface_overhead_image(
                &self.surface,
                &(delta_0_inv * true_ext.parent_se3_camera),
                true_ext,
                Some(&(delta_0_inv * true_poses_0.world_se3_cam_eih)),
                true_laser,
                cfg.render.noise_std_dn,
                &mut k.rng,
            );
            localize_surface_from_overhead(&ov_img, cell.assumed_calibration(), 0.015)?.map(|p| {
                (
                    p.start_world_m,
                    p.end_world_m,
                    p.tangent_world,
                    [0.0, 0.0, 1.0],
                    format!(
                        "overhead PCA start=({:.3}, {:.3}) len={:.1} mm",
                        p.start_world_m[0],
                        p.start_world_m[1],
                        p.panel_length_m * 1000.0
                    ),
                )
            })
        };

        if let Some((start_w, end_w, tan_w, norm_w, detail)) = localized {
            let tgt_t = Vector3::from_row_slice(&tan_w).normalize();
            let tgt_n = Vector3::from_row_slice(&norm_w).normalize();
            let tgt_p = Vector3::from_row_slice(&start_w)
                + tgt_n * self.surf_cfg.camera_standoff_m()
                + tgt_t * self.surf_cfg.lookahead_m();
            let tgt_cam = Isometry3::from_parts(
                Translation3::from(tgt_p),
                desired_surface_camera_rotation(tgt_t, tgt_n),
            );
            self.controller.set_approach_target(tgt_cam);
            self.planned_path_world_m.push(start_w);
            self.planned_path_world_m.push(end_w);
            // The ceiling pair has no pitch check.
            self.step_stereo.stereo_pitch_check =
                ceiling_pair.then_some(StereoPitchVerdict::NotChecked);
            self.step_recovery_event = Some(RecoveryEvent {
                kind: RecoveryEventKind::OverheadCoarseLocalized,
                detail,
            });
        }
        Ok(())
    }

    /// Cross-sensor watchdog: compare the stripe seen by the overhead camera with the
    /// wrist profile; latch a fault after `watchdog_fault_frames` consecutive failures.
    fn overhead_watchdog(
        &mut self,
        k: &mut LoopKernel<'_>,
        cam_in_unmoved: &Isometry3<f64>,
        profile_points_world_m: &[[f64; 3]],
    ) -> Result<()> {
        let cell = k.cell;
        let true_ext = &cell.true_calibration().inner().external;
        let true_laser = cell.true_calibration().inner().laser_plane.as_ref();
        let ov_img = render_surface_overhead_image(
            &self.surface,
            &(self.surface_delta_inv * true_ext.parent_se3_camera),
            true_ext,
            Some(cam_in_unmoved),
            true_laser,
            k.cfg.render.noise_std_dn,
            &mut k.rng,
        );
        let wd = check_overhead_stripe_consistency(
            &ov_img,
            cell.assumed_calibration(),
            profile_points_world_m,
            self.surf_cfg.watchdog_max_residual_px,
        )?;
        if !wd.evaluated {
            // Too little stripe in view to judge: keep the fault count as it is, and log it. The
            // run goes on, since the arm may hide the stripe.
            self.step_watchdog_blind = true;
            return Ok(());
        }
        self.step_watchdog_residual = Some(wd.residual_px);
        if wd.fault {
            self.consecutive_wd_faults += 1;
            if self.consecutive_wd_faults >= self.surf_cfg.watchdog_fault_frames.max(1)
                && !self.watchdog_tripped
            {
                self.watchdog_tripped = true;
                let noise_free_px = stripe_disagreement_px(
                    cell.true_calibration().inner(),
                    cell.assumed_calibration().inner(),
                    &self.surface,
                    &self.world_se3_surface_delta,
                    &(self.world_se3_surface_delta * cam_in_unmoved),
                )?;
                self.false_alarm =
                    false_alarm(noise_free_px, self.surf_cfg.watchdog_max_residual_px);
                let reason = format!(
                    "cross-sensor stripe residual {:.2} px > {:.2} px",
                    wd.residual_px, self.surf_cfg.watchdog_max_residual_px
                );
                self.controller.report_watchdog_fault(reason.clone());
                self.step_recovery_event = Some(RecoveryEvent {
                    kind: RecoveryEventKind::CrossSensorCalibrationFault,
                    detail: reason,
                });
            }
        } else {
            self.consecutive_wd_faults = 0;
        }
        Ok(())
    }

    /// Observation summary and perception NEES against the true seam at capture time.
    fn seam_summary(
        &mut self,
        cfg: &ScenarioConfig,
        t_sim: f64,
    ) -> (ObservationSummary, Option<f64>) {
        let latest = self.channel.latest();
        let mut summary = self.channel.summary(t_sim, cfg.contour.safety.max_stale_s);
        let Some(env) = latest else {
            return (summary, None);
        };
        let mut nees = None;
        let seam = env.payload.as_ref().and_then(|o| o.seam);
        summary.sigma_lat_mm = seam.map(|s| s.pos_sigma_mm[1]);
        if summary.status.is_usable()
            && let Some(o) = seam
        {
            let delta_cap = cfg
                .object_motion
                .table_se3_object(&Pose2D::identity(), env.capture_time_s);
            let obj_cap = self.world_se3_surf_origin * self.panel_offset_local * delta_cap;
            let s_delta_cap = obj_cap * self.world_se3_surf_origin.inverse();
            let obs_unmoved = s_delta_cap.inverse() * Point3::from(o.point_world_m);
            let tf_cap =
                self.surface
                    .nearest_seam_frame([obs_unmoved.x, obs_unmoved.y, obs_unmoved.z]);
            let true_pt_cap =
                (s_delta_cap * Point3::from(Vector3::from_row_slice(&tf_cap.point_world_m))).coords;
            let true_n_cap = s_delta_cap.rotation * Vector3::from_row_slice(&tf_cap.normal_world);
            let true_b_cap = s_delta_cap.rotation * Vector3::from_row_slice(&tf_cap.binormal_world);
            let err_vec_cap = Vector3::from(o.point_world_m) - true_pt_cap;
            let err_b_mm = m_to_mm(err_vec_cap.dot(&true_b_cap));
            let err_n_mm = m_to_mm(err_vec_cap.dot(&true_n_cap));
            let sigma_b = o.pos_sigma_mm[1].max(1e-3);
            let sigma_n = o.pos_sigma_mm[2].max(1e-3);
            summary.perception_lat_err_mm = Some(err_b_mm);
            nees = Some(0.5 * ((err_b_mm / sigma_b).powi(2) + (err_n_mm / sigma_n).powi(2)));
        }
        if self.step_profile_3d.is_empty()
            && let Some(ref o) = env.payload
        {
            self.step_profile_3d = o.profile_points_world_m.clone();
            self.step_est_normal = o.frame.map(|f| f.normal_world);
            self.step_groove_area = Some(o.groove_area_mm2);
        }
        (summary, nees)
    }

    /// Ground-truth 3D error of the process point against the seam, and the angle between the tool
    /// axis and the surface normal (deg).
    ///
    /// The process point is where the tool works: `desired_standoff_m` along the optical axis and
    /// `tool_lookahead_m` behind the laser line. It sits on the flange at the place that the
    /// assumed hand-eye calibration gives it, as in the controller. An error of that calibration
    /// therefore moves the point on the seam, and the score shows it.
    fn truth_error(
        &mut self,
        assumed_tool_se3_cam: &Isometry3<f64>,
        motion: &ObjectMotion,
        s: &StepCtx,
    ) -> (TaskError, f64) {
        let surf_cfg = &self.surf_cfg;
        let world_se3_surface_delta = &self.world_se3_surface_delta;
        let tool = s.poses.world_se3_tcp * assumed_tool_se3_cam;
        let tool_x = tool.rotation * Vector3::x();
        let point = tool * Point3::new(-surf_cfg.lookahead_m(), 0.0, surf_cfg.camera_standoff_m());
        let point_unmoved = self.surface_delta_inv * point;
        let true_frame =
            self.surface
                .nearest_seam_frame([point_unmoved.x, point_unmoved.y, point_unmoved.z]);
        let true_pt = (world_se3_surface_delta
            * Point3::from(Vector3::from_row_slice(&true_frame.point_world_m)))
        .coords;
        let true_t =
            world_se3_surface_delta.rotation * Vector3::from_row_slice(&true_frame.tangent_world);
        let true_n =
            world_se3_surface_delta.rotation * Vector3::from_row_slice(&true_frame.normal_world);
        let true_b =
            world_se3_surface_delta.rotation * Vector3::from_row_slice(&true_frame.binormal_world);

        let diff = point.coords - true_pt;
        let cross_track_mm = m_to_mm(diff.dot(&true_b));
        let standoff_mm = m_to_mm(diff.dot(&true_n));
        let p0_moved = (world_se3_surface_delta * Point3::from(self.p0_raw)).coords;
        let t0_moved = world_se3_surface_delta.rotation * self.t0_raw;
        let along_track_mm = m_to_mm((true_pt - p0_moved).dot(&t0_moved));
        let pos_3d_mm = cross_track_mm.hypot(standoff_mm);

        let tool_up = -(tool.rotation * Vector3::z());
        let normal_err_deg = tool_up.dot(&true_n).clamp(-1.0, 1.0).acos().to_degrees();
        // Rotation about the normal: the tool x axis seen in the tangent plane.
        let yaw_deg = tool_x
            .dot(&true_n.cross(&true_t))
            .atan2(tool_x.dot(&true_t))
            .to_degrees();
        let pose_rot_deg = desired_surface_camera_rotation(true_t, true_n)
            .angle_to(&tool.rotation)
            .to_degrees();
        if let Some(before_se3_now) = self.panel_jump.since_last_step(motion, s) {
            let origin = &self.world_se3_surf_origin;
            let before = origin * before_se3_now * origin.inverse() * point_unmoved;
            self.travel.panel_jumped(
                &self.surface,
                before.coords.into(),
                point_unmoved.coords.into(),
            );
        }
        let travelled_m = self
            .travel
            .advance_to(&self.surface, point_unmoved.coords.into());
        let progress_frac = (travelled_m / TOTAL_TRAVEL_SPAN_M).clamp(0.0, 1.0);

        let error = TaskError {
            cross_track_mm: Some(cross_track_mm),
            along_track_mm,
            standoff_mm: Some(standoff_mm),
            yaw_deg: Some(yaw_deg),
            pose_pos_mm: Some(pos_3d_mm),
            pose_rot_deg: Some(pose_rot_deg),
            tilt_along_deg: None,
            tilt_across_deg: None,
            progress_frac: Some(progress_frac),
        };
        (error, normal_err_deg)
    }
}

impl LoopMode for LaserMode {
    type Outcome = E5RunDiagnostics;

    fn true_world_se3_object(
        &self,
        k: &LoopKernel<'_>,
        _poses: &ResolvedCellPoses,
        t_sim: f64,
    ) -> Isometry3<f64> {
        let delta_local = k
            .cfg
            .object_motion
            .table_se3_object(&Pose2D::identity(), t_sim);
        self.world_se3_surf_origin * self.panel_offset_local * delta_local
    }

    fn begin_step(&mut self, _k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
        self.world_se3_surface_delta =
            s.true_world_se3_object * self.world_se3_surf_origin.inverse();
        self.surface_delta_inv = self.world_se3_surface_delta.inverse();
        Ok(())
    }

    fn capture(
        &mut self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        sink: Option<&mut dyn EihFrameSink>,
    ) -> Result<()> {
        let cfg = k.cfg;
        let cell = k.cell;
        let t_sim = s.t_sim;
        let true_eih = &cell.true_calibration().inner().eye_in_hand;
        let true_laser = cell
            .true_calibration()
            .inner()
            .laser_plane
            .as_ref()
            .context("the cell has no laser plane")?;
        let occluded = cfg
            .render_occlusion_window
            .is_some_and(|(s, e)| t_sim >= s && t_sim <= e);
        let noise_dn = cfg.render.noise_std_dn;
        let cam_in_unmoved = self.surface_delta_inv * s.poses.world_se3_cam_eih;
        let img = if occluded {
            let w = true_eih.resolution[0] as usize;
            let h = true_eih.resolution[1] as usize;
            let mut data = vec![20u8; w * h];
            if noise_dn > 0.0 {
                for px in &mut data {
                    *px = (20.0 + k.rng.normal(0.0, noise_dn))
                        .round()
                        .clamp(0.0, 255.0) as u8;
                }
            }
            Image::from_vec(w, h, data).expect("valid occluded image dims")
        } else {
            render_laser_stripe_image_with_hazards(
                &self.surface,
                &cam_in_unmoved,
                true_eih,
                true_laser,
                noise_dn,
                &cfg.laser.hazards,
                &mut k.rng,
            )
        };
        if let Some(sink) = sink {
            sink.on_eih_frame(s.step_idx, t_sim, &img);
        }
        let outcome = self.tracker.extract(
            &img,
            cell.assumed_calibration(),
            &s.assumed_cam_cap,
            self.controller.seam_direction(),
        )?;
        self.total_grazing_rejected += outcome.grazing_rejected;
        self.step_overlay = Some(outcome.overlay);
        self.groove_cut = outcome.groove_cut;
        if let Some(ref obs) = outcome.observation {
            self.total_spatter_rejected += obs.spatter_rejected;
            self.step_profile_3d = obs.profile_points_world_m.clone();
            self.step_est_normal = obs.frame.map(|f| f.normal_world);
            self.step_seam_basis = obs.seam.map(|s| s.basis);
            self.step_without_seam_point = obs.seam.is_none();
            self.step_groove_area = Some(obs.groove_area_mm2);

            // Check normal sign only once tracking has locked or outside blind/overhead approach.
            let is_pre_lock = !matches!(self.controller.phase(), LaserGuidancePhase::Tracking);
            if !is_pre_lock && let Some(frame) = obs.frame {
                let obs_pt_unmoved =
                    self.surface_delta_inv * Point3::from(obs.surface_point_world_m);
                let tf = self.surface.nearest_seam_frame([
                    obs_pt_unmoved.x,
                    obs_pt_unmoved.y,
                    obs_pt_unmoved.z,
                ]);
                let tf_normal = self.world_se3_surface_delta.rotation
                    * Vector3::from_row_slice(&tf.normal_world);
                if Vector3::from(frame.normal_world).dot(&tf_normal) < 0.0 {
                    self.normal_flip_count += 1;
                }
            }

            if cfg.laser.sensor_mode == LaserSensorMode::OverheadWatchdog && !occluded {
                self.overhead_watchdog(k, &cam_in_unmoved, &obs.profile_points_world_m)?;
            }
        }
        k.push(
            &mut self.channel,
            Capture::eih(s, outcome.status, outcome.quality, outcome.observation),
        );
        Ok(())
    }

    fn deliver(&mut self, _k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
        self.channel.poll(s.t_sim);
        Ok(())
    }

    fn control(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<RobotCommand> {
        let cell = k.cell;
        let prev_phase = self.controller.phase();
        let mut command = self.controller.step(
            s.t_sim,
            cell.robot(),
            &k.q,
            cell.assumed_calibration(),
            &s.assumed_cam_now,
            self.channel.latest(),
        )?;
        let next_phase = self.controller.phase();
        if let Some(cut) = self.groove_cut
            && command.status != ControllerStatus::Tracking
        {
            command.reason = Some(match command.reason.take() {
                Some(reason) => format!("{reason}: {}", cut.reason()),
                None => cut.reason().to_owned(),
            });
        }
        if prev_phase != LaserGuidancePhase::Tracking
            && next_phase == LaserGuidancePhase::Tracking
            && !self.seam_lock_emitted
        {
            self.seam_lock_emitted = true;
            if self.step_recovery_event.is_none() {
                self.step_recovery_event = Some(RecoveryEvent {
                    kind: RecoveryEventKind::SeamLocked,
                    detail: format!("locked onto seam at t={:.2}s", s.t_sim),
                });
            }
        }
        self.commanded_feed_mm_s = Some(m_to_mm(self.controller.last_commanded_speed_m_s()));
        Ok(command)
    }

    fn score(
        &mut self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        _command: &RobotCommand,
    ) -> Result<StepExtras> {
        let (observation, nees) = self.seam_summary(k.cfg, s.t_sim);
        let tool_se3_cam = &k
            .cell
            .assumed_calibration()
            .inner()
            .eye_in_hand
            .parent_se3_camera;
        let (error, normal_err_deg) = self.truth_error(tool_se3_cam, &k.cfg.object_motion, s);
        let travelled_mm = m_to_mm(error.progress_frac.unwrap_or(0.0) * TOTAL_TRAVEL_SPAN_M);
        if std::mem::take(&mut self.step_without_seam_point) {
            self.frames_without_seam_point += 1;
            self.travel_without_seam_point_mm = travelled_mm;
        }
        let direction_source = self.controller.seam_direction_source();
        if direction_source == Some(SeamDirectionSource::Measured)
            && self.controller.phase() == LaserGuidancePhase::Tracking
        {
            self.seam_followed_from_mm
                .get_or_insert(error.along_track_mm);
        }
        Ok(StepExtras {
            nees,
            recovery_event: self.step_recovery_event.take(),
            overlay: self.step_overlay.take(),
            profile_3d_world_m: std::mem::take(&mut self.step_profile_3d),
            estimated_normal_world: self.step_est_normal.take(),
            seam_direction_source: direction_source,
            seam_direction: self.controller.seam_direction().copied(),
            // After a stop there is no direction any more, although this frame was measured with it.
            seam_point_basis: self.step_seam_basis.take().filter(|basis| {
                *basis != SeamPointBasis::WithDirection
                    || direction_source == Some(SeamDirectionSource::Measured)
            }),
            groove_area_mm2: self.step_groove_area.take(),
            commanded_feed_mm_s: self.commanded_feed_mm_s.take(),
            cross_sensor_residual_px: self.step_watchdog_residual.take(),
            cross_sensor_unevaluated: std::mem::take(&mut self.step_watchdog_blind),
            normal_err_deg: Some(normal_err_deg),
            stereo: std::mem::take(&mut self.step_stereo),
            ..StepExtras::new(observation, error)
        })
    }

    fn finish(self, k: LoopKernel<'_>, steps: Vec<StepRecord>) -> Result<E5RunDiagnostics> {
        let cfg = k.cfg;
        let mut summary = summarize_scenario(&steps, k.total_wall_ms(), cfg);
        summary.laser.seam_followed_from_mm = self.seam_followed_from_mm;
        if self.frames_without_seam_point > 0 {
            summary.laser.frames_without_seam_point = Some(self.frames_without_seam_point);
            summary.laser.travel_without_seam_point_mm = Some(self.travel_without_seam_point_mm);
        }
        let surface_pos_3d_rms_mm = summary
            .cross_track_rms_mm
            .unwrap_or(f64::NAN)
            .hypot(summary.standoff_rms_mm.unwrap_or(f64::NAN));
        let normal_flip_count = self.normal_flip_count;
        if cfg.gate.expect_stopped.is_none() && normal_flip_count > 0 {
            let reason = format!("normal_flip_count={normal_flip_count} > 0");
            add_failures(&mut summary, [reason]);
        }
        fail_on(self.false_alarm, &mut summary);
        let log = k.experiment_log(steps, summary, self.planned_path_world_m)?;
        Ok(E5RunDiagnostics {
            log,
            normal_flip_count,
            total_grazing_rejected: self.total_grazing_rejected,
            total_spatter_rejected: self.total_spatter_rejected,
            surface_pos_3d_rms_mm,
        })
    }
}
