//! Image-driven tier B experiment runners for E1 (external LSD),
//! E2 (unknown contour extraction & topology), and E4 (eye-in-hand contour following).

use std::time::Instant;

use anyhow::{Context, Result};
use etendue_kinematics::IkOptions;
use nalgebra::{Isometry3, Point3, Translation3, Vector3};
use serde::{Deserialize, Serialize};
use vg_control::{
    ContourFollowerController, OpenLoopPathController, desired_downward_camera_rotation,
};
use vg_core::frames::{m_to_mm, mm_to_m, wrap_angle_rad};
use vg_core::{
    CameraId, ControllerStatus, DeterministicRng, ExperimentLog, LocalEdgeObservation,
    ObservationEnvelope, ObservationStatus, ObservationSummary, RecoveryEvent, RecoveryEventKind,
    StepRecord, StereoRigMode, TaskError,
};
use vg_perception::{
    ContourDiagnostics, ContourExtractConfig, GlobalContourModel, GlobalPoseProposal,
    GlobalVerifyOutcome, LocalTrackerConfig, PartPoseConfig, ReacquireConfig, StereoEdgeConfig,
    StereoEdgeTracker, StereoPartPoseConfig, acquire_stereo_contour, build_global_contour_model,
    extract_line_lsd, extract_unknown_contour, find_global_proposal,
    make_adversarial_false_proposal, shift_curve_table_mm, track_hierarchical_edge,
    track_local_edge, verify_global_proposal,
};
use vg_sim::workcell::DEFAULT_INITIAL_Q;
use vg_sim::{
    ActuatorState, ObservationQueue, PlanarShape, RayCache, RenderConfig, SceneShapeSpec, Shading,
    TimingPerturbations, Workcell, build_ur5e_arm_capsules, render_planar_image,
    render_planar_image_with_occluders,
};
use vision_metrology::Image;
use vision_metrology::curve::Curve;

use crate::frame_sink::EihFrameSink;
use crate::hybrid_eval::acquire_external_contour_for_mode;
use crate::metrics::{compute_2d_nees, summarize_run};
use crate::runner::{UPSTREAM_PINS, apply_joint_bias, effective_obs_status};
use crate::scenarios::{ControllerMode, ScenarioConfig, ShapePreset};

/// Per-shape summary inside the E2 unknown-contour benchmark suite.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct E2ShapeResult {
    /// Human-readable shape test case name.
    pub case_name: String,
    /// Raw mask staircase RMS distance to true analytic SDF boundary (mm).
    pub staircase_rms_mm: f64,
    /// Subpixel `EdgeTracker`-refined contour RMS distance to true SDF boundary (mm).
    pub refined_rms_mm: f64,
    /// Maximum refined boundary error (mm).
    pub refined_max_mm: f64,
    /// Detailed extraction diagnostics (holes, distractors, support, offset defects).
    pub diagnostics: ContourDiagnostics,
    /// Whether a deliberate large offset triggered an explicit offset defect (`fold`/`collapse`/`self_intersection`).
    #[serde(alias = "fold_defect_detected_on_large_offset")]
    pub offset_defect_detected_on_large_offset: bool,
}

/// Complete report for E2 unknown planar contour evaluation.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct E2SuiteReport {
    /// Deterministic seed used for rendering.
    pub seed: u64,
    /// Per-shape results.
    pub cases: Vec<E2ShapeResult>,
    /// Overall pass status.
    pub success: bool,
}

/// The render settings of the external camera's acquisition image for `cfg`: the
/// scenario's own settings when its prior comes from a perturbed or frozen prior, and the
/// defaults for the classical Otsu acquisition. The Studio re-renders the external view with
/// the same settings, so it shows the image perception saw.
#[must_use]
pub fn external_render_config(cfg: &ScenarioConfig) -> RenderConfig {
    if matches!(
        cfg.external_prior_mode,
        crate::scenarios::ExternalPriorMode::Otsu
    ) {
        RenderConfig::default()
    } else {
        cfg.render.clone()
    }
}

/// Convert [`ShapePreset`] into a concrete [`SceneShapeSpec`].
#[must_use]
pub fn scene_shape_for_preset(preset: ShapePreset) -> SceneShapeSpec {
    match preset {
        ShapePreset::StraightEdge => SceneShapeSpec::single(PlanarShape::StraightEdge {
            half_length_mm: 110.0,
            half_width_mm: 24.0,
        }),
        ShapePreset::Plate => SceneShapeSpec::single(PlanarShape::Plate {
            width_mm: 112.0,
            height_mm: 72.0,
            corner_radius_mm: 28.0,
        }),
        ShapePreset::Kidney => SceneShapeSpec::single(PlanarShape::default_kidney()),
        ShapePreset::BracketL => SceneShapeSpec::single(PlanarShape::default_bracket()),
        ShapePreset::PlateWithHole => {
            SceneShapeSpec::single(PlanarShape::default_plate_with_hole())
        }
        ShapePreset::PlateVariant => SceneShapeSpec::single(PlanarShape::Plate {
            width_mm: 136.0,
            height_mm: 88.0,
            corner_radius_mm: 34.0,
        }),
    }
}

/// Resolve the scene geometry for a [`ScenarioConfig`], preferring `custom_scene` if set.
#[must_use]
pub fn scene_shape_for_config(cfg: &ScenarioConfig) -> SceneShapeSpec {
    cfg.custom_scene
        .clone()
        .unwrap_or_else(|| scene_shape_for_preset(cfg.shape_preset))
}

fn evaluate_curve_against_shape_mm(
    curve_table_mm: &Curve,
    table_se3_obj: &Isometry3<f64>,
    shape: &PlanarShape,
) -> (f64, f64) {
    let mut sum_sq = 0.0_f64;
    let mut max_err = 0.0_f64;
    let inv_obj = table_se3_obj.inverse();
    for p in curve_table_mm.points() {
        let p_table_m = Point3::new(mm_to_m(f64::from(p.x)), mm_to_m(f64::from(p.y)), 0.0);
        let p_obj_m = inv_obj * p_table_m;
        let d_mm = shape.sdf_mm([m_to_mm(p_obj_m.x), m_to_mm(p_obj_m.y)]).abs();
        sum_sq += d_mm * d_mm;
        max_err = max_err.max(d_mm);
    }
    let rms = (sum_sq / curve_table_mm.points().len().max(1) as f64).sqrt();
    (rms, max_err)
}

/// Execute the E2 unknown planar contour benchmark suite (`Kidney`, `BracketL`,
/// `PlateWithHole`, `Plate` + distractor) from tier B external images.
pub fn run_e2_contour_suite(seed: u64) -> Result<E2SuiteReport> {
    let cell = Workcell::new(&Default::default())?;
    let poses = cell.resolve_true_poses(&DEFAULT_INITIAL_Q);
    let ext_true = &cell.true_calibration().inner().external;
    let ext_cache = RayCache::build(&ext_true.params, ext_true.resolution)?;
    let mut rng = DeterministicRng::new(seed);

    let test_cases = vec![
        (
            "kidney",
            SceneShapeSpec::single(PlanarShape::default_kidney()),
            vg_core::Pose2D::from_mm_deg(8.0, -6.0, 14.0),
            -35.0_f32,
        ),
        (
            "bracket_l",
            SceneShapeSpec::single(PlanarShape::default_bracket()),
            vg_core::Pose2D::from_mm_deg(-10.0, 8.0, -12.0),
            -28.0_f32,
        ),
        (
            "plate_with_hole",
            SceneShapeSpec::single(PlanarShape::default_plate_with_hole()),
            vg_core::Pose2D::from_mm_deg(5.0, 4.0, 8.0),
            -10.0_f32,
        ),
        (
            "plate_with_distractor",
            SceneShapeSpec {
                primary: PlanarShape::Plate {
                    width_mm: 100.0,
                    height_mm: 68.0,
                    corner_radius_mm: 7.0,
                },
                distractors: vec![(
                    PlanarShape::Plate {
                        width_mm: 32.0,
                        height_mm: 24.0,
                        corner_radius_mm: 4.0,
                    },
                    [92.0, 46.0],
                )],
                distractor_styles: Vec::new(),
            },
            vg_core::Pose2D::from_mm_deg(-18.0, -8.0, 6.0),
            -40.0_f32,
        ),
    ];

    let mut cases = Vec::with_capacity(test_cases.len());
    let mut all_ok = true;

    for (name, scene_shape, obj_pose, large_offset_mm) in test_cases {
        let table_se3_obj = obj_pose.to_isometry();
        let world_se3_obj = poses.world_se3_table * table_se3_obj;

        let img = render_planar_image(
            &ext_cache,
            cell.render_context(),
            &poses.world_se3_cam_ext,
            &world_se3_obj,
            &scene_shape,
            &RenderConfig::default(),
            &mut rng,
        );

        let extracted = extract_unknown_contour(
            &img,
            cell.assumed_calibration(),
            &cell
                .assumed_calibration()
                .inner()
                .external
                .parent_se3_camera,
            None,
            -3.0,
            &ContourExtractConfig::default(),
        )?;

        let (stair_rms, _) = evaluate_curve_against_shape_mm(
            &extracted.staircase_table_mm,
            &table_se3_obj,
            &scene_shape.primary,
        );
        let (ref_rms, ref_max) = evaluate_curve_against_shape_mm(
            &extracted.refined_table_mm,
            &table_se3_obj,
            &scene_shape.primary,
        );

        // Test a large offset on each shape to verify explicit offset defect detection.
        let large_off = extracted
            .refined_table_mm
            .offset(large_offset_mm, &Default::default())?;
        let defect_detected = !large_off.is_valid();

        if ref_rms > 0.25 || ref_rms >= stair_rms || !defect_detected {
            all_ok = false;
        }

        cases.push(E2ShapeResult {
            case_name: name.to_owned(),
            staircase_rms_mm: stair_rms,
            refined_rms_mm: ref_rms,
            refined_max_mm: ref_max,
            diagnostics: extracted.diagnostics,
            offset_defect_detected_on_large_offset: defect_detected,
        });
    }

    Ok(E2SuiteReport {
        seed,
        cases,
        success: all_ok,
    })
}

fn solve_cam_pose_ik(
    cell: &Workcell,
    world_se3_cam: &Isometry3<f64>,
    seed_q: &[f64],
) -> Result<Vec<f64>> {
    let tool0_se3_cam = cell
        .assumed_calibration()
        .inner()
        .eye_in_hand
        .parent_se3_camera;
    let base_se3_tool0 = world_se3_cam * tool0_se3_cam.inverse();
    let sol = cell
        .robot()
        .ik(&base_se3_tool0, seed_q, &IkOptions::default())
        .context("IK failed for start contour pose")?;
    Ok(sol.q)
}

/// Run an image-driven experiment (E1, E2, or E4) using tier B fast image synthesis
/// and `vg-perception` (`vision-metrology`).
pub fn run_image_scenario(cfg: &ScenarioConfig) -> Result<ExperimentLog> {
    run_image_scenario_with_sink(cfg, None)
}

/// Same as [`run_image_scenario`], additionally handing every eye-in-hand image fed to
/// the tracker to an optional passive `frame_sink` (no effect on behaviour or results).
pub fn run_image_scenario_with_sink(
    cfg: &ScenarioConfig,
    mut frame_sink: Option<&mut dyn EihFrameSink>,
) -> Result<ExperimentLog> {
    let run_start = Instant::now();
    let cell = Workcell::new_with_calibration(
        &cfg.calibration_mismatch,
        &cfg.laser_mismatch,
        &cfg.stereo_mismatch,
    )?;
    let part_plane = cfg.table_se3_part_plane();
    let mut rng = DeterministicRng::new(cfg.seed);

    let ext_true = &cell.true_calibration().inner().external;
    let eih_true = &cell.true_calibration().inner().eye_in_hand;
    let ext_cache = RayCache::build(&ext_true.params, ext_true.resolution)?;
    let eih_cache = RayCache::build(&eih_true.params, eih_true.resolution)?;
    let ext_stereo_caches = if matches!(
        cfg.stereo_rig,
        StereoRigMode::CeilingStereo | StereoRigMode::DualStereo
    ) {
        let rig = cell
            .true_calibration()
            .inner()
            .stereo_ext
            .as_ref()
            .context("true calibration missing stereo_ext rig")?;
        Some((
            RayCache::build(&rig.left.params, rig.left.resolution)?,
            RayCache::build(&rig.right.params, rig.right.resolution)?,
        ))
    } else {
        None
    };
    let eih_stereo_caches = if matches!(
        cfg.stereo_rig,
        StereoRigMode::WristStereo | StereoRigMode::DualStereo
    ) {
        let rig = cell
            .true_calibration()
            .inner()
            .stereo_eih
            .as_ref()
            .context("true calibration missing stereo_eih rig")?;
        Some((
            RayCache::build(&rig.left.params, rig.left.resolution)?,
            RayCache::build(&rig.right.params, rig.right.resolution)?,
        ))
    } else {
        None
    };

    let true_poses_init = cell.resolve_true_poses(&DEFAULT_INITIAL_Q);
    let initial_table_se3_obj = cfg.initial_object_pose.to_isometry();
    let initial_world_se3_obj =
        true_poses_init.world_se3_table * part_plane * initial_table_se3_obj;
    let scene_shape = scene_shape_for_config(cfg);
    let table_z_m = cell.table_centre_world_m()[2];

    let ext_render_cfg = external_render_config(cfg);
    let ext_img = render_planar_image(
        &ext_cache,
        cell.render_context(),
        &true_poses_init.world_se3_cam_ext,
        &initial_world_se3_obj,
        &scene_shape,
        &ext_render_cfg,
        &mut rng,
    );

    let assumed_ext_cam = cell
        .assumed_calibration()
        .inner()
        .external
        .parent_se3_camera;
    let assumed_table = cell.assumed_calibration().inner().world_se3_table;
    let mut active_world_se3_plane = assumed_table;

    // E1 uses LSD external line extraction; E2/E4/E6 use ceiling stereo when configured, else Otsu or hybrid prior acquisition.
    let (prior_curve_opt, waypoints_world_m, tangents_world, prior_provenance) = if cfg.id
        == crate::ScenarioId::E1ExternalLineOpenLoop
    {
        let line = extract_line_lsd(&ext_img, cell.assumed_calibration(), &assumed_ext_cam)?;
        let n_wp = 50usize;
        let mut wps = Vec::with_capacity(n_wp + 1);
        let mut tans = Vec::with_capacity(n_wp + 1);
        for i in 0..=n_wp {
            let u = 0.12 + 0.76 * (i as f64 / n_wp as f64);
            wps.push([
                line.start_world_m[0] + u * (line.end_world_m[0] - line.start_world_m[0]),
                line.start_world_m[1] + u * (line.end_world_m[1] - line.start_world_m[1]),
                table_z_m + cfg.contour.desired_standoff_m,
            ]);
            tans.push(line.tangent_world);
        }
        (None, wps, tans, None)
    } else if let Some((ref cache_l, ref cache_r)) = ext_stereo_caches {
        let rig = cell
            .assumed_calibration()
            .inner()
            .stereo_ext
            .as_ref()
            .context("assumed calibration missing stereo_ext rig")?;
        let (assumed_ext_left, _) = cell.assumed_world_se3_cam_ext_stereo();
        let img_l = render_planar_image(
            cache_l,
            cell.render_context(),
            &true_poses_init.world_se3_cam_ext_left,
            &initial_world_se3_obj,
            &scene_shape,
            &ext_render_cfg,
            &mut rng,
        );
        let img_r = render_planar_image(
            cache_r,
            cell.render_context(),
            &true_poses_init.world_se3_cam_ext_right,
            &initial_world_se3_obj,
            &scene_shape,
            &ext_render_cfg,
            &mut rng,
        );
        let stereo_cfg = StereoPartPoseConfig {
            part_pose: PartPoseConfig {
                max_scale_deviation: 0.40,
                ..PartPoseConfig::default()
            },
            z_max_m: 1.80,
            ..StereoPartPoseConfig::default()
        };
        let acq = acquire_stereo_contour(
            &img_l,
            &img_r,
            rig,
            &assumed_ext_left,
            cfg.contour_offset_mm,
            &stereo_cfg,
        )?;
        active_world_se3_plane = acq.world_se3_plane;

        let wp_source = if cfg.contour.desired_lateral_offset_mm.abs() > 1e-6 {
            &acq.offset_plane_mm
        } else {
            &acq.prior_plane_mm
        };
        let resampled = wp_source.resample(2.5)?;
        let frames = resampled.frames(6.0)?;
        let n_dir = if (active_world_se3_plane.rotation * Vector3::z()).z >= 0.0 {
            1.0
        } else {
            -1.0
        };
        let mut wps = Vec::with_capacity(resampled.points().len());
        let mut tans = Vec::with_capacity(resampled.points().len());
        for (p, t) in resampled.points().iter().zip(&frames.tangents) {
            let p_w = active_world_se3_plane
                * Point3::new(
                    mm_to_m(f64::from(p.x)),
                    mm_to_m(f64::from(p.y)),
                    n_dir * cfg.contour.desired_standoff_m,
                );
            let t_w =
                active_world_se3_plane.rotation * Vector3::new(f64::from(t.x), f64::from(t.y), 0.0);
            let tn = t_w.x.hypot(t_w.y).max(1e-12);
            wps.push([p_w.x, p_w.y, p_w.z]);
            tans.push([t_w.x / tn, t_w.y / tn]);
        }
        (Some(acq.prior_plane_mm), wps, tans, None)
    } else {
        let acq = acquire_external_contour_for_mode(
            &cfg.external_prior_mode,
            &ext_img,
            cell.assumed_calibration(),
            &assumed_ext_cam,
            ext_true,
            &true_poses_init.world_se3_cam_ext,
            &initial_world_se3_obj,
            &scene_shape.primary,
            cfg.contour_offset_mm,
            cfg.seed,
        )?;

        let wp_source = if cfg.contour.desired_lateral_offset_mm.abs() > 1e-6 {
            &acq.offset_table_mm
        } else {
            &acq.prior_table_mm
        };
        let resampled = wp_source.resample(2.5)?;
        let frames = resampled.frames(6.0)?;
        let mut wps = Vec::with_capacity(resampled.points().len());
        let mut tans = Vec::with_capacity(resampled.points().len());
        for (p, t) in resampled.points().iter().zip(&frames.tangents) {
            let p_w = assumed_table
                * Point3::new(
                    mm_to_m(f64::from(p.x)),
                    mm_to_m(f64::from(p.y)),
                    cfg.contour.desired_standoff_m,
                );
            let t_w = assumed_table.rotation * Vector3::new(f64::from(t.x), f64::from(t.y), 0.0);
            let tn = t_w.x.hypot(t_w.y).max(1e-12);
            wps.push([p_w.x, p_w.y, p_w.z]);
            tans.push([t_w.x / tn, t_w.y / tn]);
        }
        (Some(acq.prior_table_mm), wps, tans, acq.provenance)
    };

    // The planned path on the work plane, for display: the waypoints without the stand-off.
    let planned_path_world_m: Vec<[f64; 3]> = waypoints_world_m
        .iter()
        .map(|w| [w[0], w[1], w[2] - cfg.contour.desired_standoff_m])
        .collect();

    // Place camera at start of extracted path via IK.
    let start_pos = waypoints_world_m[0];
    let start_tan = tangents_world[0];
    let start_cam_pose = Isometry3::from_parts(
        Translation3::new(start_pos[0], start_pos[1], start_pos[2]),
        desired_downward_camera_rotation(start_tan),
    );
    let mut q = solve_cam_pose_ik(&cell, &start_cam_pose, &DEFAULT_INITIAL_Q)?;
    let mut true_q = apply_joint_bias(&q, &cfg.actuator);
    let mut q_dot = vec![0.0_f64; cell.robot().dof()];
    let mut act_state = ActuatorState::new(cell.robot().dof());
    let mut prev_cam_pos: Option<Vector3<f64>> = None;

    let mut contour_ctrl = ContourFollowerController::new(cfg.contour);
    let mut open_loop_ctrl =
        OpenLoopPathController::new(cfg.contour, waypoints_world_m.clone(), tangents_world);
    let mut edge_queue: ObservationQueue<LocalEdgeObservation> = ObservationQueue::new();
    let mut latest_edge_obs: Option<ObservationEnvelope<LocalEdgeObservation>> = None;

    let mut active_prior_curve = prior_curve_opt;
    let global_model_opt: Option<GlobalContourModel> = if cfg.global_reloc_fps > 0.0
        && let Some(ref c) = active_prior_curve
    {
        Some(build_global_contour_model(
            &ext_img,
            c,
            cell.assumed_calibration(),
            &assumed_ext_cam,
        )?)
    } else {
        None
    };

    let mut global_queue: ObservationQueue<GlobalPoseProposal> = ObservationQueue::new();
    let global_timing = TimingPerturbations {
        camera_fps: cfg.global_reloc_fps.max(1.0),
        delay_s: cfg.global_reloc_delay_s,
        jitter_s: 0.005,
        dropout_windows: Vec::new(),
        random_dropout_prob: 0.0,
        pixel_noise_std_px: 0.0,
        pipeline_latency: None,
        burst_drop: None,
        clock_offset_s: 0.0,
        clock_drift_ppm: 0.0,
    };
    let global_period_s = if cfg.global_reloc_fps > 0.0 {
        1.0 / cfg.global_reloc_fps
    } else {
        f64::INFINITY
    };
    let mut next_global_capture_s = 0.25_f64;
    let mut next_false_inject_idx = 0usize;
    let false_inject_times = [0.9_f64, 1.8, 2.7];

    let mut prev_eih_img: Option<Image<u8>> = None;
    let mut latest_eih_frame: Option<(f64, Image<u8>, Isometry3<f64>)> = None;
    let mut last_eih_usable = true;
    let mut stop_event_emitted = false;
    let mut wd_fault_emitted = false;
    let reacq_cfg = ReacquireConfig::default();
    let mut stereo_edge_tracker = eih_stereo_caches.is_some().then(|| {
        StereoEdgeTracker::new(
            StereoEdgeConfig {
                local: LocalTrackerConfig {
                    reject_glare_stations: cfg.reject_glare_stations,
                    ..LocalTrackerConfig::default()
                },
                ..StereoEdgeConfig::default()
            },
            Some(active_world_se3_plane),
        )
    });

    let n_steps = (cfg.duration_s / cfg.dt_s).round().max(1.0) as usize;
    let cam_period_s = 1.0 / cfg.timing.camera_fps.max(1.0);
    let mut next_capture_s = 0.0_f64;
    let mut hint_s_mm = 0.0_f64;
    let mut steps = Vec::with_capacity(n_steps);
    let mut q_history: std::collections::VecDeque<(f64, Vec<f64>)> =
        std::collections::VecDeque::with_capacity(256);

    let total_curve_len_mm = active_prior_curve
        .as_ref()
        .map_or(1.0, |c| f64::from(c.length()).max(1.0));

    for step_idx in 0..n_steps {
        let step_wall_start = Instant::now();
        let t_sim = step_idx as f64 * cfg.dt_s;
        if q_history.len() >= 256 {
            q_history.pop_front();
        }
        q_history.push_back((t_sim, q.clone()));

        let poses = cell.resolve_true_poses(&true_q);
        let cam_pos_now = poses.world_se3_cam_eih.translation.vector;
        let cam_vel_world = prev_cam_pos.map_or([0.0; 3], |prev| {
            let d = (cam_pos_now - prev) / cfg.dt_s.max(1e-6);
            [d.x, d.y, d.z]
        });
        prev_cam_pos = Some(cam_pos_now);
        let true_table_se3_obj = cfg
            .object_motion
            .table_se3_object(&cfg.initial_object_pose, t_sim);
        let true_world_se3_obj = poses.world_se3_table * part_plane * true_table_se3_obj;
        let assumed_cam_pose_now = cell.assumed_world_se3_cam_eih(&q);

        let mut step_overlay = None;
        let mut recovery_event: Option<RecoveryEvent> = None;

        // Slow asynchronous Tier-3 global relocalization capture (when enabled).
        if let Some(ref gmodel) = global_model_opt
            && t_sim + 1e-12 >= next_global_capture_s
        {
            next_global_capture_s += global_period_s;
            let ext_cur = render_planar_image(
                &ext_cache,
                cell.render_context(),
                &true_poses_init.world_se3_cam_ext,
                &true_world_se3_obj,
                &scene_shape,
                &RenderConfig::default(),
                &mut rng,
            );
            if let Ok(Some(prop)) = find_global_proposal(
                &ext_cur,
                gmodel,
                cell.assumed_calibration(),
                &assumed_ext_cam,
                &reacq_cfg,
            ) {
                global_queue.push_capture(
                    CameraId::External,
                    t_sim,
                    assumed_ext_cam,
                    &global_timing,
                    &mut rng,
                    ObservationStatus::Valid,
                    f64::from(prop.score),
                    Some(prop),
                );
            }
        }

        // Optional adversarial false-proposal injection at scheduled timestamps.
        if cfg.inject_false_proposals
            && let Some(&t_inj) = false_inject_times.get(next_false_inject_idx)
            && t_sim + 1e-12 >= t_inj
            && let Some(ref cur) = active_prior_curve
        {
            next_false_inject_idx += 1;
            if let Ok(fake) = make_adversarial_false_proposal(cur, [28.0, -22.0], 25.0) {
                global_queue.push_capture(
                    CameraId::External,
                    t_sim,
                    assumed_ext_cam,
                    &global_timing,
                    &mut rng,
                    ObservationStatus::Delayed,
                    0.91,
                    Some(fake),
                );
            }
        }

        if cfg.controller == ControllerMode::ContourClosedLoop
            && active_prior_curve.is_some()
            && t_sim + 1e-12 >= next_capture_s
        {
            next_capture_s += cam_period_s;

            // Unmodeled camera-to-robot clock synchronization error (`F10`).
            let has_clock_err =
                cfg.timing.clock_offset_s != 0.0 || cfg.timing.clock_drift_ppm != 0.0;
            let (cap_stamp_s, assumed_cam_for_cap) = if has_clock_err {
                let stamp_s =
                    t_sim + cfg.timing.clock_offset_s + 1e-6 * cfg.timing.clock_drift_ppm * t_sim;
                let q_at_stamp = interpolate_q_history(&q_history, stamp_s, &q);
                (stamp_s, cell.assumed_world_se3_cam_eih(&q_at_stamp))
            } else {
                (t_sim, assumed_cam_pose_now)
            };

            let occluded_now = cfg
                .render_occlusion_window
                .is_some_and(|(s, e)| t_sim >= s && t_sim <= e);
            let render_cfg = RenderConfig {
                occlusion_rect_px: if occluded_now {
                    Some([0, 0, eih_true.resolution[0], eih_true.resolution[1]])
                } else {
                    cfg.render.occlusion_rect_px
                },
                ..cfg.render.clone()
            };
            let exposure_s = cfg.timing.pipeline_latency.map_or(
                if render_cfg.motion_blur_samples > 1 {
                    0.008
                } else {
                    0.0
                },
                |p| p.exposure_s,
            );

            let arm_capsules = if render_cfg.shading == Shading::Photometric
                && render_cfg.photometric.enable_arm_occlusion
            {
                build_ur5e_arm_capsules(&cell.link_poses_world(&q))
            } else {
                Vec::new()
            };

            if let (Some(st_tracker), Some((cache_l, cache_r))) =
                (stereo_edge_tracker.as_mut(), eih_stereo_caches.as_ref())
            {
                let rig = cell
                    .assumed_calibration()
                    .inner()
                    .stereo_eih
                    .as_ref()
                    .context("assumed calibration missing stereo_eih rig")?;
                let (assumed_left_now, _) = cell.assumed_world_se3_cam_eih_stereo(&q);
                let eih_l = render_planar_image_with_occluders(
                    cache_l,
                    cell.render_context(),
                    &poses.world_se3_cam_eih_left,
                    &true_world_se3_obj,
                    &scene_shape,
                    &render_cfg,
                    cam_vel_world,
                    exposure_s,
                    &arm_capsules,
                    &mut rng,
                );
                let eih_r = render_planar_image_with_occluders(
                    cache_r,
                    cell.render_context(),
                    &poses.world_se3_cam_eih_right,
                    &true_world_se3_obj,
                    &scene_shape,
                    &render_cfg,
                    cam_vel_world,
                    exposure_s,
                    &arm_capsules,
                    &mut rng,
                );
                if let Some(sink) = frame_sink.as_deref_mut() {
                    sink.on_eih_frame(step_idx, t_sim, &eih_l);
                }
                latest_eih_frame = Some((t_sim, eih_l.clone(), assumed_cam_pose_now));

                let st_outcome = st_tracker.track(
                    &eih_l,
                    &eih_r,
                    rig,
                    &assumed_left_now,
                    &active_world_se3_plane,
                    active_prior_curve.as_ref().expect("checked some"),
                    hint_s_mm,
                    &cell.assumed_calibration().inner().uncertainty,
                )?;
                if let Some(updated_plane) = st_tracker.last_plane_world() {
                    active_world_se3_plane = *updated_plane;
                }
                if !occluded_now {
                    prev_eih_img = Some(eih_l);
                }
                hint_s_mm = st_outcome.updated_s_mm;
                step_overlay = Some(st_outcome.overlay_left);

                if st_outcome.diagnostics.watchdog_fault {
                    last_eih_usable = false;
                    let fault_detail = format!(
                        "Stereo epipolar watchdog tripped (median_err={:.2} px)",
                        st_outcome.diagnostics.median_epipolar_err_px
                    );
                    contour_ctrl.latch_stop(fault_detail.clone());
                    if !wd_fault_emitted {
                        wd_fault_emitted = true;
                        recovery_event = Some(RecoveryEvent {
                            kind: RecoveryEventKind::CrossSensorCalibrationFault,
                            detail: fault_detail,
                        });
                    }
                    edge_queue.push_capture(
                        CameraId::EyeInHand,
                        t_sim,
                        assumed_cam_pose_now,
                        &cfg.timing,
                        &mut rng,
                        ObservationStatus::Lost,
                        0.0,
                        None,
                    );
                } else {
                    last_eih_usable = st_outcome.status.is_usable();
                    if cfg.contour.use_delay_filter
                        && st_outcome.status.is_usable()
                        && let (Some(obs), Some(cur_curve)) =
                            (st_outcome.observation.as_ref(), active_prior_curve.as_ref())
                        && let Some(ref_pt) = cur_curve.at(hint_s_mm as f32)
                    {
                        let obs_t =
                            active_world_se3_plane.inverse() * Point3::from(obs.edge_point_world_m);
                        let obs_mm = [m_to_mm(obs_t.x) as f32, m_to_mm(obs_t.y) as f32];
                        let dn = (obs_mm[0] - ref_pt.point.x) * ref_pt.normal.x
                            + (obs_mm[1] - ref_pt.point.y) * ref_pt.normal.y;
                        if dn.abs() > 0.25 && dn.abs() < 12.0 {
                            let shift = [0.6 * dn * ref_pt.normal.x, 0.6 * dn * ref_pt.normal.y];
                            if let Ok(shifted) = shift_curve_table_mm(cur_curve, shift) {
                                active_prior_curve = Some(shifted);
                            }
                        }
                    }
                    edge_queue.push_capture(
                        CameraId::EyeInHand,
                        t_sim,
                        assumed_cam_pose_now,
                        &cfg.timing,
                        &mut rng,
                        st_outcome.status,
                        st_outcome.quality,
                        st_outcome.observation,
                    );
                }
            } else {
                let eih_img = render_planar_image_with_occluders(
                    &eih_cache,
                    cell.render_context(),
                    &poses.world_se3_cam_eih,
                    &true_world_se3_obj,
                    &scene_shape,
                    &render_cfg,
                    cam_vel_world,
                    exposure_s,
                    &arm_capsules,
                    &mut rng,
                );
                if let Some(sink) = frame_sink.as_deref_mut() {
                    sink.on_eih_frame(step_idx, t_sim, &eih_img);
                }
                // Record every live eye-in-hand capture (occluded or not) with its exposure timestamp (H16).
                latest_eih_frame = Some((t_sim, eih_img.clone(), assumed_cam_pose_now));

                let tracker_cfg = LocalTrackerConfig {
                    reject_glare_stations: cfg.reject_glare_stations,
                    ..LocalTrackerConfig::default()
                };

                let outcome = if cfg.global_reloc_fps > 0.0 || prev_eih_img.is_some() {
                    let hier = track_hierarchical_edge(
                        &eih_img,
                        prev_eih_img.as_ref(),
                        cell.assumed_calibration(),
                        &assumed_cam_for_cap,
                        active_prior_curve.as_ref().expect("checked some"),
                        hint_s_mm,
                        &tracker_cfg,
                    )?;
                    if hier.tier2_recovered {
                        if let Some(shifted) = hier.shifted_prior_table_mm {
                            active_prior_curve = Some(shifted);
                        }
                        recovery_event = Some(RecoveryEvent {
                            kind: RecoveryEventKind::Tier2LocalRecovered,
                            detail: "Tier-2 local registration recovered tracking".to_owned(),
                        });
                    }
                    hier.track
                } else {
                    track_local_edge(
                        &eih_img,
                        cell.assumed_calibration(),
                        &assumed_cam_for_cap,
                        active_prior_curve.as_ref().expect("checked some"),
                        hint_s_mm,
                        &tracker_cfg,
                    )?
                };

                if !occluded_now {
                    prev_eih_img = Some(eih_img);
                }
                hint_s_mm = outcome.updated_s_mm;
                last_eih_usable = outcome.status.is_usable();
                step_overlay = Some(outcome.overlay);

                // Keep active prior curve slowly anchored on moving dynamic workpieces (using observation only).
                if cfg.contour.use_delay_filter
                    && outcome.status.is_usable()
                    && let (Some(obs), Some(cur_curve)) =
                        (outcome.observation.as_ref(), active_prior_curve.as_ref())
                    && let Some(ref_pt) = cur_curve.at(hint_s_mm as f32)
                {
                    let obs_t = assumed_table.inverse() * Point3::from(obs.edge_point_world_m);
                    let obs_mm = [m_to_mm(obs_t.x) as f32, m_to_mm(obs_t.y) as f32];
                    let dn = (obs_mm[0] - ref_pt.point.x) * ref_pt.normal.x
                        + (obs_mm[1] - ref_pt.point.y) * ref_pt.normal.y;
                    if dn.abs() > 0.25 && dn.abs() < 12.0 {
                        let shift = [0.6 * dn * ref_pt.normal.x, 0.6 * dn * ref_pt.normal.y];
                        if let Ok(shifted) = shift_curve_table_mm(cur_curve, shift) {
                            active_prior_curve = Some(shifted);
                        }
                    }
                }

                edge_queue.push_capture(
                    CameraId::EyeInHand,
                    cap_stamp_s,
                    assumed_cam_for_cap,
                    &cfg.timing,
                    &mut rng,
                    outcome.status,
                    outcome.quality,
                    outcome.observation,
                );
            }
        }

        // Poll slow global relocalization queue and run the Geometric Consistency Gate
        // strictly against a current, un-stale live eye-in-hand frame (H16).
        if cfg.controller == ControllerMode::ContourClosedLoop
            && let Some(g_env) = global_queue.poll_ready(t_sim)
            && let Some(prop) = g_env.payload
            && let Some((eih_cap_s, ref cur_eih_img, ref cur_cam_pose)) = latest_eih_frame
            && eih_cap_s >= g_env.capture_time_s - cam_period_s
            && (t_sim - eih_cap_s) <= cfg.contour.safety.max_stale_s + 1e-9
        {
            match verify_global_proposal(
                cur_eih_img,
                cell.assumed_calibration(),
                cur_cam_pose,
                &prop,
                &reacq_cfg,
            )? {
                GlobalVerifyOutcome::Accepted {
                    updated_prior_table_mm,
                    track,
                } => {
                    let shift_mag = active_prior_curve
                        .as_ref()
                        .and_then(|cur| {
                            Some((
                                cur.points().first()?,
                                updated_prior_table_mm.points().first()?,
                            ))
                        })
                        .map_or_else(
                            || prop.shift_table_mm[0].hypot(prop.shift_table_mm[1]),
                            |(a, b)| f64::from((b.x - a.x).hypot(b.y - a.y)),
                        );
                    if prop.is_synthetic_false {
                        recovery_event = Some(RecoveryEvent {
                            kind: RecoveryEventKind::Tier3GlobalProposalAccepted,
                            detail: "FALSE_PROPOSAL_ACCEPTED unexpectedly".to_owned(),
                        });
                    } else if !last_eih_usable || shift_mag > 2.5 {
                        active_prior_curve = Some(updated_prior_table_mm);
                        hint_s_mm = track.updated_s_mm;
                        last_eih_usable = true;
                        contour_ctrl.reset_after_recovery();
                        let instant_timing = TimingPerturbations {
                            delay_s: (t_sim - eih_cap_s).max(0.0),
                            jitter_s: 0.0,
                            ..TimingPerturbations::default()
                        };
                        edge_queue.push_capture(
                            CameraId::EyeInHand,
                            eih_cap_s,
                            *cur_cam_pose,
                            &instant_timing,
                            &mut rng,
                            track.status,
                            track.quality,
                            track.observation,
                        );
                        step_overlay = Some(track.overlay);
                        recovery_event = Some(RecoveryEvent {
                            kind: RecoveryEventKind::Tier3GlobalProposalAccepted,
                            detail: format!(
                                "Tier-3 ShapeMatcher relocalized (score={:.2}, shift={:.1}mm)",
                                prop.score, shift_mag
                            ),
                        });
                    }
                }
                GlobalVerifyOutcome::Rejected { reason } => {
                    recovery_event = Some(RecoveryEvent {
                        kind: RecoveryEventKind::Tier3GlobalProposalRejected,
                        detail: reason,
                    });
                }
            }
        }

        if cfg.controller == ControllerMode::ContourClosedLoop
            && let Some(env) = edge_queue.poll_ready(t_sim)
        {
            latest_edge_obs = Some(env);
        }

        let command = match cfg.controller {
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
            _ => contour_ctrl.step(
                t_sim,
                cell.robot(),
                &q,
                cell.assumed_calibration(),
                latest_edge_obs.as_ref(),
            )?,
        };
        if command.status == ControllerStatus::Stopped && !stop_event_emitted {
            stop_event_emitted = true;
            if recovery_event.is_none() {
                recovery_event = Some(RecoveryEvent {
                    kind: RecoveryEventKind::SafeStopLatched,
                    detail: command
                        .reason
                        .clone()
                        .unwrap_or_else(|| "stopped".to_owned()),
                });
            }
        }

        let (mut obs_summary, nees) = if cfg.controller == ControllerMode::ContourClosedLoop {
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
                            * part_plane
                            * cfg
                                .object_motion
                                .table_se3_object(&cfg.initial_object_pose, env.capture_time_s);
                        let p_obj = obj_cap.inverse() * Point3::from(obs.edge_point_world_m);
                        let (_, sdf_cap_mm, true_cw_tan_cap) = scene_shape
                            .primary
                            .nearest_boundary_and_tangent_mm([m_to_mm(p_obj.x), m_to_mm(p_obj.y)]);
                        let est_lat = -sdf_cap_mm;
                        let t_true_w = obj_cap.rotation
                            * Vector3::new(true_cw_tan_cap[0], true_cw_tan_cap[1], 0.0);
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
        } else {
            (
                ObservationSummary {
                    seq: Some(0),
                    status: ObservationStatus::Valid,
                    age_ms: 0.0,
                    quality: 1.0,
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
        obs_summary.is_predicted = contour_ctrl.last_step_was_predicted();

        // Independent ground-truth evaluation against true SDF boundary of `scene_shape.primary`.
        // Under active viewpoint tilt, intersect the optical axis with the table plane (`z = table_z_m`),
        // which coincides with `poses.world_se3_tcp.xy` identically whenever tilt == 0.
        let (eval_pose_obj, standoff_mm) = if cfg.contour.active_view.enabled {
            let cam_p = poses.world_se3_cam_eih.translation.vector;
            let cam_z = poses.world_se3_cam_eih.rotation * Vector3::z();
            let plane_o = true_world_se3_obj.translation.vector;
            let plane_n = true_world_se3_obj.rotation * Vector3::z();
            let denom = cam_z.dot(&plane_n);
            let t_hit = if denom.abs() > 1e-6 {
                ((plane_o - cam_p).dot(&plane_n) / denom).clamp(0.05, 0.80)
            } else {
                cfg.contour.desired_standoff_m
            };
            let focus_world = cam_p + cam_z * t_hit;
            let focus_iso = Isometry3::from_parts(
                Translation3::from(focus_world),
                poses.world_se3_cam_eih.rotation,
            );
            (
                true_world_se3_obj.inverse() * focus_iso,
                m_to_mm(t_hit - cfg.contour.desired_standoff_m),
            )
        } else {
            let cam_in_obj = true_world_se3_obj.inverse()
                * Point3::from(poses.world_se3_cam_eih.translation.vector);
            (
                true_world_se3_obj.inverse() * poses.world_se3_tcp,
                m_to_mm(cam_in_obj.z - cfg.contour.desired_standoff_m),
            )
        };
        let tcp_xy_mm = [
            m_to_mm(eval_pose_obj.translation.vector.x),
            m_to_mm(eval_pose_obj.translation.vector.y),
        ];
        let (_b_mm, sdf_mm, true_cw_tan) = scene_shape
            .primary
            .nearest_boundary_and_tangent_mm(tcp_xy_mm);
        let signed_sdf_along_n = if active_prior_curve
            .as_ref()
            .is_some_and(|c| c.signed_area().unwrap_or(0.0) < 0.0)
        {
            sdf_mm
        } else {
            -sdf_mm
        };
        let cross_track_mm = signed_sdf_along_n - cfg.contour.desired_lateral_offset_mm;
        let tcp_x_in_obj = eval_pose_obj.rotation * Vector3::x();
        let actual_yaw = tcp_x_in_obj.y.atan2(tcp_x_in_obj.x);
        let ref_yaw = true_cw_tan[1].atan2(true_cw_tan[0]);
        let mut yaw_deg = wrap_angle_rad(actual_yaw - ref_yaw).to_degrees();
        if yaw_deg.abs() > 90.0 && active_prior_curve.is_none() {
            yaw_deg = wrap_angle_rad(actual_yaw - (ref_yaw + std::f64::consts::PI)).to_degrees();
        }
        let progress_frac = if active_prior_curve.is_some() {
            (hint_s_mm / total_curve_len_mm).clamp(0.0, 1.0)
        } else {
            (step_idx as f64 / n_steps.max(1) as f64).clamp(0.0, 1.0)
        };

        let error = TaskError {
            cross_track_mm,
            along_track_mm: hint_s_mm,
            standoff_mm,
            yaw_deg,
            pose_pos_mm: cross_track_mm.hypot(standoff_mm),
            pose_rot_deg: yaw_deg.abs(),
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
            recovery_event,
            overlay: step_overlay,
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
    let mut summary = summarize_run(&steps, total_wall_time_ms, &cfg.gate);
    summary.prior_provenance = prior_provenance;

    if cfg.id == crate::ScenarioId::E2UnknownContourSuite {
        let suite = run_e2_contour_suite(cfg.seed)?;
        if !suite.success {
            summary.success = false;
            summary
                .failure_reasons
                .push("E2 contour suite failed accuracy gate".to_owned());
        }
    }

    Ok(ExperimentLog {
        schema_version: 1,
        scenario_id: cfg.id.slug().to_owned(),
        fidelity: cfg.fidelity,
        seed: cfg.seed,
        upstream_pins: UPSTREAM_PINS.to_owned(),
        config: serde_json::to_value(cfg)?,
        steps,
        summary,
        planned_path_world_m,
    })
}

fn interpolate_q_history(
    history: &std::collections::VecDeque<(f64, Vec<f64>)>,
    t_query: f64,
    fallback: &[f64],
) -> Vec<f64> {
    if history.is_empty() {
        return fallback.to_vec();
    }
    if t_query <= history.front().expect("non-empty").0 {
        return history.front().expect("non-empty").1.clone();
    }
    let last = history.back().expect("non-empty");
    if t_query >= last.0 {
        if history.len() >= 2 {
            let prev = &history[history.len() - 2];
            let dt = (last.0 - prev.0).max(1e-6);
            let extra = (t_query - last.0).min(0.15);
            return last
                .1
                .iter()
                .zip(&prev.1)
                .map(|(ql, qp)| ql + ((ql - qp) / dt) * extra)
                .collect();
        }
        return last.1.clone();
    }
    for ((t0, q0), (t1, q1)) in history.iter().zip(history.iter().skip(1)) {
        if t_query >= *t0 && t_query <= *t1 {
            let alpha = ((t_query - t0) / (t1 - t0).max(1e-9)).clamp(0.0, 1.0);
            return q0
                .iter()
                .zip(q1)
                .map(|(a, b)| a + alpha * (b - a))
                .collect();
        }
    }
    fallback.to_vec()
}
