//! Image-driven tier B experiment runners for E1 (external LSD),
//! E2 (unknown contour extraction & topology), and E4 (eye-in-hand contour following).

use std::rc::Rc;

use anyhow::{Context, Result};
use nalgebra::{Isometry3, Point3, Translation3, Vector2, Vector3};
use serde::{Deserialize, Serialize};
use vg_control::{
    ContourFollowerController, OpenLoopPathController, desired_downward_camera_rotation,
};
use vg_core::frames::{m_to_mm, mm_to_m, wrap_angle_rad};
use vg_core::{
    CameraCalibration, CameraId, ControllerStatus, DeterministicRng, ExperimentLog,
    LocalEdgeObservation, ObservationStatus, ObservationSummary, OverlaySnapshot2D, RecoveryEvent,
    RecoveryEventKind, RobotCommand, StepRecord, StereoPitchVerdict, StereoRigMode, StereoStepExt,
    StopCause, TaskError,
};
use vg_perception::{
    ContourDiagnostics, ContourExtractConfig, GlobalContourModel, GlobalPoseProposal,
    GlobalVerifyOutcome, LocalTrackerConfig, PartPoseConfig, ReacquireConfig, StereoEdgeConfig,
    StereoEdgeTracker, StereoPartPoseConfig, acquire_stereo_contour, build_global_contour_model,
    extract_line_lsd, extract_unknown_contour, find_global_proposal, shift_curve_table_mm,
    track_hierarchical_edge, track_local_edge, verify_global_proposal,
};
use vg_sim::workcell::ResolvedCellPoses;
use vg_sim::{
    ArmCapsule, Cell, PlanarShape, RayCache, RenderConfig, SceneShapeSpec, TimingPerturbations,
    Workcell, arm_capsules_for, render_planar_image, render_planar_image_with_occluders,
};
use vision_metrology::curve::Curve;
use vision_metrology::{Image, Point2f};

use crate::calibration_fault::{fail_on, false_alarm, right_eye_shift_across_px};
use crate::contour_travel::{ContourTravel, PartJump};
use crate::frame_sink::{EihFrameSink, RunOptions};
use crate::hybrid_eval::acquire_external_contour_for_mode;
use crate::metrics::{compute_2d_nees, summarize_contour};
use crate::run_files::RunFiles;
use crate::scenarios::{
    ControllerMode, ExternalPriorMode, PlanarContourSpec, ScenarioConfig, ShapePreset,
};
use crate::sim_loop::{
    Capture, LoopKernel, LoopMode, ObsChannel, StepCtx, StepExtras, is_from_future, lost_summary,
    run_loop, solve_camera_ik,
};
use crate::tip::{LossReport, Tip, guided_point};
use crate::wall_clock::WallClock;
use crate::workcell::scenario_workcell;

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
/// scenario's own settings when its prior comes from a perturbed or frozen prior or it asks for
/// them, and the defaults for the classical Otsu acquisition and the search for a line. The Studio
/// re-renders the external view with the same settings, so it shows the image perception saw.
#[must_use]
pub fn external_render_config(cfg: &ScenarioConfig) -> RenderConfig {
    if cfg.planar().is_some_and(overhead_uses_render) {
        cfg.render.clone()
    } else {
        RenderConfig::default()
    }
}

/// Whether the overhead image of the contour run `run` has the look of `render`.
pub(crate) const fn overhead_uses_render(run: &PlanarContourSpec) -> bool {
    !matches!(
        run.external_prior_mode,
        ExternalPriorMode::Otsu | ExternalPriorMode::StraightLine { use_render: false }
    )
}

/// Half length of [`ShapePreset::StraightEdge`] (mm).
pub(crate) const STRAIGHT_EDGE_HALF_LENGTH_MM: f64 = 110.0;

/// Part of a measured line that the path along a straight line covers: from this fraction of its
/// length, over [`LINE_PATH_SHARE`].
const LINE_PATH_START: f64 = 0.12;
/// Length of the path along a straight line, as a share of the measured line.
pub(crate) const LINE_PATH_SHARE: f64 = 0.76;

/// Convert [`ShapePreset`] into a concrete [`SceneShapeSpec`].
#[must_use]
pub(crate) fn scene_shape_for_preset(preset: ShapePreset) -> SceneShapeSpec {
    match preset {
        ShapePreset::StraightEdge => SceneShapeSpec::single(PlanarShape::StraightEdge {
            half_length_mm: STRAIGHT_EDGE_HALF_LENGTH_MM,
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

/// The scene of a contour run on images: `custom_scene` if it has one, else that of
/// `shape_preset`.
#[must_use]
pub fn scene_shape_for_config(run: &PlanarContourSpec) -> SceneShapeSpec {
    run.custom_scene
        .clone()
        .unwrap_or_else(|| scene_shape_for_preset(run.shape_preset))
}

/// RMS and largest distance of the curve from the outline of `shape` (mm).
///
/// # Errors
/// A curve without points has no distance.
fn evaluate_curve_against_shape_mm(
    curve_table_mm: &Curve,
    table_se3_obj: &Isometry3<f64>,
    shape: &PlanarShape,
) -> Result<(f64, f64)> {
    let n = curve_table_mm.points().len();
    anyhow::ensure!(n > 0, "the extracted contour has no points");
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
    Ok(((sum_sq / n as f64).sqrt(), max_err))
}

/// Execute the E2 unknown planar contour benchmark suite (`Kidney`, `BracketL`,
/// `PlateWithHole`, `Plate` + distractor) from tier B external images of `cell`.
pub fn run_e2_contour_suite(cell: &Cell, seed: u64) -> Result<E2SuiteReport> {
    let cell = Workcell::nominal(cell)?;
    let poses = cell.resolve_true_poses(cell.home_q());
    let ext_true = cell.true_calibration().inner().external_camera()?;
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
                .external_camera()?
                .parent_se3_camera,
            None,
            -3.0,
            &ContourExtractConfig::default(),
        )?;

        let (stair_rms, _) = evaluate_curve_against_shape_mm(
            &extracted.staircase_table_mm,
            &table_se3_obj,
            &scene_shape.primary,
        )?;
        let (ref_rms, ref_max) = evaluate_curve_against_shape_mm(
            &extracted.refined_table_mm,
            &table_se3_obj,
            &scene_shape.primary,
        )?;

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

/// Run an image-driven experiment (E1, E2, or E4) using tier B fast image synthesis
/// and `vg-perception` (`vision-metrology`).
///
/// `opts.frame_sink` receives every eye-in-hand image fed to the tracker (no effect on
/// behaviour or results). Reached through `run_scenario`.
pub(crate) fn run_image_scenario(
    cell: &Cell,
    cfg: &ScenarioConfig,
    opts: RunOptions<'_>,
) -> Result<ExperimentLog> {
    let frame_sink = opts.frame_sink;
    let run_clock = WallClock::start();
    let files = RunFiles::for_run(cfg, opts.files, opts.workpieces)?;
    let cell = scenario_workcell(cell, cfg)?;
    let mut rng = DeterministicRng::new(cfg.seed);
    let (mode, q0) = ImageMode::new(cfg, &cell, &files, &mut rng)?;
    run_loop(
        LoopKernel::new(cfg, &cell, files, rng, q0, run_clock),
        mode,
        frame_sink,
        opts.step_sink,
    )
}

/// Planned path from the pre-loop external acquisition (assumed calibration).
struct PathAcquisition {
    /// External image the path was acquired from (also the global relocalisation model).
    ext_img: Image<u8>,
    /// Acquired contour prior on the work plane (mm); `None` for the E1 line.
    prior_curve: Option<Curve>,
    /// Waypoints (world, m) of the point that the run guides, at its height above the edge.
    waypoints_world_m: Vec<[f64; 3]>,
    /// Unit path tangents (world XY).
    tangents_world: Vec<[f64; 2]>,
    /// Provenance of a learned/frozen prior.
    provenance: Option<String>,
    /// Work plane the path lies on (ceiling stereo may re-estimate it).
    world_se3_plane: Isometry3<f64>,
}

/// Waypoints (world, m) and unit XY tangents of a planned path.
type PathWaypoints = (Vec<[f64; 3]>, Vec<[f64; 2]>);

/// Waypoints and tangents at `height_m` above `curve_mm` on `world_se3_plane`.
fn plane_path_waypoints(
    curve_mm: &Curve,
    world_se3_plane: &Isometry3<f64>,
    height_m: f64,
) -> Result<PathWaypoints> {
    let resampled = curve_mm.resample(2.5)?;
    let frames = resampled.frames(6.0)?;
    let mut wps = Vec::with_capacity(resampled.points().len());
    let mut tans = Vec::with_capacity(resampled.points().len());
    for (p, t) in resampled.points().iter().zip(&frames.tangents) {
        let p_w = world_se3_plane
            * Point3::new(mm_to_m(f64::from(p.x)), mm_to_m(f64::from(p.y)), height_m);
        let t_w = world_se3_plane.rotation * Vector3::new(f64::from(t.x), f64::from(t.y), 0.0);
        let tn = t_w.x.hypot(t_w.y).max(1e-12);
        wps.push([p_w.x, p_w.y, p_w.z]);
        tans.push([t_w.x / tn, t_w.y / tn]);
    }
    Ok((wps, tans))
}

/// The settings of the contour run `cfg`.
fn planar(cfg: &ScenarioConfig) -> Result<&PlanarContourSpec> {
    cfg.planar().context("the run follows no contour")
}

/// Acquisition stage: render the external view(s) at `t = 0` and extract the path the
/// controller follows (a straight line; ceiling stereo: triangulated contour; otherwise the
/// configured classical / hybrid / frozen prior).
fn acquire_path(
    cfg: &ScenarioConfig,
    cell: &Workcell,
    files: &RunFiles,
    caches: &ImageCaches,
    initial_world_se3_obj: &Isometry3<f64>,
    scene_shape: &SceneShapeSpec,
    rng: &mut DeterministicRng,
) -> Result<PathAcquisition> {
    let run = planar(cfg)?;
    let ext_true = cell.true_calibration().inner().external_camera()?;
    let true_poses_init = cell.resolve_true_poses(cell.home_q());
    let table_z_m = cell.table_centre_world_m()[2];
    let height_m = guided_point(cell.cell(), cfg).height_m();
    let ext_render_cfg = external_render_config(cfg);
    let ext_img = render_planar_image(
        &caches.ext,
        cell.render_context(),
        &true_poses_init.world_se3_cam_ext,
        initial_world_se3_obj,
        scene_shape,
        &ext_render_cfg,
        rng,
    );
    let assumed = cell.assumed_calibration();
    let assumed_ext_cam = assumed.external_camera()?.parent_se3_camera;
    let assumed_table = *assumed.world_se3_table()?;

    if run.traces_a_line() {
        let line = extract_line_lsd(&ext_img, assumed, &assumed_ext_cam)?;
        let n_wp = 50usize;
        let mut wps = Vec::with_capacity(n_wp + 1);
        let mut tans = Vec::with_capacity(n_wp + 1);
        for i in 0..=n_wp {
            let u = LINE_PATH_START + LINE_PATH_SHARE * (i as f64 / n_wp as f64);
            wps.push([
                line.start_world_m[0] + u * (line.end_world_m[0] - line.start_world_m[0]),
                line.start_world_m[1] + u * (line.end_world_m[1] - line.start_world_m[1]),
                table_z_m + height_m,
            ]);
            tans.push(line.tangent_world);
        }
        return Ok(PathAcquisition {
            ext_img,
            prior_curve: None,
            waypoints_world_m: wps,
            tangents_world: tans,
            provenance: None,
            world_se3_plane: assumed_table,
        });
    }

    let offset_path = run.contour.desired_lateral_offset_mm.abs() > 1e-6;
    if let Some((ref cache_l, ref cache_r)) = caches.ext_stereo {
        let rig = assumed.external_stereo()?;
        let (assumed_ext_left, _) = cell
            .assumed_world_se3_cam_ext_stereo()
            .context("the cell has no external stereo pair")?;
        let (true_left, true_right) = true_poses_init
            .world_se3_cam_ext_stereo
            .context("the cell has no external stereo pair")?;
        let img_l = render_planar_image(
            cache_l,
            cell.render_context(),
            &true_left,
            initial_world_se3_obj,
            scene_shape,
            &ext_render_cfg,
            rng,
        );
        let img_r = render_planar_image(
            cache_r,
            cell.render_context(),
            &true_right,
            initial_world_se3_obj,
            scene_shape,
            &ext_render_cfg,
            rng,
        );
        let stereo_cfg = StereoPartPoseConfig {
            part_pose: PartPoseConfig {
                max_scale_deviation: 0.40,
                ..PartPoseConfig::default()
            },
            z_max_m: 1.80,
            pixel_sigma_px: cell
                .assumed_calibration()
                .inner()
                .uncertainty
                .pixel_noise_floor_px,
            ..StereoPartPoseConfig::default()
        };
        let acq = acquire_stereo_contour(
            &img_l,
            &img_r,
            rig,
            &assumed_ext_left,
            run.contour_offset_mm,
            &stereo_cfg,
        )?;
        let world_se3_plane = acq.world_se3_plane;
        let n_dir = if (world_se3_plane.rotation * Vector3::z()).z >= 0.0 {
            1.0
        } else {
            -1.0
        };
        let (wps, tans) = plane_path_waypoints(
            if offset_path {
                &acq.offset_plane_mm
            } else {
                &acq.prior_plane_mm
            },
            &world_se3_plane,
            n_dir * height_m,
        )?;
        return Ok(PathAcquisition {
            ext_img,
            prior_curve: Some(acq.prior_plane_mm),
            waypoints_world_m: wps,
            tangents_world: tans,
            provenance: None,
            world_se3_plane,
        });
    }

    let acq = acquire_external_contour_for_mode(
        &run.external_prior_mode,
        files,
        &ext_img,
        assumed,
        &assumed_ext_cam,
        ext_true,
        &true_poses_init.world_se3_cam_ext,
        initial_world_se3_obj,
        &scene_shape.primary,
        run.contour_offset_mm,
        cfg.seed,
    )?;
    let (wps, tans) = plane_path_waypoints(
        if offset_path {
            &acq.offset_table_mm
        } else {
            &acq.prior_table_mm
        },
        &assumed_table,
        height_m,
    )?;
    Ok(PathAcquisition {
        ext_img,
        prior_curve: Some(acq.prior_table_mm),
        waypoints_world_m: wps,
        tangents_world: tans,
        provenance: acq.provenance,
        world_se3_plane: assumed_table,
    })
}

/// Ray caches of every camera the image loop renders.
struct ImageCaches {
    ext: RayCache,
    eih: RayCache,
    ext_stereo: Option<(RayCache, RayCache)>,
    eih_stereo: Option<(RayCache, RayCache)>,
}

impl ImageCaches {
    fn build(cfg: &ScenarioConfig, cell: &Workcell) -> Result<Self> {
        let true_cal = cell.true_calibration().inner();
        let pair = |rig: &vg_core::StereoRigCalibration| {
            anyhow::Ok((
                RayCache::build(&rig.left.params, rig.left.resolution)?,
                RayCache::build(&rig.right.params, rig.right.resolution)?,
            ))
        };
        Ok(Self {
            ext: RayCache::build(
                &true_cal.external_camera()?.params,
                true_cal.external_camera()?.resolution,
            )?,
            eih: RayCache::build(
                &true_cal.wrist_camera()?.params,
                true_cal.wrist_camera()?.resolution,
            )?,
            ext_stereo: if matches!(
                cfg.stereo_rig,
                StereoRigMode::CeilingStereo | StereoRigMode::DualStereo
            ) {
                Some(pair(true_cal.external_stereo()?)?)
            } else {
                None
            },
            eih_stereo: if matches!(
                cfg.stereo_rig,
                StereoRigMode::WristStereo | StereoRigMode::DualStereo
            ) {
                Some(pair(true_cal.wrist_stereo()?)?)
            } else {
                None
            },
        })
    }
}

/// Latest live eye-in-hand capture: time, image, assumed camera pose (H16).
struct EihFrame {
    /// Exposure time as stamped (s).
    stamp_s: f64,
    image: Image<u8>,
    /// Assumed camera pose at the stamped time.
    assumed_world_se3_cam: Isometry3<f64>,
}

impl EihFrame {
    fn new(s: &StepCtx, image: &Image<u8>) -> Self {
        Self {
            stamp_s: s.cap_stamp_s,
            image: image.clone(),
            assumed_world_se3_cam: s.assumed_cam_cap,
        }
    }
}

/// A Tier-3 relocalisation proposal in the evaluation loop, with the evaluation-only mark
/// of the adversarial proposals the runner injects (scored, never shown to perception).
#[derive(Clone, Debug)]
struct RelocProposal {
    proposal: GlobalPoseProposal,
    is_synthetic_false: bool,
}

/// Synthesize a deliberately offset false global proposal (for adversarial gate tests).
///
/// Evaluation-side only: perception never produces one.
fn make_adversarial_false_proposal(
    prior_table_mm: &Curve,
    shift_mm: [f64; 2],
    rot_deg: f64,
) -> vg_perception::Result<RelocProposal> {
    let pts = prior_table_mm.points();
    let n = pts.len().max(1) as f32;
    let cx = pts.iter().map(|p| p.x).sum::<f32>() / n;
    let cy = pts.iter().map(|p| p.y).sum::<f32>() / n;
    let (s, c) = (rot_deg.to_radians() as f32).sin_cos();

    let shifted: Vec<Point2f> = pts
        .iter()
        .map(|p| {
            let rx = p.x - cx;
            let ry = p.y - cy;
            Point2f::new(
                cx + rx * c - ry * s + shift_mm[0] as f32,
                cy + rx * s + ry * c + shift_mm[1] as f32,
            )
        })
        .collect();

    let curve = if prior_table_mm.is_closed() {
        Curve::closed(shifted)?
    } else {
        Curve::open(shifted)?
    };
    Ok(RelocProposal {
        proposal: GlobalPoseProposal {
            score: 0.91,
            proposed_contour_table_mm: curve,
            shift_table_mm: shift_mm,
        },
        is_synthetic_false: true,
    })
}

/// The tier B image loop (E1 open loop, E2/E4/E6 contour following): external acquisition,
/// eye-in-hand local / hierarchical / stereo edge tracking, slow Tier-3 global
/// relocalisation with a geometric consistency gate, and scoring against the true SDF.
struct ImageMode {
    /// The settings of the contour run.
    run: PlanarContourSpec,
    part_plane: Isometry3<f64>,
    scene_shape: Rc<SceneShapeSpec>,
    caches: ImageCaches,
    world_se3_cam_ext_true: Isometry3<f64>,
    assumed_ext_cam: Isometry3<f64>,
    assumed_table: Isometry3<f64>,
    active_world_se3_plane: Isometry3<f64>,
    /// The tool that the run brings to the edge.
    tip: Option<Tip>,
    loss: LossReport,
    contour_ctrl: ContourFollowerController,
    open_loop_ctrl: OpenLoopPathController,
    edge: ObsChannel<LocalEdgeObservation>,
    active_prior_curve: Option<Curve>,
    global_model: Option<GlobalContourModel>,
    global: ObsChannel<RelocProposal>,
    global_timing: TimingPerturbations,
    global_period_s: f64,
    next_global_capture_s: f64,
    next_false_inject_idx: usize,
    /// The last wrist image in which the edge was measured.
    prev_eih_img: Option<Image<u8>>,
    latest_eih_frame: Option<EihFrame>,
    last_eih_usable: bool,
    stop_event_emitted: bool,
    pitch_fault_emitted: bool,
    /// Why the pitch fault that was reported does not exist.
    false_alarm: Option<String>,
    /// The part in the true left eye for the image pairs that count towards a pitch fault.
    stereo_views: Vec<Isometry3<f64>>,
    reacq_cfg: ReacquireConfig,
    stereo_edge_tracker: Option<StereoEdgeTracker>,
    hint_s_mm: f64,
    /// True travel along the true contour, from the first scored step on.
    travel: Option<ContourTravel>,
    part_jump: PartJump,
    /// First tangent of the path (world XY) and its length if it is not a closed contour (mm).
    path_start_tangent: [f64; 2],
    open_path_len_mm: Option<f64>,
    prev_cam_pos: Option<Vector3<f64>>,
    prior_provenance: Option<String>,
    planned_path_world_m: Vec<[f64; 3]>,
    // Per-step state.
    cam_vel_world: [f64; 3],
    step_overlay: Option<OverlaySnapshot2D>,
    recovery_event: Option<RecoveryEvent>,
    step_stereo: StereoStepExt,
}

impl ImageMode {
    /// Acquire the path, place the camera or the tip at its start and build the loop state.
    /// Draws the acquisition render noise from `rng`.
    fn new(
        cfg: &ScenarioConfig,
        cell: &Workcell,
        files: &RunFiles,
        rng: &mut DeterministicRng,
    ) -> Result<(Self, Vec<f64>)> {
        let run = planar(cfg)?;
        let part_plane = cfg.table_se3_part_plane();
        let caches = ImageCaches::build(cfg, cell)?;
        let true_poses_init = cell.resolve_true_poses(cell.home_q());
        let initial_world_se3_obj =
            true_poses_init.world_se3_table * part_plane * run.initial_object_pose.to_isometry();
        let scene_shape = scene_shape_for_config(run);
        let point = guided_point(cell.cell(), cfg);
        let acq = acquire_path(
            cfg,
            cell,
            files,
            &caches,
            &initial_world_se3_obj,
            &scene_shape,
            rng,
        )?;

        // The planned path on the work plane, for display: the waypoints without their height.
        let planned_path_world_m: Vec<[f64; 3]> = acq
            .waypoints_world_m
            .iter()
            .map(|w| [w[0], w[1], w[2] - point.height_m()])
            .collect();

        // Place the camera or the tip at the start of the extracted path via IK.
        let start_pos = acq.waypoints_world_m[0];
        let start_pose = Isometry3::from_parts(
            Translation3::new(start_pos[0], start_pos[1], start_pos[2]),
            desired_downward_camera_rotation(acq.tangents_world[0]),
        );
        let assumed = cell.assumed_calibration();
        let q0 = solve_camera_ik(
            cell,
            &start_pose,
            &point.tool0_se3_point(assumed)?,
            cell.home_q(),
            "IK failed for start contour pose",
        )?;

        let assumed_ext_cam = assumed.external_camera()?.parent_se3_camera;
        let global_model = if run.global_reloc_fps > 0.0
            && let Some(ref c) = acq.prior_curve
        {
            Some(build_global_contour_model(
                &acq.ext_img,
                c,
                assumed,
                &assumed_ext_cam,
            )?)
        } else {
            None
        };
        let stereo_edge_tracker = caches.eih_stereo.is_some().then(|| {
            StereoEdgeTracker::new(
                StereoEdgeConfig {
                    local: LocalTrackerConfig {
                        reject_glare_stations: run.reject_glare_stations,
                        ..LocalTrackerConfig::default()
                    },
                    pixel_sigma_px: cell
                        .assumed_calibration()
                        .inner()
                        .uncertainty
                        .pixel_noise_floor_px,
                    ..StereoEdgeConfig::default()
                },
                Some(acq.world_se3_plane),
            )
        });
        let open_path_len_mm =
            (!acq.prior_curve.as_ref().is_some_and(Curve::is_closed)).then(|| {
                acq.waypoints_world_m
                    .windows(2)
                    .map(|w| m_to_mm((w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])))
                    .sum()
            });
        let path_start_tangent = acq.tangents_world[0];

        let mode = Self {
            run: run.clone(),
            part_plane,
            scene_shape: Rc::new(scene_shape),
            caches,
            world_se3_cam_ext_true: true_poses_init.world_se3_cam_ext,
            assumed_ext_cam,
            assumed_table: *assumed.world_se3_table()?,
            active_world_se3_plane: acq.world_se3_plane,
            tip: Tip::of(cell.cell(), cfg),
            loss: LossReport::default(),
            contour_ctrl: ContourFollowerController::new(run.contour, point),
            open_loop_ctrl: OpenLoopPathController::new(
                run.contour,
                point,
                acq.waypoints_world_m,
                acq.tangents_world,
            ),
            edge: ObsChannel::new(),
            active_prior_curve: acq.prior_curve,
            global_model,
            global: ObsChannel::new(),
            global_timing: TimingPerturbations {
                camera_fps: run.global_reloc_fps.max(1.0),
                delay_s: run.global_reloc_delay_s,
                jitter_s: 0.005,
                dropout_windows: Vec::new(),
                random_dropout_prob: 0.0,
                pixel_noise_std_px: 0.0,
                pipeline_latency: None,
                burst_drop: None,
                clock_offset_s: 0.0,
                clock_drift_ppm: 0.0,
            },
            global_period_s: if run.global_reloc_fps > 0.0 {
                1.0 / run.global_reloc_fps
            } else {
                f64::INFINITY
            },
            next_global_capture_s: 0.25,
            next_false_inject_idx: 0,
            prev_eih_img: None,
            latest_eih_frame: None,
            last_eih_usable: true,
            stop_event_emitted: false,
            pitch_fault_emitted: false,
            false_alarm: None,
            stereo_views: Vec::new(),
            reacq_cfg: ReacquireConfig::default(),
            stereo_edge_tracker,
            hint_s_mm: 0.0,
            travel: None,
            part_jump: PartJump::default(),
            path_start_tangent,
            open_path_len_mm,
            prev_cam_pos: None,
            prior_provenance: acq.provenance,
            planned_path_world_m,
            cam_vel_world: [0.0; 3],
            step_overlay: None,
            recovery_event: None,
            step_stereo: StereoStepExt::default(),
        };
        Ok((mode, q0))
    }

    /// Global relocalisation stage, capture side: render the external view on the slow
    /// Tier-3 timer and enqueue a shape-matcher proposal, if any.
    fn capture_global_proposal(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
        let Some(ref gmodel) = self.global_model else {
            return Ok(());
        };
        if s.t_sim + 1e-12 < self.next_global_capture_s {
            return Ok(());
        }
        self.next_global_capture_s += self.global_period_s;
        let cell = k.cell;
        let ext_cur = render_planar_image(
            &self.caches.ext,
            cell.render_context(),
            &self.world_se3_cam_ext_true,
            &s.true_world_se3_object,
            &self.scene_shape,
            &RenderConfig::default(),
            &mut k.rng,
        );
        let found = match find_global_proposal(
            &ext_cur,
            gmodel,
            cell.assumed_calibration(),
            &self.assumed_ext_cam,
            &self.reacq_cfg,
        ) {
            Err(why) if why.is_wrong_setup() => return Err(why.into()),
            found => found.ok().flatten(),
        };
        if let Some(prop) = found {
            self.global.push_with(
                &self.global_timing,
                &mut k.rng,
                Capture {
                    camera: CameraId::External,
                    capture_time_s: s.t_sim,
                    stamp_s: s.cap_stamp_s,
                    assumed_world_se3_camera: self.assumed_ext_cam,
                    status: ObservationStatus::Valid,
                    quality: f64::from(prop.score),
                    payload: Some(RelocProposal {
                        proposal: prop,
                        is_synthetic_false: false,
                    }),
                },
            );
        }
        Ok(())
    }

    /// False-proposal injection stage: at the configured times, enqueue an adversarial
    /// shifted contour hypothesis the geometric gate must reject.
    fn inject_false_proposal(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) {
        if self.run.inject_false_proposals
            && let Some(&t_inj) = self
                .run
                .false_proposal_times_s
                .get(self.next_false_inject_idx)
            && s.t_sim + 1e-12 >= t_inj
            && let Some(ref cur) = self.active_prior_curve
        {
            self.next_false_inject_idx += 1;
            if let Ok(fake) = make_adversarial_false_proposal(cur, [28.0, -22.0], 25.0) {
                self.global.push_with(
                    &self.global_timing,
                    &mut k.rng,
                    Capture {
                        camera: CameraId::External,
                        capture_time_s: s.t_sim,
                        stamp_s: s.cap_stamp_s,
                        assumed_world_se3_camera: self.assumed_ext_cam,
                        status: ObservationStatus::Delayed,
                        quality: 0.91,
                        payload: Some(fake),
                    },
                );
            }
        }
    }

    /// Keep where the edge was expected in the images of `cameras` if they do not show it.
    fn note_loss(
        &mut self,
        usable: bool,
        near: Option<&Point3<f64>>,
        world_se3_plane: &Isometry3<f64>,
        cameras: &[(&CameraCalibration, Isometry3<f64>)],
    ) -> Result<()> {
        if usable {
            self.loss.seen();
        } else if let (Some(near), Some(prior)) = (near, self.active_prior_curve.as_ref()) {
            let tip = world_se3_plane.inverse() * near;
            let tip_mm = Point2f::new(m_to_mm(tip.x) as f32, m_to_mm(tip.y) as f32);
            let edge = prior.nearest(tip_mm, 2.0)?.point;
            let [x, y] = [edge.x, edge.y].map(|mm| mm_to_m(f64::from(mm)));
            let edge = world_se3_plane * Point3::new(x, y, 0.0);
            self.loss.lost(&edge, cameras);
        }
        Ok(())
    }

    /// Slowly re-anchor the active prior on a moving workpiece from the observation only.
    fn anchor_prior(&mut self, obs: &LocalEdgeObservation, world_se3_plane: &Isometry3<f64>) {
        if let Some(cur_curve) = self.active_prior_curve.as_ref()
            && let Some(ref_pt) = cur_curve.at(self.hint_s_mm as f32)
        {
            let obs_t = world_se3_plane.inverse() * Point3::from(obs.edge_point_world_m);
            let obs_mm = [m_to_mm(obs_t.x) as f32, m_to_mm(obs_t.y) as f32];
            let dn = (obs_mm[0] - ref_pt.point.x) * ref_pt.normal.x
                + (obs_mm[1] - ref_pt.point.y) * ref_pt.normal.y;
            if dn.abs() > 0.25 && dn.abs() < 12.0 {
                let shift = [0.6 * dn * ref_pt.normal.x, 0.6 * dn * ref_pt.normal.y];
                if let Ok(shifted) = shift_curve_table_mm(cur_curve, shift) {
                    self.active_prior_curve = Some(shifted);
                }
            }
        }
    }

    /// Stereo tracking stage: render the wrist pair, track the edge with the stereo
    /// tracker, apply the pitch check of the pair, and enqueue the observation.
    fn track_stereo(
        &mut self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        render: &EihRender<'_>,
        sink: Option<&mut dyn EihFrameSink>,
    ) -> Result<()> {
        let cell = k.cell;
        let (Some(st_tracker), Some((cache_l, cache_r))) = (
            self.stereo_edge_tracker.as_mut(),
            self.caches.eih_stereo.as_ref(),
        ) else {
            return Ok(());
        };
        let rig = cell.assumed_calibration().wrist_stereo()?;
        let near = self
            .tip
            .map(|tip| tip.seen_from(&s.assumed_cam_cap, cell.assumed_calibration()))
            .transpose()?;
        let (assumed_left_now, assumed_right_now) = cell
            .assumed_world_se3_cam_eih_stereo(&s.cap_q)
            .context("the cell has no wrist stereo pair")?;
        let (true_left, true_right) = s
            .poses
            .world_se3_cam_eih_stereo
            .context("the cell has no wrist stereo pair")?;
        let eih_l = render.render(cache_l, &true_left, &mut k.rng);
        let eih_r = render.render(cache_r, &true_right, &mut k.rng);
        if let Some(sink) = sink {
            sink.on_eih_frame(s.step_idx, s.t_sim, &eih_l);
        }
        self.latest_eih_frame = Some(EihFrame::new(s, &eih_l));
        let st_outcome = st_tracker.track(
            &eih_l,
            &eih_r,
            rig,
            &assumed_left_now,
            &self.active_world_se3_plane,
            self.active_prior_curve.as_ref().expect("checked some"),
            self.hint_s_mm,
            near.as_ref(),
            &cell.assumed_calibration().inner().uncertainty,
        )?;
        if let Some(updated_plane) = st_tracker.last_plane_world() {
            self.active_world_se3_plane = *updated_plane;
        }
        self.hint_s_mm = st_outcome.updated_s_mm;
        self.step_overlay = Some(st_outcome.overlay_left);
        if let Some(why) = st_outcome.ambiguity {
            self.contour_ctrl.explain_ambiguity(why);
        }

        match st_outcome.diagnostics.pitch_check {
            StereoPitchVerdict::Fault => self
                .stereo_views
                .push(true_left.inverse() * render.true_world_se3_obj),
            StereoPitchVerdict::InOrder => self.stereo_views.clear(),
            StereoPitchVerdict::NotChecked => {}
        }
        self.step_stereo = StereoStepExt {
            stereo_pitch_check: Some(st_outcome.diagnostics.pitch_check),
            stereo_pitch_residual_px: st_outcome.diagnostics.pitch_residual_px,
        };
        if st_outcome.diagnostics.pitch_fault {
            self.last_eih_usable = false;
            if !self.pitch_fault_emitted {
                self.pitch_fault_emitted = true;
                let limit_px = st_tracker.pitch_monitor().limit_px();
                let detail = format!(
                    "stereo pitch check: the eyes' edges differ by {:.2} px as after a pitch error \
                     between the two cameras, limit {limit_px:.2} px",
                    st_outcome.diagnostics.pitch_residual_px.unwrap_or(f64::NAN),
                );
                self.contour_ctrl
                    .latch_stop(StopCause::CalibrationFault, detail.clone());
                let outline = self.scene_shape.primary.outline_mm(0.1);
                let points = outline.outer.iter().chain(outline.holes.iter().flatten());
                let seen = self.stereo_views.iter().flat_map(|left_se3_obj| {
                    let at = |p: &[f64; 2]| Point3::new(mm_to_m(p[0]), mm_to_m(p[1]), 0.0);
                    points.clone().map(move |p| left_se3_obj * at(p))
                });
                let noise_free_px = right_eye_shift_across_px(
                    cell.true_calibration().inner(),
                    cell.assumed_calibration().inner(),
                    seen,
                );
                self.false_alarm = false_alarm(noise_free_px, limit_px);
                self.recovery_event = Some(RecoveryEvent {
                    kind: RecoveryEventKind::StereoPitchFault,
                    detail,
                });
            }
            k.push(
                &mut self.edge,
                Capture::eih(s, ObservationStatus::Lost, 0.0, None),
            );
        } else {
            self.last_eih_usable = st_outcome.status.is_usable();
            let plane = self.active_world_se3_plane;
            let cameras = [
                (&rig.left, assumed_left_now),
                (&rig.right, assumed_right_now),
            ];
            self.note_loss(self.last_eih_usable, near.as_ref(), &plane, &cameras)?;
            if self.run.contour.use_delay_filter
                && st_outcome.status.is_usable()
                && let Some(obs) = st_outcome.observation.as_ref()
            {
                self.anchor_prior(obs, &plane);
            }
            k.push(
                &mut self.edge,
                Capture::eih(
                    s,
                    st_outcome.status,
                    st_outcome.quality,
                    st_outcome.observation,
                ),
            );
        }
        Ok(())
    }

    /// Mono tracking stage: render the wrist image, track locally (or hierarchically with
    /// Tier-2 recovery), re-anchor the prior, and enqueue at the (possibly mis-synchronised)
    /// capture stamp.
    fn track_mono(
        &mut self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        render: &EihRender<'_>,
        sink: Option<&mut dyn EihFrameSink>,
    ) -> Result<()> {
        let cell = k.cell;
        let eih_img = render.render(&self.caches.eih, &s.poses.world_se3_cam_eih, &mut k.rng);
        if let Some(sink) = sink {
            sink.on_eih_frame(s.step_idx, s.t_sim, &eih_img);
        }
        // Record every live eye-in-hand capture (occluded or not) with its exposure timestamp (H16).
        self.latest_eih_frame = Some(EihFrame::new(s, &eih_img));

        let tracker_cfg = LocalTrackerConfig {
            reject_glare_stations: self.run.reject_glare_stations,
            ..LocalTrackerConfig::default()
        };
        let near = self
            .tip
            .map(|tip| tip.seen_from(&s.assumed_cam_cap, cell.assumed_calibration()))
            .transpose()?;
        let outcome = if self.run.global_reloc_fps > 0.0 || self.prev_eih_img.is_some() {
            let hier = track_hierarchical_edge(
                &eih_img,
                self.prev_eih_img.as_ref(),
                cell.assumed_calibration(),
                &s.assumed_cam_cap,
                self.active_prior_curve.as_ref().expect("checked some"),
                self.hint_s_mm,
                near.as_ref(),
                &tracker_cfg,
            )?;
            if hier.tier2_recovered {
                if let Some(shifted) = hier.shifted_prior_table_mm {
                    self.active_prior_curve = Some(shifted);
                }
                self.recovery_event = Some(RecoveryEvent {
                    kind: RecoveryEventKind::Tier2LocalRecovered,
                    detail: "Tier-2 local registration recovered tracking".to_owned(),
                });
            }
            hier.track
        } else {
            track_local_edge(
                &eih_img,
                cell.assumed_calibration(),
                &s.assumed_cam_cap,
                self.active_prior_curve.as_ref().expect("checked some"),
                self.hint_s_mm,
                near.as_ref(),
                &tracker_cfg,
            )?
        };

        // The part may have moved since the last image with the edge, which no later one can show.
        if outcome.status.is_usable() {
            self.prev_eih_img = Some(eih_img);
        }
        self.hint_s_mm = outcome.updated_s_mm;
        self.last_eih_usable = outcome.status.is_usable();
        self.step_overlay = Some(outcome.overlay);
        let camera = cell.assumed_calibration().inner().wrist_camera()?;
        let table = self.assumed_table;
        let cameras = [(camera, s.assumed_cam_cap)];
        self.note_loss(self.last_eih_usable, near.as_ref(), &table, &cameras)?;

        // Keep active prior curve slowly anchored on moving dynamic workpieces (using observation only).
        if self.run.contour.use_delay_filter
            && outcome.status.is_usable()
            && let Some(obs) = outcome.observation.as_ref()
        {
            self.anchor_prior(obs, &table);
        }

        k.push(
            &mut self.edge,
            Capture::eih(s, outcome.status, outcome.quality, outcome.observation),
        );
        Ok(())
    }

    /// Global relocalisation stage, delivery side: run the geometric consistency gate on a
    /// delivered proposal strictly against a current, un-stale live eye-in-hand frame (H16).
    fn verify_global_proposal(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
        let t_sim = s.t_sim;
        let Some(g_env) = self.global.take_ready(t_sim) else {
            return Ok(());
        };
        let Some(RelocProposal {
            proposal: prop,
            is_synthetic_false,
        }) = g_env.payload
        else {
            return Ok(());
        };
        let Some(frame) = self.latest_eih_frame.as_ref() else {
            return Ok(());
        };
        if !(frame.stamp_s >= g_env.capture_time_s - k.cam_period_s
            && (t_sim - frame.stamp_s) <= self.run.contour.safety.max_stale_s + 1e-9
            && !is_from_future(t_sim, frame.stamp_s))
        {
            return Ok(());
        }
        let cur_cam_pose = frame.assumed_world_se3_cam;
        let eih_stamp_s = frame.stamp_s;
        let assumed = k.cell.assumed_calibration();
        let near = self
            .tip
            .map(|tip| tip.seen_from(&cur_cam_pose, assumed))
            .transpose()?;
        match verify_global_proposal(
            &frame.image,
            assumed,
            &cur_cam_pose,
            &prop,
            near.as_ref(),
            &self.reacq_cfg,
        )? {
            GlobalVerifyOutcome::Accepted {
                updated_prior_table_mm,
                track,
            } => {
                let shift_mag = self
                    .active_prior_curve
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
                if !self.last_eih_usable || shift_mag > 2.5 {
                    self.active_prior_curve = Some(updated_prior_table_mm);
                    self.hint_s_mm = track.updated_s_mm;
                    self.last_eih_usable = true;
                    self.contour_ctrl.reset_after_recovery();
                    // The queue counts from the exposure, of which only the stamp is known.
                    let delay_s = (t_sim - eih_stamp_s).max(0.0);
                    let instant_timing = TimingPerturbations {
                        delay_s,
                        jitter_s: 0.0,
                        ..TimingPerturbations::default()
                    };
                    self.edge.push_with(
                        &instant_timing,
                        &mut k.rng,
                        Capture {
                            camera: CameraId::EyeInHand,
                            capture_time_s: t_sim - delay_s,
                            stamp_s: eih_stamp_s,
                            assumed_world_se3_camera: cur_cam_pose,
                            status: track.status,
                            quality: track.quality,
                            payload: track.observation,
                        },
                    );
                    self.step_overlay = Some(track.overlay);
                    self.recovery_event = Some(RecoveryEvent {
                        kind: RecoveryEventKind::Tier3GlobalProposalAccepted,
                        detail: format!(
                            "Tier-3 ShapeMatcher relocalized (score={:.2}, shift={:.1}mm)",
                            prop.score, shift_mag
                        ),
                    });
                }
                if is_synthetic_false {
                    self.recovery_event = Some(RecoveryEvent {
                        kind: RecoveryEventKind::Tier3GlobalProposalAccepted,
                        detail: "FALSE_PROPOSAL_ACCEPTED unexpectedly".to_owned(),
                    });
                }
            }
            GlobalVerifyOutcome::Rejected { reason } => {
                self.recovery_event = Some(RecoveryEvent {
                    kind: RecoveryEventKind::Tier3GlobalProposalRejected,
                    detail: reason,
                });
            }
        }
        Ok(())
    }

    /// Observation summary and perception NEES against the true SDF at capture time.
    fn edge_summary(&self, cfg: &ScenarioConfig, s: &StepCtx) -> (ObservationSummary, Option<f64>) {
        if self.run.controller != ControllerMode::ContourClosedLoop {
            return (
                ObservationSummary {
                    seq: Some(0),
                    status: ObservationStatus::Valid,
                    quality: 1.0,
                    ..lost_summary()
                },
                None,
            );
        }
        let latest = self.edge.latest();
        let mut summary = self
            .edge
            .summary(s.t_sim, self.run.contour.safety.max_stale_s);
        let Some(env) = latest else {
            return (summary, None);
        };
        let cov = env.payload.as_ref().and_then(|p| p.covariance);
        let mut nees = None;
        if summary.status.is_usable()
            && let (Some(obs), Some(cov)) = (env.payload.as_ref(), cov)
        {
            let obj_cap = s.poses.world_se3_table
                * self.part_plane
                * cfg
                    .object_motion
                    .table_se3_object(&self.run.initial_object_pose, env.capture_time_s);
            let p_obj = obj_cap.inverse() * Point3::from(obs.edge_point_world_m);
            let (_, sdf_cap_mm, true_cw_tan_cap) = self
                .scene_shape
                .primary
                .nearest_boundary_and_tangent_mm([m_to_mm(p_obj.x), m_to_mm(p_obj.y)]);
            let est_lat = -sdf_cap_mm;
            let t_true_w =
                obj_cap.rotation * Vector3::new(true_cw_tan_cap[0], true_cw_tan_cap[1], 0.0);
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

    /// Truth scoring stage: independent ground-truth error against the true SDF boundary of
    /// `scene_shape.primary`.
    fn truth_error(&mut self, k: &LoopKernel<'_>, s: &StepCtx) -> TaskError {
        let cfg = k.cfg;
        let poses = &s.poses;
        let true_world_se3_obj = &s.true_world_se3_object;
        let link_in_obj = true_world_se3_obj.inverse() * poses.world_se3_tcp;
        let (eval_pose_obj, standoff_mm) = match &self.tip {
            Some(tip) => {
                let real = tip.real_at(&link_in_obj);
                (real, tip.height_error_mm(&real))
            }
            None => {
                let height_m = link_in_obj.translation.vector.z;
                let standoff_m = self.run.standoff_m();
                let error_mm = crate::runner::tool_height_error_mm(k.cell, standoff_m, height_m);
                (link_in_obj, error_mm)
            }
        };
        let tcp_xy_mm = [
            m_to_mm(eval_pose_obj.translation.vector.x),
            m_to_mm(eval_pose_obj.translation.vector.y),
        ];
        let (_b_mm, sdf_mm, true_cw_tan) = self
            .scene_shape
            .primary
            .nearest_boundary_and_tangent_mm(tcp_xy_mm);
        let signed_sdf_along_n = if self
            .active_prior_curve
            .as_ref()
            .is_some_and(|c| c.signed_area().unwrap_or(0.0) < 0.0)
        {
            sdf_mm
        } else {
            -sdf_mm
        };
        let cross_track_mm = signed_sdf_along_n - self.run.contour.desired_lateral_offset_mm;
        let tcp_x_in_obj = eval_pose_obj.rotation * Vector3::x();
        let actual_yaw = tcp_x_in_obj.y.atan2(tcp_x_in_obj.x);
        let ref_yaw = true_cw_tan[1].atan2(true_cw_tan[0]);
        let start_in_obj = true_world_se3_obj.inverse_transform_vector(&Vector3::new(
            self.path_start_tangent[0],
            self.path_start_tangent[1],
            0.0,
        ));
        // Without a stored curve the path is a straight line, which the tool may follow in either
        // direction. How the tool is turned does not matter.
        let mut path_direction = Vector2::new(true_cw_tan[0], true_cw_tan[1]);
        if self.active_prior_curve.is_none() && path_direction.dot(&start_in_obj.xy()) < 0.0 {
            path_direction = -path_direction;
        }
        let mut yaw_deg = wrap_angle_rad(actual_yaw - ref_yaw).to_degrees();
        if yaw_deg.abs() > 90.0 && self.active_prior_curve.is_none() {
            yaw_deg = wrap_angle_rad(actual_yaw - (ref_yaw + std::f64::consts::PI)).to_degrees();
        }
        let [along_deg, across_deg] =
            crate::runner::tool_tilt_deg(&eval_pose_obj.rotation, path_direction);
        let travel = self.travel.get_or_insert_with(|| {
            let outline = self.scene_shape.primary.outline_mm(0.1);
            ContourTravel::new(outline, tcp_xy_mm, [start_in_obj.x, start_in_obj.y])
        });
        if let Some(before_se3_now) = self.part_jump.since_last_step(&cfg.object_motion, s) {
            let before = before_se3_now * Point3::from(eval_pose_obj.translation.vector);
            let before_mm = [m_to_mm(before.x), m_to_mm(before.y)];
            travel.part_jumped(before_mm, tcp_xy_mm);
        }
        let path_len_mm = self
            .open_path_len_mm
            .unwrap_or_else(|| travel.loop_length_mm());
        let travelled_mm = travel.advance_to(path_len_mm, tcp_xy_mm);

        TaskError {
            cross_track_mm: Some(cross_track_mm),
            along_track_mm: travelled_mm,
            standoff_mm: Some(standoff_mm),
            yaw_deg: Some(yaw_deg),
            pose_pos_mm: Some(cross_track_mm.hypot(standoff_mm)),
            pose_rot_deg: Some(yaw_deg.abs()),
            tilt_along_deg: Some(along_deg),
            tilt_across_deg: Some(across_deg),
            progress_frac: Some((travelled_mm / path_len_mm).clamp(0.0, 1.0)),
        }
    }
}

/// How the eye-in-hand image(s) of this capture are rendered.
struct EihRender<'r> {
    cell: &'r Workcell,
    true_world_se3_obj: &'r Isometry3<f64>,
    scene_shape: Rc<SceneShapeSpec>,
    render_cfg: RenderConfig,
    cam_vel_world: [f64; 3],
    exposure_s: f64,
    arm_capsules: Vec<ArmCapsule>,
}

impl EihRender<'_> {
    fn render(
        &self,
        cache: &RayCache,
        world_se3_cam: &Isometry3<f64>,
        rng: &mut DeterministicRng,
    ) -> Image<u8> {
        render_planar_image_with_occluders(
            cache,
            self.cell.render_context(),
            world_se3_cam,
            self.true_world_se3_obj,
            &self.scene_shape,
            &self.render_cfg,
            self.cam_vel_world,
            self.exposure_s,
            &self.arm_capsules,
            rng,
        )
    }
}

impl LoopMode for ImageMode {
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
            .table_se3_object(&self.run.initial_object_pose, t_sim);
        poses.world_se3_table * self.part_plane * true_table_se3_obj
    }

    fn begin_step(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
        let cam_pos_now = s.poses.world_se3_cam_eih.translation.vector;
        self.cam_vel_world = self.prev_cam_pos.map_or([0.0; 3], |prev| {
            let d = (cam_pos_now - prev) / k.cfg.dt_s.max(1e-6);
            [d.x, d.y, d.z]
        });
        self.prev_cam_pos = Some(cam_pos_now);

        // Slow asynchronous Tier-3 global relocalization capture (when enabled), then the
        // optional adversarial false-proposal injection at scheduled timestamps.
        self.capture_global_proposal(k, s)?;
        self.inject_false_proposal(k, s);
        Ok(())
    }

    fn capture_due(&self, k: &LoopKernel<'_>, s: &StepCtx) -> bool {
        self.run.controller == ControllerMode::ContourClosedLoop
            && self.active_prior_curve.is_some()
            && k.camera_due(s.t_sim)
    }

    fn capture(
        &mut self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        sink: Option<&mut dyn EihFrameSink>,
    ) -> Result<()> {
        let cfg = k.cfg;
        let cell = k.cell;
        let eih_res = cell.true_calibration().inner().wrist_camera()?.resolution;
        let occluded = cfg
            .render_occlusion_window
            .is_some_and(|(a, b)| s.t_sim >= a && s.t_sim <= b);
        let render_cfg = RenderConfig {
            occlusion_rect_px: if occluded {
                Some([0, 0, eih_res[0], eih_res[1]])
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
        let arm_capsules = arm_capsules_for(cell, &render_cfg, &k.true_q);
        let scene_shape = Rc::clone(&self.scene_shape);
        let render = EihRender {
            cell,
            true_world_se3_obj: &s.true_world_se3_object,
            scene_shape,
            render_cfg,
            cam_vel_world: self.cam_vel_world,
            exposure_s,
            arm_capsules,
        };
        if self.stereo_edge_tracker.is_some() && self.caches.eih_stereo.is_some() {
            self.track_stereo(k, s, &render, sink)
        } else {
            self.track_mono(k, s, &render, sink)
        }
    }

    fn deliver(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
        if self.run.controller == ControllerMode::ContourClosedLoop {
            self.verify_global_proposal(k, s)?;
            self.edge.poll(s.t_sim);
        }
        Ok(())
    }

    fn control(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<RobotCommand> {
        let (robot, assumed) = (k.cell.robot(), k.cell.assumed_calibration());
        let mut command = match self.run.controller {
            ControllerMode::OpenLoopBaseline => self.open_loop_ctrl.step(robot, &k.q, assumed)?,
            _ => self
                .contour_ctrl
                .step(s.t_sim, robot, &k.q, assumed, self.edge.latest())?,
        };
        self.loss.explain(&mut command);
        if command.status == ControllerStatus::Stopped && !self.stop_event_emitted {
            self.stop_event_emitted = true;
            if self.recovery_event.is_none() {
                self.recovery_event = Some(RecoveryEvent {
                    kind: RecoveryEventKind::SafeStopLatched,
                    detail: command
                        .reason
                        .clone()
                        .unwrap_or_else(|| "stopped".to_owned()),
                });
            }
        }
        Ok(command)
    }

    fn score(
        &mut self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        _command: &RobotCommand,
    ) -> Result<StepExtras> {
        let (mut observation, nees) = self.edge_summary(k.cfg, s);
        observation.is_predicted = self.contour_ctrl.last_step_was_predicted();
        let error = self.truth_error(k, s);
        Ok(StepExtras {
            nees,
            recovery_event: self.recovery_event.take(),
            overlay: self.step_overlay.take(),
            stereo: std::mem::take(&mut self.step_stereo),
            ..StepExtras::new(observation, error)
        })
    }

    fn finish(self, k: LoopKernel<'_>, steps: Vec<StepRecord>) -> Result<ExperimentLog> {
        let cfg = k.cfg;
        let mut summary = summarize_contour(
            &steps,
            k.total_wall_ms(),
            cfg,
            self.tip.as_ref().map(Tip::link_se3_real),
        );
        summary.prior_provenance = self.prior_provenance;
        fail_on(self.false_alarm, &mut summary);
        if let Some(tip) = &self.tip {
            tip.judge(&steps, &mut summary);
        }
        k.experiment_log(steps, summary, self.planned_path_world_m)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenarios::ScenarioId;

    /// A wrong setting of the search must end the run: it would otherwise look as if the part were
    /// not in the overhead image.
    #[test]
    fn a_global_search_that_cannot_run_ends_the_run() {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E3MultirateOcclusionRecovery);
        cfg.duration_s = 0.4; // the first search is after one of its periods, 0.25 s
        let cell = scenario_workcell(Cell::built_in(), &cfg).unwrap();
        let files = RunFiles::for_run(&cfg, None, None).unwrap();
        let mut rng = DeterministicRng::new(cfg.seed);
        let (mut mode, q0) = ImageMode::new(&cfg, &cell, &files, &mut rng).unwrap();
        mode.reacq_cfg.min_shape_score = 2.0; // a score is at most 1
        let kernel = LoopKernel::new(&cfg, &cell, files, rng, q0, WallClock::start());
        let error = run_loop(kernel, mode, None, None).unwrap_err();
        assert!(error.to_string().contains("min_score"), "{error:#}");
    }
}
