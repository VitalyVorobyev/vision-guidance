//! Image-driven tier B experiment runners for E1 (external LSD),
//! E2 (unknown contour extraction & topology), and E4 (eye-in-hand contour following).

use std::rc::Rc;

use anyhow::{Context, Result};
use nalgebra::{Isometry3, Point3, Translation3, Vector2, Vector3};
use serde::{Deserialize, Serialize};
use vg_control::{OpenLoopPathController, desired_downward_camera_rotation};
use vg_core::frames::{m_to_mm, mm_to_m, wrap_angle_rad};
use vg_core::{
    CameraId, ControllerStatus, DeterministicRng, ExperimentLog, ObservationStatus,
    ObservationSummary, OverlaySnapshot2D, RecoveryEvent, RecoveryEventKind, RobotCommand,
    StepRecord, StereoPitchVerdict, StereoRigMode, StereoStepExt, TaskError,
};
use vg_perception::{
    ContourDiagnostics, ContourExtractConfig, GlobalPoseProposal, LocalTrackerConfig,
    ReacquireConfig, extract_unknown_contour,
};
use vg_runtime::{
    ContourFrame, ContourNotice, ContourPerceiver, ContourPerceptionConfig, ContourSearch,
    ContourUpdate, FoundContour, PlannedPath, ProposalCheck, ProposalOutcome, WristEyes,
    WristImages, find_contour_in_pair,
};
use vg_sim::workcell::ResolvedCellPoses;
use vg_sim::{
    ArmCapsule, Cell, PlanarShape, RayCache, RenderConfig, SceneShapeSpec, TimingPerturbations,
    Workcell, arm_capsules_for, render_planar_image, render_planar_image_with_occluders,
};
use vision_metrology::curve::Curve;
use vision_metrology::{Image, Point2f};

use crate::calibration_fault::{fail_on, false_alarm, right_eye_shift_across_px};
use crate::contour_host::ContourHost;
use crate::contour_travel::{ContourTravel, PartJump};
use crate::frame_sink::{EihFrameSink, RunOptions};
use crate::hybrid_eval::acquire_external_contour_for_mode;
use crate::metrics::{compute_2d_nees, summarize_contour};
use crate::run_files::RunFiles;
use crate::scenarios::{
    ControllerMode, ExternalPriorMode, PlanarContourSpec, ScenarioConfig, ShapePreset,
};
use crate::sim_loop::{
    Capture, ImagesWithoutPose, LoopKernel, LoopMode, ObsChannel, StepCtx, StepExtras,
    camera_period_s, lost_summary, run_loop, solve_camera_ik,
};
use crate::tip::{Tip, guided_point};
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

/// What the external view gave before the loop (assumed calibration).
struct PathAcquisition {
    /// External image the path was acquired from (also the global relocalisation model).
    ext_img: Image<u8>,
    /// The contour; `None` for the E1 line.
    contour: Option<FoundContour>,
    path: PlannedPath,
    /// Provenance of a learned/frozen prior.
    provenance: Option<String>,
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
    let assumed = cell.assumed_calibration();
    let true_poses_init = cell.resolve_true_poses(cell.home_q());
    let height_m = guided_point(cell.cell(), cfg).height_m();
    let ext_render_cfg = external_render_config(cfg);
    let mut render = |cache: &RayCache, world_se3_cam: &Isometry3<f64>| {
        render_planar_image(
            cache,
            cell.render_context(),
            world_se3_cam,
            initial_world_se3_obj,
            scene_shape,
            &ext_render_cfg,
            rng,
        )
    };
    let ext_img = render(&caches.ext, &true_poses_init.world_se3_cam_ext);
    if run.traces_a_line() {
        let path = PlannedPath::along_line(&ext_img, assumed, height_m)?;
        return Ok(PathAcquisition {
            ext_img,
            contour: None,
            path,
            provenance: None,
        });
    }
    let (found, provenance) = if let Some((cache_l, cache_r)) = &caches.ext_stereo {
        let (true_left, true_right) = true_poses_init
            .world_se3_cam_ext_stereo
            .context("the cell has no external stereo pair")?;
        let left = render(cache_l, &true_left);
        let right = render(cache_r, &true_right);
        let found = find_contour_in_pair(&left, &right, assumed, run.contour_offset_mm)?;
        (found, None)
    } else {
        acquire_external_contour_for_mode(
            &run.external_prior_mode,
            files,
            &ext_img,
            assumed,
            cell.true_calibration().inner().external_camera()?,
            &true_poses_init.world_se3_cam_ext,
            initial_world_se3_obj,
            &scene_shape.primary,
            run.contour_offset_mm,
            cfg.seed,
        )?
    };
    let curve = if run.contour.desired_lateral_offset_mm.abs() > 1e-6 {
        &found.offset_mm
    } else {
        &found.outline_mm
    };
    let path = PlannedPath::along_contour(curve, &found.world_se3_plane, height_m)?;
    Ok(PathAcquisition {
        ext_img,
        contour: Some(found),
        path,
        provenance,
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

/// What steers the arm of an image run.
enum Steering {
    /// The path of the start, without looking (the baseline).
    OpenLoop(Box<OpenLoopPathController>),
    /// The objects of `vg-runtime`.
    ClosedLoop(Box<ContourHost>),
}

/// The tier B image loop (E1 open loop, E2/E4/E6 contour following): it renders what the cameras
/// see, calls `vg-runtime`, and scores against the true SDF.
struct ImageMode {
    /// The settings of the contour run.
    run: PlanarContourSpec,
    part_plane: Isometry3<f64>,
    scene_shape: Rc<SceneShapeSpec>,
    caches: ImageCaches,
    world_se3_cam_ext_true: Isometry3<f64>,
    assumed_ext_cam: Isometry3<f64>,
    /// The tool that the run brings to the edge.
    tip: Option<Tip>,
    steering: Steering,
    /// The contour that the external view gave at the start; `None` for a line.
    start_contour: Option<Curve>,
    /// Looks for the part in the external view while the arm moves.
    search: Option<ContourSearch>,
    global: ObsChannel<RelocProposal>,
    global_timing: TimingPerturbations,
    global_period_s: f64,
    next_global_capture_s: f64,
    next_false_inject_idx: usize,
    stop_event_emitted: bool,
    pitch_fault_emitted: bool,
    /// Why the pitch fault that was reported does not exist.
    false_alarm: Option<String>,
    /// The part in the true left eye for the image pairs that count towards a pitch fault.
    stereo_views: Vec<Isometry3<f64>>,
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
    without_pose: ImagesWithoutPose,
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

        let assumed = cell.assumed_calibration();
        let (waypoints_world_m, tangents_world) =
            (acq.path.waypoints_world_m, acq.path.tangents_world);
        let world_se3_plane = match &acq.contour {
            Some(found) => found.world_se3_plane,
            None => *assumed.world_se3_table()?,
        };
        let prior_curve = acq.contour.map(|found| found.outline_mm);

        // The planned path on the work plane, for display: the waypoints without their height.
        let planned_path_world_m: Vec<[f64; 3]> = waypoints_world_m
            .iter()
            .map(|w| [w[0], w[1], w[2] - point.height_m()])
            .collect();

        // Place the camera or the tip at the start of the extracted path via IK.
        let start_pos = waypoints_world_m[0];
        let start_pose = Isometry3::from_parts(
            Translation3::new(start_pos[0], start_pos[1], start_pos[2]),
            desired_downward_camera_rotation(tangents_world[0]),
        );
        let q0 = solve_camera_ik(
            cell,
            &start_pose,
            &point.tool0_se3_point(assumed)?,
            cell.home_q(),
            "IK failed for start contour pose",
        )?;

        let search = if run.global_reloc_fps > 0.0
            && let Some(contour) = &prior_curve
        {
            let gate = ReacquireConfig::default();
            Some(ContourSearch::new(
                assumed.clone(),
                &acq.ext_img,
                contour,
                gate,
            )?)
        } else {
            None
        };
        let open_path_len_mm = (!prior_curve.as_ref().is_some_and(Curve::is_closed)).then(|| {
            waypoints_world_m
                .windows(2)
                .map(|w| m_to_mm((w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])))
                .sum()
        });
        let path_start_tangent = tangents_world[0];
        let steering = if run.controller == ControllerMode::OpenLoopBaseline {
            Steering::OpenLoop(Box::new(OpenLoopPathController::new(
                run.contour,
                point,
                waypoints_world_m,
                tangents_world,
            )))
        } else {
            let perception = ContourPerceptionConfig {
                eyes: if caches.eih_stereo.is_some() {
                    WristEyes::Pair { world_se3_plane }
                } else {
                    WristEyes::One
                },
                point,
                follow_part: run.contour.use_delay_filter,
                tracker: LocalTrackerConfig {
                    reject_glare_stations: run.reject_glare_stations,
                    ..LocalTrackerConfig::default()
                },
                proposals: (run.global_reloc_fps > 0.0 || run.inject_false_proposals).then(|| {
                    ProposalCheck {
                        frame_period_s: camera_period_s(cfg),
                        max_frame_age_s: run.contour.safety.max_stale_s,
                        gate: ReacquireConfig::default(),
                    }
                }),
            };
            // The other controllers have no target in such a run, so their arm holds at the start.
            let follows = run.is_closed_loop();
            let perceiver = prior_curve
                .clone()
                .filter(|_| follows)
                .map(|contour| ContourPerceiver::new(assumed.clone(), contour, perception))
                .transpose()?;
            let host = ContourHost::new(cell, cfg.dt_s, &q0, point, run.contour, perceiver)?;
            Steering::ClosedLoop(Box::new(host))
        };

        let mode = Self {
            run: run.clone(),
            part_plane,
            scene_shape: Rc::new(scene_shape),
            caches,
            world_se3_cam_ext_true: true_poses_init.world_se3_cam_ext,
            assumed_ext_cam: assumed.external_camera()?.parent_se3_camera,
            tip: Tip::of(cell.cell(), cfg),
            steering,
            start_contour: prior_curve,
            search,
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
            stop_event_emitted: false,
            pitch_fault_emitted: false,
            false_alarm: None,
            stereo_views: Vec::new(),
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
            without_pose: ImagesWithoutPose::default(),
            step_stereo: StereoStepExt::default(),
        };
        Ok((mode, q0))
    }

    /// The contour as the perceiver has it, or the one of the start without a perceiver.
    fn contour(&self) -> Option<&Curve> {
        let perceiver = match &self.steering {
            Steering::ClosedLoop(host) => host.perceiver(),
            Steering::OpenLoop(_) => None,
        };
        match perceiver {
            Some(perceiver) => Some(perceiver.contour_mm()),
            None => self.start_contour.as_ref(),
        }
    }

    /// Global relocalisation stage, capture side: render the external view on the slow
    /// Tier-3 timer and enqueue a shape-matcher proposal, if any.
    fn capture_global_proposal(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
        let Some(search) = &self.search else {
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
        if let Some(prop) = search.find(&ext_cur)? {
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
            && let Some(cur) = self.contour()
        {
            let fake = make_adversarial_false_proposal(cur, [28.0, -22.0], 25.0);
            self.next_false_inject_idx += 1;
            if let Ok(fake) = fake {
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

    /// Log what the perceiver noticed in the image or the image pair of this step.
    fn note(&mut self, cell: &Workcell, s: &StepCtx, update: &ContourUpdate) {
        if let Some(stereo) = &update.stereo {
            self.step_stereo = StereoStepExt {
                stereo_pitch_check: Some(stereo.pitch_check),
                stereo_pitch_residual_px: stereo.pitch_residual_px,
            };
            match stereo.pitch_check {
                StereoPitchVerdict::Fault => {
                    if let Some((true_left, _)) = &s.poses.world_se3_cam_eih_stereo {
                        let left_se3_obj = true_left.inverse() * s.true_world_se3_object;
                        self.stereo_views.push(left_se3_obj);
                    }
                }
                StereoPitchVerdict::InOrder => self.stereo_views.clear(),
                StereoPitchVerdict::NotChecked => {}
            }
        }
        for notice in &update.notices {
            match notice {
                ContourNotice::FoundAgain => {
                    self.recovery_event = Some(RecoveryEvent {
                        kind: RecoveryEventKind::Tier2LocalRecovered,
                        detail: "Tier-2 local registration recovered tracking".to_owned(),
                    });
                }
                ContourNotice::CalibrationFault { detail, limit_px }
                    if !self.pitch_fault_emitted =>
                {
                    self.pitch_fault_emitted = true;
                    self.false_alarm = false_alarm(self.noise_free_pitch_px(cell), *limit_px);
                    self.recovery_event = Some(RecoveryEvent {
                        kind: RecoveryEventKind::StereoPitchFault,
                        detail: detail.clone(),
                    });
                }
                _ => {}
            }
        }
    }

    /// What the calibration errors of the pair alone do to the edges in the image pairs that count
    /// towards the pitch fault (px).
    fn noise_free_pitch_px(&self, cell: &Workcell) -> Option<f64> {
        let outline = self.scene_shape.primary.outline_mm(0.1);
        let points = outline.outer.iter().chain(outline.holes.iter().flatten());
        let seen = self.stereo_views.iter().flat_map(|left_se3_obj| {
            let at = |p: &[f64; 2]| Point3::new(mm_to_m(p[0]), mm_to_m(p[1]), 0.0);
            points.clone().map(move |p| left_se3_obj * at(p))
        });
        right_eye_shift_across_px(
            cell.true_calibration().inner(),
            cell.assumed_calibration().inner(),
            seen,
        )
    }

    /// Global relocalisation stage, delivery side: the perceiver checks a proposal that has arrived
    /// in its newest wrist image.
    fn check_global_proposal(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
        let Steering::ClosedLoop(host) = &mut self.steering else {
            return Ok(());
        };
        let Some(arrived) = self.global.take_ready(s.t_sim) else {
            return Ok(());
        };
        let Some(RelocProposal {
            proposal,
            is_synthetic_false,
        }) = arrived.payload
        else {
            return Ok(());
        };
        let accepted = |detail| {
            Some(RecoveryEvent {
                kind: RecoveryEventKind::Tier3GlobalProposalAccepted,
                detail,
            })
        };
        let outcome = host.check_proposal(s.t_sim, arrived.capture_time_s, &proposal)?;
        let passed = matches!(
            outcome,
            ProposalOutcome::Accepted(_) | ProposalOutcome::Known
        );
        match outcome {
            ProposalOutcome::Accepted(mut update) => {
                for notice in &update.notices {
                    if let ContourNotice::Relocalized { score, shift_mm } = notice {
                        self.recovery_event = accepted(format!(
                            "Tier-3 ShapeMatcher relocalized (score={score:.2}, \
                             shift={shift_mm:.1}mm)"
                        ));
                    }
                }
                self.step_overlay = update.overlay.take();
                // The queue counts from the exposure, of which only the stamp is known.
                let delay_s = (s.t_sim - update.observation.capture_time_s).max(0.0);
                let at_once = TimingPerturbations {
                    delay_s,
                    jitter_s: 0.0,
                    ..TimingPerturbations::default()
                };
                host.send(s.t_sim - delay_s, &at_once, &mut k.rng, *update);
            }
            ProposalOutcome::Rejected { reason } => {
                self.recovery_event = Some(RecoveryEvent {
                    kind: RecoveryEventKind::Tier3GlobalProposalRejected,
                    detail: reason,
                });
            }
            _ => {}
        }
        if is_synthetic_false && passed {
            self.recovery_event = accepted("FALSE_PROPOSAL_ACCEPTED unexpectedly".to_owned());
        }
        Ok(())
    }

    /// Observation summary and perception NEES against the true SDF at capture time.
    fn edge_summary(&self, cfg: &ScenarioConfig, s: &StepCtx) -> (ObservationSummary, Option<f64>) {
        let (true, Steering::ClosedLoop(host)) = (self.run.is_closed_loop(), &self.steering) else {
            return (
                ObservationSummary {
                    seq: Some(0),
                    status: ObservationStatus::Valid,
                    quality: 1.0,
                    ..lost_summary()
                },
                None,
            );
        };
        let mut summary = host.summary(s.t_sim);
        summary.is_predicted = host.guide().last_command_was_predicted();
        let Some(env) = host.guide().newest_observation() else {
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
            .contour()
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
        if self.start_contour.is_none() && path_direction.dot(&start_in_obj.xy()) < 0.0 {
            path_direction = -path_direction;
        }
        let mut yaw_deg = wrap_angle_rad(actual_yaw - ref_yaw).to_degrees();
        if yaw_deg.abs() > 90.0 && self.start_contour.is_none() {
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
        if let Steering::ClosedLoop(host) = &mut self.steering {
            host.push_robot_state(s.t_sim, &k.q)?;
        }

        // Slow asynchronous Tier-3 global relocalization capture (when enabled), then the
        // optional adversarial false-proposal injection at scheduled timestamps.
        self.capture_global_proposal(k, s)?;
        self.inject_false_proposal(k, s);
        Ok(())
    }

    fn capture_due(&self, k: &LoopKernel<'_>, s: &StepCtx) -> bool {
        let Steering::ClosedLoop(host) = &self.steering else {
            return false;
        };
        host.perceiver().is_some() && k.camera_due(s.t_sim)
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
        let Steering::ClosedLoop(host) = &mut self.steering else {
            return Ok(());
        };
        let (left, right) = match (&self.caches.eih_stereo, &s.poses.world_se3_cam_eih_stereo) {
            (Some((cache_l, cache_r)), Some((true_left, true_right))) => (
                render.render(cache_l, true_left, &mut k.rng),
                Some(render.render(cache_r, true_right, &mut k.rng)),
            ),
            _ => {
                let pose = &s.poses.world_se3_cam_eih;
                (render.render(&self.caches.eih, pose, &mut k.rng), None)
            }
        };
        if let Some(sink) = sink {
            sink.on_eih_frame(s.step_idx, s.t_sim, &left);
        }
        // A program at a robot knows the time stamp and the robot states, not the exposure. Without a
        // pose at the time of the stamp it cannot use the image.
        let guide = host.guide();
        let pose = guide.camera_pose_at(s.cap_stamp_s);
        let Some(world_se3_camera) = (self.without_pose).check(pose, &mut self.recovery_event)
        else {
            return Ok(());
        };
        let images = match &right {
            Some(right) => WristImages::Pair {
                left: &left,
                right,
                world_se3_eyes: guide.stereo_poses_at(s.cap_stamp_s)?.value,
            },
            None => WristImages::One(&left),
        };
        let frame = ContourFrame {
            capture_time_s: s.cap_stamp_s,
            world_se3_camera,
            images,
        };
        let Some(mut update) = host.perceive(&frame)? else {
            return Ok(());
        };
        self.step_overlay = update.overlay.take();
        self.note(cell, s, &update);
        if let Steering::ClosedLoop(host) = &mut self.steering {
            host.send(s.t_sim, &cfg.timing, &mut k.rng, update);
        }
        Ok(())
    }

    fn deliver(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
        self.check_global_proposal(k, s)?;
        if let Steering::ClosedLoop(host) = &mut self.steering {
            host.deliver(s.t_sim)?;
        }
        Ok(())
    }

    fn control(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<RobotCommand> {
        let (robot, assumed) = (k.cell.robot(), k.cell.assumed_calibration());
        let command = match &mut self.steering {
            Steering::OpenLoop(path) => path.step(robot, &k.q, assumed)?,
            Steering::ClosedLoop(host) => host.command(s.t_sim)?,
        };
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
        let (observation, nees) = self.edge_summary(k.cfg, s);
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
        let view = render_planar_image(
            &mode.caches.ext,
            cell.render_context(),
            &mode.world_se3_cam_ext_true,
            &(cell.true_world_se3_table() * cfg.initial_object_pose().unwrap().to_isometry()),
            &mode.scene_shape,
            &RenderConfig::default(),
            &mut DeterministicRng::new(1),
        );
        let gate = ReacquireConfig {
            min_shape_score: 2.0, // a score is at most 1
            ..ReacquireConfig::default()
        };
        let assumed = cell.assumed_calibration().clone();
        let contour = mode.contour().unwrap();
        mode.search = Some(ContourSearch::new(assumed, &view, contour, gate).unwrap());
        let kernel = LoopKernel::new(&cfg, &cell, files, rng, q0, WallClock::start());
        let error = run_loop(kernel, mode, None, None).unwrap_err();
        assert!(error.to_string().contains("min_score"), "{error:#}");
    }
}
