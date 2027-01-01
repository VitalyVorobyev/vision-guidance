//! PNG replay-dataset ingestion and deterministic open-loop replay runner.
//!
//! A replay dataset (`manifest.json` + PNG frames) is an **ingestion format**, not a
//! fidelity tier: the manifest declares which tier its images belong to (B synthetic,
//! C physically rendered, or R replayed real — see ADR 0008). The declaration is taken
//! on trust from whoever produced the dataset. Datasets so far are tier B,
//! written by [`write_synthetic_replay_dataset`], and tier C, rendered offline with Blender
//! (`assets/datasets/`). This path has not been run on real (tier R) images.

use std::fs::File;
use std::io::BufWriter;
use std::path::{Path, PathBuf};
use std::time::Instant;

use anyhow::{Context, Result, bail};
use nalgebra::Isometry3;
use serde::{Deserialize, Serialize};
use vg_control::{ContourControlConfig, DEFAULT_STANDOFF_M, GuidedPoint};
use vg_core::frames::m_to_mm;
use vg_core::{
    AssumedCalibration, CalibrationSet, DeterministicRng, ExperimentLog, FidelityTier,
    ObservationSummary, TaskError,
};
use vg_perception::LocalTrackerConfig;
use vg_runtime::{
    ContourFrame, ContourGuide, ContourPerceiver, ContourPerceptionConfig, RobotState, WristEyes,
    WristImages,
};
use vg_sim::{Cell, PlanarShape, RayCache, SimError, render_planar_image};
use vision_metrology::{Image, Point2f, curve::Curve};

use crate::image_runner::{scene_shape_for_config, scene_shape_for_preset};
use crate::metrics::summarize_run;
use crate::scenarios::{AcceptanceGate, ConfigError, ScenarioConfig, ShapePreset, gate_errors};
use crate::sim_loop::{StepCommon, StepExtras, assemble_step_record, build_experiment_log};

/// Smallest share of tracked frames of a replay (%) whose manifest sets no limit of its own. The
/// camera path of a replay is given, so its error can be small although nothing was seen.
pub const MIN_REPLAY_COVERAGE_PCT: f64 = 85.0;

/// How long a command of a replay holds (s). There is no arm to use it.
const COMMAND_VALIDITY_S: f64 = 0.1;

/// Single timestamped PNG frame entry inside a [`ReplayDatasetManifest`].
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ReplayFrameEntry {
    /// Monotonic camera frame identifier.
    pub frame_id: u64,
    /// Capture timestamp (simulated / hardware clock seconds).
    pub capture_time_s: f64,
    /// Arrival timestamp into the guidance pipeline (seconds).
    pub arrival_time_s: f64,
    /// Path to 8-bit grayscale (or RGB) PNG image, resolved relative to the manifest file.
    pub image_path: String,
    /// Assumed eye-in-hand camera pose in world frame at `capture_time_s`.
    pub assumed_world_se3_camera: Isometry3<f64>,
    /// Joint positions `q` recorded at exposure time (rad), one for each active joint of the robot.
    /// A frame without them is refused.
    #[serde(default)]
    pub q_at_capture: Vec<f64>,
    /// Optional ground-truth object pose in world (only used for offline accuracy evaluation).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub optional_true_world_se3_object: Option<Isometry3<f64>>,
    /// Optional ground-truth eye-in-hand camera pose in world (`None` for unlabelled datasets).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub optional_true_world_se3_camera: Option<Isometry3<f64>>,
    /// Optional ground-truth TCP pose in world (`None` for unlabelled datasets).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub optional_true_world_se3_tcp: Option<Isometry3<f64>>,
}

/// Provenance record describing the renderer, simulator version, and parameters
/// used to produce a [`ReplayDatasetManifest`].
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReplayDatasetProvenance {
    /// Rendering backend identifier (e.g., `"blender_cycles"`, `"vg_sim_lit"`, `"vg_sim_photometric"`).
    pub renderer: String,
    /// Renderer version string (e.g., `"5.2.2 LTS"` or crate version).
    pub renderer_version: String,
    /// Samples per pixel when path-traced (if applicable).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub samples_per_pixel: Option<u32>,
    /// Compute device used for rendering (e.g., `"METAL"`, `"CPU"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub device: Option<String>,
    /// Source scenario slug that generated the trajectory (when synthetic/rendered).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_scenario: Option<String>,
    /// Source RNG seed (if deterministic).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub seed: Option<u64>,
    /// Free-form notes (lighting setup, camera alignment error, etc.).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub notes: Option<String>,
}

/// Quantitative side-by-side comparison between two replayed [`ExperimentLog`] runs
/// on the same trajectory (for instance Tier B vs. Tier C perception accuracy).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ReplayComparisonSummary {
    pub baseline_id: String,
    pub candidate_id: String,
    pub baseline_fidelity: FidelityTier,
    pub candidate_fidelity: FidelityTier,
    pub frames: usize,
    pub baseline_coverage_pct: f64,
    pub candidate_coverage_pct: f64,
    pub baseline_mean_perc_err_mm: Option<f64>,
    pub candidate_mean_perc_err_mm: Option<f64>,
    pub perc_err_delta_mm: Option<f64>,
    pub baseline_max_perc_err_mm: Option<f64>,
    pub candidate_max_perc_err_mm: Option<f64>,
    pub baseline_mean_quality: f64,
    pub candidate_mean_quality: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub baseline_ct_rms_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub candidate_ct_rms_mm: Option<f64>,
}

/// Summarize per-frame perception accuracy, coverage, quality, and deltas across two replay logs.
#[must_use]
pub fn compare_replay_logs(
    baseline: &ExperimentLog,
    candidate: &ExperimentLog,
) -> ReplayComparisonSummary {
    fn stats(log: &ExperimentLog) -> (f64, Option<f64>, Option<f64>, f64) {
        let n = log.steps.len().max(1) as f64;
        let usable = log
            .steps
            .iter()
            .filter(|s| s.observation.status.is_usable())
            .count() as f64;
        let cov_pct = 100.0 * usable / n;
        let mean_q = log.steps.iter().map(|s| s.observation.quality).sum::<f64>() / n;
        let perc_errs: Vec<f64> = log
            .steps
            .iter()
            .filter(|s| s.observation.status.is_usable())
            .filter_map(|s| s.observation.perception_lat_err_mm)
            .collect();
        let mean_e =
            (!perc_errs.is_empty()).then(|| perc_errs.iter().sum::<f64>() / perc_errs.len() as f64);
        let max_e = perc_errs
            .iter()
            .copied()
            .fold(None::<f64>, |acc, v| Some(acc.map_or(v, |a| a.max(v))));
        (cov_pct, mean_e, max_e, mean_q)
    }

    let (b_cov, b_mean_e, b_max_e, b_q) = stats(baseline);
    let (c_cov, c_mean_e, c_max_e, c_q) = stats(candidate);
    let delta = match (b_mean_e, c_mean_e) {
        (Some(b), Some(c)) => Some(c - b),
        _ => None,
    };

    ReplayComparisonSummary {
        baseline_id: baseline.scenario_id.clone(),
        candidate_id: candidate.scenario_id.clone(),
        baseline_fidelity: baseline.fidelity,
        candidate_fidelity: candidate.fidelity,
        frames: baseline.steps.len().min(candidate.steps.len()),
        baseline_coverage_pct: b_cov,
        candidate_coverage_pct: c_cov,
        baseline_mean_perc_err_mm: b_mean_e,
        candidate_mean_perc_err_mm: c_mean_e,
        perc_err_delta_mm: delta,
        baseline_max_perc_err_mm: b_max_e,
        candidate_max_perc_err_mm: c_max_e,
        baseline_mean_quality: b_q,
        candidate_mean_quality: c_q,
        baseline_ct_rms_mm: baseline.summary.cross_track_rms_mm,
        candidate_ct_rms_mm: candidate.summary.cross_track_rms_mm,
    }
}

/// The default limits without the ones a replay cannot measure.
fn default_replay_gate() -> AcceptanceGate {
    AcceptanceGate {
        max_yaw_rms_deg: None,
        max_tilt_rms_deg: None,
        ..AcceptanceGate::default()
    }
}

/// Canonical manifest schema for PNG replay datasets (an ingestion format for tier B, C or R data).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ReplayDatasetManifest {
    /// Version of the format, [`Self::SCHEMA_VERSION`].
    pub schema_version: u32,
    /// Dataset / experiment slug.
    pub dataset_id: String,
    /// Evidence tier of the images, as declared by the dataset author (`SyntheticImage`,
    /// `PhysicallyRendered` or `ReplayedReal`). It is copied into the output log unverified.
    pub fidelity: FidelityTier,
    /// Optional provenance record identifying renderer/hardware settings.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub provenance: Option<ReplayDatasetProvenance>,
    /// Assumed calibration bundle used by `vg-perception` & `vg-control`.
    pub assumed_calibration: CalibrationSet,
    /// Optional shape preset for independent ground-truth SDF scoring when ground-truth pose exists.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shape_preset: Option<ShapePreset>,
    /// Initial contour prior curve in assumed table coordinates (mm).
    pub initial_prior_table_mm: Vec<[f32; 2]>,
    /// Whether the contour prior is closed.
    pub closed: bool,
    /// Contour controller settings.
    #[serde(default)]
    pub contour_control: ContourControlConfig,
    /// Acceptance gate applied to the replay summary. A replay measures no yaw, no progress
    /// and no final position, so a limit on any of them fails.
    #[serde(default = "default_replay_gate")]
    pub gate: AcceptanceGate,
    /// Ordered sequence of captured camera frames.
    pub frames: Vec<ReplayFrameEntry>,
}

impl ReplayDatasetManifest {
    /// The version that this program writes and reads. In version 2 `assumed_calibration` has the
    /// names of the cell file (`wrist_camera`, `external_camera`), and each camera is optional.
    pub const SCHEMA_VERSION: u32 = 2;

    /// Reads a manifest. The version is checked before the rest is parsed, so that an older file
    /// is not refused for one of its fields.
    ///
    /// # Errors
    /// For another version or none, with the one found and the one expected, and for a text that
    /// is not a manifest.
    pub fn from_json(text: &str) -> Result<Self> {
        #[derive(Deserialize)]
        struct Version {
            schema_version: Option<serde_json::Value>,
        }
        let Version { schema_version } = serde_json::from_str(text)?;
        let expected = Self::SCHEMA_VERSION;
        if schema_version.as_ref().and_then(serde_json::Value::as_u64) != Some(expected.into()) {
            let found = schema_version.map_or_else(
                || "no schema version".to_owned(),
                |v| format!("schema version {v}"),
            );
            bail!(
                "the replay dataset manifest has {found}, and this program reads only version {expected}"
            );
        }
        Ok(serde_json::from_str(text)?)
    }
}

/// Load an 8-bit PNG (grayscale, RGB or RGBA; colour is converted with the
/// `(77 R + 150 G + 29 B) >> 8` luma rule) as a grayscale image.
///
/// # Errors
/// Fails when the file cannot be read or decoded, or has another colour type.
pub fn load_gray_png(path: &Path) -> Result<Image<u8>> {
    let file = File::open(path)
        .with_context(|| format!("failed to open replay PNG frame {}", path.display()))?;
    let decoder = png::Decoder::new(std::io::BufReader::new(file));
    let mut reader = decoder.read_info()?;
    let mut buf = vec![0u8; reader.output_buffer_size().unwrap_or(0)];
    let info = reader.next_frame(&mut buf)?;
    let w = info.width as usize;
    let h = info.height as usize;
    let gray = match info.color_type {
        png::ColorType::Grayscale => buf[..w * h].to_vec(),
        png::ColorType::Rgb => buf[..w * h * 3]
            .as_chunks::<3>()
            .0
            .iter()
            .map(|c| {
                ((u16::from(c[0]) * 77 + u16::from(c[1]) * 150 + u16::from(c[2]) * 29) >> 8) as u8
            })
            .collect(),
        png::ColorType::Rgba => buf[..w * h * 4]
            .as_chunks::<4>()
            .0
            .iter()
            .map(|c| {
                ((u16::from(c[0]) * 77 + u16::from(c[1]) * 150 + u16::from(c[2]) * 29) >> 8) as u8
            })
            .collect(),
        other => bail!("unsupported PNG color type {other:?} in {}", path.display()),
    };
    Ok(Image::from_vec(w, h, gray)?)
}

/// Write a grayscale image as an 8-bit grayscale PNG.
///
/// # Errors
/// Fails when the file cannot be created or encoded.
pub fn save_gray_png(path: &Path, img: &Image<u8>) -> Result<()> {
    let file = File::create(path)?;
    let w = BufWriter::new(file);
    let mut encoder = png::Encoder::new(w, img.width() as u32, img.height() as u32);
    encoder.set_color(png::ColorType::Grayscale);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder.write_header()?;
    writer.write_image_data(img.data())?;
    Ok(())
}

/// A dataset does not hold the tool, and a replay steers the camera.
fn refuse_tool(cell: &Cell) -> Result<()> {
    match cell.tool() {
        Some(tool) => Err(SimError::Unsupported(format!(
            "tools: a replay steers the wrist camera and not the tip of `{}`, which its dataset \
             does not hold",
            tool.id
        ))
        .into()),
        None => Ok(()),
    }
}

/// Replay the images of a dataset manifest through the contour task of `vg-runtime` and emit a
/// standard [`ExperimentLog`] carrying the manifest's declared fidelity tier.
///
/// Replay is open-loop with respect to the robot: commands are computed and logged but cannot
/// change the recorded frames.
///
/// # Errors
/// Fails for a cell with a tool and for a manifest or an image that cannot be read. A frame that the
/// perceiver or the guide refuses, as for missing joint angles, is an error with its `frame_id`.
pub fn run_replay_dataset(cell: &Cell, manifest_path: &Path) -> Result<ExperimentLog> {
    let run_start = Instant::now();
    refuse_tool(cell)?;
    let raw = std::fs::read_to_string(manifest_path)
        .with_context(|| format!("failed to read manifest {}", manifest_path.display()))?;
    let manifest = ReplayDatasetManifest::from_json(&raw)?;
    if manifest.frames.is_empty() {
        bail!("replay dataset manifest has zero frames");
    }
    let gate_errors = gate_errors(&manifest.gate);
    if !gate_errors.is_empty() {
        bail!(
            "replay dataset manifest: {}",
            ConfigError::join(&gate_errors)
        );
    }

    let base_dir = manifest_path.parent().unwrap_or_else(|| Path::new("."));
    let assumed = AssumedCalibration::new(manifest.assumed_calibration.clone());
    let robot = cell.robot();
    let standoff_m = manifest.contour_control.desired_standoff_m;
    let camera = GuidedPoint::Camera {
        standoff_m: standoff_m.unwrap_or(DEFAULT_STANDOFF_M),
    };
    let prior_pts: Vec<Point2f> = manifest
        .initial_prior_table_mm
        .iter()
        .map(|&[x, y]| Point2f::new(x, y))
        .collect();
    let prior_curve = if manifest.closed {
        Curve::closed(prior_pts)?
    } else {
        Curve::open(prior_pts)?
    };
    let shape_opt: Option<PlanarShape> = manifest
        .shape_preset
        .map(|p| scene_shape_for_preset(p).primary);

    let perception = ContourPerceptionConfig {
        eyes: WristEyes::One,
        point: camera,
        follow_part: manifest.contour_control.use_delay_filter,
        tracker: LocalTrackerConfig::default(),
        proposals: None,
    };
    let mut perceiver = ContourPerceiver::new(assumed.clone(), prior_curve, perception)?;
    let mut guide = ContourGuide::new(
        robot.clone(),
        assumed.clone(),
        camera,
        manifest.contour_control,
        COMMAND_VALIDITY_S,
    )?;
    let mut steps = Vec::with_capacity(manifest.frames.len());

    for (idx, frame) in manifest.frames.iter().enumerate() {
        let step_start = Instant::now();
        let img_path = base_dir.join(&frame.image_path);
        let img = load_gray_png(&img_path)?;

        let refused = || format!("frame {} of the replay dataset", frame.frame_id);
        let q = &frame.q_at_capture;
        let state = RobotState {
            t_s: frame.capture_time_s,
            q: q.clone(),
        };
        guide.push_robot_state(state).with_context(refused)?;
        let live = ContourFrame {
            capture_time_s: frame.capture_time_s,
            world_se3_camera: frame.assumed_world_se3_camera,
            images: WristImages::One(&img),
        };
        let update = perceiver.perceive(&live).with_context(refused)?;
        let seen = update.observation.clone();
        let edge = seen.payload.as_ref();
        let overlay = update.overlay.clone();
        guide
            .push_update(frame.arrival_time_s, update)
            .with_context(refused)?;
        let command = guide
            .command(frame.arrival_time_s)
            .with_context(refused)?
            .command;

        let (error, perc_err_mm) = if let (Some(shape), Some(true_obj)) = (
            shape_opt.as_ref(),
            frame.optional_true_world_se3_object.as_ref(),
        ) {
            let p_in_obj = true_obj.inverse() * frame.assumed_world_se3_camera;
            let (_b, sdf_mm, _) = shape.nearest_boundary_and_tangent_mm([
                m_to_mm(p_in_obj.translation.vector.x),
                m_to_mm(p_in_obj.translation.vector.y),
            ]);
            let ct = -sdf_mm;
            let obs_perc_err = edge.map(|o| {
                let pe_obj = true_obj.inverse() * nalgebra::Point3::from(o.edge_point_world_m);
                shape.sdf_mm([m_to_mm(pe_obj.x), m_to_mm(pe_obj.y)]).abs()
            });
            (
                TaskError {
                    cross_track_mm: Some(ct),
                    along_track_mm: perceiver.place_mm(),
                    standoff_mm: None,
                    yaw_deg: None,
                    pose_pos_mm: None,
                    pose_rot_deg: None,
                    tilt_along_deg: None,
                    tilt_across_deg: None,
                    progress_frac: None,
                },
                obs_perc_err,
            )
        } else {
            // Without object truth the tracker's own reading is the error; a lost frame has none.
            let lat = edge
                .filter(|_| seen.status.is_usable())
                .map(|o| o.lateral_error_mm);
            (
                TaskError {
                    cross_track_mm: lat,
                    along_track_mm: perceiver.place_mm(),
                    standoff_mm: None,
                    yaw_deg: None,
                    pose_pos_mm: None,
                    pose_rot_deg: None,
                    tilt_along_deg: None,
                    tilt_across_deg: None,
                    progress_frac: None,
                },
                None,
            )
        };

        let covariance = edge.and_then(|o| o.covariance);
        let sigma_lat_mm = covariance.map(|c| c.var_lat_mm2.sqrt());
        let sigma_yaw_deg = covariance.map(|c| c.var_yaw_deg2.sqrt());

        let assumed_tcp =
            frame.assumed_world_se3_camera * assumed.wrist_camera()?.parent_se3_camera.inverse();
        let has_gt_poses = frame.optional_true_world_se3_camera.is_some()
            && frame.optional_true_world_se3_tcp.is_some();
        steps.push(assemble_step_record(
            StepCommon {
                step: idx,
                sim_time_s: frame.arrival_time_s,
                wall_step_ms: step_start.elapsed().as_secs_f64() * 1000.0,
                q: q.clone(),
                q_dot: vec![0.0; robot.dof()],
                true_world_se3_tcp: frame
                    .optional_true_world_se3_tcp
                    .unwrap_or_else(Isometry3::identity),
                true_world_se3_cam: frame
                    .optional_true_world_se3_camera
                    .unwrap_or_else(Isometry3::identity),
                true_world_se3_object: frame
                    .optional_true_world_se3_object
                    .unwrap_or_else(Isometry3::identity),
                assumed_world_se3_tcp: Some(assumed_tcp),
                assumed_world_se3_cam: Some(frame.assumed_world_se3_camera),
                has_ground_truth_poses: has_gt_poses,
                assumed_calibration_version: assumed.inner().version.clone(),
                command,
                actuator_saturated: false,
                manipulability: robot.manipulability(q),
                min_joint_margin_rad: None,
                joint_limits: None,
                stage_wall_ms: None,
            },
            StepExtras {
                observation: ObservationSummary {
                    seq: Some(frame.frame_id),
                    status: seen.status,
                    age_ms: ((frame.arrival_time_s - frame.capture_time_s) * 1000.0).max(0.0),
                    quality: seen.quality,
                    observed_lateral_mm: edge.map(|o| o.lateral_error_mm),
                    sigma_lat_mm,
                    sigma_yaw_deg,
                    tip_sigma_lat_mm: None,
                    tip_sigma_yaw_deg: None,
                    perception_lat_err_mm: perc_err_mm,
                    perception_yaw_err_deg: None,
                    is_predicted: guide.last_command_was_predicted(),
                },
                error,
                nees: None,
                nees_scale: vg_core::NeesScale::default(),
                recovery_event: None,
                overlay,
                profile_3d_world_m: Vec::new(),
                estimated_normal_world: None,
                groove_area_mm2: None,
                commanded_feed_mm_s: None,
                cross_sensor_residual_px: None,
                cross_sensor_unevaluated: false,
                normal_err_deg: None,
                stereo: vg_core::StereoStepExt::default(),
                object_pose: None,
            },
        ));
    }

    let mut gate = manifest.gate;
    gate.min_tracking_coverage_pct
        .get_or_insert(MIN_REPLAY_COVERAGE_PCT);
    let summary = summarize_run(&steps, run_start.elapsed().as_secs_f64() * 1000.0, &gate);
    let mut config = serde_json::to_value(manifest.contour_control)?;
    config["gate"] = serde_json::to_value(gate)?;
    Ok(build_experiment_log(
        manifest.dataset_id,
        manifest.fidelity,
        0,
        cell.id().clone(),
        config,
        steps,
        summary,
    ))
}

/// Export a synthetic closed-loop scenario run into an on-disk PNG replay dataset
/// (`manifest.json` + `frames/*.png`) for testing the ingestion path.
///
/// The frames come from the tier B rasteriser, so the manifest is always tagged
/// [`FidelityTier::SyntheticImage`]; this function cannot label synthetic frames as real.
pub fn write_synthetic_replay_dataset(
    cell: &Cell,
    out_dir: &Path,
    cfg: &ScenarioConfig,
    max_frames: usize,
) -> Result<PathBuf> {
    refuse_tool(cell)?;
    let run = cfg
        .planar()
        .context("a replay dataset is made from a contour run")?;
    let frames_dir = out_dir.join("frames");
    std::fs::create_dir_all(&frames_dir)?;

    let log = crate::run_scenario_with(cell, cfg, crate::RunOptions::default())?;
    let cell = crate::scenario_workcell(cell, cfg)?;
    let eih = cell.true_calibration().inner().wrist_camera()?;
    let eih_cache = RayCache::build(&eih.params, eih.resolution)?;
    let scene_shape = scene_shape_for_config(run);
    let mut rng = DeterministicRng::new(cfg.seed ^ 0xBEEF);

    let initial_obj = run.initial_object_pose.to_isometry();
    let true_table = cell.true_calibration().inner().world_se3_table()?;
    let pts_mm = scene_shape.primary.sample_true_boundary_mm(96);
    let initial_prior_table_mm: Vec<[f32; 2]> = pts_mm
        .iter()
        .map(|&[x, y]| {
            let p_tbl =
                initial_obj * nalgebra::Point3::new(vg_core::mm_to_m(x), vg_core::mm_to_m(y), 0.0);
            [
                vg_core::m_to_mm(p_tbl.x) as f32,
                vg_core::m_to_mm(p_tbl.y) as f32,
            ]
        })
        .collect();
    let _ = true_table;

    let stride = (log.steps.len() / max_frames.max(1)).max(1);
    let mut entries = Vec::new();
    for (frame_idx, step) in log
        .steps
        .iter()
        .step_by(stride)
        .take(max_frames)
        .enumerate()
    {
        let filename = format!("frames/frame_{frame_idx:04}.png");
        let img = render_planar_image(
            &eih_cache,
            cell.render_context(),
            &step.true_world_se3_cam,
            &step.true_world_se3_object,
            &scene_shape,
            &cfg.render,
            &mut rng,
        );
        save_gray_png(&out_dir.join(&filename), &img)?;
        let assumed_cam = cell.assumed_world_se3_cam_eih(&step.q);
        entries.push(ReplayFrameEntry {
            frame_id: frame_idx as u64,
            capture_time_s: step.sim_time_s,
            arrival_time_s: step.sim_time_s + 0.01,
            image_path: filename,
            assumed_world_se3_camera: assumed_cam,
            q_at_capture: step.q.clone(),
            optional_true_world_se3_object: Some(step.true_world_se3_object),
            optional_true_world_se3_camera: Some(step.true_world_se3_cam),
            optional_true_world_se3_tcp: Some(step.true_world_se3_tcp),
        });
    }

    let manifest = ReplayDatasetManifest {
        schema_version: ReplayDatasetManifest::SCHEMA_VERSION,
        dataset_id: format!("{}_replay", cfg.id.slug()),
        fidelity: FidelityTier::SyntheticImage,
        provenance: Some(ReplayDatasetProvenance {
            renderer: match cfg.render.shading {
                vg_sim::Shading::Flat => "vg_sim_flat",
                vg_sim::Shading::Lit => "vg_sim_lit",
                vg_sim::Shading::Photometric => "vg_sim_photometric",
            }
            .to_owned(),
            renderer_version: env!("CARGO_PKG_VERSION").to_owned(),
            samples_per_pixel: None,
            device: Some("cpu".to_owned()),
            source_scenario: Some(cfg.id.slug().to_owned()),
            seed: Some(cfg.seed),
            notes: None,
        }),
        assumed_calibration: cell.assumed_calibration().inner().clone(),
        shape_preset: Some(run.shape_preset),
        initial_prior_table_mm,
        closed: true,
        contour_control: run.contour,
        gate: AcceptanceGate {
            max_cross_track_rms_mm: Some(1.0),
            max_final_pos_mm: None,
            max_yaw_rms_deg: None,
            max_tilt_rms_deg: None,
            max_normal_rms_deg: None,
            max_standoff_rms_mm: None,
            max_final_standoff_mm: None,
            max_height_approach_frac: None,
            expect_stopped: None,
            view_lost_from_start: false,
            max_cross_track_before_event_mm: None,
            max_yaw_before_event_deg: None,
            min_progress_frac: None,
            min_tracking_coverage_pct: None,
            min_watchdog_evaluated_frac: None,
            expect_calibration_fault: false,
        },
        frames: entries,
    };
    let manifest_path = out_dir.join("manifest.json");
    std::fs::write(&manifest_path, serde_json::to_string_pretty(&manifest)?)?;
    Ok(manifest_path)
}

#[cfg(test)]
mod tests {
    use vg_sim::Workcell;

    use super::*;

    #[test]
    fn unlabelled_replay_log_does_not_alias_assumed_poses_as_truth() {
        let tmp = std::env::temp_dir().join("vg_unlabelled_replay_test");
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(tmp.join("frames")).unwrap();

        let cell = Workcell::nominal(Cell::built_in()).unwrap();
        let eih = cell.true_calibration().inner().wrist_camera().unwrap();
        let cache = RayCache::build(&eih.params, eih.resolution).unwrap();
        let poses = cell.resolve_true_poses(cell.home_q());
        let obj_pose = cell.true_calibration().inner().world_se3_table().unwrap();
        let shape = scene_shape_for_preset(ShapePreset::StraightEdge);
        let mut rng = DeterministicRng::new(9);
        let img = render_planar_image(
            &cache,
            cell.render_context(),
            &poses.world_se3_cam_eih,
            obj_pose,
            &shape,
            &Default::default(),
            &mut rng,
        );
        save_gray_png(&tmp.join("frames/f0.png"), &img).unwrap();

        let assumed_cam = cell.assumed_world_se3_cam_eih(cell.home_q());
        let manifest = ReplayDatasetManifest {
            schema_version: ReplayDatasetManifest::SCHEMA_VERSION,
            dataset_id: "unlabelled_test".to_owned(),
            fidelity: FidelityTier::ReplayedReal,
            provenance: None,
            assumed_calibration: cell.assumed_calibration().inner().clone(),
            shape_preset: None,
            initial_prior_table_mm: vec![[0.0, 0.0], [50.0, 0.0]],
            closed: false,
            contour_control: ContourControlConfig::default(),
            gate: AcceptanceGate::default(),
            frames: vec![ReplayFrameEntry {
                frame_id: 1,
                capture_time_s: 0.0,
                arrival_time_s: 0.01,
                image_path: "frames/f0.png".to_owned(),
                assumed_world_se3_camera: assumed_cam,
                q_at_capture: cell.home_q().to_vec(),
                optional_true_world_se3_object: None,
                optional_true_world_se3_camera: None,
                optional_true_world_se3_tcp: None,
            }],
        };
        let mpath = tmp.join("manifest.json");
        std::fs::write(&mpath, serde_json::to_string_pretty(&manifest).unwrap()).unwrap();

        let log = run_replay_dataset(Cell::built_in(), &mpath).unwrap();
        let _ = std::fs::remove_dir_all(&tmp);
        let st = &log.steps[0];
        assert!(!st.has_ground_truth_poses);
        assert_eq!(st.true_world_se3_tcp, Isometry3::identity());
        assert_eq!(st.true_world_se3_cam, Isometry3::identity());
        assert_eq!(st.assumed_world_se3_cam, Some(assumed_cam));
        assert!(st.assumed_world_se3_tcp.is_some());
    }

    /// The home pose must not take the place of missing or too few joint angles.
    #[test]
    fn a_frame_without_good_joint_angles_is_refused_by_its_number() {
        let dir = std::env::temp_dir().join("vg_replay_joints_test");
        let _ = std::fs::remove_dir_all(&dir);
        let mut cfg = ScenarioConfig::preset(crate::ScenarioId::E4EyeInHandContourFollow);
        cfg.duration_s = 0.1;
        let path = write_synthetic_replay_dataset(Cell::built_in(), &dir, &cfg, 3).unwrap();
        let good = std::fs::read_to_string(&path).unwrap();
        run_replay_dataset(Cell::built_in(), &path).unwrap();
        for q in [vec![], vec![0.0; 5]] {
            let mut manifest = ReplayDatasetManifest::from_json(&good).unwrap();
            manifest.frames[1].frame_id = 42;
            manifest.frames[1].q_at_capture = q;
            std::fs::write(&path, serde_json::to_string(&manifest).unwrap()).unwrap();
            let error = run_replay_dataset(Cell::built_in(), &path).unwrap_err();
            assert!(error.to_string().contains("frame 42"), "{error:#}");
        }
        let _ = std::fs::remove_dir_all(&dir);
    }
}
