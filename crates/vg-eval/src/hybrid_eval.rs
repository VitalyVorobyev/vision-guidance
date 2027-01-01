//! E2 coarse-prior-to-subpixel ablation and E6 prior-guided acquisition evaluation.
//!
//! No learned model runs anywhere in this module. The "coarse prior" is produced by
//! `simulate_truth_perturbed_prior`, which projects the true workpiece boundary and
//! degrades it; the frozen files under `assets/priors/` store that same simulated output.
//! These experiments measure the classical subpixel refinement given a coarse boundary of
//! a chosen error level, at evidence tier B (synthetic image). They say nothing about
//! how any real segmentation model would behave.

use std::path::Path;
use std::time::Instant;

use anyhow::{Context, Result, bail};
use nalgebra::Point3;
use serde::{Deserialize, Serialize};
use vg_core::frames::{m_to_mm, mm_to_m};
use vg_core::{AssumedCalibration, CalibrationBridge, DeterministicRng};
use vg_perception::{
    ClassicalOtsuProvider, ContourDiagnostics, ContourExtractConfig, HybridPriorConfig,
    JsonFilePriorProvider, PerceptionError, PriorProposal, RegionPriorProvider, TaskPrompt,
    extract_contour_from_prior, extract_unknown_contour, lift_coarse_prior_only,
};
use vg_sim::{Cell, PlanarShape, RayCache, RenderConfig, SceneShapeSpec, render_planar_image};
use vision_metrology::Image;
use vision_metrology::curve::Curve;

use crate::run_files::RunFiles;
use crate::scenarios::{ExternalPriorMode, ScenarioConfig, ScenarioId};
use crate::workcell::scenario_workcell;
use crate::{RunOptions, compare_logs, joint_was_held, run_scenario_with};

/// Provider label emitted by [`PerturbedMaskPriorProvider`].
pub const TRUTH_PERTURBED_SIM_PROVIDER: &str = "truth_perturbed_sim";
/// Algorithm version tag emitted by [`PerturbedMaskPriorProvider`]; it names no real model.
pub const TRUTH_PERTURBED_SIM_VERSION: &str = "normal-jitter-bias-wobble-v1";
/// License field emitted by [`PerturbedMaskPriorProvider`]: there is no model to license.
pub const TRUTH_PERTURBED_SIM_LICENSE: &str = "n/a";

/// Deterministic **simulation** of a coarse segmenter: perturbs a supplied polygon along
/// its local normals with a constant bias, Gaussian jitter and a low-frequency wobble.
///
/// This is not a learned model and does not look at the image. It lives in `vg-eval`
/// because `base_boundary_px` is derived from ground truth. Downstream, `vg-perception`
/// refinement receives only the degraded polygon and the image. Results that use this
/// provider characterise the refinement stage under a coarse prior of this error level;
/// they must not be reported as learned-perception evidence.
#[derive(Clone, Debug)]
pub struct PerturbedMaskPriorProvider {
    /// Unperturbed pixel polygon supplied by the harness (derived from ground truth).
    pub base_boundary_px: Vec<[f32; 2]>,
    /// Whether the contour is closed.
    pub closed: bool,
    /// Deterministic RNG seed.
    pub seed: u64,
    /// Zero-mean normal jitter standard deviation (px).
    pub jitter_std_px: f32,
    /// Constant outward dilation/erosion bias (px).
    pub radial_bias_px: f32,
    /// Optional smooth low-frequency harmonic wobble amplitude (px).
    pub wobble_amp_px: f32,
    /// Provenance provider label.
    pub provider_label: String,
}

impl PerturbedMaskPriorProvider {
    /// Construct the simulator with its default error level: 3.6 px constant normal bias,
    /// 3.0 px Gaussian normal jitter (1 sigma) and a 2.2 px three-lobe wobble.
    #[must_use]
    pub fn new(base_boundary_px: Vec<[f32; 2]>, closed: bool, seed: u64) -> Self {
        Self {
            base_boundary_px,
            closed,
            seed,
            jitter_std_px: 3.0,
            radial_bias_px: 3.6,
            wobble_amp_px: 2.2,
            provider_label: TRUTH_PERTURBED_SIM_PROVIDER.to_owned(),
        }
    }
}

impl RegionPriorProvider for PerturbedMaskPriorProvider {
    fn name(&self) -> &str {
        &self.provider_label
    }

    fn propose(
        &self,
        _image: &Image<u8>,
        _prompt: &TaskPrompt,
    ) -> vg_perception::Result<PriorProposal> {
        let t0 = Instant::now();
        let n = self.base_boundary_px.len();
        if n < 3 {
            return Err(PerceptionError::NoValidFeature(
                "PerturbedMaskPriorProvider requires at least 3 points".to_owned(),
            ));
        }

        let mut rng = DeterministicRng::new(self.seed);
        let phase = rng.uniform_range(0.0, std::f64::consts::TAU);
        let mut boundary_px = Vec::with_capacity(n);
        let mut sum_sq_offset = 0.0_f64;

        for i in 0..n {
            let p_prev = self.base_boundary_px[(i + n - 1) % n];
            let p_curr = self.base_boundary_px[i];
            let p_next = self.base_boundary_px[(i + 1) % n];
            let tx = p_next[0] - p_prev[0];
            let ty = p_next[1] - p_prev[1];
            let tlen = tx.hypot(ty).max(1e-6);
            // Right/left unit normal in image pixels
            let nx = -ty / tlen;
            let ny = tx / tlen;
            let angle = 2.0 * std::f64::consts::PI * (i as f64 / n as f64);
            let wobble = f64::from(self.wobble_amp_px) * (3.0 * angle + phase).sin();
            let noise = rng.normal(
                f64::from(self.radial_bias_px),
                f64::from(self.jitter_std_px),
            );
            let offset_f64 = noise + wobble;
            sum_sq_offset += offset_f64 * offset_f64;
            let offset = offset_f64 as f32;
            boundary_px.push([p_curr[0] + offset * nx, p_curr[1] + offset * ny]);
        }

        // Confidence derived monotonically from realized RMS normal perturbation (H21).
        let rms_px = (sum_sq_offset / n as f64).sqrt();
        let confidence = (1.0 / (1.0 + rms_px / 10.0)).clamp(0.0, 1.0) as f32;

        Ok(PriorProposal {
            provider: self.provider_label.clone(),
            model_version: TRUTH_PERTURBED_SIM_VERSION.to_owned(),
            license: TRUTH_PERTURBED_SIM_LICENSE.to_owned(),
            wall_ms: t0.elapsed().as_secs_f64() * 1000.0,
            confidence,
            boundary_px,
            closed: self.closed,
        })
    }
}

/// Simulate the output of a coarse external segmenter as a pixel-polygon [`PriorProposal`].
///
/// The polygon is **derived from ground truth**: the true workpiece boundary is projected
/// into the external image with the true calibration and true object pose, and
/// [`PerturbedMaskPriorProvider`] then displaces every vertex along its local normal by
/// its defaults — 3.6 px constant bias, 3.0 px Gaussian jitter (1 sigma) and a 2.2 px
/// three-lobe wobble. The image itself is not used.
///
/// This is a declared simulation that lives in the evaluation harness. Downstream,
/// `vg-perception` refinement and `vg-control` receive only the degraded polygon, the
/// image and the assumed calibration — never the true boundary, pose or calibration.
/// Because the prior is truth plus bounded noise, it is always roughly on the right part:
/// it cannot pick the wrong object, miss the part, or fail the way a real model can.
/// Results that depend on it therefore do not count as learned-model evidence.
pub(crate) fn simulate_truth_perturbed_prior(
    ext_img: &Image<u8>,
    ext_true: &vg_core::CameraCalibration,
    true_world_se3_ext_cam: &nalgebra::Isometry3<f64>,
    true_world_se3_obj: &nalgebra::Isometry3<f64>,
    shape: &PlanarShape,
    seed: u64,
) -> Result<PriorProposal> {
    let calib_cam = CalibrationBridge::to_calib_camera(&ext_true.params)?;
    let cam_se3_obj = true_world_se3_ext_cam.inverse() * true_world_se3_obj;
    let pts_mm = shape.sample_true_boundary_mm(96);
    let mut base_px = Vec::with_capacity(pts_mm.len());
    for [x_mm, y_mm] in pts_mm {
        let p_obj = Point3::new(mm_to_m(x_mm), mm_to_m(y_mm), 0.0);
        let p_cam = cam_se3_obj * p_obj;
        if let Some(uv) = calib_cam.project_point(&p_cam) {
            base_px.push([uv.x as f32, uv.y as f32]);
        }
    }
    let provider = PerturbedMaskPriorProvider::new(base_px, true, seed);
    let prompt = TaskPrompt {
        label: "workpiece_outer_contour".to_owned(),
        reference_hint_px: None,
        target_closed: true,
    };
    Ok(provider.propose(ext_img, &prompt)?)
}

/// Extracted external initial contour bundle shared across runners and evaluation.
pub(crate) struct ExternalAcquisitionBundle {
    pub prior_table_mm: Curve,
    pub offset_table_mm: Curve,
    pub overlay: vg_core::OverlaySnapshot2D,
    pub provenance: Option<String>,
}

fn offset_curve_to_curve(off: &vision_metrology::curve::OffsetCurve) -> Result<Curve> {
    if off.closed {
        Ok(Curve::closed(off.points.clone())?)
    } else {
        Ok(Curve::open(off.points.clone())?)
    }
}

/// Acquire initial external contour + metric offset path according to [`ExternalPriorMode`].
#[allow(clippy::too_many_arguments)]
pub(crate) fn acquire_external_contour_for_mode(
    mode: &ExternalPriorMode,
    files: &RunFiles,
    ext_img: &Image<u8>,
    assumed: &AssumedCalibration,
    assumed_ext_cam: &nalgebra::Isometry3<f64>,
    ext_true: &vg_core::CameraCalibration,
    true_world_se3_ext_cam: &nalgebra::Isometry3<f64>,
    initial_world_se3_obj: &nalgebra::Isometry3<f64>,
    primary_shape: &PlanarShape,
    offset_mm: f32,
    seed: u64,
) -> Result<ExternalAcquisitionBundle> {
    match mode {
        ExternalPriorMode::Otsu => {
            let extracted = extract_unknown_contour(
                ext_img,
                assumed,
                assumed_ext_cam,
                None,
                offset_mm,
                &ContourExtractConfig::default(),
            )?;
            let otsu = ClassicalOtsuProvider::default()
                .propose(ext_img, &TaskPrompt::default())
                .ok()
                .map(|p| p.provenance_label());
            let offset_curve = offset_curve_to_curve(&extracted.offset_table_mm)?;
            Ok(ExternalAcquisitionBundle {
                prior_table_mm: extracted.refined_table_mm,
                offset_table_mm: offset_curve,
                overlay: extracted.overlay,
                provenance: otsu,
            })
        }
        ExternalPriorMode::CoarseMaskOnly => {
            let prior = simulate_truth_perturbed_prior(
                ext_img,
                ext_true,
                true_world_se3_ext_cam,
                initial_world_se3_obj,
                primary_shape,
                seed ^ 0xA5A5_1234,
            )?;
            let lifted =
                lift_coarse_prior_only(ext_img, assumed, assumed_ext_cam, &prior, offset_mm)?;
            let offset_curve = offset_curve_to_curve(&lifted.offset_table_mm)?;
            Ok(ExternalAcquisitionBundle {
                prior_table_mm: lifted.refined_table_mm,
                offset_table_mm: offset_curve,
                overlay: lifted.overlay,
                provenance: Some(format!(
                    "COARSE MASK ONLY ({})",
                    lifted.prior.provenance_label()
                )),
            })
        }
        ExternalPriorMode::HybridSubpixelFromPrior => {
            let prior = simulate_truth_perturbed_prior(
                ext_img,
                ext_true,
                true_world_se3_ext_cam,
                initial_world_se3_obj,
                primary_shape,
                seed ^ 0xA5A5_1234,
            )?;
            let hybrid = extract_contour_from_prior(
                ext_img,
                assumed,
                assumed_ext_cam,
                &prior,
                offset_mm,
                &HybridPriorConfig::default(),
            )?;
            let prov = hybrid.prior.provenance_label();
            let offset_curve = offset_curve_to_curve(&hybrid.offset_table_mm)?;
            Ok(ExternalAcquisitionBundle {
                prior_table_mm: hybrid.refined_table_mm,
                offset_table_mm: offset_curve,
                overlay: hybrid.overlay,
                provenance: Some(prov),
            })
        }
        ExternalPriorMode::FrozenJsonPrior { path } => {
            let provider = JsonFilePriorProvider::from_json_str(files.text(path)?)
                .with_context(|| format!("file `{path}`"))?;
            let prior = provider.propose(ext_img, &TaskPrompt::default())?;
            acquire_from_proposal(ext_img, assumed, assumed_ext_cam, &prior, offset_mm)
        }
        ExternalPriorMode::InlinePrior { proposal } => {
            acquire_from_proposal(ext_img, assumed, assumed_ext_cam, proposal, offset_mm)
        }
        ExternalPriorMode::StraightLine { .. } => {
            bail!("external_prior_mode straight_line finds a line, which is no contour")
        }
    }
}

fn acquire_from_proposal(
    ext_img: &Image<u8>,
    assumed: &AssumedCalibration,
    assumed_ext_cam: &nalgebra::Isometry3<f64>,
    prior: &vg_perception::PriorProposal,
    offset_mm: f32,
) -> Result<ExternalAcquisitionBundle> {
    let hybrid = extract_contour_from_prior(
        ext_img,
        assumed,
        assumed_ext_cam,
        prior,
        offset_mm,
        &HybridPriorConfig::default(),
    )?;
    let prov = hybrid.prior.provenance_label();
    let offset_curve = offset_curve_to_curve(&hybrid.offset_table_mm)?;
    Ok(ExternalAcquisitionBundle {
        prior_table_mm: hybrid.refined_table_mm,
        offset_table_mm: offset_curve,
        overlay: hybrid.overlay,
        provenance: Some(prov),
    })
}

/// One strategy row inside [`E2HybridAblationReport`].
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct E2HybridAblationCase {
    /// Strategy name (`"otsu_textured_clutter"`, `"coarse_mask_only"`, `"hybrid_subpixel"`, `"frozen_json_hybrid"`).
    pub strategy: String,
    /// Initial external acquisition RMS distance to true shape boundary (mm), if extraction succeeded.
    pub initial_acq_rms_mm: Option<f64>,
    /// Closed/open-loop cross-track RMS on the full scenario run (mm), if run succeeded.
    pub run_cross_track_rms_mm: Option<f64>,
    /// Closed/open-loop cross-track max error (mm).
    pub run_cross_track_max_mm: Option<f64>,
    /// Provider provenance string.
    pub provenance: Option<String>,
    /// Detailed extraction diagnostics if available.
    pub diagnostics: Option<ContourDiagnostics>,
}

/// Report for [`run_e2_hybrid_ablation`].
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct E2HybridAblationReport {
    /// RNG seed.
    pub seed: u64,
    /// Ablation comparison rows.
    pub cases: Vec<E2HybridAblationCase>,
    /// Improvement factor of `hybrid_subpixel` over `coarse_mask_only` on `run_cross_track_rms_mm`.
    pub hybrid_vs_coarse_improvement_factor: f64,
    /// Whether acceptance criteria passed (`>= 2.5x` improvement and `<= 0.55 mm` RMS).
    pub success: bool,
}

/// RMS distance of the curve from the outline of `shape` (mm). `None` for a curve without points.
fn curve_rms_to_shape(
    curve_table_mm: &Curve,
    table_se3_obj: &nalgebra::Isometry3<f64>,
    shape: &PlanarShape,
) -> Option<f64> {
    let inv_obj = table_se3_obj.inverse();
    let mut sum_sq = 0.0_f64;
    for p in curve_table_mm.points() {
        let p_tbl = Point3::new(mm_to_m(f64::from(p.x)), mm_to_m(f64::from(p.y)), 0.0);
        let p_obj = inv_obj * p_tbl;
        let d = shape.sdf_mm([m_to_mm(p_obj.x), m_to_mm(p_obj.y)]);
        sum_sq += d * d;
    }
    let n = curve_table_mm.points().len();
    (n > 0).then(|| (sum_sq / n as f64).sqrt())
}

/// The cluttered, textured external-camera scene of the E2 ablation: the kidney part with
/// two larger plate distractors, strong background texture, an illumination gradient and
/// sensor noise. The L1 learned-prior study reuses the scene and these settings but renders
/// them with the flat shading model it was recorded with.
pub fn e2_cluttered_scene_and_render(base: &RenderConfig) -> (SceneShapeSpec, RenderConfig) {
    let scene = SceneShapeSpec {
        primary: PlanarShape::default_kidney(),
        distractors: vec![
            (
                PlanarShape::Plate {
                    width_mm: 118.0,
                    height_mm: 86.0,
                    corner_radius_mm: 8.0,
                },
                [-115.0, -25.0],
            ),
            (
                PlanarShape::Plate {
                    width_mm: 92.0,
                    height_mm: 58.0,
                    corner_radius_mm: 8.0,
                },
                [95.0, 28.0],
            ),
        ],
        distractor_styles: Vec::new(),
    };
    let render = RenderConfig {
        bg_dn: 75.0,
        fg_dn: 155.0,
        grad_x_dn_per_m: 165.0,
        bg_texture_amp_dn: 28.0,
        fg_texture_amp_dn: 16.0,
        texture_freq_per_mm: 0.28,
        noise_std_dn: 9.0,
        ..base.clone()
    };
    (scene, render)
}

/// Run the full E2 textured refined-vs-coarse ablation and return structured comparison metrics.
///
/// All prior-based rows use the simulated truth-perturbed prior; the `frozen_json_hybrid`
/// row replays the same prior from disk and is therefore numerically identical to
/// `hybrid_subpixel` by construction.
pub fn run_e2_hybrid_ablation(cell: &Cell, seed: u64) -> Result<E2HybridAblationReport> {
    let base_cfg = ScenarioConfig {
        seed,
        ..ScenarioConfig::preset(ScenarioId::E2HybridTexturedAblation)
    };

    // 1) Textured/cluttered scene Otsu stress test (background clutter distractors + high texture).
    let run = |cfg: &ScenarioConfig| run_scenario_with(cell, cfg, RunOptions::default());
    let cell = scenario_workcell(cell, &base_cfg)?;
    let poses = cell.resolve_true_poses(cell.home_q());
    let ext_true = cell.true_calibration().inner().external_camera()?;
    let ext_cache = RayCache::build(&ext_true.params, ext_true.resolution)?;
    let obj_pose = base_cfg
        .initial_object_pose()
        .context("not a contour scenario")?;
    let table_se3_obj = obj_pose.to_isometry();
    let world_se3_obj = poses.world_se3_table * table_se3_obj;
    let (cluttered_scene, cluttered_render) = e2_cluttered_scene_and_render(&base_cfg.render);
    let mut rng = vg_core::DeterministicRng::new(seed);
    let cluttered_img = render_planar_image(
        &ext_cache,
        cell.render_context(),
        &poses.world_se3_cam_ext,
        &world_se3_obj,
        &cluttered_scene,
        &cluttered_render,
        &mut rng,
    );
    let assumed_ext_cam = cell
        .assumed_calibration()
        .inner()
        .external_camera()?
        .parent_se3_camera;

    let otsu_acq_rms = extract_unknown_contour(
        &cluttered_img,
        cell.assumed_calibration(),
        &assumed_ext_cam,
        None,
        -3.0,
        &ContourExtractConfig::default(),
    )
    .ok()
    .and_then(|ex| {
        curve_rms_to_shape(
            &ex.refined_table_mm,
            &table_se3_obj,
            &cluttered_scene.primary,
        )
    });

    // Also test hybrid prior on the EXACT same cluttered/textured image!
    let prior_cluttered = simulate_truth_perturbed_prior(
        &cluttered_img,
        ext_true,
        &poses.world_se3_cam_ext,
        &world_se3_obj,
        &cluttered_scene.primary,
        seed ^ 0xA5A5_1234,
    )?;
    let hybrid_cluttered = extract_contour_from_prior(
        &cluttered_img,
        cell.assumed_calibration(),
        &assumed_ext_cam,
        &prior_cluttered,
        -3.0,
        &HybridPriorConfig::default(),
    )?;
    let cluttered_hybrid_rms = curve_rms_to_shape(
        &hybrid_cluttered.refined_table_mm,
        &table_se3_obj,
        &cluttered_scene.primary,
    );

    // 2) Full trajectory comparison: CoarseMaskOnly vs HybridSubpixelFromPrior vs FrozenJsonPrior.
    let run_with = |mode| {
        let mut cfg = base_cfg.clone();
        let spec = cfg.planar_mut().context("not a contour scenario")?;
        spec.external_prior_mode = mode;
        run(&cfg)
    };
    let coarse_log = run_with(ExternalPriorMode::CoarseMaskOnly)?;
    let hybrid_log = run_with(ExternalPriorMode::HybridSubpixelFromPrior)?;
    let frozen_log = run_with(ExternalPriorMode::FrozenJsonPrior {
        path: "assets/priors/e2_textured_prior.json".to_owned(),
    })?;

    let cmp = compare_logs(&coarse_log, &hybrid_log);
    let improvement = cmp.cross_track_improvement_factor.unwrap_or(0.0);
    // 3.0x until ADR 0012 (flat model 3.09x, lit model 2.88x on this one scene).
    let within = |rms: Option<f64>| rms.is_some_and(|v| v <= 0.55);
    let success = improvement >= 2.5
        && within(hybrid_log.summary.cross_track_rms_mm)
        && within(frozen_log.summary.cross_track_rms_mm)
        && within(cluttered_hybrid_rms)
        && [&coarse_log, &hybrid_log, &frozen_log]
            .iter()
            .all(|log| !joint_was_held(&log.summary));

    let cases = vec![
        E2HybridAblationCase {
            strategy: "otsu_textured_clutter".to_owned(),
            initial_acq_rms_mm: otsu_acq_rms,
            run_cross_track_rms_mm: None,
            run_cross_track_max_mm: None,
            provenance: Some("classical_otsu (wrong-distractor / clutter baseline)".to_owned()),
            diagnostics: None,
        },
        E2HybridAblationCase {
            strategy: "hybrid_textured_clutter".to_owned(),
            initial_acq_rms_mm: cluttered_hybrid_rms,
            run_cross_track_rms_mm: None,
            run_cross_track_max_mm: None,
            provenance: Some(hybrid_cluttered.prior.provenance_label()),
            diagnostics: Some(hybrid_cluttered.diagnostics),
        },
        E2HybridAblationCase {
            strategy: "coarse_mask_only".to_owned(),
            initial_acq_rms_mm: None,
            run_cross_track_rms_mm: coarse_log.summary.cross_track_rms_mm,
            run_cross_track_max_mm: coarse_log.summary.cross_track_max_mm,
            provenance: coarse_log.summary.prior_provenance.clone(),
            diagnostics: None,
        },
        E2HybridAblationCase {
            strategy: "hybrid_subpixel".to_owned(),
            initial_acq_rms_mm: None,
            run_cross_track_rms_mm: hybrid_log.summary.cross_track_rms_mm,
            run_cross_track_max_mm: hybrid_log.summary.cross_track_max_mm,
            provenance: hybrid_log.summary.prior_provenance.clone(),
            diagnostics: None,
        },
        E2HybridAblationCase {
            strategy: "frozen_json_hybrid".to_owned(),
            initial_acq_rms_mm: None,
            run_cross_track_rms_mm: frozen_log.summary.cross_track_rms_mm,
            run_cross_track_max_mm: frozen_log.summary.cross_track_max_mm,
            provenance: frozen_log.summary.prior_provenance.clone(),
            diagnostics: None,
        },
    ];

    Ok(E2HybridAblationReport {
        seed,
        cases,
        hybrid_vs_coarse_improvement_factor: improvement,
        success,
    })
}

/// Generate the canonical frozen JSON prior fixtures into `assets/priors/`.
///
/// The files are the simulated truth-perturbed prior (see
/// `simulate_truth_perturbed_prior`) written to disk, labelled as such. They exist to
/// exercise the frozen-file replay path deterministically; no model produced them.
pub fn generate_frozen_prior_assets(cell: &Cell, out_dir: &Path) -> Result<()> {
    std::fs::create_dir_all(out_dir)?;

    let write_for = |scenario: ScenarioId, filename: &str| -> Result<()> {
        let cfg = ScenarioConfig::preset(scenario);
        let run = cfg.planar().context("not a contour scenario")?;
        let cell = scenario_workcell(cell, &cfg)?;
        let poses = cell.resolve_true_poses(cell.home_q());
        let ext_true = cell.true_calibration().inner().external_camera()?;
        let ext_cache = RayCache::build(&ext_true.params, ext_true.resolution)?;
        let table_se3_obj = run.initial_object_pose.to_isometry();
        let world_se3_obj = poses.world_se3_table * table_se3_obj;
        let shape = crate::image_runner::scene_shape_for_preset(run.shape_preset);
        let mut rng = vg_core::DeterministicRng::new(cfg.seed);
        let ext_img = render_planar_image(
            &ext_cache,
            cell.render_context(),
            &poses.world_se3_cam_ext,
            &world_se3_obj,
            &shape,
            &cfg.render,
            &mut rng,
        );
        let mut proposal = simulate_truth_perturbed_prior(
            &ext_img,
            ext_true,
            &poses.world_se3_cam_ext,
            &world_se3_obj,
            &shape.primary,
            cfg.seed ^ 0xA5A5_1234,
        )?;
        // The fixture keeps the simulated provider's own provenance labels: it is the
        // same truth-perturbed polygon, only stored on disk. The wall-clock field is
        // zeroed so regenerating the files is byte-for-byte reproducible.
        proposal.wall_ms = 0.0;
        let json = serde_json::to_string_pretty(&proposal)?;
        std::fs::write(out_dir.join(filename), format!("{json}\n"))?;
        Ok(())
    };

    write_for(
        ScenarioId::E2HybridTexturedAblation,
        "e2_textured_prior.json",
    )?;
    write_for(
        ScenarioId::E6PriorGuidedAcquisitionScaled,
        "e6_variant_prior.json",
    )?;
    Ok(())
}

/// Extract the initial 640×480 external-camera overlay snapshot for Studio UI display. `files` are
/// those of the run.
pub fn extract_external_overlay_for_run(
    cell: &Cell,
    cfg: &ScenarioConfig,
    files: &RunFiles,
) -> Result<vg_core::OverlaySnapshot2D> {
    let run = cfg
        .planar()
        .context("only a contour run looks for its path in the overhead image")?;
    let cell = scenario_workcell(cell, cfg)?;
    let poses = cell.resolve_true_poses(cell.home_q());
    let ext_true = cell.true_calibration().inner().external_camera()?;
    let ext_cache = RayCache::build(&ext_true.params, ext_true.resolution)?;
    let table_se3_obj = run.initial_object_pose.to_isometry();
    let world_se3_obj = poses.world_se3_table * table_se3_obj;
    let scene_shape = crate::image_runner::scene_shape_for_config(run);
    let mut rng = vg_core::DeterministicRng::new(cfg.seed);
    let ext_render_cfg = crate::image_runner::external_render_config(cfg);
    let ext_img = render_planar_image(
        &ext_cache,
        cell.render_context(),
        &poses.world_se3_cam_ext,
        &world_se3_obj,
        &scene_shape,
        &ext_render_cfg,
        &mut rng,
    );
    let assumed_ext_cam = cell
        .assumed_calibration()
        .inner()
        .external_camera()?
        .parent_se3_camera;
    if run.traces_a_line() {
        let line = vg_perception::extract_line_lsd(
            &ext_img,
            cell.assumed_calibration(),
            &assumed_ext_cam,
        )?;
        Ok(line.overlay)
    } else {
        let acq = acquire_external_contour_for_mode(
            &run.external_prior_mode,
            files,
            &ext_img,
            cell.assumed_calibration(),
            &assumed_ext_cam,
            ext_true,
            &poses.world_se3_cam_ext,
            &world_se3_obj,
            &scene_shape.primary,
            run.contour_offset_mm,
            cfg.seed,
        )?;
        Ok(acq.overlay)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn simulated_provider_declares_simulation_and_derives_confidence_from_perturbation() {
        let base = vec![[10.0, 10.0], [40.0, 10.0], [40.0, 30.0], [10.0, 30.0]];
        let img = Image::from_vec(4, 4, vec![0u8; 16]).unwrap();

        let p_default = PerturbedMaskPriorProvider::new(base.clone(), true, 7)
            .propose(&img, &TaskPrompt::default())
            .unwrap();
        assert_eq!(p_default.provider, TRUTH_PERTURBED_SIM_PROVIDER);
        assert_eq!(p_default.model_version, TRUTH_PERTURBED_SIM_VERSION);
        assert_eq!(p_default.license, TRUTH_PERTURBED_SIM_LICENSE);
        let label = p_default.provenance_label().to_lowercase();
        for model in ["sam", "dino", "neural", "apache"] {
            assert!(!label.contains(model), "label `{label}` mentions `{model}`");
        }
        assert!(p_default.confidence > 0.0 && p_default.confidence < 0.9);

        let mut p_zero_cfg = PerturbedMaskPriorProvider::new(base, true, 7);
        p_zero_cfg.jitter_std_px = 0.0;
        p_zero_cfg.radial_bias_px = 0.0;
        p_zero_cfg.wobble_amp_px = 0.0;
        let p_zero = p_zero_cfg.propose(&img, &TaskPrompt::default()).unwrap();
        assert!((p_zero.confidence - 1.0).abs() < 1e-6);
    }
}
