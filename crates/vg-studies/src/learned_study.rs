//! L1 learned-prior study: clutter and texture acquisition at evidence tier B.
//!
//! This module is the model-free half of the offline learned-perception protocol
//! (ADR 0010). It
//!
//! 1. generates a seeded family of cluttered / textured / low-contrast / glare scenes with
//!    the tier B rasteriser and writes them as PNG files plus a `scenes.json` index that
//!    carries **no ground truth** ([`write_l1_scenes`]);
//! 2. replays frozen [`PriorProposal`] files that the Python sidecar produced from those
//!    PNG files with real models (`assets/priors/learned/l1_clutter/`), through
//!    [`JsonFilePriorProvider`];
//! 3. scores every acquisition method against the true part boundary ([`run_l1_study`]).
//!
//! No model runs here and nothing here needs Python. Ground truth is used in exactly two
//! places, both inside this evaluation harness: to generate the scenes (including the
//! simulated operator click, see [`L1SceneMeta::operator_click_px`]) and to score results.
//! `vg-perception` receives only the image, the assumed calibration and a proposal.

use std::collections::BTreeMap;
use std::path::Path;
use std::time::Instant;

use anyhow::{Context, Result, bail};
use nalgebra::{Isometry3, Point3};
use serde::{Deserialize, Serialize};
use vg_core::frames::{Pose2D, m_to_mm, mm_to_m};
use vg_core::{CalibrationBridge, DeterministicRng};
use vg_perception::{
    ClassicalOtsuProvider, ContourExtractConfig, FlattenConfig, GlareSuppressConfig,
    HybridPriorConfig, JsonFilePriorProvider, OutlineMatchPriorProvider, PriorProposal,
    RegionPriorProvider, ShapeSelectOtsuProvider, TaskPrompt, extract_contour_from_prior,
    extract_unknown_contour, lift_coarse_prior_only,
};
use vg_sim::raster::GlareSpot;
use vg_sim::{
    ObjectMotion, PartRenderStyle, PlanarShape, RayCache, RenderConfig, SceneShapeSpec, Shading,
    Workcell, render_planar_image,
};
use vision_metrology::Image;
use vision_metrology::curve::Curve;

use crate::studies::exact_sign_test_p_value;
use vg_eval::save_gray_png;
use vg_eval::wilson_interval_95;
use vg_eval::{PerturbedMaskPriorProvider, e2_cluttered_scene_and_render};
use vg_eval::{ScenarioConfig, ScenarioId, ShapePreset, title_in_one_line};

/// Study identifier used in file names and manifests.
pub const L1_STUDY_ID: &str = "l1_clutter";
/// Declared acquisition-failure threshold: a contour whose symmetric boundary RMS against
/// the true part exceeds this value (mm) is a failed acquisition.
pub const L1_FAILURE_RMS_MM: f64 = 2.0;
/// Schema tag of `scenes.json`.
pub const L1_SCENES_SCHEMA: &str = "vg-learned-scenes/1";
/// Schema tag of the prior manifest written by the sidecar.
pub const L1_MANIFEST_SCHEMA: &str = "vg-learned-prior-manifest/1";
/// Block grid (columns, rows) of the image fingerprint stored in `scenes.json` and the manifest.
pub const FINGERPRINT_GRID: [usize; 2] = [8, 6];
/// Path offset passed to the contour extraction (mm); same value as the E2 ablation.
const OFFSET_MM: f32 = -3.0;
/// Minimum depth inside the part of the simulated operator click (mm).
const CLICK_MIN_DEPTH_MM: f64 = 6.0;

/// Options controlling scene generation and classical comparator rows in [`run_l1_study`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct L1StudyOptions {
    /// Tier B shading model (`Shading::Flat` default preserves original frozen L1 study; `Shading::Lit` for C10).
    pub shading: Shading,
    /// When `true`, include the M2 `Q1a` classical glare-remedy baselines (`GlareSuppressConfig` + `OutlineMatchPriorProvider`).
    pub include_q1a: bool,
    /// When `true`, append the M2 `Q1b` `"overlap"` family (16 touching/overlapping multi-part scenes).
    pub include_overlap: bool,
}

impl Default for L1StudyOptions {
    fn default() -> Self {
        Self {
            shading: Shading::Flat,
            include_q1a: false,
            include_overlap: false,
        }
    }
}

/// Development split (used to choose prompts and parameters) or held-out split (run once,
/// after the gate was frozen).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StudySplit {
    /// Scenes used while developing prompts, thresholds and the classical baselines.
    Dev,
    /// Scenes evaluated only after the gate was written down.
    Heldout,
}

impl StudySplit {
    /// Stable slug.
    #[must_use]
    pub const fn slug(self) -> &'static str {
        match self {
            Self::Dev => "dev",
            Self::Heldout => "heldout",
        }
    }

    /// Parse a slug.
    #[must_use]
    pub fn from_slug(s: &str) -> Option<Self> {
        match s {
            "dev" => Some(Self::Dev),
            "heldout" => Some(Self::Heldout),
            _ => None,
        }
    }
}

/// Which part is the target of a scene.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TargetKind {
    /// The kidney-shaped benchmark part.
    Kidney,
    /// The L-bracket.
    Bracket,
}

impl TargetKind {
    /// Stable slug (also the reference-image file stem).
    #[must_use]
    pub const fn slug(self) -> &'static str {
        match self {
            Self::Kidney => "kidney",
            Self::Bracket => "bracket",
        }
    }

    /// True shape (harness only).
    #[must_use]
    pub const fn shape(self) -> PlanarShape {
        match self {
            Self::Kidney => PlanarShape::default_kidney(),
            Self::Bracket => PlanarShape::default_bracket(),
        }
    }

    /// Text phrase an operator would give for this part. Fixed per part, never adapted per
    /// scene. Chosen on the development split from about twenty candidate phrases per part
    /// by how often SAM 3's top-scoring instance contained the operator click (see
    /// `docs/research/learned-vision-track.md`); plain names such as "L-shaped bracket"
    /// returned no instance on these synthetic images.
    #[must_use]
    pub const fn text_prompt(self) -> &'static str {
        match self {
            Self::Kidney => "C-shaped object",
            Self::Bracket => "gray L",
        }
    }

    const fn other(self) -> Self {
        match self {
            Self::Kidney => Self::Bracket,
            Self::Bracket => Self::Kidney,
        }
    }
}

/// One generated scene with its ground truth. Lives only in the evaluation harness.
#[derive(Clone, Debug)]
pub struct L1Scene {
    /// Scene identifier (`l1_<family>_<nn>` or `e2_clutter`).
    pub id: String,
    /// Split membership.
    pub split: StudySplit,
    /// Scene family: `e2`, `clutter`, `low_contrast` or `glare`.
    pub family: String,
    /// Seed of the scene layout, appearance, sensor noise and operator click.
    pub seed: u64,
    /// Target part.
    pub target: TargetKind,
    /// True part pose on the table.
    pub table_pose_obj: Pose2D,
    /// True scene layout (target plus distractors in the object frame).
    pub scene: SceneShapeSpec,
    /// Appearance and noise.
    pub render: RenderConfig,
}

/// Non-truth description of one scene, as written to `scenes.json` for the sidecar.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct L1SceneMeta {
    /// Scene identifier.
    pub id: String,
    /// Split membership.
    pub split: StudySplit,
    /// Scene family label (lighting / clutter class). Not used by any model.
    pub family: String,
    /// PNG path relative to the scenes directory.
    pub image: String,
    /// Image width (px).
    pub width: u32,
    /// Image height (px).
    pub height: u32,
    /// Fingerprint: block means of the image over [`FINGERPRINT_GRID`], row-major, in DN.
    pub block_means: Vec<f32>,
    /// Which taught part the operator is looking for (selects the reference image).
    pub target: TargetKind,
    /// Operator text phrase for the part.
    pub text_prompt: String,
    /// **Simulated operator click** `[u, v]` (px): one point a person would click to say
    /// "this part". The harness draws it uniformly from the pixels that lie at least
    /// 6 mm inside the true part and rounds it to an integer pixel. It carries exactly the
    /// information a human pointing at the part on the screen gives, and no boundary.
    pub operator_click_px: [f32; 2],
}

/// Non-truth description of one teach image (part alone, taught once per part).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct L1ReferenceMeta {
    /// Target part this teach image shows.
    pub target: TargetKind,
    /// PNG path relative to the scenes directory.
    pub image: String,
    /// Operator text phrase for the part.
    pub text_prompt: String,
}

/// `scenes.json`: everything the sidecar may read. Contains no pose, shape or boundary.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct L1ScenesIndex {
    /// Schema tag ([`L1_SCENES_SCHEMA`]).
    pub schema: String,
    /// Study identifier.
    pub study: String,
    /// Evidence tier of the images (always `synthetic_image`, tier B).
    pub fidelity: String,
    /// Pixel-centre convention of every pixel coordinate in this file.
    pub pixel_centre: String,
    /// Teach images, one per target part.
    pub references: Vec<L1ReferenceMeta>,
    /// Scenes.
    pub scenes: Vec<L1SceneMeta>,
}

struct Ctx {
    cell: Workcell,
    world_se3_cam_ext: Isometry3<f64>,
    world_se3_table: Isometry3<f64>,
    cache: RayCache,
    assumed_ext_cam: Isometry3<f64>,
}

impl Ctx {
    fn new() -> Result<Self> {
        let cfg = ScenarioConfig::preset(ScenarioId::E2HybridTexturedAblation);
        let cell = vg_eval::scenario_workcell(cfg.own_cell()?, &cfg)?;
        let poses = cell.resolve_true_poses(cell.home_q());
        let ext_true = cell.true_calibration().inner().external_camera()?;
        let cache = RayCache::build(&ext_true.params, ext_true.resolution)?;
        let assumed_ext_cam = cell
            .assumed_calibration()
            .inner()
            .external_camera()?
            .parent_se3_camera;
        Ok(Self {
            world_se3_cam_ext: poses.world_se3_cam_ext,
            world_se3_table: poses.world_se3_table,
            cache,
            assumed_ext_cam,
            cell,
        })
    }

    /// Project a table-plane point (mm) into the **true** external camera (harness only).
    fn project_table_mm(&self, p_table_mm: [f64; 2]) -> Result<Option<[f64; 2]>> {
        let ext_true = self.cell.true_calibration().inner().external_camera()?;
        let cam = CalibrationBridge::to_calib_camera(&ext_true.params)?;
        let cam_se3_table = self.world_se3_cam_ext.inverse() * self.world_se3_table;
        let p = cam_se3_table * Point3::new(mm_to_m(p_table_mm[0]), mm_to_m(p_table_mm[1]), 0.0);
        Ok(cam.project_point(&p).map(|uv| [uv.x, uv.y]))
    }

    fn render(&self, scene: &L1Scene) -> Image<u8> {
        let world_se3_obj = self.world_se3_table * scene.table_pose_obj.to_isometry();
        let mut rng = DeterministicRng::new(scene.seed);
        render_planar_image(
            &self.cache,
            self.cell.render_context(),
            &self.world_se3_cam_ext,
            &world_se3_obj,
            &scene.scene,
            &scene.render,
            &mut rng,
        )
    }
}

fn obj_to_table_mm(pose: &Pose2D, p_obj_mm: [f64; 2]) -> [f64; 2] {
    let (s, c) = pose.yaw_rad.sin_cos();
    [
        m_to_mm(pose.x_m) + c * p_obj_mm[0] - s * p_obj_mm[1],
        m_to_mm(pose.y_m) + s * p_obj_mm[0] + c * p_obj_mm[1],
    ]
}

fn table_to_obj_mm(pose: &Pose2D, p_table_mm: [f64; 2]) -> [f64; 2] {
    let (s, c) = pose.yaw_rad.sin_cos();
    let dx = p_table_mm[0] - m_to_mm(pose.x_m);
    let dy = p_table_mm[1] - m_to_mm(pose.y_m);
    [c * dx + s * dy, -s * dx + c * dy]
}

/// Ordered samples of the true outer boundary of `shape` (object frame, mm), about
/// `step_mm` apart, obtained by walking the zero level set of the SDF.
///
/// Frozen for the L1 study: its recorded results depend on these exact points. New code
/// should use the exact `PlanarShape::outline_mm` (the test below checks the two agree).
#[must_use]
pub fn ordered_true_boundary_mm(shape: &PlanarShape, step_mm: f64) -> Vec<[f64; 2]> {
    let project = |p: [f64; 2]| -> [f64; 2] {
        let q = shape.nearest_boundary_and_tangent_mm(p).0;
        shape.nearest_boundary_and_tangent_mm(q).0
    };
    // Start on the outer loop: the near-boundary grid point with the largest x.
    let mut start: Option<[f64; 2]> = None;
    let mut x = 160.0_f64;
    'scan: while x >= -160.0 {
        let mut y = -160.0_f64;
        while y <= 160.0 {
            if shape.sdf_mm([x, y]).abs() < 1.5 {
                start = Some(project([x, y]));
                break 'scan;
            }
            y += 1.0;
        }
        x -= 1.0;
    }
    let Some(start) = start else {
        return Vec::new();
    };
    let mut pts = vec![start];
    let mut p = start;
    for i in 0..6000 {
        let t = shape.nearest_boundary_and_tangent_mm(p).2;
        p = project([p[0] + step_mm * t[0], p[1] + step_mm * t[1]]);
        if i > 20 && (p[0] - start[0]).hypot(p[1] - start[1]) < 0.75 * step_mm {
            break;
        }
        pts.push(p);
    }
    pts
}

#[cfg(test)]
fn polygon_area_mm2(pts: &[[f64; 2]]) -> f64 {
    let n = pts.len();
    let mut a = 0.0;
    for i in 0..n {
        let j = (i + 1) % n;
        a += pts[i][0] * pts[j][1] - pts[j][0] * pts[i][1];
    }
    0.5 * a.abs()
}

fn sample_distractor(rng: &mut DeterministicRng, target: TargetKind) -> PlanarShape {
    match (rng.uniform01() * 4.0) as u32 {
        0 => PlanarShape::Plate {
            width_mm: rng.uniform_range(60.0, 135.0),
            height_mm: rng.uniform_range(45.0, 95.0),
            corner_radius_mm: rng.uniform_range(4.0, 12.0),
        },
        1 => PlanarShape::PlateWithHole {
            width_mm: rng.uniform_range(90.0, 120.0),
            height_mm: rng.uniform_range(70.0, 90.0),
            hole_radius_mm: rng.uniform_range(12.0, 18.0),
            hole_offset_mm: [rng.uniform_range(-10.0, 10.0), rng.uniform_range(-8.0, 8.0)],
        },
        2 => target.other().shape(),
        _ => PlanarShape::StraightEdge {
            half_length_mm: rng.uniform_range(40.0, 70.0),
            half_width_mm: rng.uniform_range(8.0, 14.0),
        },
    }
}

fn sample_render(rng: &mut DeterministicRng, family: &str, shading: Shading) -> RenderConfig {
    let low = family == "low_contrast";
    let bg = if low {
        rng.uniform_range(70.0, 95.0)
    } else {
        rng.uniform_range(55.0, 85.0)
    };
    let contrast = if low {
        rng.uniform_range(36.0, 52.0)
    } else {
        rng.uniform_range(70.0, 100.0)
    };
    RenderConfig {
        bg_dn: bg,
        fg_dn: bg + contrast,
        edge_sigma_mm: rng.uniform_range(0.24, 0.40),
        grad_x_dn_per_m: rng.uniform_range(-165.0, 165.0),
        noise_std_dn: if low {
            rng.uniform_range(5.0, 9.0)
        } else {
            rng.uniform_range(4.0, 9.0)
        },
        occlusion_rect_px: None,
        fg_texture_amp_dn: if low {
            rng.uniform_range(6.0, 12.0)
        } else {
            rng.uniform_range(8.0, 16.0)
        },
        bg_texture_amp_dn: if low {
            rng.uniform_range(16.0, 26.0)
        } else {
            rng.uniform_range(14.0, 28.0)
        },
        texture_freq_per_mm: rng.uniform_range(0.15, 0.30),
        glare_spots: Vec::new(),
        motion_blur_samples: 1,
        shading,
        photometric: Default::default(),
        lit_lens_psf: false,
    }
}

fn layout_is_valid(ctx: &Ctx, pose: &Pose2D, scene: &SceneShapeSpec) -> Result<bool> {
    const MARGIN_PX: f64 = 14.0;
    const MIN_GAP_MM: f64 = 10.0;
    let (w, h) = (ctx.cache.width() as f64, ctx.cache.height() as f64);
    let mut shapes: Vec<(&PlanarShape, [f64; 2])> = vec![(&scene.primary, [0.0, 0.0])];
    shapes.extend(scene.distractors.iter().map(|(s, o)| (s, *o)));
    let boundaries: Vec<Vec<[f64; 2]>> = shapes
        .iter()
        .map(|(s, o)| {
            ordered_true_boundary_mm(s, 2.0)
                .into_iter()
                .map(|p| [p[0] + o[0], p[1] + o[1]])
                .collect()
        })
        .collect();
    for (i, b) in boundaries.iter().enumerate() {
        if b.len() < 16 {
            return Ok(false);
        }
        for p in b {
            let Some(uv) = ctx.project_table_mm(obj_to_table_mm(pose, *p))? else {
                return Ok(false);
            };
            if uv[0] < MARGIN_PX
                || uv[1] < MARGIN_PX
                || uv[0] > w - MARGIN_PX
                || uv[1] > h - MARGIN_PX
            {
                return Ok(false);
            }
            for (j, (s, o)) in shapes.iter().enumerate() {
                if i != j && s.sdf_mm([p[0] - o[0], p[1] - o[1]]) < MIN_GAP_MM {
                    return Ok(false);
                }
            }
        }
    }
    Ok(true)
}

fn all_parts_in_frame(ctx: &Ctx, pose: &Pose2D, scene: &SceneShapeSpec) -> Result<bool> {
    const MARGIN_PX: f64 = 14.0;
    let (w, h) = (ctx.cache.width() as f64, ctx.cache.height() as f64);
    let mut shapes: Vec<(&PlanarShape, [f64; 2])> = vec![(&scene.primary, [0.0, 0.0])];
    shapes.extend(scene.distractors.iter().map(|(s, o)| (s, *o)));
    for (s, o) in shapes {
        for p in ordered_true_boundary_mm(s, 2.0) {
            let Some(uv) =
                ctx.project_table_mm(obj_to_table_mm(pose, [p[0] + o[0], p[1] + o[1]]))?
            else {
                return Ok(false);
            };
            if uv[0] < MARGIN_PX
                || uv[1] < MARGIN_PX
                || uv[0] > w - MARGIN_PX
                || uv[1] > h - MARGIN_PX
            {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

fn generate_overlap_scene(
    ctx: &Ctx,
    index: usize,
    split: StudySplit,
    seed: u64,
    shading: Shading,
) -> Result<L1Scene> {
    let target = if index.is_multiple_of(2) {
        TargetKind::Kidney
    } else {
        TargetKind::Bracket
    };
    let primary = target.shape();
    let primary_boundary = ordered_true_boundary_mm(&primary, 2.0);
    let mut interior_pts = Vec::new();
    let mut x = -70.0_f64;
    while x <= 70.0 {
        let mut y = -70.0_f64;
        while y <= 70.0 {
            if primary.sdf_mm([x, y]) < -CLICK_MIN_DEPTH_MM {
                interior_pts.push([x, y]);
            }
            y += 2.0;
        }
        x += 2.0;
    }

    let mut rng = DeterministicRng::new(seed ^ 0x4F56_4552_4C41_5031);
    for _ in 0..5000 {
        let pose = Pose2D::from_mm_deg(
            rng.uniform_range(-70.0, 70.0),
            rng.uniform_range(-45.0, 45.0),
            rng.uniform_range(-180.0, 180.0),
        );
        // Pick primary-adjacent distractor 0 that touches or mildly overlaps primary.
        let touch_shape = sample_distractor(&mut rng, target);
        let touch_boundary = ordered_true_boundary_mm(&touch_shape, 3.0);
        if touch_boundary.len() < 16 {
            continue;
        }
        let anchor_p = primary_boundary[((rng.uniform01() * primary_boundary.len() as f64)
            as usize)
            .min(primary_boundary.len() - 1)];
        let (_, _, cw_t) = primary.nearest_boundary_and_tangent_mm(anchor_p);
        let out_n = [-cw_t[1], cw_t[0]];
        let radial = rng.uniform_range(18.0, 52.0);
        let tangent_jitter = rng.uniform_range(-20.0, 20.0);
        let touch_off = [
            anchor_p[0] + radial * out_n[0] + tangent_jitter * cw_t[0],
            anchor_p[1] + radial * out_n[1] + tangent_jitter * cw_t[1],
        ];

        // Verify touching/overlapping gap in [-10.0, +1.5] mm and >= 65% visible interior.
        let mut min_dist = f64::INFINITY;
        for q in &touch_boundary {
            min_dist = min_dist.min(primary.sdf_mm([q[0] + touch_off[0], q[1] + touch_off[1]]));
        }
        for p in &primary_boundary {
            min_dist = min_dist.min(touch_shape.sdf_mm([p[0] - touch_off[0], p[1] - touch_off[1]]));
        }
        if !(-10.0..=1.5).contains(&min_dist) {
            continue;
        }
        let unoccluded_interior = interior_pts
            .iter()
            .filter(|p| touch_shape.sdf_mm([p[0] - touch_off[0], p[1] - touch_off[1]]) > 3.0)
            .count();
        if unoccluded_interior * 100 < interior_pts.len() * 65 || unoccluded_interior < 30 {
            continue;
        }

        let z_order_0 = if index.is_multiple_of(2) { -1 } else { 1 };
        let fg_sign_0 = if rng.bernoulli(0.5) { 1.0 } else { -1.0 };
        let style_0 = PartRenderStyle {
            fg_dn_offset: fg_sign_0 * rng.uniform_range(20.0, 38.0),
            z_order: z_order_0,
        };

        let mut distractors = vec![(touch_shape, touch_off)];
        let mut styles = vec![style_0];

        let n_extra = if rng.bernoulli(0.5) { 1 } else { 2 };
        let mut extra_ok = true;
        for _ in 0..n_extra {
            let mut placed = false;
            for _attempt in 0..60 {
                let eshape = sample_distractor(&mut rng, target);
                let ebound = ordered_true_boundary_mm(&eshape, 3.0);
                if ebound.len() < 16 {
                    continue;
                }
                let p_table = [
                    rng.uniform_range(-195.0, 195.0),
                    rng.uniform_range(-135.0, 135.0),
                ];
                let eoff = table_to_obj_mm(&pose, p_table);
                let clear_primary = ebound
                    .iter()
                    .all(|q| primary.sdf_mm([q[0] + eoff[0], q[1] + eoff[1]]) >= 10.0)
                    && primary_boundary
                        .iter()
                        .all(|p| eshape.sdf_mm([p[0] - eoff[0], p[1] - eoff[1]]) >= 10.0);
                let clear_others = distractors.iter().all(|(os, oo)| {
                    ebound.iter().all(|q| {
                        os.sdf_mm([q[0] + eoff[0] - oo[0], q[1] + eoff[1] - oo[1]]) >= 10.0
                    })
                });
                if clear_primary && clear_others {
                    let sign = if rng.bernoulli(0.5) { 1.0 } else { -1.0 };
                    distractors.push((eshape, eoff));
                    styles.push(PartRenderStyle {
                        fg_dn_offset: sign * rng.uniform_range(14.0, 32.0),
                        z_order: 0,
                    });
                    placed = true;
                    break;
                }
            }
            if !placed {
                extra_ok = false;
                break;
            }
        }
        if !extra_ok {
            continue;
        }

        let scene = SceneShapeSpec {
            primary: primary.clone(),
            distractors,
            distractor_styles: styles,
        };
        if !all_parts_in_frame(ctx, &pose, &scene)? {
            continue;
        }
        let render = sample_render(&mut rng, "overlap", shading);
        return Ok(L1Scene {
            id: format!("l1_overlap_{index:02}"),
            split,
            family: "overlap".to_owned(),
            seed,
            target,
            table_pose_obj: pose,
            scene,
            render,
        });
    }
    bail!("could not place a valid overlap scene for seed {seed}")
}

fn generate_scene(
    ctx: &Ctx,
    family: &str,
    index: usize,
    split: StudySplit,
    seed: u64,
    shading: Shading,
) -> Result<L1Scene> {
    let target = if index.is_multiple_of(2) {
        TargetKind::Kidney
    } else {
        TargetKind::Bracket
    };
    let mut rng = DeterministicRng::new(seed ^ 0x4C31_5343_454E_4553);
    for _ in 0..4000 {
        let pose = Pose2D::from_mm_deg(
            rng.uniform_range(-90.0, 90.0),
            rng.uniform_range(-60.0, 60.0),
            rng.uniform_range(-180.0, 180.0),
        );
        let n_distractors = if rng.bernoulli(0.5) { 2 } else { 3 };
        let mut distractors = Vec::with_capacity(n_distractors);
        for _ in 0..n_distractors {
            let shape = sample_distractor(&mut rng, target);
            let p_table = [
                rng.uniform_range(-200.0, 200.0),
                rng.uniform_range(-140.0, 140.0),
            ];
            distractors.push((shape, table_to_obj_mm(&pose, p_table)));
        }
        let scene = SceneShapeSpec {
            primary: target.shape(),
            distractors,
            distractor_styles: Vec::new(),
        };
        if !layout_is_valid(ctx, &pose, &scene)? {
            continue;
        }
        let mut render = sample_render(&mut rng, family, shading);
        if family == "glare" {
            let boundary = ordered_true_boundary_mm(&scene.primary, 2.0);
            let k = ((rng.uniform01() * boundary.len() as f64) as usize).min(boundary.len() - 1);
            render.glare_spots.push(GlareSpot {
                center_obj_mm: [
                    boundary[k][0] + rng.normal(0.0, 4.0),
                    boundary[k][1] + rng.normal(0.0, 4.0),
                ],
                radius_mm: rng.uniform_range(9.0, 16.0),
                peak_dn: rng.uniform_range(120.0, 200.0),
                specular_lobe_rad: None,
            });
            if rng.bernoulli(0.5) {
                let o = scene.distractors[0].1;
                render.glare_spots.push(GlareSpot {
                    center_obj_mm: [o[0] + rng.normal(0.0, 10.0), o[1] + rng.normal(0.0, 10.0)],
                    radius_mm: rng.uniform_range(9.0, 16.0),
                    peak_dn: rng.uniform_range(120.0, 200.0),
                    specular_lobe_rad: None,
                });
            }
        }
        return Ok(L1Scene {
            id: format!("l1_{family}_{index:02}"),
            split,
            family: family.to_owned(),
            seed,
            target,
            table_pose_obj: pose,
            scene,
            render,
        });
    }
    bail!("could not place a valid {family} scene for seed {seed}")
}

/// Number of scenes per generated family and how many of them are development scenes.
const PER_FAMILY: usize = 16;
const DEV_PER_FAMILY: usize = 4;
const FAMILIES: [&str; 3] = ["clutter", "low_contrast", "glare"];

fn build_scenes_with_options(ctx: &Ctx, opts: L1StudyOptions) -> Result<Vec<L1Scene>> {
    let e2_cfg = ScenarioConfig::preset(ScenarioId::E2HybridTexturedAblation);
    let (e2_scene, e2_render) = e2_cluttered_scene_and_render(&e2_cfg.render);
    let mut scenes = vec![L1Scene {
        id: "e2_clutter".to_owned(),
        split: StudySplit::Dev,
        family: "e2".to_owned(),
        seed: e2_cfg.seed,
        target: TargetKind::Kidney,
        table_pose_obj: e2_cfg
            .initial_object_pose()
            .context("E2 is a contour scenario")?,
        scene: e2_scene,
        render: RenderConfig {
            shading: opts.shading,
            ..e2_render
        },
    }];
    for (f, family) in FAMILIES.iter().enumerate() {
        for i in 0..PER_FAMILY {
            let split = if i < DEV_PER_FAMILY {
                StudySplit::Dev
            } else {
                StudySplit::Heldout
            };
            let seed = 7000 + (f * 100 + i) as u64;
            scenes.push(generate_scene(ctx, family, i, split, seed, opts.shading)?);
        }
    }
    if opts.include_overlap {
        for i in 0..PER_FAMILY {
            let split = if i < DEV_PER_FAMILY {
                StudySplit::Dev
            } else {
                StudySplit::Heldout
            };
            let seed = 7300 + i as u64;
            scenes.push(generate_overlap_scene(ctx, i, split, seed, opts.shading)?);
        }
    }
    Ok(scenes)
}

/// The seeded scene list of the L1 study: the E2 cluttered frame plus 16 scenes in each of
/// three families (`clutter`, `low_contrast`, `glare`); the first four of each family and
/// the E2 frame are the development split (13), the rest the held-out split (36).
/// [`L1StudyOptions::default`] reproduces the original (flat-shaded) study.
pub fn l1_scenes(opts: L1StudyOptions) -> Result<Vec<L1Scene>> {
    build_scenes_with_options(&Ctx::new()?, opts)
}

fn reference_scene(target: TargetKind, shading: Shading) -> L1Scene {
    L1Scene {
        id: format!("reference_{}", target.slug()),
        split: StudySplit::Dev,
        family: "reference".to_owned(),
        seed: 6900 + target as u64,
        target,
        table_pose_obj: Pose2D::from_mm_deg(-20.0, 10.0, 25.0),
        scene: SceneShapeSpec::single(target.shape()),
        render: RenderConfig {
            bg_dn: 62.0,
            fg_dn: 162.0,
            edge_sigma_mm: 0.34,
            grad_x_dn_per_m: 15.0,
            noise_std_dn: 4.0,
            fg_texture_amp_dn: 10.0,
            bg_texture_amp_dn: 14.0,
            texture_freq_per_mm: 0.24,
            shading,
            ..RenderConfig::default()
        },
    }
}

/// Block-mean fingerprint of an image over [`FINGERPRINT_GRID`], rounded to 0.01 DN.
#[must_use]
pub fn image_block_means(img: &Image<u8>) -> Vec<f32> {
    let [nx, ny] = FINGERPRINT_GRID;
    let (w, h) = (img.width(), img.height());
    let mut out = Vec::with_capacity(nx * ny);
    for by in 0..ny {
        for bx in 0..nx {
            let (x0, x1) = (bx * w / nx, (bx + 1) * w / nx);
            let (y0, y1) = (by * h / ny, (by + 1) * h / ny);
            let mut sum = 0u64;
            for y in y0..y1 {
                for x in x0..x1 {
                    sum += u64::from(img.data()[y * w + x]);
                }
            }
            let mean = sum as f64 / ((x1 - x0) * (y1 - y0)).max(1) as f64;
            out.push(((mean * 100.0).round() / 100.0) as f32);
        }
    }
    out
}

fn operator_click(ctx: &Ctx, scene: &L1Scene) -> Result<[f32; 2]> {
    let shape = &scene.scene.primary;
    let mut interior = Vec::new();
    let mut x = -80.0_f64;
    while x <= 80.0 {
        let mut y = -80.0_f64;
        while y <= 80.0 {
            if shape.sdf_mm([x, y]) < -CLICK_MIN_DEPTH_MM {
                let occluded =
                    scene
                        .scene
                        .distractors
                        .iter()
                        .enumerate()
                        .any(|(idx, (dshape, doff))| {
                            scene.scene.distractor_style(idx).z_order > 0
                                && dshape.sdf_mm([x - doff[0], y - doff[1]]) <= 3.0
                        });
                if !occluded {
                    interior.push([x, y]);
                }
            }
            y += 1.0;
        }
        x += 1.0;
    }
    if interior.is_empty() {
        bail!("part has no unoccluded interior deeper than {CLICK_MIN_DEPTH_MM} mm");
    }
    let mut rng = DeterministicRng::new(scene.seed ^ 0x0C11_C4B5);
    let k = ((rng.uniform01() * interior.len() as f64) as usize).min(interior.len() - 1);
    let uv = ctx
        .project_table_mm(obj_to_table_mm(&scene.table_pose_obj, interior[k]))?
        .context("operator click does not project into the image")?;
    Ok([uv[0].round() as f32, uv[1].round() as f32])
}

fn scene_meta(ctx: &Ctx, scene: &L1Scene, img: &Image<u8>) -> Result<L1SceneMeta> {
    Ok(L1SceneMeta {
        id: scene.id.clone(),
        split: scene.split,
        family: scene.family.clone(),
        image: format!("scenes/{}.png", scene.id),
        width: img.width() as u32,
        height: img.height() as u32,
        block_means: image_block_means(img),
        target: scene.target,
        text_prompt: scene.target.text_prompt().to_owned(),
        operator_click_px: operator_click(ctx, scene)?,
    })
}

/// Render every scene and teach image of the L1 study with configurable [`L1StudyOptions`]
/// into `out_dir` (`scenes/*.png`, `reference/*.png`) and write `scenes.json`, the truth-free
/// index the sidecar reads.
pub fn write_l1_scenes(out_dir: &Path, opts: L1StudyOptions) -> Result<L1ScenesIndex> {
    let ctx = Ctx::new()?;
    std::fs::create_dir_all(out_dir.join("scenes"))?;
    std::fs::create_dir_all(out_dir.join("reference"))?;
    let mut references = Vec::new();
    for target in [TargetKind::Kidney, TargetKind::Bracket] {
        let img = ctx.render(&reference_scene(target, opts.shading));
        let rel = format!("reference/{}.png", target.slug());
        save_gray_png(&out_dir.join(&rel), &img)?;
        references.push(L1ReferenceMeta {
            target,
            image: rel,
            text_prompt: target.text_prompt().to_owned(),
        });
    }
    let mut scenes = Vec::new();
    for scene in build_scenes_with_options(&ctx, opts)? {
        let img = ctx.render(&scene);
        let meta = scene_meta(&ctx, &scene, &img)?;
        save_gray_png(&out_dir.join(&meta.image), &img)?;
        scenes.push(meta);
    }
    let index = L1ScenesIndex {
        schema: L1_SCENES_SCHEMA.to_owned(),
        study: L1_STUDY_ID.to_owned(),
        fidelity: "synthetic_image".to_owned(),
        pixel_centre: "integer".to_owned(),
        references,
        scenes,
    };
    std::fs::write(
        out_dir.join("scenes.json"),
        format!("{}\n", serde_json::to_string_pretty(&index)?),
    )?;
    Ok(index)
}

// ---------------------------------------------------------------------------------------
// Manifest written by the sidecar
// ---------------------------------------------------------------------------------------

/// Provenance of one learned method, as recorded by the sidecar.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ManifestModel {
    /// Hugging Face repository id.
    pub repo_id: String,
    /// Exact commit hash of the weights repository.
    pub revision: String,
    /// Licence name as stated on the model card.
    pub license: String,
}

/// One learned method in the manifest.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ManifestMethod {
    /// `provider` string written into every prior file of this method.
    pub provider: String,
    /// Kind of operator input: `text`, `click`, `reference_image`, ...
    pub prompt_kind: String,
    /// Models that ran for this method (one, or two for a composite).
    pub models: Vec<ManifestModel>,
    /// Inference device.
    pub device: String,
}

/// One (scene, method) record in the manifest.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ManifestEntry {
    /// Scene identifier.
    pub scene_id: String,
    /// Method key.
    pub method: String,
    /// `ok` or `no_detection`.
    pub status: String,
    /// Prior file relative to the manifest directory (absent when nothing was detected).
    #[serde(default)]
    pub file: Option<String>,
    /// Fingerprint of the image the model saw.
    pub image_block_means: Vec<f32>,
    /// Model inference time (ms).
    pub wall_ms: f64,
    /// Point the method selected as "the part" (`[u, v]` px), if it produces one.
    #[serde(default)]
    pub selection_point_px: Option<[f32; 2]>,
}

/// Manifest of a frozen learned-prior set (`manifest.json`). Fields not needed by the
/// replay (library versions, prompts, hashes) are kept in the file and ignored here.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LearnedPriorManifest {
    /// Schema tag ([`L1_MANIFEST_SCHEMA`]).
    pub schema: String,
    /// Study identifier.
    pub study: String,
    /// Methods by key.
    pub methods: BTreeMap<String, ManifestMethod>,
    /// Entries.
    pub entries: Vec<ManifestEntry>,
}

impl LearnedPriorManifest {
    /// Load `manifest.json` from a prior directory.
    pub fn load(dir: &Path) -> Result<Self> {
        let path = dir.join("manifest.json");
        let text = std::fs::read_to_string(&path)
            .with_context(|| format!("failed to read {}", path.display()))?;
        let m: Self = serde_json::from_str(&text)
            .with_context(|| format!("invalid manifest {}", path.display()))?;
        if m.schema != L1_MANIFEST_SCHEMA {
            bail!("unexpected manifest schema `{}`", m.schema);
        }
        Ok(m)
    }
}

// ---------------------------------------------------------------------------------------
// Scoring
// ---------------------------------------------------------------------------------------

/// Outcome class of one acquisition.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AcquisitionStatus {
    /// Symmetric boundary RMS against the true part ≤ [`L1_FAILURE_RMS_MM`].
    Success,
    /// The contour lies on a distractor (RMS to that distractor's boundary ≤ threshold).
    WrongObject,
    /// The method returned nothing (no detection, or the extraction rejected the contour).
    NoObject,
    /// A contour was returned that is neither the part nor a distractor within threshold.
    GrossError,
}

/// Result of one method on one scene.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct L1SceneOutcome {
    /// Scene identifier.
    pub scene_id: String,
    /// Outcome class.
    pub status: AcquisitionStatus,
    /// Symmetric boundary RMS against the true part (mm), when a contour was returned.
    pub rms_mm: Option<f64>,
    /// 95th percentile of the symmetric boundary distances (mm), when a contour was returned.
    pub p95_mm: Option<f64>,
}

/// Aggregate of one method over a set of scenes.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct L1MethodSummary {
    /// Row key `<method>:<stage>`; stage is `native`, `alone` or `refined`.
    pub row: String,
    /// Where the proposal came from: `classical`, `simulated` or `learned`.
    pub prior_source: String,
    /// Kind of operator input the method needs: `none`, `reference_image`, `text`, `click`.
    pub prompt_kind: String,
    /// Number of scenes.
    pub n: usize,
    /// Number of failures (`n - successes`).
    pub failures: usize,
    /// Failures by class.
    pub wrong_object: usize,
    /// Failures by class.
    pub no_object: usize,
    /// Failures by class.
    pub gross_error: usize,
    /// Mean symmetric RMS over the successes (mm).
    pub rms_mean_mm: Option<f64>,
    /// Median symmetric RMS over the successes (mm).
    pub rms_median_mm: Option<f64>,
    /// Mean of the per-scene p95 distance over the successes (mm).
    pub p95_mean_mm: Option<f64>,
    /// Largest per-scene p95 distance over the successes (mm).
    pub p95_max_mm: Option<f64>,
    /// Mean model inference time recorded in the frozen files (ms); `None` for rows that
    /// are computed live (their wall time is printed by the CLI, not stored).
    pub model_wall_ms_mean: Option<f64>,
    /// Per-scene outcomes.
    pub scenes: Vec<L1SceneOutcome>,
    /// Mean live wall time of the Rust-side computation (ms). Not serialised: it differs
    /// between runs.
    #[serde(skip)]
    pub rust_wall_ms_mean: f64,
}

/// Where the point selected by a "find this part" method landed.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct L1SelectionSummary {
    /// Method key.
    pub method: String,
    /// Number of scenes.
    pub n: usize,
    /// Point inside the true part.
    pub on_part: usize,
    /// Point inside a distractor.
    pub on_distractor: usize,
    /// Point on the background.
    pub on_background: usize,
    /// No point returned.
    pub none: usize,
}

/// Full report of the L1 study over one scene subset.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct L1StudyReport {
    /// Study identifier.
    pub study: String,
    /// Evidence tier letter.
    pub tier: String,
    /// Split filter (`dev`, `heldout` or `all`).
    pub split: String,
    /// Declared failure threshold (mm).
    pub failure_rms_mm: f64,
    /// Scene identifiers evaluated.
    pub scene_ids: Vec<String>,
    /// Learned methods found in the manifest, with provenance.
    pub learned_methods: BTreeMap<String, ManifestMethod>,
    /// One row per method and stage.
    pub rows: Vec<L1MethodSummary>,
    /// Object-selection accuracy of methods that output a selection point.
    pub selection: Vec<L1SelectionSummary>,
}

fn point_segment_dist(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (abx, aby) = (b[0] - a[0], b[1] - a[1]);
    let len2 = abx * abx + aby * aby;
    let t = if len2 > 1e-18 {
        (((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p[0] - (a[0] + t * abx)).hypot(p[1] - (a[1] + t * aby))
}

struct Truth {
    target: PlanarShape,
    boundary_obj_mm: Vec<[f64; 2]>,
    distractors: Vec<(PlanarShape, [f64; 2])>,
    distractor_z_orders: Vec<i32>,
    pose: Pose2D,
}

impl Truth {
    fn of(scene: &L1Scene) -> Self {
        let distractor_z_orders = (0..scene.scene.distractors.len())
            .map(|i| scene.scene.distractor_style(i).z_order)
            .collect();
        Self {
            boundary_obj_mm: ordered_true_boundary_mm(&scene.scene.primary, 1.0),
            target: scene.scene.primary.clone(),
            distractors: scene.scene.distractors.clone(),
            distractor_z_orders,
            pose: scene.table_pose_obj,
        }
    }

    /// Classify a closed contour given on the assumed table plane (mm).
    fn score(&self, contour_table_mm: &Curve) -> (AcquisitionStatus, f64, f64) {
        let poly: Vec<[f64; 2]> = contour_table_mm
            .points()
            .iter()
            .map(|p| table_to_obj_mm(&self.pose, [f64::from(p.x), f64::from(p.y)]))
            .collect();
        let n = poly.len();
        // Contour resampled at <= 1 mm along its closed polyline.
        let mut samples = Vec::new();
        for i in 0..n {
            let (a, b) = (poly[i], poly[(i + 1) % n]);
            let len = (b[0] - a[0]).hypot(b[1] - a[1]);
            let k = (len.ceil() as usize).max(1);
            for s in 0..k {
                let t = s as f64 / k as f64;
                samples.push([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]);
            }
        }
        // Forward: contour -> true boundary. Reverse: true boundary -> contour polyline.
        let mut d: Vec<f64> = samples
            .iter()
            .map(|p| self.target.sdf_mm(*p).abs())
            .collect();
        for q in &self.boundary_obj_mm {
            let mut best = f64::INFINITY;
            for i in 0..n {
                best = best.min(point_segment_dist(*q, poly[i], poly[(i + 1) % n]));
            }
            d.push(best);
        }
        let rms = (d.iter().map(|v| v * v).sum::<f64>() / d.len().max(1) as f64).sqrt();
        d.sort_by(f64::total_cmp);
        let p95 = d[((d.len() as f64 * 0.95) as usize).min(d.len() - 1)];
        if rms <= L1_FAILURE_RMS_MM {
            return (AcquisitionStatus::Success, rms, p95);
        }
        for (shape, off) in &self.distractors {
            let fwd = (samples
                .iter()
                .map(|p| shape.sdf_mm([p[0] - off[0], p[1] - off[1]]).powi(2))
                .sum::<f64>()
                / samples.len().max(1) as f64)
                .sqrt();
            if fwd <= L1_FAILURE_RMS_MM {
                return (AcquisitionStatus::WrongObject, rms, p95);
            }
        }
        (AcquisitionStatus::GrossError, rms, p95)
    }

    /// Classify where a selected pixel landed (uses the true camera; harness only).
    fn locate_px(&self, ctx: &Ctx, uv: [f32; 2]) -> Result<&'static str> {
        let project = |shape: &PlanarShape, off: [f64; 2]| -> Result<Vec<[f64; 2]>> {
            let mut out = Vec::new();
            for p in ordered_true_boundary_mm(shape, 1.0) {
                let pt = obj_to_table_mm(&self.pose, [p[0] + off[0], p[1] + off[1]]);
                if let Some(q) = ctx.project_table_mm(pt)? {
                    out.push(q);
                }
            }
            Ok(out)
        };
        let inside = |poly: &[[f64; 2]]| -> bool {
            let (x, y) = (f64::from(uv[0]), f64::from(uv[1]));
            let mut c = false;
            let n = poly.len();
            for i in 0..n {
                let (a, b) = (poly[i], poly[(i + 1) % n]);
                if ((a[1] > y) != (b[1] > y))
                    && (x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1] + 1e-12) + a[0])
                {
                    c = !c;
                }
            }
            c
        };
        for (idx, (shape, off)) in self.distractors.iter().enumerate() {
            if self.distractor_z_orders[idx] > 0 && inside(&project(shape, *off)?) {
                return Ok("distractor");
            }
        }
        if inside(&project(&self.target, [0.0, 0.0])?) {
            return Ok("part");
        }
        for (idx, (shape, off)) in self.distractors.iter().enumerate() {
            if self.distractor_z_orders[idx] <= 0 && inside(&project(shape, *off)?) {
                return Ok("distractor");
            }
        }
        Ok("background")
    }
}

#[derive(Default)]
struct RowAcc {
    prior_source: String,
    prompt_kind: String,
    scenes: Vec<L1SceneOutcome>,
    model_ms: Vec<f64>,
    rust_ms: Vec<f64>,
}

impl RowAcc {
    fn push(&mut self, scene_id: &str, truth: &Truth, contour: Result<Curve>, rust_ms: f64) {
        let (status, rms, p95) = match contour {
            Ok(c) if c.points().len() >= 3 => {
                let (s, r, p) = truth.score(&c);
                (s, Some(r), Some(p))
            }
            _ => (AcquisitionStatus::NoObject, None, None),
        };
        self.scenes.push(L1SceneOutcome {
            scene_id: scene_id.to_owned(),
            status,
            rms_mm: rms,
            p95_mm: p95,
        });
        self.rust_ms.push(rust_ms);
    }

    fn summary(self, row: &str) -> L1MethodSummary {
        let count = |s: AcquisitionStatus| self.scenes.iter().filter(|o| o.status == s).count();
        let ok: Vec<&L1SceneOutcome> = self
            .scenes
            .iter()
            .filter(|o| o.status == AcquisitionStatus::Success)
            .collect();
        let mean = |v: &[f64]| (!v.is_empty()).then(|| v.iter().sum::<f64>() / v.len() as f64);
        let mut rms: Vec<f64> = ok.iter().filter_map(|o| o.rms_mm).collect();
        rms.sort_by(f64::total_cmp);
        let p95: Vec<f64> = ok.iter().filter_map(|o| o.p95_mm).collect();
        let n = self.scenes.len();
        L1MethodSummary {
            row: row.to_owned(),
            prior_source: self.prior_source,
            prompt_kind: self.prompt_kind,
            n,
            failures: n - ok.len(),
            wrong_object: count(AcquisitionStatus::WrongObject),
            no_object: count(AcquisitionStatus::NoObject),
            gross_error: count(AcquisitionStatus::GrossError),
            rms_mean_mm: mean(&rms),
            rms_median_mm: (!rms.is_empty()).then(|| rms[rms.len() / 2]),
            p95_mean_mm: mean(&p95),
            p95_max_mm: p95.iter().copied().reduce(f64::max),
            model_wall_ms_mean: mean(&self.model_ms),
            rust_wall_ms_mean: mean(&self.rust_ms).unwrap_or(0.0),
            scenes: self.scenes,
        }
    }
}

struct Rows {
    order: Vec<String>,
    acc: BTreeMap<String, RowAcc>,
}

impl Rows {
    fn row(&mut self, key: &str, prior_source: &str, prompt_kind: &str) -> &mut RowAcc {
        if !self.acc.contains_key(key) {
            self.order.push(key.to_owned());
        }
        self.acc.entry(key.to_owned()).or_insert_with(|| RowAcc {
            prior_source: prior_source.to_owned(),
            prompt_kind: prompt_kind.to_owned(),
            ..RowAcc::default()
        })
    }
}

fn timed<T>(f: impl FnOnce() -> T) -> (T, f64) {
    let t0 = Instant::now();
    let out = f();
    (out, t0.elapsed().as_secs_f64() * 1000.0)
}

/// Evaluate every acquisition method of the L1 study under [`L1StudyOptions`]
/// ([`L1StudyOptions::default`]: `Shading::Flat`, the recorded study).
pub fn run_l1_study(
    priors_dir: Option<&Path>,
    split: Option<StudySplit>,
    opts: L1StudyOptions,
) -> Result<L1StudyReport> {
    let ctx = Ctx::new()?;
    let assumed = ctx.cell.assumed_calibration();
    let manifest = priors_dir.map(LearnedPriorManifest::load).transpose()?;
    let hybrid_cfg = HybridPriorConfig::default();

    let mut selectors = BTreeMap::new();
    let mut glare_selectors = BTreeMap::new();
    let mut outline_matchers = BTreeMap::new();
    for target in [TargetKind::Kidney, TargetKind::Bracket] {
        let teach_img = ctx.render(&reference_scene(target, opts.shading));
        selectors.insert(
            target,
            ShapeSelectOtsuProvider::teach(&teach_img, Some(FlattenConfig::default()))?,
        );
        if opts.include_q1a {
            let mut glare_sel =
                ShapeSelectOtsuProvider::teach(&teach_img, Some(FlattenConfig::default()))?;
            glare_sel.glare_suppress = Some(GlareSuppressConfig::default());
            glare_selectors.insert(target, glare_sel);
            outline_matchers.insert(
                target,
                OutlineMatchPriorProvider::teach(
                    &teach_img,
                    Some(FlattenConfig::default()),
                    Some(225),
                )?,
            );
        }
    }

    let scenes: Vec<L1Scene> = build_scenes_with_options(&ctx, opts)?
        .into_iter()
        .filter(|s| split.is_none_or(|sp| s.split == sp))
        .collect();
    let mut rows = Rows {
        order: Vec::new(),
        acc: BTreeMap::new(),
    };
    let mut selection: BTreeMap<String, L1SelectionSummary> = BTreeMap::new();

    for scene in &scenes {
        let img = ctx.render(scene);
        let truth = Truth::of(scene);
        let click = operator_click(&ctx, scene)?;
        let id = scene.id.as_str();

        let alone = |prior: &PriorProposal| -> Result<Curve> {
            Ok(
                lift_coarse_prior_only(&img, assumed, &ctx.assumed_ext_cam, prior, OFFSET_MM)
                    .map(|o| o.refined_table_mm)?,
            )
        };
        let refined = |prior: &PriorProposal| -> Result<Curve> {
            Ok(extract_contour_from_prior(
                &img,
                assumed,
                &ctx.assumed_ext_cam,
                prior,
                OFFSET_MM,
                &hybrid_cfg,
            )
            .map(|o| o.refined_table_mm)?)
        };
        // Push the `alone` and `refined` rows of one proposal (or of its absence).
        let push_pair = |rows: &mut Rows,
                         key: &str,
                         source: &str,
                         prompt_kind: &str,
                         prior: Option<&PriorProposal>,
                         propose_ms: f64,
                         model_ms: Option<f64>| {
            for (stage, f) in [
                ("alone", &alone as &dyn Fn(&PriorProposal) -> Result<Curve>),
                ("refined", &refined),
            ] {
                let (contour, ms) = match prior {
                    Some(p) => timed(|| f(p)),
                    None => (Err(anyhow::anyhow!("no proposal")), 0.0),
                };
                let acc = rows.row(&format!("{key}:{stage}"), source, prompt_kind);
                acc.push(id, &truth, contour, propose_ms + ms);
                if let Some(m) = model_ms {
                    acc.model_ms.push(m);
                }
            }
        };

        // 1) Existing classical baseline: largest thresholded component, native refinement.
        let (native, ms) = timed(|| {
            extract_unknown_contour(
                &img,
                assumed,
                &ctx.assumed_ext_cam,
                None,
                OFFSET_MM,
                &ContourExtractConfig::default(),
            )
            .map(|e| e.refined_table_mm)
            .map_err(anyhow::Error::from)
        });
        rows.row("classical_otsu_largest:native", "classical", "none")
            .push(id, &truth, native, ms);

        // 2) Strongest cheap classical alternative: shape-prior component selection.
        let (p, ms) = timed(|| selectors[&scene.target].propose(&img, &TaskPrompt::default()));
        push_pair(
            &mut rows,
            "classical_flat_shape_select",
            "classical",
            "reference_image",
            p.as_ref().ok(),
            ms,
            None,
        );

        // 3) Classical with the same operator click the click-prompted models get.
        let strict = ClassicalOtsuProvider {
            strict_hint: true,
            flatten: Some(FlattenConfig::default()),
            ..ClassicalOtsuProvider::default()
        };
        let click_prompt = |uv: [f32; 2]| TaskPrompt {
            reference_hint_px: Some(uv),
            ..TaskPrompt::default()
        };
        let (p, ms) = timed(|| strict.propose(&img, &click_prompt(click)));
        push_pair(
            &mut rows,
            "classical_flat_click",
            "classical",
            "click",
            p.as_ref().ok(),
            ms,
            None,
        );

        if opts.include_q1a {
            let glare_click = ClassicalOtsuProvider {
                strict_hint: true,
                flatten: Some(FlattenConfig::default()),
                glare_suppress: Some(GlareSuppressConfig::default()),
                ..ClassicalOtsuProvider::default()
            };
            let (p, ms) = timed(|| glare_click.propose(&img, &click_prompt(click)));
            push_pair(
                &mut rows,
                "classical_glare_mask_click",
                "classical",
                "click",
                p.as_ref().ok(),
                ms,
                None,
            );

            let (p, ms) =
                timed(|| glare_selectors[&scene.target].propose(&img, &TaskPrompt::default()));
            push_pair(
                &mut rows,
                "classical_glare_mask_shape_select",
                "classical",
                "reference_image",
                p.as_ref().ok(),
                ms,
                None,
            );

            let (p, ms) =
                timed(|| outline_matchers[&scene.target].propose(&img, &TaskPrompt::default()));
            push_pair(
                &mut rows,
                "classical_outline_match",
                "classical",
                "reference_image",
                p.as_ref().ok(),
                ms,
                None,
            );
        }

        // 4) Simulated prior (derived from truth and perturbed; reference only).
        let mut base_px = Vec::new();
        let ordered = ordered_true_boundary_mm(&scene.scene.primary, 1.0);
        let stride = (ordered.len() / 96).max(1);
        for p in ordered.iter().step_by(stride) {
            if let Some(uv) = ctx.project_table_mm(obj_to_table_mm(&scene.table_pose_obj, *p))? {
                base_px.push([uv[0] as f32, uv[1] as f32]);
            }
        }
        let sim = PerturbedMaskPriorProvider::new(base_px, true, scene.seed ^ 0xA5A5_1234)
            .propose(&img, &TaskPrompt::default());
        push_pair(
            &mut rows,
            "truth_perturbed_sim",
            "simulated",
            "none (truth-derived)",
            sim.as_ref().ok(),
            0.0,
            None,
        );

        // 5) Learned methods replayed from frozen files.
        if let (Some(m), Some(dir)) = (&manifest, priors_dir) {
            for (method, info) in &m.methods {
                let entry = m
                    .entries
                    .iter()
                    .find(|e| e.scene_id == scene.id && &e.method == method)
                    .with_context(|| format!("manifest has no entry for {method} on {id}"))?;
                let fingerprint = image_block_means(&img);
                let max_diff = fingerprint
                    .iter()
                    .zip(&entry.image_block_means)
                    .map(|(a, b)| (a - b).abs())
                    .fold(0.0_f32, f32::max);
                if fingerprint.len() != entry.image_block_means.len() || max_diff > 0.05 {
                    bail!(
                        "frozen prior {method}/{id} was made from a different image \
                         (fingerprint differs by {max_diff} DN)"
                    );
                }
                let prior = match (&entry.file, entry.status.as_str()) {
                    (Some(file), "ok") => {
                        let prior = JsonFilePriorProvider::from_path(dir.join(file))?
                            .propose(&img, &TaskPrompt::default())?;
                        if prior.provider != info.provider {
                            bail!(
                                "{file}: provider `{}` does not match manifest `{}`",
                                prior.provider,
                                info.provider
                            );
                        }
                        Some(prior)
                    }
                    (None, "no_detection") => None,
                    (file, status) => bail!("{method}/{id}: bad status `{status}` / file {file:?}"),
                };
                push_pair(
                    &mut rows,
                    method,
                    "learned",
                    &info.prompt_kind,
                    prior.as_ref(),
                    0.0,
                    Some(entry.wall_ms),
                );

                if method_outputs_selection(m, method) && info.models.len() == 1 {
                    let sel =
                        selection
                            .entry(method.clone())
                            .or_insert_with(|| L1SelectionSummary {
                                method: method.clone(),
                                n: 0,
                                on_part: 0,
                                on_distractor: 0,
                                on_background: 0,
                                none: 0,
                            });
                    sel.n += 1;
                    let key = format!("{method}+otsu_component");
                    match entry.selection_point_px {
                        Some(uv) => {
                            match truth.locate_px(&ctx, uv)? {
                                "part" => sel.on_part += 1,
                                "distractor" => sel.on_distractor += 1,
                                _ => sel.on_background += 1,
                            }
                            let (p, ms) = timed(|| strict.propose(&img, &click_prompt(uv)));
                            push_pair(
                                &mut rows,
                                &key,
                                "learned selection + classical segmentation",
                                &info.prompt_kind,
                                p.as_ref().ok(),
                                ms,
                                Some(entry.wall_ms),
                            );
                        }
                        None => {
                            sel.none += 1;
                            push_pair(
                                &mut rows,
                                &key,
                                "learned selection + classical segmentation",
                                &info.prompt_kind,
                                None,
                                0.0,
                                Some(entry.wall_ms),
                            );
                        }
                    }
                }
            }
        }
    }

    let Rows { order, mut acc } = rows;
    let rows = order
        .iter()
        .map(|k| acc.remove(k).expect("row exists").summary(k))
        .collect();
    Ok(L1StudyReport {
        study: L1_STUDY_ID.to_owned(),
        tier: "B".to_owned(),
        split: split.map_or("all", StudySplit::slug).to_owned(),
        failure_rms_mm: L1_FAILURE_RMS_MM,
        scene_ids: scenes.iter().map(|s| s.id.clone()).collect(),
        learned_methods: manifest.map(|m| m.methods).unwrap_or_default(),
        rows,
        selection: selection.into_values().collect(),
    })
}

fn method_outputs_selection(m: &LearnedPriorManifest, method: &str) -> bool {
    m.entries
        .iter()
        .any(|e| e.method == method && e.selection_point_px.is_some())
}

/// Format the report as a Markdown table (failures with numerator / denominator).
#[must_use]
pub fn format_l1_markdown(r: &L1StudyReport) -> String {
    let f = |v: Option<f64>| v.map_or_else(|| "—".to_owned(), |x| format!("{x:.3}"));
    let mut s = format!(
        "L1 clutter/texture acquisition — tier {} (synthetic image), split `{}`, N = {} scenes, \
         failure = symmetric boundary RMS > {:.1} mm\n\n",
        r.tier,
        r.split,
        r.scene_ids.len(),
        r.failure_rms_mm
    );
    s.push_str(
        "| Method : stage | Prior source | Operator input | Failures | wrong / none / gross | \
         RMS mean (mm) | RMS median (mm) | p95 mean (mm) | p95 max (mm) | Model ms | Rust ms |\n\
         |---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|\n",
    );
    for row in &r.rows {
        s.push_str(&format!(
            "| `{}` | {} | {} | {}/{} | {} / {} / {} | {} | {} | {} | {} | {} | {:.1} |\n",
            row.row,
            row.prior_source,
            row.prompt_kind,
            row.failures,
            row.n,
            row.wrong_object,
            row.no_object,
            row.gross_error,
            f(row.rms_mean_mm),
            f(row.rms_median_mm),
            f(row.p95_mean_mm),
            f(row.p95_max_mm),
            row.model_wall_ms_mean
                .map_or_else(|| "—".to_owned(), |x| format!("{x:.0}")),
            row.rust_wall_ms_mean,
        ));
    }
    if !r.selection.is_empty() {
        s.push_str(
            "\nObject selection (where the method's selected point landed)\n\n\
             | Method | On part | On distractor | On background | None |\n|---|---:|---:|---:|---:|\n",
        );
        for sel in &r.selection {
            s.push_str(&format!(
                "| `{}` | {}/{} | {} | {} | {} |\n",
                sel.method, sel.on_part, sel.n, sel.on_distractor, sel.on_background, sel.none
            ));
        }
    }
    s
}

/// Accuracy tolerance of the L1 gate: on the scenes where both methods succeed, the
/// learned method's mean refined RMS may exceed the classical comparator's by at most
/// this much (mm).
pub const L1_GATE_RMS_TOLERANCE_MM: f64 = 0.02;

/// Outcome of the pre-registered L1 gate for one learned `:refined` row.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct L1GateOutcome {
    /// Learned row (`<method>:refined`).
    pub row: String,
    /// Classical comparator row with the same kind of operator input.
    pub comparator: String,
    /// Scenes.
    pub n: usize,
    /// Failures of the learned row.
    pub failures: usize,
    /// Failures of the comparator.
    pub comparator_failures: usize,
    /// Scenes the learned row acquires and the comparator does not.
    pub learned_only_successes: usize,
    /// Scenes the comparator acquires and the learned row does not.
    pub comparator_only_successes: usize,
    /// Scenes both acquire.
    pub common_successes: usize,
    /// Mean refined RMS of the learned row on the common successes (mm).
    pub rms_mean_common_mm: Option<f64>,
    /// Mean refined RMS of the comparator on the common successes (mm).
    pub comparator_rms_mean_common_mm: Option<f64>,
    /// Condition (a): strictly fewer failures than the comparator.
    pub lower_failure_rate: bool,
    /// Condition (b): accuracy not degraded beyond [`L1_GATE_RMS_TOLERANCE_MM`].
    pub accuracy_not_degraded: bool,
    /// Gate result: (a) and (b).
    pub pass: bool,
    /// Exact two-sided binomial sign-test p-value on discordant pairs (learned-only vs comparator-only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sign_test_p_value: Option<f64>,
    /// Wilson 95% confidence interval for the learned failure rate.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub failure_rate_wilson_95: Option<[f64; 2]>,
}

fn evaluate_l1_gate_with_selector<F>(
    report: &L1StudyReport,
    pick_comparator: F,
) -> Vec<L1GateOutcome>
where
    F: for<'a> Fn(&'a L1StudyReport, &'a L1MethodSummary) -> Option<&'a L1MethodSummary>,
{
    let mut out = Vec::new();
    for row in &report.rows {
        if !row.row.ends_with(":refined") || !row.prior_source.starts_with("learned") {
            continue;
        }
        let Some(cmp) = pick_comparator(report, row) else {
            continue;
        };
        let ok = |o: &L1SceneOutcome| o.status == AcquisitionStatus::Success;
        let (mut both, mut l_only, mut c_only) = (Vec::new(), 0usize, 0usize);
        for (a, b) in row.scenes.iter().zip(&cmp.scenes) {
            debug_assert_eq!(a.scene_id, b.scene_id);
            match (ok(a), ok(b)) {
                (true, true) => both.push((a.rms_mm.unwrap_or(0.0), b.rms_mm.unwrap_or(0.0))),
                (true, false) => l_only += 1,
                (false, true) => c_only += 1,
                (false, false) => {}
            }
        }
        let mean = |f: fn(&(f64, f64)) -> f64| {
            (!both.is_empty()).then(|| both.iter().map(f).sum::<f64>() / both.len() as f64)
        };
        let (m_l, m_c) = (mean(|p| p.0), mean(|p| p.1));
        let lower = row.failures < cmp.failures;
        let accurate = match (m_l, m_c) {
            (Some(l), Some(c)) => l <= c + L1_GATE_RMS_TOLERANCE_MM,
            _ => false,
        };
        let p_val = exact_sign_test_p_value(l_only, l_only + c_only);
        let [w_lo, w_hi] = wilson_interval_95(row.failures, row.n);
        out.push(L1GateOutcome {
            row: row.row.clone(),
            comparator: cmp.row.clone(),
            n: row.n,
            failures: row.failures,
            comparator_failures: cmp.failures,
            learned_only_successes: l_only,
            comparator_only_successes: c_only,
            common_successes: both.len(),
            rms_mean_common_mm: m_l,
            comparator_rms_mean_common_mm: m_c,
            lower_failure_rate: lower,
            accuracy_not_degraded: accurate,
            pass: lower && accurate,
            sign_test_p_value: Some(p_val),
            failure_rate_wilson_95: Some([w_lo, w_hi]),
        });
    }
    out
}

/// Evaluate the L1 gate on a report (intended for the held-out split).
///
/// For every learned `:refined` row the comparator is the strongest classical row that
/// receives the same kind of operator input: `classical_flat_click:refined` for
/// click-prompted methods and `classical_flat_shape_select:refined` for methods taught
/// once per part (a reference image or a text phrase). The gate passes when the learned
/// row (a) fails on strictly fewer scenes and (b) has a mean refined RMS on the scenes
/// both acquire that is at most [`L1_GATE_RMS_TOLERANCE_MM`] above the comparator's.
#[must_use]
pub fn l1_gate(report: &L1StudyReport) -> Vec<L1GateOutcome> {
    evaluate_l1_gate_with_selector(report, |rep, row| {
        let comparator_key = if row.prompt_kind == "click" {
            "classical_flat_click:refined"
        } else {
            "classical_flat_shape_select:refined"
        };
        rep.rows.iter().find(|r| r.row == comparator_key)
    })
}

/// Evaluate the M2 gate comparing every learned `:refined` row against the **strongest**
/// available classical `:refined` row with matching operator input (`click` vs
/// `reference_image`/`text`), including any Q1a classical glare remedies when present.
#[must_use]
pub fn l1_gate_best_classical(report: &L1StudyReport) -> Vec<L1GateOutcome> {
    evaluate_l1_gate_with_selector(report, |rep, row| {
        let wants_click = row.prompt_kind == "click";
        rep.rows
            .iter()
            .filter(|r| {
                r.prior_source == "classical"
                    && r.row.ends_with(":refined")
                    && ((wants_click && r.prompt_kind == "click")
                        || (!wants_click && r.prompt_kind == "reference_image"))
            })
            .min_by_key(|r| {
                (
                    r.failures,
                    r.rms_mean_mm.map_or(u64::MAX, |v| (v * 1e6) as u64),
                )
            })
    })
}

/// Format gate outcomes as a Markdown table.
#[must_use]
pub fn format_l1_gate_markdown(gate: &[L1GateOutcome]) -> String {
    let f = |v: Option<f64>| v.map_or_else(|| "—".to_owned(), |x| format!("{x:.3}"));
    let mut s = String::from(
        "| Learned row | Comparator | Failures | Comparator failures | Learned-only / comparator-only \
         successes | RMS on common (mm) | Comparator RMS on common (mm) | Sign p | (a) fewer failures | \
         (b) accuracy kept | Gate |\n|---|---|---:|---:|---:|---:|---:|---:|---|---|---|\n",
    );
    for g in gate {
        s.push_str(&format!(
            "| `{}` | `{}` | {}/{} | {}/{} | {} / {} | {} (n={}) | {} | {} | {} | {} | **{}** |\n",
            g.row,
            g.comparator,
            g.failures,
            g.n,
            g.comparator_failures,
            g.n,
            g.learned_only_successes,
            g.comparator_only_successes,
            f(g.rms_mean_common_mm),
            g.common_successes,
            f(g.comparator_rms_mean_common_mm),
            g.sign_test_p_value
                .map_or_else(|| "—".to_owned(), |p| format!("{p:.4}")),
            if g.lower_failure_rate { "yes" } else { "no" },
            if g.accuracy_not_degraded { "yes" } else { "no" },
            if g.pass { "pass" } else { "fail" },
        ));
    }
    s
}

// ---------------------------------------------------------------------------------------
// Single-scene inspection, live proposal scoring, and closed-loop handoff (Vision Lab)
// ---------------------------------------------------------------------------------------

/// Scene summary entry inside [`L1StudyCatalog`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct L1SceneCatalogEntry {
    /// Scene identifier (`e2_clutter`, `l1_clutter_00`, ...).
    pub id: String,
    /// Split (`dev` or `heldout`).
    pub split: StudySplit,
    /// Scene family (`e2`, `clutter`, `low_contrast`, `glare`, `overlap`).
    pub family: String,
    /// Target workpiece class.
    pub target: TargetKind,
    /// Fixed operator text phrase for the target class.
    pub text_prompt: String,
    /// Simulated operator click `[u, v]` inside the target part.
    pub operator_click_px: [f32; 2],
    /// Deterministic scene seed.
    pub seed: u64,
}

/// Compact summary row from a study's `results.json` for display in Studio Vision Lab.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct L1StudySummaryRow {
    /// Row key `<method>:<stage>`.
    pub row: String,
    /// Prior source (`classical`, `simulated`, `learned`).
    pub prior_source: String,
    /// Operator input kind.
    pub prompt_kind: String,
    /// Evaluated scene count.
    pub n: usize,
    /// Failure count.
    pub failures: usize,
    /// Wrong-object failures.
    pub wrong_object: usize,
    /// No-object failures.
    pub no_object: usize,
    /// Gross-error failures.
    pub gross_error: usize,
    /// Mean symmetric RMS on successes (mm).
    pub rms_mean_mm: Option<f64>,
    /// Mean p95 distance on successes (mm).
    pub p95_mean_mm: Option<f64>,
    /// Mean model inference time (ms).
    pub model_wall_ms_mean: Option<f64>,
}

/// Study catalog metadata + optional precomputed summary/gate tables for Studio Vision Lab.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct L1StudyCatalog {
    /// Study identifier (`l1_clutter_lit` or `l1_clutter`).
    pub study_id: String,
    /// Human-readable title.
    pub label: String,
    /// Tier B shading model (`flat` or `lit`).
    pub shading: Shading,
    /// Whether `Q1a` glare remedies are included.
    pub include_q1a: bool,
    /// Whether `Q1b` touching/overlapping scenes are included.
    pub include_overlap: bool,
    /// Total scene count.
    pub scene_count: usize,
    /// Scene catalog entries.
    pub scenes: Vec<L1SceneCatalogEntry>,
    /// Learned method metadata from `manifest.json`.
    pub learned_methods: BTreeMap<String, ManifestMethod>,
    /// Optional summary rows loaded from `results.json`.
    pub summary_rows: Vec<L1StudySummaryRow>,
    /// Optional gate rows loaded from `gate_heldout.json`.
    pub gate_outcomes: Vec<L1GateOutcome>,
}

/// One method's acquisition proposal, refined subpixel contour, and truth-side metrics.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct L1MethodInspection {
    /// Method identifier (`classical_outline_match`, `sam2_click`, `sam3_text`, ...).
    pub method: String,
    /// Prior source (`classical`, `learned`, `learned_live`, ...).
    pub prior_source: String,
    /// Whether this entry came from a learned neural model.
    pub is_learned: bool,
    /// Operator input (`none`, `click`, `text`, `reference_image`).
    pub operator_input: String,
    /// Model or algorithm version string.
    pub model_version: String,
    /// Licence identifier.
    pub license: String,
    /// Acquisition outcome (`success`, `wrong_object`, `no_object`, `gross_error`).
    pub status: AcquisitionStatus,
    /// Symmetric boundary RMS against ground truth (mm).
    pub rms_mm: Option<f64>,
    /// 95th percentile boundary error (mm).
    pub p95_mm: Option<f64>,
    /// Model inference wall time (ms), if applicable.
    pub model_wall_ms: Option<f64>,
    /// Rust refinement wall time (ms).
    pub rust_wall_ms: f64,
    /// Optional point selected by one-shot selectors (e.g. DINOv3).
    pub selected_point_px: Option<[f32; 2]>,
    /// Raw coarse pixel polygon prior to classical refinement.
    pub coarse_boundary_px: Vec<[f32; 2]>,
    /// Subpixel refined metric contour projected back to external camera pixels.
    pub refined_boundary_px: Vec<[f32; 2]>,
    /// Raw proposal ready for closed-loop handoff via [`ExternalPriorMode::InlinePrior`](vg_eval::ExternalPriorMode::InlinePrior).
    pub proposal: Option<PriorProposal>,
}

/// Complete single-scene inspection payload (image + truth boundary + all method rows).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L1SceneInspection {
    /// Study identifier.
    pub study_id: String,
    /// Scene identifier.
    pub scene_id: String,
    /// Split (`dev` or `heldout`).
    pub split: StudySplit,
    /// Scene family.
    pub family: String,
    /// Target workpiece class.
    pub target: TargetKind,
    /// Operator text prompt.
    pub text_prompt: String,
    /// Simulated operator click `[u, v]` (px).
    pub operator_click_px: [f32; 2],
    /// Image width (px).
    pub width: u32,
    /// Image height (px).
    pub height: u32,
    /// Rendered grayscale image (encoded to PNG by `vg-server`).
    #[serde(skip)]
    pub image: Image<u8>,
    /// Ground-truth part outer boundary in external camera pixels (display/eval only).
    pub true_boundary_px: Vec<[f32; 2]>,
    /// Evaluated classical and learned methods on this scene.
    pub methods: Vec<L1MethodInspection>,
}

fn find_l1_scene(ctx: &Ctx, opts: L1StudyOptions, scene_id: &str) -> Result<L1Scene> {
    build_scenes_with_options(ctx, opts)?
        .into_iter()
        .find(|s| s.id == scene_id)
        .with_context(|| format!("unknown L1 scene `{scene_id}`"))
}

fn project_curve_to_assumed_px(ctx: &Ctx, curve_table_mm: &Curve) -> Result<Vec<[f32; 2]>> {
    let assumed = ctx.cell.assumed_calibration();
    let cam = CalibrationBridge::to_calib_camera(&assumed.external_camera()?.params)?;
    let cam_se3_table = ctx.assumed_ext_cam.inverse() * assumed.world_se3_table()?;
    let mut out = Vec::with_capacity(curve_table_mm.points().len());
    for p in curve_table_mm.points() {
        let p_cam =
            cam_se3_table * Point3::new(mm_to_m(f64::from(p.x)), mm_to_m(f64::from(p.y)), 0.0);
        if let Some(uv) = cam.project_point(&p_cam) {
            out.push([uv.x as f32, uv.y as f32]);
        }
    }
    Ok(out)
}

#[allow(clippy::too_many_arguments)]
fn inspect_from_proposal(
    ctx: &Ctx,
    img: &Image<u8>,
    truth: &Truth,
    method: &str,
    prior_source: &str,
    is_learned: bool,
    operator_input: &str,
    default_version: &str,
    default_license: &str,
    model_wall_ms: Option<f64>,
    selected_point_px: Option<[f32; 2]>,
    propose_ms: f64,
    proposal: Option<PriorProposal>,
) -> Result<L1MethodInspection> {
    let assumed = ctx.cell.assumed_calibration();
    let hybrid_cfg = HybridPriorConfig::default();
    match proposal {
        Some(prior) => {
            let (refined_res, refine_ms) = timed(|| {
                extract_contour_from_prior(
                    img,
                    assumed,
                    &ctx.assumed_ext_cam,
                    &prior,
                    OFFSET_MM,
                    &hybrid_cfg,
                )
            });
            let model_version = prior.model_version.clone();
            let license = prior.license.clone();
            let coarse_boundary_px = prior.boundary_px.clone();
            match refined_res {
                Ok(out) if out.refined_table_mm.points().len() >= 3 => {
                    let (status, rms, p95) = truth.score(&out.refined_table_mm);
                    let refined_boundary_px =
                        project_curve_to_assumed_px(ctx, &out.refined_table_mm)?;
                    Ok(L1MethodInspection {
                        method: method.to_owned(),
                        prior_source: prior_source.to_owned(),
                        is_learned,
                        operator_input: operator_input.to_owned(),
                        model_version,
                        license,
                        status,
                        rms_mm: Some(rms),
                        p95_mm: Some(p95),
                        model_wall_ms,
                        rust_wall_ms: propose_ms + refine_ms,
                        selected_point_px,
                        coarse_boundary_px,
                        refined_boundary_px,
                        proposal: Some(prior),
                    })
                }
                _ => Ok(L1MethodInspection {
                    method: method.to_owned(),
                    prior_source: prior_source.to_owned(),
                    is_learned,
                    operator_input: operator_input.to_owned(),
                    model_version,
                    license,
                    status: AcquisitionStatus::NoObject,
                    rms_mm: None,
                    p95_mm: None,
                    model_wall_ms,
                    rust_wall_ms: propose_ms + refine_ms,
                    selected_point_px,
                    coarse_boundary_px,
                    refined_boundary_px: Vec::new(),
                    proposal: Some(prior),
                }),
            }
        }
        None => Ok(L1MethodInspection {
            method: method.to_owned(),
            prior_source: prior_source.to_owned(),
            is_learned,
            operator_input: operator_input.to_owned(),
            model_version: default_version.to_owned(),
            license: default_license.to_owned(),
            status: AcquisitionStatus::NoObject,
            rms_mm: None,
            p95_mm: None,
            model_wall_ms,
            rust_wall_ms: propose_ms,
            selected_point_px,
            coarse_boundary_px: Vec::new(),
            refined_boundary_px: Vec::new(),
            proposal: None,
        }),
    }
}

/// Build the Studio Vision Lab catalog for a committed learned-prior study directory.
pub fn l1_study_catalog(
    study_id: &str,
    label: &str,
    priors_dir: &Path,
    opts: L1StudyOptions,
) -> Result<L1StudyCatalog> {
    let ctx = Ctx::new()?;
    let scenes_raw = build_scenes_with_options(&ctx, opts)?;
    let mut scenes = Vec::with_capacity(scenes_raw.len());
    for s in &scenes_raw {
        let click = operator_click(&ctx, s)?;
        scenes.push(L1SceneCatalogEntry {
            id: s.id.clone(),
            split: s.split,
            family: s.family.clone(),
            target: s.target,
            text_prompt: s.target.text_prompt().to_owned(),
            operator_click_px: click,
            seed: s.seed,
        });
    }
    let manifest = LearnedPriorManifest::load(priors_dir)?;

    let results_path = priors_dir.join("results.json");
    let summary_rows = if results_path.is_file() {
        let text = std::fs::read_to_string(&results_path)?;
        let report: L1StudyReport = serde_json::from_str(&text)?;
        report
            .rows
            .into_iter()
            .map(|r| L1StudySummaryRow {
                row: r.row,
                prior_source: r.prior_source,
                prompt_kind: r.prompt_kind,
                n: r.n,
                failures: r.failures,
                wrong_object: r.wrong_object,
                no_object: r.no_object,
                gross_error: r.gross_error,
                rms_mean_mm: r.rms_mean_mm,
                p95_mean_mm: r.p95_mean_mm,
                model_wall_ms_mean: r.model_wall_ms_mean,
            })
            .collect()
    } else {
        Vec::new()
    };

    let gate_path = priors_dir.join("gate_heldout.json");
    let gate_outcomes = if gate_path.is_file() {
        let text = std::fs::read_to_string(&gate_path)?;
        serde_json::from_str(&text)?
    } else {
        Vec::new()
    };

    Ok(L1StudyCatalog {
        study_id: study_id.to_owned(),
        label: label.to_owned(),
        shading: opts.shading,
        include_q1a: opts.include_q1a,
        include_overlap: opts.include_overlap,
        scene_count: scenes.len(),
        scenes,
        learned_methods: manifest.methods,
        summary_rows,
        gate_outcomes,
    })
}

/// Render a single L1 scene and evaluate all classical baselines + frozen learned priors on it.
pub fn inspect_l1_scene(
    study_id: &str,
    priors_dir: &Path,
    opts: L1StudyOptions,
    scene_id: &str,
) -> Result<L1SceneInspection> {
    let ctx = Ctx::new()?;
    let scene = find_l1_scene(&ctx, opts, scene_id)?;
    let img = ctx.render(&scene);
    let click = operator_click(&ctx, &scene)?;
    let truth = Truth::of(&scene);
    let assumed = ctx.cell.assumed_calibration();

    let mut true_boundary_px = Vec::new();
    for p in ordered_true_boundary_mm(&scene.scene.primary, 1.5) {
        if let Some(uv) = ctx.project_table_mm(obj_to_table_mm(&scene.table_pose_obj, p))? {
            true_boundary_px.push([uv[0] as f32, uv[1] as f32]);
        }
    }

    let mut methods = Vec::new();

    // 1. Classical Otsu largest (native).
    let (native_res, native_ms) = timed(|| {
        extract_unknown_contour(
            &img,
            assumed,
            &ctx.assumed_ext_cam,
            None,
            OFFSET_MM,
            &ContourExtractConfig::default(),
        )
    });
    let native_row = match native_res {
        Ok(out) if out.refined_table_mm.points().len() >= 3 => {
            let (status, rms, p95) = truth.score(&out.refined_table_mm);
            let refined_boundary_px = project_curve_to_assumed_px(&ctx, &out.refined_table_mm)?;
            L1MethodInspection {
                method: "classical_otsu_largest".to_owned(),
                prior_source: "classical".to_owned(),
                is_learned: false,
                operator_input: "none".to_owned(),
                model_version: "otsu-largest-v1".to_owned(),
                license: "MIT OR Apache-2.0".to_owned(),
                status,
                rms_mm: Some(rms),
                p95_mm: Some(p95),
                model_wall_ms: None,
                rust_wall_ms: native_ms,
                selected_point_px: None,
                coarse_boundary_px: Vec::new(),
                refined_boundary_px,
                proposal: None,
            }
        }
        _ => L1MethodInspection {
            method: "classical_otsu_largest".to_owned(),
            prior_source: "classical".to_owned(),
            is_learned: false,
            operator_input: "none".to_owned(),
            model_version: "otsu-largest-v1".to_owned(),
            license: "MIT OR Apache-2.0".to_owned(),
            status: AcquisitionStatus::NoObject,
            rms_mm: None,
            p95_mm: None,
            model_wall_ms: None,
            rust_wall_ms: native_ms,
            selected_point_px: None,
            coarse_boundary_px: Vec::new(),
            refined_boundary_px: Vec::new(),
            proposal: None,
        },
    };
    methods.push(native_row);

    // 2. Classical flattened + click.
    let strict = ClassicalOtsuProvider {
        strict_hint: true,
        flatten: Some(FlattenConfig::default()),
        ..ClassicalOtsuProvider::default()
    };
    let click_prompt = TaskPrompt {
        reference_hint_px: Some(click),
        ..TaskPrompt::default()
    };
    let (p_click, ms_click) = timed(|| strict.propose(&img, &click_prompt));
    methods.push(inspect_from_proposal(
        &ctx,
        &img,
        &truth,
        "classical_flat_click",
        "classical",
        false,
        "click",
        "flat-otsu-click-v1",
        "MIT OR Apache-2.0",
        None,
        None,
        ms_click,
        p_click.ok(),
    )?);

    // 3. Classical flattened + shape select + optional Q1a outline match.
    let teach_img = ctx.render(&reference_scene(scene.target, opts.shading));
    let selector = ShapeSelectOtsuProvider::teach(&teach_img, Some(FlattenConfig::default()))?;
    let (p_sel, ms_sel) = timed(|| selector.propose(&img, &TaskPrompt::default()));
    methods.push(inspect_from_proposal(
        &ctx,
        &img,
        &truth,
        "classical_flat_shape_select",
        "classical",
        false,
        "reference_image",
        "shape-select-otsu-v1",
        "MIT OR Apache-2.0",
        None,
        None,
        ms_sel,
        p_sel.ok(),
    )?);

    if opts.include_q1a {
        let matcher = OutlineMatchPriorProvider::teach(
            &teach_img,
            Some(FlattenConfig::default()),
            Some(225),
        )?;
        let (p_match, ms_match) = timed(|| matcher.propose(&img, &TaskPrompt::default()));
        methods.push(inspect_from_proposal(
            &ctx,
            &img,
            &truth,
            "classical_outline_match",
            "classical",
            false,
            "reference_image",
            "shape-matcher-360-v1",
            "MIT OR Apache-2.0",
            None,
            None,
            ms_match,
            p_match.ok(),
        )?);
    }

    // 4. Frozen learned priors from manifest.
    let manifest = LearnedPriorManifest::load(priors_dir)?;
    for (method, info) in &manifest.methods {
        let entry = manifest
            .entries
            .iter()
            .find(|e| e.scene_id == scene.id && &e.method == method)
            .with_context(|| format!("manifest has no entry for {method} on {}", scene.id))?;
        let prior = match (&entry.file, entry.status.as_str()) {
            (Some(file), "ok") => Some(
                JsonFilePriorProvider::from_path(priors_dir.join(file))?
                    .propose(&img, &TaskPrompt::default())?,
            ),
            (None, "no_detection") => None,
            (file, status) => bail!(
                "{method}/{}: bad status `{status}` / file {file:?}",
                scene.id
            ),
        };
        let model_ver = info
            .models
            .iter()
            .map(|m| format!("{}@{}", m.repo_id, m.revision))
            .collect::<Vec<_>>()
            .join(" + ");
        let license = info
            .models
            .iter()
            .map(|m| m.license.as_str())
            .collect::<Vec<_>>()
            .join(" + ");
        methods.push(inspect_from_proposal(
            &ctx,
            &img,
            &truth,
            method,
            "learned",
            true,
            &info.prompt_kind,
            &model_ver,
            &license,
            Some(entry.wall_ms),
            entry.selection_point_px,
            0.0,
            prior,
        )?);
    }

    Ok(L1SceneInspection {
        study_id: study_id.to_owned(),
        scene_id: scene.id,
        split: scene.split,
        family: scene.family,
        target: scene.target,
        text_prompt: scene.target.text_prompt().to_owned(),
        operator_click_px: click,
        width: img.width() as u32,
        height: img.height() as u32,
        image: img,
        true_boundary_px,
        methods,
    })
}

/// Render an L1 scene image and its simulated operator click (used by the live ML proxy).
pub fn render_l1_scene_gray(
    opts: L1StudyOptions,
    scene_id: &str,
) -> Result<(L1Scene, Image<u8>, [f32; 2])> {
    let ctx = Ctx::new()?;
    let scene = find_l1_scene(&ctx, opts, scene_id)?;
    let img = ctx.render(&scene);
    let click = operator_click(&ctx, &scene)?;
    Ok((scene, img, click))
}

/// Refine and score a live `PriorProposal` (returned by `vg-ml-server`) on an L1 scene.
pub fn evaluate_live_prior_on_l1_scene(
    opts: L1StudyOptions,
    scene_id: &str,
    proposal: &PriorProposal,
) -> Result<L1MethodInspection> {
    let ctx = Ctx::new()?;
    let scene = find_l1_scene(&ctx, opts, scene_id)?;
    let img = ctx.render(&scene);
    let truth = Truth::of(&scene);
    let operator_input = if proposal.provider.contains("text") {
        "text"
    } else {
        "click"
    };
    let is_learned = proposal.provider != "numpy_coarse_segment";
    let prior_source = if is_learned {
        "learned_live"
    } else {
        "classical_live"
    };
    inspect_from_proposal(
        &ctx,
        &img,
        &truth,
        &format!("{}:live", proposal.provider),
        prior_source,
        is_learned,
        operator_input,
        &proposal.model_version,
        &proposal.license,
        Some(proposal.wall_ms),
        None,
        0.0,
        Some(proposal.clone()),
    )
}

/// Load a frozen [`PriorProposal`] from `priors_dir` for one `(scene_id, method)`.
pub fn load_frozen_l1_proposal(
    priors_dir: &Path,
    opts: L1StudyOptions,
    scene_id: &str,
    method: &str,
) -> Result<PriorProposal> {
    let ctx = Ctx::new()?;
    let scene = find_l1_scene(&ctx, opts, scene_id)?;
    let img = ctx.render(&scene);
    let manifest = LearnedPriorManifest::load(priors_dir)?;
    let entry = manifest
        .entries
        .iter()
        .find(|e| e.scene_id == scene.id && e.method == method)
        .with_context(|| format!("manifest has no entry for `{method}` on `{scene_id}`"))?;
    let file = entry
        .file
        .as_deref()
        .with_context(|| format!("method `{method}` had no detection on `{scene_id}`"))?;
    Ok(JsonFilePriorProvider::from_path(priors_dir.join(file))?
        .propose(&img, &TaskPrompt::default())?)
}

/// Build a closed-loop contour-following [`ScenarioConfig`] initialized from an L1 scene
/// and an explicit [`PriorProposal`] (frozen or live).
pub fn build_closed_loop_config_for_l1_scene(
    opts: L1StudyOptions,
    scene_id: &str,
    proposal: PriorProposal,
) -> Result<ScenarioConfig> {
    let ctx = Ctx::new()?;
    let scene = find_l1_scene(&ctx, opts, scene_id)?;
    let mut cfg = ScenarioConfig::preset(ScenarioId::E6PriorGuidedAcquisitionMoved);
    cfg.seed = scene.seed;
    cfg.duration_s = 3.5;
    cfg.object_motion = ObjectMotion::Static;
    cfg.render = scene.render;
    let title = format!("Vision Lab · {} ({})", scene.id, proposal.provider);
    cfg.custom_title = title_in_one_line(&title);
    let run = cfg.planar_mut().context("E6 is a contour scenario")?;
    run.shape_preset = match scene.target {
        TargetKind::Kidney => ShapePreset::Kidney,
        TargetKind::Bracket => ShapePreset::BracketL,
    };
    run.initial_object_pose = scene.table_pose_obj;
    run.contour_offset_mm = OFFSET_MM;
    run.contour.desired_lateral_offset_mm = f64::from(OFFSET_MM);
    run.custom_scene = Some(scene.scene);
    run.external_prior_mode = vg_eval::ExternalPriorMode::InlinePrior { proposal };
    cfg.gate = vg_eval::AcceptanceGate {
        max_cross_track_rms_mm: None,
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
    };
    Ok(cfg)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frozen_walker_agrees_with_the_exact_outline() {
        for shape in [
            PlanarShape::default_kidney(),
            PlanarShape::default_bracket(),
            PlanarShape::default_plate_with_hole(),
        ] {
            let walked = polygon_area_mm2(&ordered_true_boundary_mm(&shape, 1.0));
            let exact = polygon_area_mm2(&shape.outline_mm(0.25).outer);
            assert!(
                (walked - exact).abs() < 0.01 * exact,
                "{shape:?}: walked area {walked} vs exact outer area {exact}"
            );
        }
    }

    #[test]
    fn ordered_boundary_closes_and_lies_on_the_zero_level_set() {
        for shape in [
            PlanarShape::default_kidney(),
            PlanarShape::default_bracket(),
            PlanarShape::default_plate_with_hole(),
        ] {
            let pts = ordered_true_boundary_mm(&shape, 1.0);
            assert!(pts.len() > 250, "{shape:?}: {} points", pts.len());
            for p in &pts {
                assert!(shape.sdf_mm(*p).abs() < 0.05, "{shape:?} {p:?}");
            }
            let (a, b) = (pts[0], pts[pts.len() - 1]);
            assert!((a[0] - b[0]).hypot(a[1] - b[1]) < 2.0);
        }
        // Enclosed area of the L-bracket: two 32 mm arms of a 110 x 90 mm outline.
        let area = polygon_area_mm2(&ordered_true_boundary_mm(
            &PlanarShape::default_bracket(),
            0.5,
        ));
        assert!(
            (area - (110.0 * 32.0 + 32.0 * 58.0)).abs() < 40.0,
            "area {area}"
        );
    }

    #[test]
    fn scene_list_is_deterministic_and_split_as_documented() {
        let a = l1_scenes(L1StudyOptions::default()).unwrap();
        let b = l1_scenes(L1StudyOptions::default()).unwrap();
        assert_eq!(a.len(), 49);
        assert_eq!(a.iter().filter(|s| s.split == StudySplit::Dev).count(), 13);
        assert_eq!(a[0].id, "e2_clutter");
        for (x, y) in a.iter().zip(&b) {
            assert_eq!(x.id, y.id);
            assert_eq!(x.table_pose_obj, y.table_pose_obj);
            assert_eq!(x.scene, y.scene);
            assert_eq!(x.render, y.render);
        }
    }

    #[test]
    fn scenes_index_carries_no_truth_fields() {
        let ctx = Ctx::new().unwrap();
        let scene = &build_scenes_with_options(&ctx, L1StudyOptions::default()).unwrap()[1];
        let img = ctx.render(scene);
        let meta = scene_meta(&ctx, scene, &img).unwrap();
        let json = serde_json::to_value(&meta).unwrap();
        let keys: Vec<&str> = json
            .as_object()
            .unwrap()
            .keys()
            .map(String::as_str)
            .collect();
        assert_eq!(
            keys,
            [
                "block_means",
                "family",
                "height",
                "id",
                "image",
                "operator_click_px",
                "split",
                "target",
                "text_prompt",
                "width"
            ]
        );
        // The click is inside the true part.
        let truth = Truth::of(scene);
        assert_eq!(
            truth.locate_px(&ctx, meta.operator_click_px).unwrap(),
            "part"
        );
    }
}
