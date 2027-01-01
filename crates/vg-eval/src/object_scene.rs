//! G7 scene understanding before metric tracking ([ADR 0017]).
//!
//! An optional [`SceneSpec`] on an object-follow scenario turns the one-part, known-station
//! cold start into a **Survey → Understand → Detect → Track → Follow** run:
//!
//! * the scene holds static distractor workpieces on identical carrier plates, and the target
//!   starts anywhere inside a search region instead of at the nominal station
//!   ([`object_scene_layout`], seeded; truth stays here, in the evaluation harness);
//! * the robot starts at a high **survey** pose looking straight down at the region
//!   ([`survey_world_se3_cam`]);
//! * the survey frame is **understood**: a [`ProposalSource`] proposes image regions (or none,
//!   for the classical baseline) and `vg_perception::scene_understanding` searches, refines
//!   and verifies the target model; the result reaches the controller through the pipeline
//!   latency model, delayed by the stage's modelled latency ([`UnderstandCost`]);
//! * a found target starts the existing detect → track → follow loop; a target that is not
//!   found holds the robot at the survey pose.
//!
//! Frozen proposal files ([`SceneProposalFile`]) extend the ADR 0010 offline protocol: they
//! are keyed by the block-mean fingerprint of the survey frame, which is deterministic from
//! the seed ([`render_survey_frame`], [`write_survey_scenes`]).
//!
//! [ADR 0017]: ../../../docs/dev/adr/0017-scene-understanding-before-metric-tracking.md

use std::path::Path;
use std::sync::Arc;

use anyhow::{Context, Result, bail};
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::{
    AssumedCalibration, CalibrationBridge, CameraCalibration, DeterministicRng, ObjectModel,
    ObjectPrimitive, ObjectProposal, Pose2D, ProposalRecord, SceneUnderstandingRecord,
    UnderstandOutcome, WorkpieceLibrary, WorkpieceRef,
};
use vg_perception::{
    AppearanceCheckConfig, AppearanceGate, ObjectTrackerConfig, SceneUnderstanding,
    SupportPlaneHint, appearance_signature, detect_object_pose, understand_with_proposals,
    understand_without_proposals,
};
use vg_sim::{
    Cell, MeshInstance, MeshRenderConfig, MeshScene, ObjectMotion, PipelineLatencyModel, RayCache,
    StripeMarking, TimingPerturbations, Workcell, look_at, render_mesh_scene,
};
use vision_metrology::Image;

use crate::object_follow::ObjectFollowSpec;
use crate::run_files::RunFiles;
use crate::scenarios::{ContentRef, ScenarioConfig};
use crate::sim_loop::{apply_joint_bias, solve_camera_ik};
use crate::wall_clock::WallClock;
use crate::workcell::scenario_workcell;

/// Provider string of simulated (truth-derived) proposals. No model is involved (ADR 0008
/// rule 4).
pub const SIMULATED_PROPOSAL_PROVIDER: &str = "truth_perturbed_sim";
/// Schema tag of a frozen scene-proposal file.
pub const SCENE_PROPOSALS_SCHEMA: &str = "vg-scene-proposals/1";
/// Schema tag of the survey-scene index written for the sidecar.
pub const SURVEY_SCENES_SCHEMA: &str = "vg-survey-scenes/1";
/// Block grid (columns, rows) of the survey-frame fingerprint (the ADR 0010 grid).
pub const SURVEY_FINGERPRINT_GRID: [usize; 2] = [8, 6];
/// Largest per-block difference (DN) for a frozen entry to match a rendered survey frame.
pub const SURVEY_FINGERPRINT_TOL_DN: f32 = 0.05;
/// RNG salt of the scene layout (a stream of its own: it never touches the loop's stream).
const LAYOUT_SALT: u64 = 0x6700_5CE0;
/// RNG salt of the simulated proposals of survey attempt 0 (attempt `k` adds `k`).
const PROPOSAL_SALT: u64 = 0x6700_5013;
/// RNG salt of the loop kernel of an object-follow run (`object_follow`).
pub(crate) const LOOP_SALT: u64 = 0x6700_0001;
/// RNG salt of the teach image's sensor noise.
const TEACH_SALT: u64 = 0x6700_7EAC;

/// One kind of static distractor.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(default)]
pub struct DistractorSpec {
    /// Workpiece drawn (built-in or local slug).
    pub asset: WorkpieceRef,
    /// Number of instances.
    pub count: usize,
    /// Uniform scale of the drawn mesh (`1` = the part as modelled; another value makes a
    /// size variant: a lookalike of the same shape). Simulation only.
    pub scale: f64,
    /// Multiplier on every material albedo (`1` = as modelled; another value makes a finish
    /// variant: the same geometry, a different appearance). Simulation only.
    pub albedo_scale: f64,
    /// Half extents of the region around the station in which these instances are drawn first (mm).
    /// Absent, or when nothing fits: `clutter_region_half_mm` of the scene.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub region_half_mm: Option<[f64; 2]>,
    /// Optional printed stripe marking (a marking variant: the same geometry and mean
    /// brightness, another appearance). Simulation only.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub marking: Option<StripeMarking>,
}

impl Default for DistractorSpec {
    fn default() -> Self {
        Self {
            asset: vg_core::WorkpieceAssetId::BeadSnowflake.into(),
            count: 1,
            scale: 1.0,
            albedo_scale: 1.0,
            region_half_mm: None,
            marking: None,
        }
    }
}

impl DistractorSpec {
    /// Label of these instances as a proposer would name them: the slug, plus `_x<scale>`
    /// for a size variant, `_a<albedo>` for a finish variant and `_s<period mm>` for a stripe
    /// marking.
    #[must_use]
    pub fn label(&self) -> String {
        let mut l = self.asset.slug().to_owned();
        if (self.scale - 1.0).abs() > 1e-9 {
            l.push_str(&format!("_x{:.2}", self.scale));
        }
        if (self.albedo_scale - 1.0).abs() > 1e-9 {
            l.push_str(&format!("_a{:.2}", self.albedo_scale));
        }
        if let Some(m) = &self.marking {
            l.push_str(&format!("_s{:.0}", m.period_m * 1e3));
        }
        l
    }

    /// Whether these instances have the target's geometry (same asset, same scale): a twin
    /// that CAD edges cannot tell apart, whatever its finish.
    #[must_use]
    pub fn is_twin_of(&self, target: &WorkpieceRef) -> bool {
        self.asset == *target && (self.scale - 1.0).abs() < 1e-9
    }
}

/// Truth-derived proposals with configurable defects (ADR 0008 rule 4: labelled
/// [`SIMULATED_PROPOSAL_PROVIDER`], no model name).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(default)]
pub struct SimulatedProposals {
    /// Standard deviation of the box-centre error per axis (px).
    pub centre_noise_px: f64,
    /// Box growth over the tight projected box, as a fraction of its size.
    pub box_inflation: f64,
    /// Probability that an instance gets no proposal.
    pub miss_rate: f64,
    /// Probability that a proposal carries the label of another part in the scene.
    pub confusion_rate: f64,
    /// Modelled inference latency of the proposer (s).
    pub latency_s: f64,
}

impl Default for SimulatedProposals {
    fn default() -> Self {
        Self {
            centre_noise_px: 6.0,
            box_inflation: 0.15,
            miss_rate: 0.0,
            confusion_rate: 0.0,
            latency_s: 0.15,
        }
    }
}

/// Where the understand stage gets its proposals.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "source", rename_all = "snake_case")]
pub enum ProposalSource {
    /// No proposals: the classical baseline searches the whole region for the target model.
    #[default]
    None,
    /// Proposals made from the true poses, for every instance that is at least a quarter in view.
    Simulated(SimulatedProposals),
    /// Recorded proposals from a file, matched to the image of the survey.
    ///
    /// Replay of a [`SceneProposalFile`] keyed by the survey-frame fingerprint.
    Frozen {
        /// Path of the file: absolute, or relative to the working directory or the data folder of the
        /// program.
        path: String,
        /// Modelled proposer latency (s); `None` uses the inference time the file records.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        latency_s: Option<f64>,
    },
}

impl ProposalSource {
    /// `none`, `simulated` or `frozen`.
    #[must_use]
    pub const fn kind(&self) -> &'static str {
        match self {
            Self::None => "none",
            Self::Simulated(_) => "simulated",
            Self::Frozen { .. } => "frozen",
        }
    }
}

/// Modelled cost of the classical part of the understand stage: it delays the result like
/// inference time. Deterministic (host wall time is reported, never used).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(default)]
pub struct UnderstandCost {
    /// Cost per 1000 chamfer hypotheses (s).
    pub per_khyp_s: f64,
    /// Cost per hypothesis refined and verified by the tracker (s).
    pub per_refine_s: f64,
}

impl Default for UnderstandCost {
    /// Calibrated on the development host (release build, one core): see
    /// `docs/dev/status.md` (G7 scene understanding).
    fn default() -> Self {
        Self {
            per_khyp_s: 0.0045,
            per_refine_s: 0.004,
        }
    }
}

/// The appearance identity check of the understand stage (ADR 0017 addendum, `U4`): every
/// refined pose is compared with a teach image of the target before ranking.
///
/// The teach image is the operator's one-time input: the target alone at the station (at
/// `teach_offset_mm_deg` from it), seen from the survey pose. Perception finds its pose with
/// the ordinary local cold start (a ±40 mm window at the station) and keeps its appearance
/// signature; the simulator only renders the image.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(default)]
pub struct AppearanceCheckSpec {
    /// What is compared, and the bounds.
    pub check: AppearanceCheckConfig,
    /// Pose of the target in the teach image, relative to the station on the table: `[x, y, yaw]`
    /// (mm, deg). At most 40 mm in x and y, or it is not found and the run fails.
    pub teach_offset_mm_deg: [f64; 3],
    /// Seed of the teach image's sensor noise (the teach image does not depend on the
    /// scenario seed: it is taken once).
    pub teach_seed: u64,
    /// Modelled cost of one check (s), added to the stage latency per refined pose checked.
    pub per_check_s: f64,
}

impl Default for AppearanceCheckSpec {
    fn default() -> Self {
        Self {
            check: AppearanceCheckConfig::default(),
            teach_offset_mm_deg: [0.0, 0.0, 30.0],
            teach_seed: 1,
            per_check_s: 0.002,
        }
    }
}

/// A cluttered G7 scene and its survey step (see the module docs).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(default)]
pub struct SceneSpec {
    /// Half extents of the region around the station in which the object starts, at a random place
    /// and yaw (mm).
    ///
    /// The station is `ObjectFollowSpec::initial_object_pose`, in the table frame.
    pub target_region_half_mm: [f64; 2],
    /// Half extents of the region, around the station, where distractors are drawn (mm).
    pub clutter_region_half_mm: [f64; 2],
    /// Static distractors, each on a carrier plate like the target's.
    pub distractors: Vec<DistractorSpec>,
    /// Smallest gap between carrier plates (mm).
    pub min_gap_mm: f64,
    /// Survey camera height above the support plane (m), looking straight down at the
    /// station.
    pub survey_height_m: f64,
    /// Where the proposals come from that narrow the search.
    pub proposals: ProposalSource,
    /// Margin between the survey frame's footprint on the support plane and the search area
    /// perception is told (mm).
    pub search_margin_mm: f64,
    /// Number of candidates that the search without proposals refines.
    pub search_refine_top: usize,
    /// A proposal box restricts the model centre to this fraction of the box (about its
    /// centre): a box spans the whole part, so its centre lies near the box centre.
    pub proposal_centre_fraction: f64,
    /// Computing time that the simulation charges for the search and the refinement.
    pub cost: UnderstandCost,
    /// Survey attempts before the robot holds for good.
    pub survey_attempts: usize,
    /// Compare the look of every candidate with a taught image of the object. Absent: no check.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub appearance: Option<AppearanceCheckSpec>,
}

impl Default for SceneSpec {
    fn default() -> Self {
        Self {
            target_region_half_mm: [80.0, 45.0],
            clutter_region_half_mm: [210.0, 170.0],
            distractors: Vec::new(),
            min_gap_mm: 12.0,
            survey_height_m: 0.55,
            proposals: ProposalSource::None,
            search_margin_mm: 20.0,
            search_refine_top: 12,
            proposal_centre_fraction: 0.5,
            cost: UnderstandCost::default(),
            survey_attempts: 1,
            appearance: None,
        }
    }
}

// ------------------------------------------------------------------------------------------
// Layout (truth)

/// One static distractor (truth; evaluation side only).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneInstance {
    /// Workpiece.
    pub asset: WorkpieceRef,
    /// Uniform scale of the drawn mesh.
    pub scale: f64,
    /// Albedo multiplier of the drawn mesh.
    pub albedo_scale: f64,
    /// Stripe marking of the drawn mesh, if any.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub marking: Option<StripeMarking>,
    /// Label a proposer would give it.
    pub label: String,
    /// Pose on the table (support plane at the motion's base height).
    pub table_pose: Pose2D,
}

/// The seeded layout of a cluttered scene (truth).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneLayout {
    /// Start pose of the target on the table.
    pub target_start: Pose2D,
    /// Static distractors.
    pub distractors: Vec<SceneInstance>,
}

fn rect_corners(p: &Pose2D, half: [f64; 2]) -> [[f64; 2]; 4] {
    let (s, c) = p.yaw_rad.sin_cos();
    [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]].map(|[a, b]| {
        let (x, y) = (a * half[0], b * half[1]);
        [p.x_m + c * x - s * y, p.y_m + s * x + c * y]
    })
}

/// Separating-axis test of two oriented rectangles (metres).
fn rects_overlap(a: &[[f64; 2]; 4], b: &[[f64; 2]; 4]) -> bool {
    for poly in [a, b] {
        for i in 0..4 {
            let (p, q) = (poly[i], poly[(i + 1) % 4]);
            let axis = [q[1] - p[1], p[0] - q[0]];
            let proj = |r: &[[f64; 2]; 4]| {
                r.iter()
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
                        let d = v[0] * axis[0] + v[1] * axis[1];
                        (lo.min(d), hi.max(d))
                    })
            };
            let (a0, a1) = proj(a);
            let (b0, b1) = proj(b);
            if a1 < b0 || b1 < a0 {
                return false;
            }
        }
    }
    true
}

fn point_rect_distance(p: [f64; 2], r: &Pose2D, half: [f64; 2]) -> f64 {
    let (s, c) = r.yaw_rad.sin_cos();
    let (dx, dy) = (p[0] - r.x_m, p[1] - r.y_m);
    let (lx, ly) = (c * dx + s * dy, -s * dx + c * dy);
    let ex = (lx.abs() - half[0]).max(0.0);
    let ey = (ly.abs() - half[1]).max(0.0);
    ex.hypot(ey)
}

/// The seeded layout of `cfg`'s cluttered scene, or `None` without a [`SceneSpec`]. Pure
/// function of the configuration (its own RNG stream from the seed).
///
/// Every instance rests on a carrier plate like the target's; plates never overlap (by at
/// least `min_gap_mm`), and no distractor plate comes within `min_gap_mm` of the target
/// plate's footprint over the run (swept along the conveyor path; its circumscribed circle
/// when it turns).
///
/// # Errors
/// Invalid spec values, or a distractor that cannot be placed.
pub fn object_scene_layout(cfg: &ScenarioConfig) -> Result<Option<SceneLayout>> {
    let Some(spec) = cfg.object_follow() else {
        return Ok(None);
    };
    let Some(scene) = spec.scene.as_ref() else {
        return Ok(None);
    };
    let ObjectMotion::Rigid6Dof(motion) = cfg.object_motion else {
        bail!("object following needs a rigid6_dof object motion");
    };
    let non_negative = |h: f64| h.is_finite() && h >= 0.0;
    if !scene
        .target_region_half_mm
        .iter()
        .chain(&scene.clutter_region_half_mm)
        .chain(std::iter::once(&scene.min_gap_mm))
        .all(|h| non_negative(*h))
    {
        bail!("scene regions and gap must be non-negative");
    }
    let station = spec.initial_object_pose;
    let mut rng = DeterministicRng::new(cfg.seed).fork(LAYOUT_SALT);
    let mm = 1e-3;
    let target_start = Pose2D {
        x_m: station.x_m
            + rng.uniform_range(
                -scene.target_region_half_mm[0],
                scene.target_region_half_mm[0],
            ) * mm,
        y_m: station.y_m
            + rng.uniform_range(
                -scene.target_region_half_mm[1],
                scene.target_region_half_mm[1],
            ) * mm,
        yaw_rad: rng.uniform_range(0.0, std::f64::consts::TAU),
    };
    let half = [spec.platform.half_x_mm * mm, spec.platform.half_y_mm * mm];
    let gap = scene.min_gap_mm * mm;
    let grown = [half[0] + 0.5 * gap, half[1] + 0.5 * gap];
    // The target plate's footprint over the run: its rectangle swept along the conveyor path,
    // or, when it turns, its circumscribed circle along that path. A tilt margin covers the
    // wobble.
    let tilt_margin = 3.0 * mm;
    let turns = motion.turntable_deg_s.abs() > 1e-12;
    let r_target = half[0].hypot(half[1]);
    let run_s = (cfg.duration_s - motion.start_s).max(0.0);
    let travel = [
        motion.conveyor_vx_mm_s * mm * run_s,
        motion.conveyor_vy_mm_s * mm * run_s,
    ];
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n_path = (travel[0].hypot(travel[1]) / 0.005).ceil() as usize;
    let target_at = |i: usize| {
        #[allow(clippy::cast_precision_loss)]
        let f = if n_path == 0 {
            0.0
        } else {
            i as f64 / n_path as f64
        };
        Pose2D {
            x_m: target_start.x_m + f * travel[0],
            y_m: target_start.y_m + f * travel[1],
            yaw_rad: target_start.yaw_rad,
        }
    };
    let target_grown = [
        half[0] + 0.5 * gap + tilt_margin,
        half[1] + 0.5 * gap + tilt_margin,
    ];
    let clear_of_target = |p: &Pose2D, rect: &[[f64; 2]; 4]| {
        (0..=n_path).all(|i| {
            let t = target_at(i);
            if turns {
                point_rect_distance([t.x_m, t.y_m], p, half) > r_target + gap + tilt_margin
            } else {
                !rects_overlap(&rect_corners(&t, target_grown), rect)
            }
        })
    };
    let mut placed: Vec<[[f64; 2]; 4]> = Vec::new();
    let mut distractors = Vec::new();
    for d in &scene.distractors {
        if !(d.scale > 0.0 && d.scale.is_finite())
            || !(d.albedo_scale > 0.0 && d.albedo_scale.is_finite())
        {
            bail!("distractor scale and albedo scale must be positive");
        }
        let region = d.region_half_mm.unwrap_or(scene.clutter_region_half_mm);
        for _ in 0..d.count {
            let mut ok = None;
            // Within the distractor's own region first, then anywhere in the clutter region.
            for (tries, r) in [(2000, region), (4000, scene.clutter_region_half_mm)] {
                for _ in 0..tries {
                    let p = Pose2D {
                        x_m: station.x_m + rng.uniform_range(-r[0], r[0]) * mm,
                        y_m: station.y_m + rng.uniform_range(-r[1], r[1]) * mm,
                        yaw_rad: rng.uniform_range(0.0, std::f64::consts::TAU),
                    };
                    let rect = rect_corners(&p, grown);
                    if clear_of_target(&p, &rect) && placed.iter().all(|q| !rects_overlap(q, &rect))
                    {
                        placed.push(rect);
                        ok = Some(p);
                        break;
                    }
                }
                if ok.is_some() {
                    break;
                }
            }
            let Some(table_pose) = ok else {
                bail!(
                    "cannot place {} distractor(s) of `{}` without overlap; enlarge the clutter region",
                    d.count,
                    d.asset.slug()
                );
            };
            distractors.push(SceneInstance {
                asset: d.asset.clone(),
                scale: d.scale,
                albedo_scale: d.albedo_scale,
                marking: d.marking,
                label: d.label(),
                table_pose,
            });
        }
    }
    Ok(Some(SceneLayout {
        target_start,
        distractors,
    }))
}

/// The target's start pose on the table: the layout's draw for a cluttered scene, else the
/// scenario's initial pose (the nominal station).
///
/// # Errors
/// As [`object_scene_layout`].
pub fn object_start_pose(cfg: &ScenarioConfig) -> Result<Pose2D> {
    let spec = cfg
        .object_follow()
        .context("scenario has no object-follow specification")?;
    Ok(object_scene_layout(cfg)?.map_or(spec.initial_object_pose, |l| l.target_start))
}

/// `model` scaled uniformly about its origin (a size variant, drawn by the simulator only).
#[must_use]
pub fn scaled_object_model(model: &ObjectModel, scale: f64) -> ObjectModel {
    let mut m = model.clone();
    for p in &mut m.positions_obj_m {
        *p *= scale;
    }
    for e in &mut m.edges {
        for p in &mut e.points_obj_m {
            *p *= scale;
        }
    }
    for prim in &mut m.primitives {
        let ObjectPrimitive::SphereCap {
            center_obj_m,
            radius_m,
            z_min_m,
            ..
        } = prim;
        *center_obj_m *= scale;
        *radius_m *= scale;
        *z_min_m *= scale;
    }
    for p in m.landmarks.values_mut() {
        *p *= scale;
    }
    // Mesh-derived models: the contour candidates and the render mesh scale with the mesh
    // (normals are unchanged by a uniform scale).
    if let Some(c) = &mut m.occluding_contours {
        for e in &mut c.edges {
            e.a *= scale;
            e.b *= scale;
        }
    }
    if let Some(r) = &mut m.render_mesh {
        for p in &mut r.positions_obj_m {
            *p *= scale;
        }
    }
    m
}

/// A resolved distractor: its drawn model and true world pose (simulation side).
#[derive(Clone, Debug)]
pub(crate) struct PlacedDistractor {
    pub label: String,
    pub model: Arc<ObjectModel>,
    pub albedo_scale: f64,
    pub marking: Option<StripeMarking>,
    pub world_se3_object: Isometry3<f64>,
}

/// A static distractor instance for display: which asset, how it is varied, and where it
/// stands (truth, simulation side; the Studio draws it, perception never sees it).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneInstanceDisplay {
    /// Asset of the instance.
    pub asset: WorkpieceRef,
    /// Instance label (`DistractorSpec::label`).
    pub label: String,
    /// Uniform scale of the model.
    pub scale: f64,
    /// Albedo multiplier.
    pub albedo_scale: f64,
    /// Pose of the object frame in the world (object frame on the platform's top face).
    pub world_se3_object: Isometry3<f64>,
}

/// The distractors of `cfg`'s cluttered scene with their true world poses, for display.
/// Empty when the scenario has no scene.
///
/// # Errors
/// The layout cannot be built (see [`object_scene_layout`]).
pub fn scene_instances_for_display(
    cfg: &ScenarioConfig,
    cell: &Workcell,
) -> Result<Vec<SceneInstanceDisplay>> {
    let Some(layout) = object_scene_layout(cfg)? else {
        return Ok(Vec::new());
    };
    let ObjectMotion::Rigid6Dof(motion) = cfg.object_motion else {
        bail!("object following needs a rigid6_dof object motion");
    };
    let world_se3_table = cell.true_calibration().inner().world_se3_table()?;
    Ok(layout
        .distractors
        .iter()
        .map(|d| SceneInstanceDisplay {
            asset: d.asset.clone(),
            label: d.label.clone(),
            scale: d.scale,
            albedo_scale: d.albedo_scale,
            world_se3_object: distractor_world_pose(world_se3_table, d, motion.base_height_mm),
        })
        .collect())
}

fn distractor_world_pose(
    world_se3_table: &Isometry3<f64>,
    d: &SceneInstance,
    base_height_mm: f64,
) -> Isometry3<f64> {
    world_se3_table
        * Isometry3::from_parts(
            Translation3::new(d.table_pose.x_m, d.table_pose.y_m, base_height_mm * 1e-3),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), d.table_pose.yaw_rad),
        )
}

/// Resolve the layout's distractors to drawn models and world poses.
pub(crate) fn placed_distractors(
    cfg: &ScenarioConfig,
    cell: &Workcell,
    workpieces: &WorkpieceLibrary,
    layout: &SceneLayout,
) -> Result<Vec<PlacedDistractor>> {
    let ObjectMotion::Rigid6Dof(motion) = cfg.object_motion else {
        bail!("object following needs a rigid6_dof object motion");
    };
    let world_se3_table = cell.true_calibration().inner().world_se3_table()?;
    layout
        .distractors
        .iter()
        .map(|d| {
            let base = workpieces.model(&d.asset)?;
            let model = if (d.scale - 1.0).abs() < 1e-12 {
                base
            } else {
                Arc::new(scaled_object_model(&base, d.scale))
            };
            let world_se3_object = distractor_world_pose(world_se3_table, d, motion.base_height_mm);
            Ok(PlacedDistractor {
                label: d.label.clone(),
                model,
                albedo_scale: d.albedo_scale,
                marking: d.marking,
                world_se3_object,
            })
        })
        .collect()
}

/// The mesh scene of a G7 frame: the target on its plate plus every distractor on its own.
pub(crate) fn mesh_scene<'a>(
    spec: &ObjectFollowSpec,
    model: &'a ObjectModel,
    world_se3_object: Isometry3<f64>,
    distractors: &'a [PlacedDistractor],
) -> MeshScene<'a> {
    let mut objects = vec![MeshInstance::new(model, world_se3_object)];
    let mut platforms = vec![(spec.platform, world_se3_object)];
    for d in distractors {
        objects.push(MeshInstance {
            albedo_scale: d.albedo_scale,
            marking: d.marking,
            ..MeshInstance::new(&d.model, d.world_se3_object)
        });
        platforms.push((spec.platform, d.world_se3_object));
    }
    MeshScene {
        objects,
        platforms,
        shadows: spec.shadows,
        robot: vg_sim::RobotOccluders::default(),
    }
}

// ------------------------------------------------------------------------------------------
// Survey (task knowledge)

/// The nominal station on the assumed support plane (task knowledge: where the region is).
fn assumed_station(cfg: &ScenarioConfig, assumed: &AssumedCalibration) -> Result<Isometry3<f64>> {
    let station = cfg
        .object_follow()
        .context("scenario has no object-follow specification")?
        .initial_object_pose;
    let ObjectMotion::Rigid6Dof(motion) = cfg.object_motion else {
        bail!("object following needs a rigid6_dof object motion");
    };
    Ok(assumed.world_se3_table()?
        * Translation3::new(station.x_m, station.y_m, motion.base_height_mm * 1e-3))
}

/// Assumed survey camera pose: straight down at the station from `survey_height_m` above
/// the support plane, image `+u` along table `+X`.
///
/// # Errors
/// `cfg` has no scene spec or no rigid 6-DoF motion.
pub fn survey_world_se3_cam(cfg: &ScenarioConfig, cell: &Workcell) -> Result<Isometry3<f64>> {
    let scene = scene_spec(cfg)?;
    let station = assumed_station(cfg, cell.assumed_calibration())?;
    let table = cell.assumed_calibration().inner().world_se3_table()?;
    let up = table.rotation * Vector3::z();
    let c = Point3::from(station.translation.vector);
    Ok(look_at(
        &(c + up * scene.survey_height_m),
        &c,
        &(table.rotation * Vector3::x()),
    ))
}

/// Start joints of a cluttered run: the survey pose, solved with the assumed hand-eye
/// transform (the robot program's own calculation).
///
/// # Errors
/// The survey pose is out of reach.
pub fn survey_start_q(cfg: &ScenarioConfig, cell: &Workcell) -> Result<Vec<f64>> {
    let cam = survey_world_se3_cam(cfg, cell)?;
    solve_camera_ik(
        cell,
        &cam,
        &cell
            .assumed_calibration()
            .inner()
            .wrist_camera()?
            .parent_se3_camera,
        cell.home_q(),
        "survey pose out of reach (lower survey_height_m)",
    )
}

/// The search area perception is told: the whole support-plane footprint of the survey frame
/// around the station, less `search_margin_mm` (task knowledge: "the part is somewhere in
/// view"; not the target's pose, and not the narrower region the simulator draws it from).
///
/// # Errors
/// `cfg` has no scene spec or no rigid 6-DoF motion.
pub fn survey_hint(cfg: &ScenarioConfig, assumed: &AssumedCalibration) -> Result<SupportPlaneHint> {
    let scene = scene_spec(cfg)?;
    let station = assumed_station(cfg, assumed)?;
    let t = station.translation.vector;
    let eih = assumed.wrist_camera()?;
    let k = eih.params.intrinsics;
    let [w, h] = eih.resolution.map(f64::from);
    let margin = scene.search_margin_mm * 1e-3;
    let half = [
        (0.5 * w / k.fx * scene.survey_height_m - margin).max(0.0),
        (0.5 * h / k.fy * scene.survey_height_m - margin).max(0.0),
    ];
    Ok(SupportPlaneHint {
        world_z_m: t.z,
        search_center_m: [t.x, t.y],
        search_half_extent_m: half,
        axes_yaw_rad: station.rotation.euler_angles().2,
    })
}

fn scene_spec(cfg: &ScenarioConfig) -> Result<&SceneSpec> {
    cfg.object_follow()
        .and_then(|s| s.scene.as_ref())
        .context("scenario has no scene-understanding specification")
}

/// The first wrist frame of a cluttered run, as the run renders it.
#[derive(Clone, Debug)]
pub struct SurveyFrame {
    /// The image (tier B).
    pub image: Image<u8>,
    /// Assumed camera pose at capture (what perception gets).
    pub assumed_world_se3_cam: Isometry3<f64>,
    /// True camera pose at capture (truth; scoring and simulated proposals only).
    pub true_world_se3_cam: Isometry3<f64>,
    /// True target pose at capture (truth).
    pub true_world_se3_object: Isometry3<f64>,
    /// Label and true world pose of every distractor (truth).
    pub distractors: Vec<(String, Isometry3<f64>)>,
}

/// Render the survey frame of `cfg` exactly as the run's first capture does (same start
/// joints, joint bias, render settings and noise stream).
///
/// # Errors
/// `cfg` is not a cluttered object-follow scenario, or rendering fails.
pub fn render_survey_frame(
    cell: &Cell,
    cfg: &ScenarioConfig,
    workpieces: &WorkpieceLibrary,
) -> Result<SurveyFrame> {
    let spec = cfg
        .object_follow()
        .context("scenario has no object-follow specification")?;
    let layout = object_scene_layout(cfg)?.context("scenario has no scene specification")?;
    let cell = scenario_workcell(cell, cfg)?;
    let model = workpieces.model(&spec.asset)?;
    let distractors = placed_distractors(cfg, &cell, workpieces, &layout)?;
    let q0 = survey_start_q(cfg, &cell)?;
    let true_q = apply_joint_bias(&q0, &cfg.actuator);
    let poses = cell.resolve_true_poses(&true_q);
    let truth = crate::object_follow::object_follow_true_pose(cfg, &cell, 0.0)?;
    let eih = cell.true_calibration().inner().wrist_camera()?.clone();
    let cache = RayCache::build(&eih.params, eih.resolution)?;
    let render_cfg = MeshRenderConfig {
        threads: spec.render_threads,
        ..MeshRenderConfig::from_render_config(&cfg.render, 0.0)?
    };
    let mut rng = DeterministicRng::new(cfg.seed).fork(LOOP_SALT);
    let scene = mesh_scene(spec, &model, truth, &distractors);
    let image = render_mesh_scene(
        &cache,
        cell.render_context(),
        &poses.world_se3_cam_eih,
        &scene,
        &render_cfg,
        &mut rng,
    );
    Ok(SurveyFrame {
        image,
        assumed_world_se3_cam: cell.assumed_world_se3_cam_eih(&q0),
        true_world_se3_cam: poses.world_se3_cam_eih,
        true_world_se3_object: truth,
        distractors: distractors
            .iter()
            .map(|d| (d.label.clone(), d.world_se3_object))
            .collect(),
    })
}

/// The teach image of an appearance check: the target alone on its plate at the station
/// (offset by `teach.teach_offset_mm_deg`, level), from the survey pose, with the scenario's
/// joint bias and render settings and the teach seed's noise.
#[derive(Clone, Debug)]
pub struct TeachFrame {
    /// The image (tier B).
    pub image: Image<u8>,
    /// Assumed camera pose at capture (what perception gets).
    pub assumed_world_se3_cam: Isometry3<f64>,
}

/// Render the teach image of `cfg`'s target (simulation side).
///
/// # Errors
/// `cfg` is not a cluttered object-follow scenario, or rendering fails.
pub fn render_teach_frame(
    cfg: &ScenarioConfig,
    cell: &Workcell,
    model: &ObjectModel,
    teach: &AppearanceCheckSpec,
) -> Result<TeachFrame> {
    let spec = cfg
        .object_follow()
        .context("scenario has no object-follow specification")?;
    let ObjectMotion::Rigid6Dof(motion) = cfg.object_motion else {
        bail!("object following needs a rigid6_dof object motion");
    };
    let q0 = survey_start_q(cfg, cell)?;
    let true_q = apply_joint_bias(&q0, &cfg.actuator);
    let poses = cell.resolve_true_poses(&true_q);
    let [dx, dy, yaw] = teach.teach_offset_mm_deg;
    let st = spec.initial_object_pose;
    let world_se3_object = cell.true_calibration().inner().world_se3_table()?
        * Isometry3::from_parts(
            Translation3::new(
                st.x_m + dx * 1e-3,
                st.y_m + dy * 1e-3,
                motion.base_height_mm * 1e-3,
            ),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), st.yaw_rad + yaw.to_radians()),
        );
    let eih = cell.true_calibration().inner().wrist_camera()?.clone();
    let cache = RayCache::build(&eih.params, eih.resolution)?;
    let render_cfg = MeshRenderConfig {
        threads: spec.render_threads,
        ..MeshRenderConfig::from_render_config(&cfg.render, 0.0)?
    };
    let mut rng = DeterministicRng::new(teach.teach_seed).fork(TEACH_SALT);
    let scene = mesh_scene(spec, model, world_se3_object, &[]);
    let image = render_mesh_scene(
        &cache,
        cell.render_context(),
        &poses.world_se3_cam_eih,
        &scene,
        &render_cfg,
        &mut rng,
    );
    Ok(TeachFrame {
        image,
        assumed_world_se3_cam: cell.assumed_world_se3_cam_eih(&q0),
    })
}

/// Teach the appearance check: find the target's pose in its teach image with the local cold
/// start (a ±40 mm window at the assumed station: the operator put it there) and keep its
/// appearance signature. Estimate side: image, model and assumed calibration only.
///
/// # Errors
/// The teach image cannot be rendered, or the target is not found unambiguously in it.
pub fn teach_appearance(
    cfg: &ScenarioConfig,
    cell: &Workcell,
    model: &ObjectModel,
    teach: &AppearanceCheckSpec,
) -> Result<AppearanceGate> {
    let spec = cfg
        .object_follow()
        .context("scenario has no object-follow specification")?;
    let frame = render_teach_frame(cfg, cell, model, teach)?;
    let assumed = cell.assumed_calibration();
    let world_se3_station = assumed_station(cfg, assumed)?;
    let station = world_se3_station.translation.vector;
    let hint = SupportPlaneHint {
        world_z_m: station.z,
        search_center_m: [station.x, station.y],
        search_half_extent_m: [0.04, 0.04],
        axes_yaw_rad: world_se3_station.rotation.euler_angles().2,
    };
    let det = detect_object_pose(
        &frame.image,
        assumed,
        model,
        &frame.assumed_world_se3_cam,
        &hint,
        &spec.tracker,
    )?;
    let Some(best) = det.best.as_ref().filter(|_| !det.ambiguous()) else {
        bail!("teach image: the target was not found unambiguously");
    };
    let teach_sig = appearance_signature(
        &frame.image,
        assumed,
        model,
        &best.camera_se3_object,
        teach.check.erode_px,
    )?;
    Ok(AppearanceGate {
        teach: teach_sig,
        cfg: teach.check,
    })
}

/// Proposals of `source` for survey attempt `attempt` of `cfg` on `frame` (the run's own
/// draw: simulated proposals use the same stream as the run). Returns `None` for the
/// classical source, and the proposer latency (s).
///
/// # Errors
/// `cfg` is not a cluttered scenario, or a frozen file cannot be read.
pub fn survey_frame_proposals(
    cell: &Cell,
    cfg: &ScenarioConfig,
    workpieces: &WorkpieceLibrary,
    frame: &SurveyFrame,
    source: &ProposalSource,
    attempt: usize,
) -> Result<(Option<Vec<ObjectProposal>>, f64)> {
    let spec = cfg
        .object_follow()
        .context("scenario has no object-follow specification")?;
    let layout = object_scene_layout(cfg)?.context("scenario has no scene specification")?;
    let cell = scenario_workcell(cell, cfg)?;
    let model = workpieces.model(&spec.asset)?;
    let distractors = placed_distractors(cfg, &cell, workpieces, &layout)?;
    let instances = scene_instances(&model, frame.true_world_se3_object, &distractors);
    let files = match source {
        ProposalSource::Frozen { path, latency_s: _ } => {
            RunFiles::read(&[ContentRef::File(path)], None)?
        }
        ProposalSource::None | ProposalSource::Simulated(_) => RunFiles::default(),
    };
    proposals_for_frame(
        source,
        &files,
        &frame.image,
        &instances,
        &frame.true_world_se3_cam,
        cell.true_calibration().inner().wrist_camera()?,
        &mut proposal_rng(cfg.seed, attempt),
    )
}

// ------------------------------------------------------------------------------------------
// Proposal sources

/// Truth-derived proposals for every instance that is at least partly in view, with the
/// defects of `sim` (simulation side; never passed truth into perception, only boxes).
pub(crate) fn simulated_proposals(
    sim: &SimulatedProposals,
    instances: &[(String, &ObjectModel, Isometry3<f64>)],
    true_world_se3_cam: &Isometry3<f64>,
    eih: &CameraCalibration,
    rng: &mut DeterministicRng,
) -> Result<Vec<ObjectProposal>> {
    let cam = CalibrationBridge::to_calib_camera(&eih.params)?;
    let [w, h] = eih.resolution.map(f64::from);
    let labels: Vec<String> = {
        let mut l: Vec<String> = instances.iter().map(|i| i.0.clone()).collect();
        l.sort();
        l.dedup();
        l
    };
    let cam_se3_world = true_world_se3_cam.inverse();
    let mut out = Vec::new();
    for (label, model, world_se3_object) in instances {
        // Draws happen for every instance in a fixed order, so the stream does not depend on
        // which instances are visible.
        let miss = rng.bernoulli(sim.miss_rate);
        let du = rng.normal(0.0, sim.centre_noise_px);
        let dv = rng.normal(0.0, sim.centre_noise_px);
        let confuse = rng.bernoulli(sim.confusion_rate);
        let pick = rng.uniform01();
        let conf_jitter = rng.uniform01();
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        let mut n_in = 0usize;
        let n_all = model.positions_obj_m.len();
        for p in &model.positions_obj_m {
            let pc = cam_se3_world * (world_se3_object * Point3::from(*p));
            if pc.z <= 1e-3 {
                continue;
            }
            let Some(uv) = cam.project_point(&pc) else {
                continue;
            };
            if uv.x >= 0.0 && uv.y >= 0.0 && uv.x <= w - 1.0 && uv.y <= h - 1.0 {
                n_in += 1;
            }
            lo = [lo[0].min(uv.x), lo[1].min(uv.y)];
            hi = [hi[0].max(uv.x), hi[1].max(uv.y)];
        }
        // An instance with less than a quarter of its vertices in view gets no proposal.
        if miss || n_all == 0 || n_in * 4 < n_all {
            continue;
        }
        let c = [0.5 * (lo[0] + hi[0]) + du, 0.5 * (lo[1] + hi[1]) + dv];
        let half = [
            0.5 * (hi[0] - lo[0]) * (1.0 + sim.box_inflation),
            0.5 * (hi[1] - lo[1]) * (1.0 + sim.box_inflation),
        ];
        let others: Vec<&String> = labels.iter().filter(|l| *l != label).collect();
        let label = if confuse && !others.is_empty() {
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                clippy::cast_precision_loss
            )]
            let k = ((pick * others.len() as f64) as usize).min(others.len() - 1);
            others[k].clone()
        } else {
            label.clone()
        };
        #[allow(clippy::cast_possible_truncation)]
        out.push(ObjectProposal {
            box_px: [
                (c[0] - half[0]).max(0.0) as f32,
                (c[1] - half[1]).max(0.0) as f32,
                (c[0] + half[0]).min(w - 1.0) as f32,
                (c[1] + half[1]).min(h - 1.0) as f32,
            ],
            polygon_px: Vec::new(),
            label: Some(label),
            confidence: (0.95 - 0.3 * conf_jitter) as f32,
            provider: SIMULATED_PROPOSAL_PROVIDER.to_owned(),
            model_version: "n/a".to_owned(),
            license: "n/a".to_owned(),
            wall_ms: 0.0,
        });
    }
    Ok(out)
}

/// One survey frame's entry in a frozen proposal file.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneProposalEntry {
    /// Scene identifier from the survey-scene index.
    pub scene_id: String,
    /// Image width (px).
    pub width: u32,
    /// Image height (px).
    pub height: u32,
    /// Fingerprint of the image the proposer saw ([`survey_fingerprint`]).
    pub block_means: Vec<f32>,
    /// `ok` or `no_detection`.
    pub status: String,
    /// Inference time of the call (ms; model loading excluded).
    pub wall_ms: f64,
    /// Proposals, in the proposer's order.
    #[serde(default)]
    pub proposals: Vec<ObjectProposal>,
}

/// A frozen proposal file (`vg-scene-proposals/1`): provenance plus one entry per survey
/// frame. Produced offline (by a model through the `ml/` sidecar, or by the simulated source
/// for a fixture); replayed without Python.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneProposalFile {
    /// Schema tag ([`SCENE_PROPOSALS_SCHEMA`]).
    pub schema: String,
    /// What produced the proposals (every proposal's `provider` must equal it).
    pub provider: String,
    /// Model version (`<repo>@<revision>`, or `n/a`).
    pub model_version: String,
    /// Licence (or `n/a`).
    pub license: String,
    /// Evidence tier of the images (`synthetic_image`).
    pub fidelity: String,
    /// Entries.
    pub scenes: Vec<SceneProposalEntry>,
}

impl SceneProposalFile {
    /// Load and check a file: schema, and every proposal's provenance equals the file's.
    ///
    /// # Errors
    /// Unreadable or invalid file.
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("cannot read scene proposals {}", path.display()))?;
        Self::from_json(&text)
            .with_context(|| format!("invalid scene proposals {}", path.display()))
    }

    /// Parse and check the text of a file, as [`Self::load`] does.
    ///
    /// # Errors
    /// Invalid text.
    pub fn from_json(text: &str) -> Result<Self> {
        let f: Self = serde_json::from_str(text)?;
        f.check()?;
        Ok(f)
    }

    /// Schema and provenance consistency.
    ///
    /// # Errors
    /// Wrong schema or a proposal whose provenance differs from the file's.
    pub fn check(&self) -> Result<()> {
        if self.schema != SCENE_PROPOSALS_SCHEMA {
            bail!("unexpected scene-proposal schema `{}`", self.schema);
        }
        for e in &self.scenes {
            if e.block_means.len() != SURVEY_FINGERPRINT_GRID[0] * SURVEY_FINGERPRINT_GRID[1] {
                bail!("scene `{}`: fingerprint has the wrong size", e.scene_id);
            }
            if e.proposals.iter().any(|p| {
                p.provider != self.provider
                    || p.model_version != self.model_version
                    || p.license != self.license
            }) {
                bail!(
                    "scene `{}`: a proposal's provenance differs from the file's",
                    e.scene_id
                );
            }
        }
        Ok(())
    }

    /// The entry whose fingerprint matches `img` (every block within
    /// [`SURVEY_FINGERPRINT_TOL_DN`]), if any.
    #[must_use]
    pub fn lookup(&self, img: &Image<u8>) -> Option<&SceneProposalEntry> {
        let fp = survey_fingerprint(img);
        self.scenes.iter().find(|e| {
            e.width as usize == img.width()
                && e.height as usize == img.height()
                && e.block_means.len() == fp.len()
                && e.block_means
                    .iter()
                    .zip(&fp)
                    .all(|(a, b)| (a - b).abs() <= SURVEY_FINGERPRINT_TOL_DN)
        })
    }
}

/// Block-mean fingerprint of a survey frame over [`SURVEY_FINGERPRINT_GRID`], rounded to
/// 0.01 DN (the ADR 0010 fingerprint; `vg_ml.study.image_block_means` computes the same).
#[must_use]
pub fn survey_fingerprint(img: &Image<u8>) -> Vec<f32> {
    let [nx, ny] = SURVEY_FINGERPRINT_GRID;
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
            #[allow(clippy::cast_precision_loss)]
            let mean = sum as f64 / ((x1 - x0) * (y1 - y0)).max(1) as f64;
            #[allow(clippy::cast_possible_truncation)]
            out.push(((mean * 100.0).round() / 100.0) as f32);
        }
    }
    out
}

/// Resolve a frozen-file path relative to the working directory or the workspace root.
#[must_use]
pub fn resolve_proposal_path(path: &str) -> std::path::PathBuf {
    crate::install::resolve_prior_path(path)
}

// ------------------------------------------------------------------------------------------
// Understand stage

/// What the understand stage hands back: the perception result plus its log record.
#[derive(Clone, Debug)]
pub struct UnderstandResult {
    /// Perception result.
    pub understanding: SceneUnderstanding,
    /// Modelled latency of the stage (s).
    pub modelled_latency_s: f64,
    /// Host wall time of the stage (ms).
    pub wall_time_ms: f64,
}

/// Proposals of `source` for one survey frame. `instances` (label, drawn model, true world
/// pose; target first) and `true_world_se3_cam` are used only by the simulated source.
/// Returns `None` for the classical source, and the proposer's own latency (s).
///
/// # Errors
/// A frozen file that is not in `files` or is no proposal file.
pub(crate) fn proposals_for_frame(
    source: &ProposalSource,
    files: &RunFiles,
    img: &Image<u8>,
    instances: &[(String, &ObjectModel, Isometry3<f64>)],
    true_world_se3_cam: &Isometry3<f64>,
    eih: &CameraCalibration,
    rng: &mut DeterministicRng,
) -> Result<(Option<Vec<ObjectProposal>>, f64)> {
    match source {
        ProposalSource::None => Ok((None, 0.0)),
        ProposalSource::Simulated(sim) => Ok((
            Some(simulated_proposals(
                sim,
                instances,
                true_world_se3_cam,
                eih,
                rng,
            )?),
            sim.latency_s,
        )),
        ProposalSource::Frozen { path, latency_s } => {
            let file = SceneProposalFile::from_json(files.text(path)?)
                .with_context(|| format!("invalid scene proposals `{path}`"))?;
            Ok(match file.lookup(img) {
                Some(e) => (
                    Some(e.proposals.clone()),
                    latency_s.unwrap_or(e.wall_ms * 1e-3),
                ),
                // No entry for this frame: the proposer produced nothing for it.
                None => (Some(Vec::new()), latency_s.unwrap_or(0.0)),
            })
        }
    }
}

/// Run the understand stage on a survey frame (estimate side: image, assumed calibration and
/// pose, the target model, the search hint and the proposals only).
///
/// # Errors
/// Perception setup errors.
#[allow(clippy::too_many_arguments)]
pub fn understand_survey_frame(
    img: &Image<u8>,
    assumed: &AssumedCalibration,
    model: &ObjectModel,
    world_se3_cam: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    scene: &SceneSpec,
    proposals: Option<&[ObjectProposal]>,
    proposer_latency_s: f64,
    tracker: &ObjectTrackerConfig,
    appearance: Option<&AppearanceGate>,
) -> Result<UnderstandResult> {
    let clock = WallClock::start();
    let understanding = match proposals {
        None => understand_without_proposals(
            img,
            assumed,
            model,
            world_se3_cam,
            hint,
            scene.search_refine_top,
            tracker,
            appearance,
        )?,
        Some(p) => understand_with_proposals(
            img,
            assumed,
            model,
            world_se3_cam,
            hint,
            p,
            model.id.slug(),
            scene.proposal_centre_fraction,
            tracker,
            appearance,
        )?,
    };
    let per_check_s = scene
        .appearance
        .as_ref()
        .map_or(AppearanceCheckSpec::default().per_check_s, |a| {
            a.per_check_s
        });
    #[allow(clippy::cast_precision_loss)]
    let modelled_latency_s = proposer_latency_s
        + scene.cost.per_khyp_s * understanding.hypotheses as f64 / 1000.0
        + scene.cost.per_refine_s * understanding.refined as f64
        + understanding
            .appearance
            .as_ref()
            .map_or(0.0, |a| per_check_s * a.checked as f64);
    Ok(UnderstandResult {
        understanding,
        modelled_latency_s,
        wall_time_ms: clock.elapsed_ms(),
    })
}

/// The scenario timing with the understand stage's latency added as inference time, so the
/// result travels through the same staged latency model as every observation.
#[must_use]
pub(crate) fn understand_timing(base: &TimingPerturbations, latency_s: f64) -> TimingPerturbations {
    let pl = base.pipeline_latency.unwrap_or(PipelineLatencyModel {
        transport_s: base.delay_s,
        inference_jitter_s: base.jitter_s,
        ..PipelineLatencyModel::default()
    });
    TimingPerturbations {
        pipeline_latency: Some(PipelineLatencyModel {
            inference_mean_s: pl.inference_mean_s + latency_s,
            ..pl
        }),
        ..base.clone()
    }
}

/// The log record of an understand pass.
#[must_use]
pub(crate) fn understanding_record(
    source: &ProposalSource,
    attempt: usize,
    capture_time_s: f64,
    world_se3_cam: &Isometry3<f64>,
    r: &UnderstandResult,
    detect: Option<vg_core::ObjectDetectEvidence>,
) -> SceneUnderstandingRecord {
    let u = &r.understanding;
    SceneUnderstandingRecord {
        source: source.kind().to_owned(),
        attempt,
        capture_time_s,
        outcome: u.outcome,
        proposals: u.proposals.clone(),
        est_world_se3_object: u.chosen_camera_se3_object().map(|c| world_se3_cam * c),
        detect,
        hypotheses: u.hypotheses,
        refined: u.refined,
        modelled_latency_s: r.modelled_latency_s,
        wall_time_ms: r.wall_time_ms,
        appearance: u.appearance.clone(),
    }
}

// ------------------------------------------------------------------------------------------
// Truth-side scoring

/// Outcome of an understand pass, scored against the truth.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SceneScore {
    /// Found, and within the right-pose bounds of the target.
    FoundCorrect,
    /// Found, but on a distractor (its centre is nearer a distractor than the target).
    WrongObject,
    /// Found on the target, but outside the right-pose bounds.
    WrongPose,
    /// Ambiguous: hypotheses converged, no clear winner. The robot holds.
    Ambiguous,
    /// Nothing verified. The robot holds.
    NotFound,
}

/// A found pose is correct within these bounds of the target (modulo symmetry; survey frame).
pub const SCENE_RIGHT_MM: f64 = 5.0;
/// See [`SCENE_RIGHT_MM`].
pub const SCENE_RIGHT_DEG: f64 = 5.0;

/// Score `est_world_se3_object` (assumed world) of an understand pass against the target and
/// the distractors. Returns the class and, when found, the error to the target `[mm, deg]`.
#[must_use]
pub fn score_understanding(
    outcome: UnderstandOutcome,
    est_world_se3_object: Option<&Isometry3<f64>>,
    target_model: &ObjectModel,
    true_target: &Isometry3<f64>,
    distractors: &[Isometry3<f64>],
) -> (SceneScore, Option<[f64; 2]>) {
    match (outcome, est_world_se3_object) {
        (UnderstandOutcome::Found, Some(est)) => {
            let err = target_model
                .symmetry_transforms()
                .iter()
                .map(|s| {
                    let d = (true_target * s).inverse() * est;
                    [
                        d.translation.vector.norm() * 1e3,
                        d.rotation.angle().to_degrees(),
                    ]
                })
                .min_by(|a, b| a[1].total_cmp(&b[1]).then(a[0].total_cmp(&b[0])))
                .unwrap_or([f64::INFINITY; 2]);
            if err[0] < SCENE_RIGHT_MM && err[1] < SCENE_RIGHT_DEG {
                return (SceneScore::FoundCorrect, Some(err));
            }
            let c = est.translation.vector;
            let dt = (true_target.translation.vector - c).xy().norm();
            let near_distractor = distractors
                .iter()
                .any(|d| (d.translation.vector - c).xy().norm() < dt);
            (
                if near_distractor {
                    SceneScore::WrongObject
                } else {
                    SceneScore::WrongPose
                },
                Some(err),
            )
        }
        (UnderstandOutcome::Ambiguous, _) => (SceneScore::Ambiguous, None),
        _ => (SceneScore::NotFound, None),
    }
}

/// Truth-side summary of the understand passes of a cluttered run, for the report.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneRunReport {
    /// Proposal source.
    pub source: String,
    /// The seeded layout (truth).
    pub layout: SceneLayout,
    /// Survey passes run.
    pub attempts: usize,
    /// Score of the last pass.
    pub score: Option<SceneScore>,
    /// Error of the last pass's pose to the target `[mm, deg]`, when found.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error_mm_deg: Option<[f64; 2]>,
    /// When the last pass's result reached the controller (s).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub result_arrival_s: Option<f64>,
    /// Modelled latency of the last pass (s).
    pub modelled_latency_s: f64,
}

// ------------------------------------------------------------------------------------------
// Export for the sidecar

/// One survey frame in the truth-free index the sidecar reads.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SurveySceneMeta {
    /// Scene identifier (opaque).
    pub id: String,
    /// `dev` or `heldout`.
    pub split: String,
    /// PNG path relative to the index directory.
    pub image: String,
    /// Image width (px).
    pub width: u32,
    /// Image height (px).
    pub height: u32,
    /// Fingerprint over [`SURVEY_FINGERPRINT_GRID`] (DN).
    pub block_means: Vec<f32>,
    /// Which part the operator wants (its label).
    pub target: String,
}

/// `scenes.json` of a survey-scene export: no pose, layout, seed or render setting.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SurveyScenesIndex {
    /// Schema tag ([`SURVEY_SCENES_SCHEMA`]).
    pub schema: String,
    /// Scene-set identifier.
    pub study: String,
    /// Evidence tier of the images.
    pub fidelity: String,
    /// Pixel-centre convention.
    pub pixel_centre: String,
    /// Part labels a proposer may use (every part that can appear in the set).
    pub labels: Vec<String>,
    /// Teach images: one per target, the part alone at the station from the survey pose
    /// (the operator input the classical appearance check is taught from, too).
    #[serde(default)]
    pub references: Vec<SurveyReference>,
    /// Scenes.
    pub scenes: Vec<SurveySceneMeta>,
}

/// One teach image of a survey-scene export.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SurveyReference {
    /// Label of the taught part.
    pub target: String,
    /// PNG path relative to the index directory.
    pub image: String,
}

/// The scenario configuration of scene `k` of a set: `base` with seed `base_seed + k`.
#[must_use]
pub fn scene_set_config(base: &ScenarioConfig, base_seed: u64, k: usize) -> ScenarioConfig {
    ScenarioConfig {
        seed: base_seed + k as u64,
        ..base.clone()
    }
}

/// Render the survey frames of scenes `0..n` of `base` (seeds `base_seed..`) into
/// `out_dir/scenes/*.png` and write the truth-free `scenes.json`. Scenes with an even index
/// are `dev`, odd ones `heldout`.
///
/// # Errors
/// `base` is not a cluttered object-follow scenario, rendering or writing fails.
pub fn write_survey_scenes(
    cell: &Cell,
    out_dir: &Path,
    study: &str,
    base: &ScenarioConfig,
    base_seed: u64,
    n: usize,
    workpieces: &WorkpieceLibrary,
) -> Result<SurveyScenesIndex> {
    let spec = base
        .object_follow()
        .context("scenario has no object-follow specification")?;
    let scene = spec
        .scene
        .as_ref()
        .context("scenario has no scene specification")?;
    std::fs::create_dir_all(out_dir.join("scenes"))?;
    std::fs::create_dir_all(out_dir.join("references"))?;
    let target_model = workpieces.model(&spec.asset)?;
    let teach = render_teach_frame(
        base,
        &scenario_workcell(cell, base)?,
        &target_model,
        &scene.appearance.unwrap_or_default(),
    )?;
    let reference = SurveyReference {
        target: spec.asset.slug().to_owned(),
        image: format!("references/{}.png", spec.asset.slug()),
    };
    crate::replay_dataset::save_gray_png(&out_dir.join(&reference.image), &teach.image)?;
    let mut labels = vec![spec.asset.slug().to_owned()];
    labels.extend(scene.distractors.iter().map(DistractorSpec::label));
    labels.sort();
    labels.dedup();
    let mut scenes = Vec::with_capacity(n);
    for k in 0..n {
        let cfg = scene_set_config(base, base_seed, k);
        let frame = render_survey_frame(cell, &cfg, workpieces)?;
        let id = format!("{study}_{k:03}");
        let image = format!("scenes/{id}.png");
        crate::replay_dataset::save_gray_png(&out_dir.join(&image), &frame.image)?;
        #[allow(clippy::cast_possible_truncation)]
        scenes.push(SurveySceneMeta {
            id,
            split: if k % 2 == 0 { "dev" } else { "heldout" }.to_owned(),
            image,
            width: frame.image.width() as u32,
            height: frame.image.height() as u32,
            block_means: survey_fingerprint(&frame.image),
            target: spec.asset.slug().to_owned(),
        });
    }
    let index = SurveyScenesIndex {
        schema: SURVEY_SCENES_SCHEMA.to_owned(),
        study: study.to_owned(),
        fidelity: "synthetic_image".to_owned(),
        pixel_centre: "integer".to_owned(),
        labels,
        references: vec![reference],
        scenes,
    };
    std::fs::write(
        out_dir.join("scenes.json"),
        format!("{}\n", serde_json::to_string_pretty(&index)?),
    )?;
    Ok(index)
}

/// Proposals of the simulated source for scenes `0..n` of `base`, written as a frozen
/// [`SceneProposalFile`] (a fixture for the replay path; never model output).
///
/// # Errors
/// As [`write_survey_scenes`].
pub fn simulated_proposal_file(
    cell: &Cell,
    study: &str,
    base: &ScenarioConfig,
    base_seed: u64,
    n: usize,
    sim: &SimulatedProposals,
    workpieces: &WorkpieceLibrary,
) -> Result<SceneProposalFile> {
    let mut scenes = Vec::with_capacity(n);
    for k in 0..n {
        let cfg = scene_set_config(base, base_seed, k);
        let frame = render_survey_frame(cell, &cfg, workpieces)?;
        let (proposals, _) = survey_frame_proposals(
            cell,
            &cfg,
            workpieces,
            &frame,
            &ProposalSource::Simulated(*sim),
            0,
        )?;
        let proposals = proposals.unwrap_or_default();
        #[allow(clippy::cast_possible_truncation)]
        scenes.push(SceneProposalEntry {
            scene_id: format!("{study}_{k:03}"),
            width: frame.image.width() as u32,
            height: frame.image.height() as u32,
            block_means: survey_fingerprint(&frame.image),
            status: if proposals.is_empty() {
                "no_detection"
            } else {
                "ok"
            }
            .to_owned(),
            wall_ms: sim.latency_s * 1e3,
            proposals,
        });
    }
    Ok(SceneProposalFile {
        schema: SCENE_PROPOSALS_SCHEMA.to_owned(),
        provider: SIMULATED_PROPOSAL_PROVIDER.to_owned(),
        model_version: "n/a".to_owned(),
        license: "n/a".to_owned(),
        fidelity: "synthetic_image".to_owned(),
        scenes,
    })
}

/// `(label, drawn model, true world pose)` of every instance, target first.
pub(crate) fn scene_instances<'a>(
    target: &'a ObjectModel,
    target_pose: Isometry3<f64>,
    distractors: &'a [PlacedDistractor],
) -> Vec<(String, &'a ObjectModel, Isometry3<f64>)> {
    let mut v = vec![(target.id.slug().to_owned(), target, target_pose)];
    v.extend(
        distractors
            .iter()
            .map(|d| (d.label.clone(), &*d.model, d.world_se3_object)),
    );
    v
}

/// The RNG of the simulated proposals of survey attempt `attempt` of a run with `seed`.
#[must_use]
pub(crate) fn proposal_rng(seed: u64, attempt: usize) -> DeterministicRng {
    DeterministicRng::new(seed).fork(PROPOSAL_SALT + attempt as u64)
}

/// The proposal record list's provenance labels (deduplicated), for reports.
#[must_use]
pub fn proposal_provenance(records: &[ProposalRecord]) -> Vec<String> {
    let mut v: Vec<String> = records
        .iter()
        .map(|r| r.proposal.provenance_label())
        .collect();
    v.sort();
    v.dedup();
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rectangle_overlap_and_distance() {
        let a = rect_corners(&Pose2D::from_mm_deg(0.0, 0.0, 0.0), [0.05, 0.05]);
        let b = rect_corners(&Pose2D::from_mm_deg(90.0, 0.0, 45.0), [0.05, 0.05]);
        let c = rect_corners(&Pose2D::from_mm_deg(130.0, 0.0, 45.0), [0.05, 0.05]);
        assert!(rects_overlap(&a, &b));
        assert!(!rects_overlap(&a, &c));
        let d = point_rect_distance(
            [0.1, 0.0],
            &Pose2D::from_mm_deg(0.0, 0.0, 0.0),
            [0.05, 0.05],
        );
        assert!((d - 0.05).abs() < 1e-12);
    }

    #[test]
    fn understand_timing_adds_inference_time() {
        let base = TimingPerturbations {
            delay_s: 0.02,
            ..TimingPerturbations::default()
        };
        let t = understand_timing(&base, 0.3);
        let pl = t.pipeline_latency.unwrap();
        assert!((pl.inference_mean_s - 0.3).abs() < 1e-12);
        assert!((pl.transport_s - 0.02).abs() < 1e-12);
    }

    #[test]
    fn scaled_model_scales_geometry() {
        let m = ObjectModel::builtin(vg_core::WorkpieceAssetId::DomeFixture);
        let s = scaled_object_model(m, 0.5);
        let (lo, hi) = m.bounds();
        let (slo, shi) = s.bounds();
        assert!(((shi - slo) - (hi - lo) * 0.5).norm() < 1e-9);
    }

    #[test]
    fn scaled_mesh_derived_model_scales_its_contours_and_render_mesh() {
        let m = ObjectModel::builtin(vg_core::WorkpieceAssetId::TurnedHousing);
        let s = scaled_object_model(m, 0.5);
        let (c, sc) = (
            m.occluding_contours.as_ref().unwrap(),
            s.occluding_contours.as_ref().unwrap(),
        );
        assert_eq!(c.edges.len(), sc.edges.len());
        assert!((sc.edges[0].a - c.edges[0].a * 0.5).norm() < 1e-12);
        assert!((sc.edges[0].b - c.edges[0].b * 0.5).norm() < 1e-12);
        let (r, sr) = (
            m.render_mesh.as_ref().unwrap(),
            s.render_mesh.as_ref().unwrap(),
        );
        assert!((sr.positions_obj_m[7] - r.positions_obj_m[7] * 0.5).norm() < 1e-12);
        assert_eq!(sr.normals_obj[7], r.normals_obj[7]);
    }
}
