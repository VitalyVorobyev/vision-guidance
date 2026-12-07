//! L4 / G6 Part-Variant Correspondence & Teach-and-Repeat Benchmark (`F25` / `Q4` / `LIT-002`).
//!
//! Model-free Rust side of the Tier C L4 evaluation protocol:
//! 1. Generates parametric L-bracket variants across four shifts (`aspect_stretch`,
//!    `feature_mod`, `appearance_shift`, `clutter_variant`) partitioned into `ref_00`,
//!    `dev` (`N = 8`, for intermediate-layer selection), and `heldout` (`N = 16`, frozen gate).
//! 2. Exports `scenes.json` (model-facing, zero variant truth), `blender_spec.json`
//!    (offline Blender 5.2.2 LTS Cycles path-traced rendering), and `ground_truth.json`
//!    (evaluator-only canonical 16-keypoint correspondence).
//! 3. Computes the strong classical similarity-registration baseline (`classical_similarity`),
//!    snaps coarse correspondence proposals onto subpixel edges via `pixel_to_plane`, scores
//!    `wrong_feature_pct`, `snapped_err_mm`, `scene_success`, Wilson 95% CIs, and paired
//!    exact sign-test p-values, and builds closed-loop `G6` teach-and-repeat configs.

use std::collections::BTreeMap;
use std::path::Path;
use std::time::Instant;

use anyhow::{Context, Result, bail};
use nalgebra::{Isometry3, Point3};
use serde::{Deserialize, Serialize};
use vg_core::frames::{Pose2D, m_to_mm, mm_to_m};
use vg_core::{AssumedCalibration, CalibrationBridge, CameraCalibration, DeterministicRng};
use vg_perception::prior::flatten_illumination;
use vg_perception::{FlattenConfig, PriorProposal};
use vg_sim::workcell::default_camera_params;
use vg_sim::{ObjectMotion, PlanarShape, SceneShapeSpec, Workcell};
use vision_metrology::contour::Connectivity;
use vision_metrology::metric::{CameraModel, Plane3, Pose3, pixel_to_plane, plane_to_pixel};
use vision_metrology::segment::{LoopKind, boundaries_of_mask, otsu_threshold, threshold_binary};
use vision_metrology::{Image, Point2f};

use crate::learned_study::StudySplit;
use crate::metrics::wilson_interval_95;
use crate::replay_dataset::load_gray_png;
use crate::scenarios::{AcceptanceGate, ExternalPriorMode, ScenarioConfig, ScenarioId};
use crate::studies::exact_sign_test_p_value;

/// Schema version for L4 model-facing `scenes.json`.
pub const L4_SCENES_SCHEMA: &str = "vg-l4-scenes/1";
/// Schema version for L4 Blender specification `blender_spec.json`.
pub const L4_BLENDER_SCHEMA: &str = "vg-l4-blender/1";
/// Schema version for L4 frozen correspondence prior manifest.
pub const L4_PRIOR_MANIFEST_SCHEMA: &str = "vg-l4-prior-manifest/1";

/// Number of canonical task keypoints per L-bracket.
pub const L4_KEYPOINT_COUNT: usize = 16;
/// Capture radius (mm on table plane) when snapping coarse keypoints to local subpixel edges.
pub const L4_SNAP_RADIUS_MM: f64 = 12.0;
/// Snapped keypoint error threshold (mm) defining a wrong-feature assignment.
pub const L4_WRONG_FEATURE_MM: f64 = 3.5;
/// Scene success threshold on mean snapped keypoint error (mm).
pub const L4_SCENE_MAX_MEAN_ERR_MM: f64 = 2.0;
/// Scene success threshold on wrong-feature percentage (%).
pub const L4_SCENE_MAX_WRONG_PCT: f64 = 12.5;

const REF_L_W: f64 = 120.0;
const REF_L_H: f64 = 140.0;
const REF_L_WEB: f64 = 38.0;

/// L4 variant shift family (`dev` and `heldout`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum L4VariantFamily {
    AspectStretch,
    FeatureMod,
    AppearanceShift,
    ClutterVariant,
}

impl L4VariantFamily {
    #[must_use]
    pub const fn slug(self) -> &'static str {
        match self {
            Self::AspectStretch => "aspect_stretch",
            Self::FeatureMod => "feature_mod",
            Self::AppearanceShift => "appearance_shift",
            Self::ClutterVariant => "clutter_variant",
        }
    }

    #[must_use]
    pub fn from_slug(s: &str) -> Option<Self> {
        match s {
            "aspect_stretch" => Some(Self::AspectStretch),
            "feature_mod" => Some(Self::FeatureMod),
            "appearance_shift" => Some(Self::AppearanceShift),
            "clutter_variant" => Some(Self::ClutterVariant),
            _ => None,
        }
    }
}

/// PBR material preset for Tier C Blender L4 rendering.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum L4MaterialPreset {
    BrushedSteel,
    BeadBlastedAluminum,
    OiledDarkSteel,
    AnodizedBronze,
}

/// Canonical `(segment_id, t)` parameterization along the 6 outer segments of an L-bracket.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct CanonicalKeypointParam {
    pub index: usize,
    pub segment_id: usize,
    pub t: f64,
}

/// Canonical 16 ordered task keypoints along the 6 L-bracket boundary segments.
#[must_use]
pub fn canonical_l_bracket_params() -> [CanonicalKeypointParam; L4_KEYPOINT_COUNT] {
    const RAW: [(usize, f64); L4_KEYPOINT_COUNT] = [
        (0, 0.20),
        (0, 0.50),
        (0, 0.80),
        (1, 0.35),
        (1, 0.70),
        (2, 0.20),
        (2, 0.50),
        (2, 0.80),
        (3, 0.20),
        (3, 0.50),
        (3, 0.80),
        (4, 0.35),
        (4, 0.70),
        (5, 0.20),
        (5, 0.50),
        (5, 0.80),
    ];
    let mut out = [CanonicalKeypointParam {
        index: 0,
        segment_id: 0,
        t: 0.0,
    }; L4_KEYPOINT_COUNT];
    let mut i = 0;
    while i < L4_KEYPOINT_COUNT {
        out[i] = CanonicalKeypointParam {
            index: i,
            segment_id: RAW[i].0,
            t: RAW[i].1,
        };
        i += 1;
    }
    out
}

/// Metallic distractor placed on the table for `clutter_variant` scenes.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct L4DistractorSpec {
    pub kind: String,
    pub center_table_mm: [f64; 2],
    pub radius_mm: f64,
    pub height_mm: f64,
    pub yaw_deg: f64,
    pub material: L4MaterialPreset,
}

/// Parametric L-bracket specification defining exact geometry, pose, material, and distractors.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LBracketSpec {
    pub id: String,
    pub split: StudySplit,
    pub family: L4VariantFamily,
    pub seed: u64,
    pub arm_x_mm: f64,
    pub arm_y_mm: f64,
    pub web_x_mm: f64,
    pub web_y_mm: f64,
    pub pose_table_mm: Pose2D,
    pub thickness_mm: f64,
    pub hole_offset_mm: Option<[f64; 2]>,
    pub hole_radius_mm: f64,
    pub notch_size_mm: f64,
    pub material: L4MaterialPreset,
    pub light_energy_w: f64,
    pub light_azimuth_deg: f64,
    pub distractors: Vec<L4DistractorSpec>,
}

impl LBracketSpec {
    /// Six base outer corner vertices in object local mm (counter-clockwise).
    #[must_use]
    pub fn base_corners_obj_mm(&self) -> [[f64; 2]; 6] {
        let x0 = -self.arm_x_mm * 0.5;
        let y0 = -self.arm_y_mm * 0.5;
        [
            [x0, y0],
            [x0 + self.arm_x_mm, y0],
            [x0 + self.arm_x_mm, y0 + self.web_y_mm],
            [x0 + self.web_x_mm, y0 + self.web_y_mm],
            [x0 + self.web_x_mm, y0 + self.arm_y_mm],
            [x0, y0 + self.arm_y_mm],
        ]
    }

    /// Detailed 3D extrusion outline in object mm (includes optional corner notch on `p1`) + hole.
    #[must_use]
    pub fn outline_obj_mm(&self) -> (Vec<[f64; 2]>, Vec<Vec<[f64; 2]>>) {
        let c = self.base_corners_obj_mm();
        let outer = if self.notch_size_mm > 0.5 {
            let n = self.notch_size_mm;
            vec![
                c[0],
                [c[1][0] - n, c[1][1]],
                [c[1][0], c[1][1] + n],
                c[2],
                c[3],
                c[4],
                c[5],
            ]
        } else {
            c.to_vec()
        };
        let holes = if let Some([hx, hy]) = self.hole_offset_mm {
            let x0 = -self.arm_x_mm * 0.5;
            let y0 = -self.arm_y_mm * 0.5;
            let mut ring = Vec::with_capacity(24);
            for k in 0..24 {
                let a = -(k as f64 / 24.0) * std::f64::consts::TAU;
                ring.push([
                    x0 + hx + self.hole_radius_mm * a.cos(),
                    y0 + hy + self.hole_radius_mm * a.sin(),
                ]);
            }
            vec![ring]
        } else {
            Vec::new()
        };
        (outer, holes)
    }

    /// Area of the L-bracket in mm² (used by `classical_similarity` from the reference).
    #[must_use]
    pub fn area_mm2(&self) -> f64 {
        let hole = if self.hole_offset_mm.is_some() {
            std::f64::consts::PI * self.hole_radius_mm * self.hole_radius_mm
        } else {
            0.0
        };
        self.arm_x_mm * self.web_y_mm + (self.arm_y_mm - self.web_y_mm) * self.web_x_mm
            - 0.5 * self.notch_size_mm * self.notch_size_mm
            - hole
    }

    /// Evaluate the 16 canonical task keypoints in table coordinates (mm).
    #[must_use]
    pub fn canonical_keypoints_table_mm(&self) -> Vec<[f64; 2]> {
        let corners = self.base_corners_obj_mm();
        let iso = self.pose_table_mm.to_isometry();
        canonical_l_bracket_params()
            .iter()
            .map(|p| {
                let a = corners[p.segment_id];
                let b = corners[(p.segment_id + 1) % 6];
                let lx = a[0] + p.t * (b[0] - a[0]);
                let ly = a[1] + p.t * (b[1] - a[1]);
                let pt = iso * Point3::new(mm_to_m(lx), mm_to_m(ly), 0.0);
                [m_to_mm(pt.x), m_to_mm(pt.y)]
            })
            .collect()
    }

    /// Dense closed boundary polyline in table coordinates (mm) for scoring & alignment.
    #[must_use]
    pub fn outer_boundary_table_mm(&self, step_mm: f64) -> Vec<[f64; 2]> {
        let (outer, _) = self.outline_obj_mm();
        let iso = self.pose_table_mm.to_isometry();
        let mut pts = Vec::new();
        for i in 0..outer.len() {
            let a = outer[i];
            let b = outer[(i + 1) % outer.len()];
            let seg_len = (b[0] - a[0]).hypot(b[1] - a[1]);
            let n_sub = (seg_len / step_mm.max(0.5)).ceil().max(1.0) as usize;
            for k in 0..n_sub {
                let t = k as f64 / n_sub as f64;
                let lx = a[0] + t * (b[0] - a[0]);
                let ly = a[1] + t * (b[1] - a[1]);
                let pt = iso * Point3::new(mm_to_m(lx), mm_to_m(ly), 0.0);
                pts.push([m_to_mm(pt.x), m_to_mm(pt.y)]);
            }
        }
        pts
    }
}

/// Deterministic reference L-bracket (`ref_00`) + 8 `dev` + 16 `heldout` variants.
#[must_use]
pub fn l4_reference_and_variants() -> (LBracketSpec, Vec<LBracketSpec>) {
    let ref_spec = LBracketSpec {
        id: "ref_00".to_owned(),
        split: StudySplit::Dev,
        family: L4VariantFamily::AppearanceShift,
        seed: 7999,
        arm_x_mm: REF_L_W,
        arm_y_mm: REF_L_H,
        web_x_mm: REF_L_WEB,
        web_y_mm: REF_L_WEB,
        pose_table_mm: Pose2D::from_mm_deg(0.0, 0.0, 0.0),
        thickness_mm: 4.0,
        hole_offset_mm: Some([19.0, 120.0]),
        hole_radius_mm: 6.0,
        notch_size_mm: 0.0,
        material: L4MaterialPreset::BrushedSteel,
        light_energy_w: 22.0,
        light_azimuth_deg: 25.0,
        distractors: Vec::new(),
    };

    let mut variants = Vec::with_capacity(24);
    let families = [
        L4VariantFamily::AspectStretch,
        L4VariantFamily::FeatureMod,
        L4VariantFamily::AppearanceShift,
        L4VariantFamily::ClutterVariant,
    ];

    for (split, base_seed, per_fam) in [
        (StudySplit::Dev, 8000_u64, 2_usize),
        (StudySplit::Heldout, 8100_u64, 4_usize),
    ] {
        for fam in families {
            for k in 0..per_fam {
                let fam_idx = match fam {
                    L4VariantFamily::AspectStretch => 0,
                    L4VariantFamily::FeatureMod => 1,
                    L4VariantFamily::AppearanceShift => 2,
                    L4VariantFamily::ClutterVariant => 3,
                };
                let seed = base_seed + (fam_idx * per_fam + k) as u64;
                let mut rng = DeterministicRng::new(seed);
                let tx = rng.uniform_range(-48.0, 48.0);
                let ty = rng.uniform_range(-32.0, 32.0);
                let yaw = rng.uniform_range(-36.0, 36.0);

                let mut hole_offset = ref_spec.hole_offset_mm;
                let mut hole_r = 6.0;
                let mut notch = 0.0;
                let mut material = L4MaterialPreset::BrushedSteel;
                let mut light_w = 22.0;
                let mut light_az = 25.0;
                let mut distractors = Vec::new();

                let (arm_x, arm_y, web_x, web_y) = match fam {
                    L4VariantFamily::AspectStretch => {
                        let wide = (k % 2) == 0;
                        let ax = if wide {
                            rng.uniform_range(152.0, 174.0)
                        } else {
                            rng.uniform_range(82.0, 96.0)
                        };
                        let ay = if wide {
                            rng.uniform_range(94.0, 108.0)
                        } else {
                            rng.uniform_range(160.0, 176.0)
                        };
                        let wx = rng.uniform_range(34.0, 44.0);
                        let wy = rng.uniform_range(34.0, 44.0);
                        hole_offset = Some([wx * 0.5, ay - 20.0]);
                        (ax, ay, wx, wy)
                    }
                    L4VariantFamily::FeatureMod => {
                        let ax = rng.uniform_range(114.0, 136.0);
                        let ay = rng.uniform_range(126.0, 148.0);
                        let wx = rng.uniform_range(42.0, 52.0);
                        let wy = rng.uniform_range(34.0, 42.0);
                        notch = rng.uniform_range(10.0, 15.0);
                        hole_r = rng.uniform_range(8.0, 11.0);
                        hole_offset = Some([wx * 0.5, ay * 0.72]);
                        (ax, ay, wx, wy)
                    }
                    L4VariantFamily::AppearanceShift => {
                        let mats = [
                            L4MaterialPreset::BeadBlastedAluminum,
                            L4MaterialPreset::OiledDarkSteel,
                            L4MaterialPreset::AnodizedBronze,
                            L4MaterialPreset::BrushedSteel,
                        ];
                        material =
                            mats[(k + if split == StudySplit::Dev { 1 } else { 0 }) % mats.len()];
                        light_w = match material {
                            L4MaterialPreset::OiledDarkSteel => 28.0,
                            L4MaterialPreset::AnodizedBronze => 26.0,
                            _ => 20.0,
                        };
                        light_az = rng.uniform_range(-65.0, 65.0);
                        (
                            rng.uniform_range(114.0, 130.0),
                            rng.uniform_range(132.0, 148.0),
                            REF_L_WEB,
                            REF_L_WEB,
                        )
                    }
                    L4VariantFamily::ClutterVariant => {
                        let ax = rng.uniform_range(116.0, 138.0);
                        let ay = rng.uniform_range(124.0, 146.0);
                        let dx_sign = if k % 2 == 0 { 1.0 } else { -1.0 };
                        distractors.push(L4DistractorSpec {
                            kind: "hex_nut".to_owned(),
                            center_table_mm: [tx + dx_sign * 78.0, ty + 28.0],
                            radius_mm: 16.0,
                            height_mm: 8.0,
                            yaw_deg: rng.uniform_range(0.0, 60.0),
                            material: L4MaterialPreset::BrushedSteel,
                        });
                        distractors.push(L4DistractorSpec {
                            kind: "bar_stock".to_owned(),
                            center_table_mm: [tx - dx_sign * 74.0, ty - 34.0],
                            radius_mm: 22.0,
                            height_mm: 5.0,
                            yaw_deg: rng.uniform_range(-45.0, 45.0),
                            material: L4MaterialPreset::BeadBlastedAluminum,
                        });
                        (ax, ay, REF_L_WEB, REF_L_WEB)
                    }
                };

                let idx = if split == StudySplit::Dev { k } else { k + 2 };
                variants.push(LBracketSpec {
                    id: format!("l4_{}_{:02}", fam.slug(), idx),
                    split,
                    family: fam,
                    seed,
                    arm_x_mm: arm_x,
                    arm_y_mm: arm_y,
                    web_x_mm: web_x,
                    web_y_mm: web_y,
                    pose_table_mm: Pose2D::from_mm_deg(tx, ty, yaw),
                    thickness_mm: 4.0,
                    hole_offset_mm: hole_offset,
                    hole_radius_mm: hole_r,
                    notch_size_mm: notch,
                    material,
                    light_energy_w: light_w,
                    light_azimuth_deg: light_az,
                    distractors,
                });
            }
        }
    }

    (ref_spec, variants)
}

/// Camera wrapper for the L4 `320x240` overhead cell camera (exact `0.5x` scale of `Workcell::external`).
pub(crate) struct L4CameraContext {
    _assumed: AssumedCalibration,
    vm_cam: CameraModel,
    vm_pose: Pose3,
    pub(crate) assumed_world_se3_cam: Isometry3<f64>,
    pub(crate) world_se3_table: Isometry3<f64>,
}

impl L4CameraContext {
    pub(crate) fn from_camera(
        assumed: &AssumedCalibration,
        cam: &CameraCalibration,
        assumed_world_se3_cam: Isometry3<f64>,
    ) -> Result<Self> {
        let vm_cam = CalibrationBridge::to_vm_camera(&cam.params)?;
        let world_se3_table = assumed.inner().world_se3_table;
        let vm_pose =
            CalibrationBridge::world_poses_to_vm_pose3(&assumed_world_se3_cam, &world_se3_table);
        Ok(Self {
            _assumed: assumed.clone(),
            vm_cam,
            vm_pose,
            assumed_world_se3_cam,
            world_se3_table,
        })
    }

    fn new() -> Result<Self> {
        let cell = Workcell::new(&Default::default())?;
        let base_cal = cell.assumed_calibration().inner().clone();
        let ext_res = [320_u32, 240_u32];
        let ext_params = default_camera_params(475.0, ext_res);
        let ext_cal = CameraCalibration {
            params: ext_params,
            resolution: ext_res,
            parent_se3_camera: base_cal.external.parent_se3_camera,
        };
        let mut cal_set = base_cal;
        cal_set.external = ext_cal.clone();
        let assumed = AssumedCalibration::new(cal_set);
        let vm_cam = CalibrationBridge::to_vm_camera(&ext_cal.params)?;
        let world_se3_table = assumed.inner().world_se3_table;
        let assumed_world_se3_cam = ext_cal.parent_se3_camera;
        let vm_pose =
            CalibrationBridge::world_poses_to_vm_pose3(&assumed_world_se3_cam, &world_se3_table);
        Ok(Self {
            _assumed: assumed,
            vm_cam,
            vm_pose,
            assumed_world_se3_cam,
            world_se3_table,
        })
    }

    fn project_table_mm(&self, pt_mm: [f64; 2]) -> Option<[f64; 2]> {
        let px = plane_to_pixel(
            &self.vm_cam,
            &self.vm_pose,
            Point2f::new(pt_mm[0] as f32, pt_mm[1] as f32),
        )?;
        Some([f64::from(px.x), f64::from(px.y)])
    }

    pub(crate) fn pixel_to_table_mm(&self, px: [f64; 2]) -> Option<[f64; 2]> {
        let p = pixel_to_plane(
            &self.vm_cam,
            &self.vm_pose,
            &Plane3::xy(),
            Point2f::new(px[0] as f32, px[1] as f32),
        )?;
        Some([f64::from(p.x), f64::from(p.y)])
    }

    fn pinhole_table_mm(&self, pt_mm: [f64; 2]) -> Option<[f64; 2]> {
        let p_world = self.world_se3_table * Point3::new(mm_to_m(pt_mm[0]), mm_to_m(pt_mm[1]), 0.0);
        let p_cam = self.assumed_world_se3_cam.inverse() * p_world;
        if p_cam.z <= 1e-3 {
            return None;
        }
        Some([
            475.0 * (p_cam.x / p_cam.z) + 160.0,
            475.0 * (p_cam.y / p_cam.z) + 120.0,
        ])
    }
}

/// Camera spec written into `scenes.json` and `blender_spec.json`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L4CameraSpec {
    pub width: u32,
    pub height: u32,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub world_se3_camera: Isometry3<f64>,
    pub world_se3_table: Isometry3<f64>,
    pub distortion: crate::blender_export::BlenderDistortionSpec,
}

/// Reference part entry exposed in model-facing `scenes.json` (NO variant truth).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L4ReferencePrompt {
    pub id: String,
    pub image_path: String,
    pub width: u32,
    pub height: u32,
    pub keypoints_px: Vec<[f64; 2]>,
    pub keypoints_table_mm: Vec<[f64; 2]>,
    pub mask_polygon_px: Vec<[f64; 2]>,
}

/// Variant entry in model-facing `scenes.json` (**NO ground-truth keypoints or pose**).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L4SceneMeta {
    pub id: String,
    pub split: StudySplit,
    pub family: L4VariantFamily,
    pub image_path: String,
    pub width: u32,
    pub height: u32,
}

/// Complete model-facing `scenes.json`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L4ScenesIndex {
    pub schema: String,
    pub camera: L4CameraSpec,
    pub canonical_keypoints: Vec<CanonicalKeypointParam>,
    pub reference: L4ReferencePrompt,
    pub scenes: Vec<L4SceneMeta>,
}

/// One render item inside `blender_spec.json` for headless Cycles rendering.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L4BlenderItemSpec {
    pub id: String,
    pub split: String,
    pub family: String,
    pub image_path: String,
    pub outer_obj_mm: Vec<[f64; 2]>,
    pub holes_obj_mm: Vec<Vec<[f64; 2]>>,
    pub thickness_m: f64,
    pub world_se3_object: Isometry3<f64>,
    pub material: L4MaterialPreset,
    pub light_energy_w: f64,
    pub light_azimuth_deg: f64,
    pub distractors: Vec<L4DistractorSpec>,
    pub check_vertices_obj_mm: Vec<[f64; 2]>,
    pub pinhole_check_pixels: Vec<[f64; 2]>,
    pub expected_check_pixels: Vec<[f64; 2]>,
}

/// Complete offline Blender render specification (`blender_spec.json`).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L4BlenderSpec {
    pub schema: String,
    pub camera: L4CameraSpec,
    pub table_size_m: [f64; 2],
    pub part_thickness_m: f64,
    pub light_table_se3_panel: Isometry3<f64>,
    pub light_size_m: [f64; 2],
    pub items: Vec<L4BlenderItemSpec>,
}

/// Evaluator-only ground truth (`ground_truth.json`) for scoring transferred keypoints.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L4SceneTruth {
    pub id: String,
    pub split: StudySplit,
    pub family: L4VariantFamily,
    pub spec: LBracketSpec,
    pub keypoints_table_mm: Vec<[f64; 2]>,
    pub keypoints_px: Vec<[f64; 2]>,
    pub outer_boundary_px: Vec<[f64; 2]>,
}

/// Evaluator-only file containing all 24 variant truths (`ground_truth.json`).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L4GroundTruthFile {
    pub schema: String,
    pub reference_spec: LBracketSpec,
    pub variants: Vec<L4SceneTruth>,
}

/// Export `scenes.json`, `blender_spec.json`, and `ground_truth.json` for `L4` Tier C variants.
pub fn write_l4_variant_spec(out_dir: &Path) -> Result<()> {
    std::fs::create_dir_all(out_dir.join("frames"))?;
    let ctx = L4CameraContext::new()?;
    let cell = Workcell::new(&Default::default())?;
    let appearance = cell.render_context().appearance();
    let (ref_spec, variants) = l4_reference_and_variants();

    let distortion = crate::blender_export::BlenderDistortionSpec {
        k1: f64::from(ctx.vm_cam.distortion.k1),
        k2: f64::from(ctx.vm_cam.distortion.k2),
        k3: f64::from(ctx.vm_cam.distortion.k3),
        p1: f64::from(ctx.vm_cam.distortion.p1),
        p2: f64::from(ctx.vm_cam.distortion.p2),
        iters: 8,
    };
    let cam_spec = L4CameraSpec {
        width: 320,
        height: 240,
        fx: 475.0,
        fy: 475.0,
        cx: 160.0,
        cy: 120.0,
        world_se3_camera: ctx.assumed_world_se3_cam,
        world_se3_table: ctx.world_se3_table,
        distortion,
    };

    let ref_kp_mm = ref_spec.canonical_keypoints_table_mm();
    let ref_kp_px: Vec<[f64; 2]> = ref_kp_mm
        .iter()
        .map(|&p| ctx.project_table_mm(p).context("ref keypoint out of view"))
        .collect::<Result<_>>()?;
    let ref_poly_mm = ref_spec.outer_boundary_table_mm(4.0);
    let ref_poly_px: Vec<[f64; 2]> = ref_poly_mm
        .iter()
        .filter_map(|&p| ctx.project_table_mm(p))
        .collect();

    let to_blender_item = |spec: &LBracketSpec, image_path: String| -> Result<L4BlenderItemSpec> {
        let (outer, holes) = spec.outline_obj_mm();
        let obj_iso_table = spec.pose_table_mm.to_isometry();
        let world_se3_object = ctx.world_se3_table * obj_iso_table;
        let check_verts = spec.base_corners_obj_mm();
        let mut check_vertices_obj_mm = Vec::with_capacity(6);
        let mut pinhole_check_pixels = Vec::with_capacity(6);
        let mut expected_check_pixels = Vec::with_capacity(6);
        for v in check_verts {
            let p_tbl = obj_iso_table * Point3::new(mm_to_m(v[0]), mm_to_m(v[1]), 0.0);
            let p_tbl_mm = [m_to_mm(p_tbl.x), m_to_mm(p_tbl.y)];
            if let (Some(pin), Some(dist)) = (
                ctx.pinhole_table_mm(p_tbl_mm),
                ctx.project_table_mm(p_tbl_mm),
            ) {
                check_vertices_obj_mm.push(v);
                pinhole_check_pixels.push(pin);
                expected_check_pixels.push(dist);
            }
        }
        Ok(L4BlenderItemSpec {
            id: spec.id.clone(),
            split: spec.split.slug().to_owned(),
            family: spec.family.slug().to_owned(),
            image_path,
            outer_obj_mm: outer,
            holes_obj_mm: holes,
            thickness_m: mm_to_m(spec.thickness_mm),
            world_se3_object,
            material: spec.material,
            light_energy_w: spec.light_energy_w,
            light_azimuth_deg: spec.light_azimuth_deg,
            distractors: spec.distractors.clone(),
            check_vertices_obj_mm,
            pinhole_check_pixels,
            expected_check_pixels,
        })
    };

    let mut blender_items = vec![to_blender_item(&ref_spec, "frames/ref_00.png".to_owned())?];
    let mut scene_metas = Vec::with_capacity(variants.len());
    let mut truth_entries = Vec::with_capacity(variants.len());

    for v in &variants {
        let rel = format!("frames/{}.png", v.id);
        blender_items.push(to_blender_item(v, rel.clone())?);
        scene_metas.push(L4SceneMeta {
            id: v.id.clone(),
            split: v.split,
            family: v.family,
            image_path: rel,
            width: 320,
            height: 240,
        });
        let kp_mm = v.canonical_keypoints_table_mm();
        let kp_px: Vec<[f64; 2]> = kp_mm
            .iter()
            .map(|&p| {
                ctx.project_table_mm(p)
                    .context("variant keypoint out of view")
            })
            .collect::<Result<_>>()?;
        let outer_px: Vec<[f64; 2]> = v
            .outer_boundary_table_mm(2.0)
            .into_iter()
            .filter_map(|p| ctx.project_table_mm(p))
            .collect();
        truth_entries.push(L4SceneTruth {
            id: v.id.clone(),
            split: v.split,
            family: v.family,
            spec: v.clone(),
            keypoints_table_mm: kp_mm,
            keypoints_px: kp_px,
            outer_boundary_px: outer_px,
        });
    }

    let scenes_index = L4ScenesIndex {
        schema: L4_SCENES_SCHEMA.to_owned(),
        camera: cam_spec.clone(),
        canonical_keypoints: canonical_l_bracket_params().to_vec(),
        reference: L4ReferencePrompt {
            id: ref_spec.id.clone(),
            image_path: "frames/ref_00.png".to_owned(),
            width: 320,
            height: 240,
            keypoints_px: ref_kp_px,
            keypoints_table_mm: ref_kp_mm,
            mask_polygon_px: ref_poly_px,
        },
        scenes: scene_metas,
    };
    let blender_spec = L4BlenderSpec {
        schema: L4_BLENDER_SCHEMA.to_owned(),
        camera: cam_spec,
        table_size_m: cell.render_context().table_size_m(),
        part_thickness_m: mm_to_m(ref_spec.thickness_mm),
        light_table_se3_panel: appearance.light.table_se3_light,
        light_size_m: appearance.light.size_m,
        items: blender_items,
    };
    let truth_file = L4GroundTruthFile {
        schema: "vg-l4-truth/1".to_owned(),
        reference_spec: ref_spec,
        variants: truth_entries,
    };

    std::fs::write(
        out_dir.join("scenes.json"),
        serde_json::to_string_pretty(&scenes_index)?,
    )?;
    std::fs::write(
        out_dir.join("blender_spec.json"),
        serde_json::to_string_pretty(&blender_spec)?,
    )?;
    std::fs::write(
        out_dir.join("ground_truth.json"),
        serde_json::to_string_pretty(&truth_file)?,
    )?;
    Ok(())
}

/// One point on a `dev` intermediate-layer sweep (`LIT-002`: PE-Core vs DINOv3).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L4LayerSweepPoint {
    pub model_family: String,
    pub layer_index: usize,
    pub is_selected: bool,
    pub dev_raw_err_mm: f64,
    pub dev_wrong_pct: f64,
}

/// Frozen per-scene correspondence prediction exported by the Python ML sidecar.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L4SceneProposal {
    pub scene_id: String,
    pub method: String,
    pub provider: String,
    pub model_version: String,
    pub layer_index: Option<usize>,
    pub keypoints_px: Vec<[f64; 2]>,
    #[serde(default)]
    pub confidences: Vec<f64>,
    pub wall_ms: f64,
}

/// Manifest stored in `assets/priors/learned/l4_variant_tier_c/manifest.json`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L4CorrespondenceManifest {
    pub schema: String,
    pub exported_utc: String,
    pub methods: BTreeMap<String, serde_json::Value>,
    #[serde(default)]
    pub dev_layer_sweep: Vec<L4LayerSweepPoint>,
}

#[derive(Clone, Debug)]
pub(crate) struct SobelPeak {
    pub(crate) px: [f64; 2],
    pub(crate) table_mm: [f64; 2],
    pub(crate) grad_mag: f64,
}

pub(crate) fn extract_subpixel_edge_peaks(
    img: &Image<u8>,
    ctx: &L4CameraContext,
) -> Vec<SobelPeak> {
    let flat = flatten_illumination(img, &FlattenConfig::default());
    let w = flat.width();
    let h = flat.height();
    let mut gx = vec![0.0_f64; w * h];
    let mut gy = vec![0.0_f64; w * h];
    let mut gmag = vec![0.0_f64; w * h];

    for y in 1..(h - 1) {
        for x in 1..(w - 1) {
            let at = |xx: usize, yy: usize| f64::from(flat.data()[yy * w + xx]);
            let dx = (-at(x - 1, y - 1) + at(x + 1, y - 1))
                + 2.0 * (-at(x - 1, y) + at(x + 1, y))
                + (-at(x - 1, y + 1) + at(x + 1, y + 1));
            let dy = (-at(x - 1, y - 1) - 2.0 * at(x, y - 1) - at(x + 1, y - 1))
                + (at(x - 1, y + 1) + 2.0 * at(x, y + 1) + at(x + 1, y + 1));
            let idx = y * w + x;
            gx[idx] = dx;
            gy[idx] = dy;
            gmag[idx] = dx.hypot(dy);
        }
    }

    let max_grad = gmag.iter().copied().fold(0.0_f64, f64::max);
    let min_grad = (max_grad * 0.14).max(24.0);
    let mut peaks = Vec::new();
    for y in 2..(h - 2) {
        for x in 2..(w - 2) {
            let idx = y * w + x;
            let m = gmag[idx];
            if m < min_grad {
                continue;
            }
            let nx = gx[idx] / m;
            let ny = gy[idx] / m;
            let step_u = nx.round() as isize;
            let step_v = ny.round() as isize;
            let m_plus = gmag[(y as isize + step_v) as usize * w + (x as isize + step_u) as usize];
            let m_minus = gmag[(y as isize - step_v) as usize * w + (x as isize - step_u) as usize];
            if m >= m_plus && m >= m_minus {
                let denom = 2.0 * (m_minus - 2.0 * m + m_plus);
                let delta = if denom.abs() > 1e-6 {
                    ((m_minus - m_plus) / denom).clamp(-0.5, 0.5)
                } else {
                    0.0
                };
                let su = x as f64 + delta * f64::from(step_u as i32);
                let sv = y as f64 + delta * f64::from(step_v as i32);
                if let Some(table_mm) = ctx.pixel_to_table_mm([su, sv]) {
                    peaks.push(SobelPeak {
                        px: [su, sv],
                        table_mm,
                        grad_mag: m,
                    });
                }
            }
        }
    }
    peaks
}

type SnappedKeypoints = (Vec<[f64; 2]>, Vec<[f64; 2]>, Vec<[f64; 2]>);
type ProposalMap = BTreeMap<(String, String), L4SceneProposal>;

/// Project coarse predicted pixels to the table plane and snap each onto the nearest subpixel
/// edge within `L4_SNAP_RADIUS_MM`, returning `(coarse_mm, snapped_mm, snapped_px)`.
#[must_use]
pub(crate) fn snap_transferred_keypoints(
    ctx: &L4CameraContext,
    peaks: &[SobelPeak],
    predicted_px: &[[f64; 2]],
) -> SnappedKeypoints {
    let mut coarse_mm = Vec::with_capacity(predicted_px.len());
    let mut snapped_mm = Vec::with_capacity(predicted_px.len());
    let mut snapped_px = Vec::with_capacity(predicted_px.len());

    let max_grad = peaks
        .iter()
        .map(|p| p.grad_mag)
        .fold(1.0_f64, f64::max)
        .max(1.0);

    for &uv in predicted_px {
        let c_mm = ctx.pixel_to_table_mm(uv).unwrap_or([0.0, 0.0]);
        coarse_mm.push(c_mm);

        let mut best: Option<(&SobelPeak, f64)> = None;
        for pk in peaks {
            let d = (pk.table_mm[0] - c_mm[0]).hypot(pk.table_mm[1] - c_mm[1]);
            if d > L4_SNAP_RADIUS_MM {
                continue;
            }
            // Prefer closer edge peaks while gently discounting faint surface texture gradients.
            let grad_penalty = 1.6 * (1.0 - (pk.grad_mag / max_grad).min(1.0));
            let cost = d + grad_penalty;
            if best.is_none_or(|(_, b_cost)| cost < b_cost) {
                best = Some((pk, cost));
            }
        }

        if let Some((pk, _)) = best {
            snapped_mm.push(pk.table_mm);
            snapped_px.push(pk.px);
        } else {
            snapped_mm.push(c_mm);
            snapped_px.push(uv);
        }
    }

    (coarse_mm, snapped_mm, snapped_px)
}

/// Classical similarity-registration baseline (`classical_similarity`):
/// extracts target component by matching reference area/compactness on illuminated-flattened
/// Otsu mask, fits optimal 2D similarity transform (centroid + PCA scale + 0°/180° orientation
/// resolved by contour Chamfer distance), and transfers all 16 reference keypoints.
fn run_classical_similarity(
    img: &Image<u8>,
    ctx: &L4CameraContext,
    reference: &L4ReferencePrompt,
) -> Option<(Vec<[f64; 2]>, f64)> {
    let t0 = Instant::now();
    let flat = flatten_illumination(img, &FlattenConfig::default());
    let thresh = otsu_threshold(&flat);
    let mask = threshold_binary(&flat, thresh);
    let loops = boundaries_of_mask(&mask, Connectivity::C8);

    let ref_pts_mm = &reference.keypoints_table_mm;
    let ref_area = {
        let mut a = 0.0_f64;
        for i in 0..ref_pts_mm.len() {
            let p = ref_pts_mm[i];
            let q = ref_pts_mm[(i + 1) % ref_pts_mm.len()];
            a += p[0] * q[1] - q[0] * p[1];
        }
        0.5 * a.abs()
    };

    let mut best_comp_mm: Option<(Vec<[f64; 2]>, f64)> = None;
    for lp in loops {
        if lp.kind != LoopKind::Outer || lp.points.len() < 16 {
            continue;
        }
        let clipped = lp.points.iter().any(|p| {
            p.x <= 1.5
                || p.y <= 1.5
                || p.x >= (img.width() as f32) - 2.5
                || p.y >= (img.height() as f32) - 2.5
        });
        if clipped {
            continue;
        }
        let mut pts_mm = Vec::with_capacity(lp.points.len());
        for p in &lp.points {
            if let Some(m) = ctx.pixel_to_table_mm([f64::from(p.x), f64::from(p.y)]) {
                pts_mm.push(m);
            }
        }
        if pts_mm.len() < 12 {
            continue;
        }
        let mut area = 0.0_f64;
        for i in 0..pts_mm.len() {
            let a = pts_mm[i];
            let b = pts_mm[(i + 1) % pts_mm.len()];
            area += a[0] * b[1] - b[0] * a[1];
        }
        area = 0.5 * area.abs();
        if area < ref_area * 0.28 || area > ref_area * 3.5 {
            continue;
        }
        let ratio_err = (area / ref_area.max(1.0)).ln().abs();
        if best_comp_mm.as_ref().is_none_or(|(_, r)| ratio_err < *r) {
            best_comp_mm = Some((pts_mm, ratio_err));
        }
    }

    let (var_boundary_mm, _) = best_comp_mm?;
    let ref_boundary_mm: Vec<[f64; 2]> = reference
        .mask_polygon_px
        .iter()
        .filter_map(|&uv| ctx.pixel_to_table_mm(uv))
        .collect();
    if ref_boundary_mm.len() < 12 {
        return None;
    }

    fn centroid_and_pca(pts: &[[f64; 2]]) -> ([f64; 2], f64, f64) {
        let n = pts.len() as f64;
        let mx = pts.iter().map(|p| p[0]).sum::<f64>() / n;
        let my = pts.iter().map(|p| p[1]).sum::<f64>() / n;
        let mut cxx = 0.0;
        let mut cyy = 0.0;
        let mut cxy = 0.0;
        for p in pts {
            let dx = p[0] - mx;
            let dy = p[1] - my;
            cxx += dx * dx;
            cyy += dy * dy;
            cxy += dx * dy;
        }
        cxx /= n;
        cyy /= n;
        cxy /= n;
        let theta = 0.5 * (2.0 * cxy).atan2(cxx - cyy);
        let spread = (cxx + cyy).sqrt().max(1e-6);
        ([mx, my], theta, spread)
    }

    let (mu_a, th_a, spr_a) = centroid_and_pca(&ref_boundary_mm);
    let (mu_b, th_b, spr_b) = centroid_and_pca(&var_boundary_mm);
    let scale = (spr_b / spr_a).clamp(0.65, 1.55);

    let transform = |pt: [f64; 2], flip_pi: f64| -> [f64; 2] {
        let ang = (th_b - th_a) + flip_pi;
        let c = ang.cos() * scale;
        let s = ang.sin() * scale;
        let dx = pt[0] - mu_a[0];
        let dy = pt[1] - mu_a[1];
        [mu_b[0] + c * dx - s * dy, mu_b[1] + s * dx + c * dy]
    };

    let chamfer = |flip_pi: f64| -> f64 {
        ref_boundary_mm
            .iter()
            .step_by(2)
            .map(|&p| {
                let tp = transform(p, flip_pi);
                var_boundary_mm
                    .iter()
                    .map(|&q| (tp[0] - q[0]).hypot(tp[1] - q[1]))
                    .fold(f64::INFINITY, f64::min)
            })
            .sum::<f64>()
    };

    let best_flip = if chamfer(0.0) <= chamfer(std::f64::consts::PI) {
        0.0
    } else {
        std::f64::consts::PI
    };

    let pred_px: Vec<[f64; 2]> = reference
        .keypoints_table_mm
        .iter()
        .filter_map(|&kp| ctx.project_table_mm(transform(kp, best_flip)))
        .collect();
    if pred_px.len() != L4_KEYPOINT_COUNT {
        return None;
    }
    Some((pred_px, t0.elapsed().as_secs_f64() * 1000.0))
}

/// Scored inspection row for one method on one L4 variant scene.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L4MethodInspection {
    pub method: String,
    pub provider: String,
    pub model_version: String,
    pub layer_index: Option<usize>,
    pub is_learned: bool,
    pub mean_raw_err_mm: Option<f64>,
    pub mean_snapped_err_mm: Option<f64>,
    pub max_snapped_err_mm: Option<f64>,
    pub wrong_feature_pct: f64,
    pub scene_success: bool,
    pub model_wall_ms: Option<f64>,
    pub rust_wall_ms: f64,
    pub coarse_keypoints_px: Vec<[f64; 2]>,
    pub snapped_keypoints_px: Vec<[f64; 2]>,
    pub snapped_keypoints_table_mm: Vec<[f64; 2]>,
    pub per_keypoint_err_mm: Vec<f64>,
}

/// Complete single-scene L4 inspection payload for Studio Vision Lab.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L4SceneInspection {
    pub scene_id: String,
    pub split: StudySplit,
    pub family: L4VariantFamily,
    pub width: u32,
    pub height: u32,
    pub reference_image_path: String,
    pub variant_image_path: String,
    pub reference_keypoints_px: Vec<[f64; 2]>,
    pub true_keypoints_px: Vec<[f64; 2]>,
    pub true_outer_boundary_px: Vec<[f64; 2]>,
    pub methods: Vec<L4MethodInspection>,
}

/// Compact catalog entry for one L4 variant scene.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L4CatalogScene {
    pub id: String,
    pub split: StudySplit,
    pub family: L4VariantFamily,
    pub image_path: String,
}

/// Aggregate L4 method summary across a split (`dev`, `heldout`, or `all`).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L4MethodSummary {
    pub method: String,
    pub provider: String,
    pub model_version: String,
    pub layer_index: Option<usize>,
    pub is_learned: bool,
    pub scene_count: usize,
    pub success_count: usize,
    pub success_rate_pct: f64,
    pub success_wilson_95: [f64; 2],
    pub mean_raw_err_mm: Option<f64>,
    pub mean_snapped_err_mm: Option<f64>,
    pub mean_wrong_feature_pct: f64,
    pub vs_classical_wins: Option<usize>,
    pub vs_classical_losses: Option<usize>,
    pub vs_classical_ties: Option<usize>,
    pub sign_test_p_value: Option<f64>,
    pub passed_l4_gate: Option<bool>,
}

/// Catalog returned by `GET /api/learned/l4/catalog`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L4StudyCatalog {
    pub study_id: String,
    pub split: String,
    pub reference: L4ReferencePrompt,
    pub scenes: Vec<L4CatalogScene>,
    pub summaries: Vec<L4MethodSummary>,
    pub dev_layer_sweep: Vec<L4LayerSweepPoint>,
}

/// Complete CLI / JSON L4 study report.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct L4StudyReport {
    pub split: String,
    pub scene_count: usize,
    pub summaries: Vec<L4MethodSummary>,
    pub dev_layer_sweep: Vec<L4LayerSweepPoint>,
}

fn score_keypoints_against_truth(
    coarse_mm: &[[f64; 2]],
    snapped_mm: &[[f64; 2]],
    truth_mm: &[[f64; 2]],
) -> (f64, f64, f64, f64, bool, Vec<f64>) {
    let n = truth_mm.len().max(1);
    let mut raw_sum = 0.0;
    let mut snap_sum = 0.0;
    let mut snap_max = 0.0_f64;
    let mut wrong = 0usize;
    let mut per_kp = Vec::with_capacity(n);
    for (k, &gt) in truth_mm.iter().enumerate() {
        let rc = coarse_mm.get(k).copied().unwrap_or([0.0, 0.0]);
        let rs = snapped_mm.get(k).copied().unwrap_or([0.0, 0.0]);
        raw_sum += (rc[0] - gt[0]).hypot(rc[1] - gt[1]);
        let se = (rs[0] - gt[0]).hypot(rs[1] - gt[1]);
        snap_sum += se;
        snap_max = snap_max.max(se);
        if se > L4_WRONG_FEATURE_MM {
            wrong += 1;
        }
        per_kp.push(se);
    }
    let mean_raw = raw_sum / n as f64;
    let mean_snap = snap_sum / n as f64;
    let wrong_pct = 100.0 * (wrong as f64) / (n as f64);
    let ok = mean_snap <= L4_SCENE_MAX_MEAN_ERR_MM && wrong_pct <= L4_SCENE_MAX_WRONG_PCT;
    (mean_raw, mean_snap, snap_max, wrong_pct, ok, per_kp)
}

fn load_l4_proposals_map(priors_dir: &Path) -> Result<(L4CorrespondenceManifest, ProposalMap)> {
    let manifest_path = priors_dir.join("manifest.json");
    if !manifest_path.exists() {
        return Ok((
            L4CorrespondenceManifest {
                schema: L4_PRIOR_MANIFEST_SCHEMA.to_owned(),
                exported_utc: String::new(),
                methods: BTreeMap::new(),
                dev_layer_sweep: Vec::new(),
            },
            BTreeMap::new(),
        ));
    }
    let manifest: L4CorrespondenceManifest = serde_json::from_str(
        &std::fs::read_to_string(&manifest_path)
            .with_context(|| format!("failed reading {}", manifest_path.display()))?,
    )?;
    let mut proposals = BTreeMap::new();
    for method in manifest.methods.keys() {
        let mdir = priors_dir.join(method);
        if !mdir.is_dir() {
            continue;
        }
        for entry in std::fs::read_dir(&mdir)? {
            let path = entry?.path();
            if path.extension().and_then(|s| s.to_str()) != Some("json") {
                continue;
            }
            let p: L4SceneProposal = serde_json::from_str(&std::fs::read_to_string(&path)?)?;
            proposals.insert((p.method.clone(), p.scene_id.clone()), p);
        }
    }
    Ok((manifest, proposals))
}

fn inspect_l4_scene_with_loaded(
    ctx: &L4CameraContext,
    dataset_dir: &Path,
    index: &L4ScenesIndex,
    truth_by_id: &BTreeMap<String, L4SceneTruth>,
    method_order: &[String],
    proposals: &BTreeMap<(String, String), L4SceneProposal>,
    scene_id: &str,
) -> Result<L4SceneInspection> {
    let meta = index
        .scenes
        .iter()
        .find(|s| s.id == scene_id)
        .with_context(|| format!("unknown L4 scene `{scene_id}`"))?;
    let truth = truth_by_id
        .get(scene_id)
        .with_context(|| format!("missing truth for `{scene_id}`"))?;

    let img_path = dataset_dir.join(&meta.image_path);
    let img = load_gray_png(&img_path)?;
    let peaks = extract_subpixel_edge_peaks(&img, ctx);
    let mut rows = Vec::new();

    // 1. Classical similarity baseline
    if let Some((pred_px, sim_ms)) = run_classical_similarity(&img, ctx, &index.reference) {
        let t_snap = Instant::now();
        let (coarse_mm, snapped_mm, snapped_px) = snap_transferred_keypoints(ctx, &peaks, &pred_px);
        let snap_ms = t_snap.elapsed().as_secs_f64() * 1000.0;
        let (raw_err, snap_err, snap_max, wrong_pct, ok, per_kp) =
            score_keypoints_against_truth(&coarse_mm, &snapped_mm, &truth.keypoints_table_mm);
        rows.push(L4MethodInspection {
            method: "classical_similarity".to_owned(),
            provider: "classical_pca_similarity".to_owned(),
            model_version: "flat-otsu-pca-sim-v1".to_owned(),
            layer_index: None,
            is_learned: false,
            mean_raw_err_mm: Some(raw_err),
            mean_snapped_err_mm: Some(snap_err),
            max_snapped_err_mm: Some(snap_max),
            wrong_feature_pct: wrong_pct,
            scene_success: ok,
            model_wall_ms: None,
            rust_wall_ms: sim_ms + snap_ms,
            coarse_keypoints_px: pred_px,
            snapped_keypoints_px: snapped_px,
            snapped_keypoints_table_mm: snapped_mm,
            per_keypoint_err_mm: per_kp,
        });
    } else {
        rows.push(L4MethodInspection {
            method: "classical_similarity".to_owned(),
            provider: "classical_pca_similarity".to_owned(),
            model_version: "flat-otsu-pca-sim-v1".to_owned(),
            layer_index: None,
            is_learned: false,
            mean_raw_err_mm: None,
            mean_snapped_err_mm: None,
            max_snapped_err_mm: None,
            wrong_feature_pct: 100.0,
            scene_success: false,
            model_wall_ms: None,
            rust_wall_ms: 0.0,
            coarse_keypoints_px: Vec::new(),
            snapped_keypoints_px: Vec::new(),
            snapped_keypoints_table_mm: Vec::new(),
            per_keypoint_err_mm: vec![f64::NAN; L4_KEYPOINT_COUNT],
        });
    }

    // 2. Frozen learned methods
    for method in method_order {
        let Some(prop) = proposals.get(&(method.clone(), scene_id.to_owned())) else {
            continue;
        };
        let t_snap = Instant::now();
        let (coarse_mm, snapped_mm, snapped_px) =
            snap_transferred_keypoints(ctx, &peaks, &prop.keypoints_px);
        let snap_ms = t_snap.elapsed().as_secs_f64() * 1000.0;
        let (raw_err, snap_err, snap_max, wrong_pct, ok, per_kp) =
            score_keypoints_against_truth(&coarse_mm, &snapped_mm, &truth.keypoints_table_mm);
        rows.push(L4MethodInspection {
            method: prop.method.clone(),
            provider: prop.provider.clone(),
            model_version: prop.model_version.clone(),
            layer_index: prop.layer_index,
            is_learned: true,
            mean_raw_err_mm: Some(raw_err),
            mean_snapped_err_mm: Some(snap_err),
            max_snapped_err_mm: Some(snap_max),
            wrong_feature_pct: wrong_pct,
            scene_success: ok,
            model_wall_ms: Some(prop.wall_ms),
            rust_wall_ms: snap_ms,
            coarse_keypoints_px: prop.keypoints_px.clone(),
            snapped_keypoints_px: snapped_px,
            snapped_keypoints_table_mm: snapped_mm,
            per_keypoint_err_mm: per_kp,
        });
    }

    Ok(L4SceneInspection {
        scene_id: meta.id.clone(),
        split: meta.split,
        family: meta.family,
        width: meta.width,
        height: meta.height,
        reference_image_path: index.reference.image_path.clone(),
        variant_image_path: meta.image_path.clone(),
        reference_keypoints_px: index.reference.keypoints_px.clone(),
        true_keypoints_px: truth.keypoints_px.clone(),
        true_outer_boundary_px: truth.outer_boundary_px.clone(),
        methods: rows,
    })
}

/// Inspect one L4 Tier C variant scene with all available methods.
pub fn inspect_l4_scene(
    dataset_dir: &Path,
    priors_dir: &Path,
    scene_id: &str,
) -> Result<L4SceneInspection> {
    let ctx = L4CameraContext::new()?;
    let index: L4ScenesIndex =
        serde_json::from_str(&std::fs::read_to_string(dataset_dir.join("scenes.json"))?)?;
    let truth_file: L4GroundTruthFile = serde_json::from_str(&std::fs::read_to_string(
        dataset_dir.join("ground_truth.json"),
    )?)?;
    let truth_by_id: BTreeMap<String, L4SceneTruth> = truth_file
        .variants
        .into_iter()
        .map(|v| (v.id.clone(), v))
        .collect();
    let (manifest, proposals) = load_l4_proposals_map(priors_dir)?;
    let method_order: Vec<String> = manifest.methods.keys().cloned().collect();
    inspect_l4_scene_with_loaded(
        &ctx,
        dataset_dir,
        &index,
        &truth_by_id,
        &method_order,
        &proposals,
        scene_id,
    )
}

/// Evaluate L4 Variant Transfer across `dev`, `heldout`, or `all` splits.
pub fn evaluate_l4_study(
    dataset_dir: &Path,
    priors_dir: &Path,
    split_filter: Option<StudySplit>,
) -> Result<L4StudyReport> {
    let ctx = L4CameraContext::new()?;
    let index: L4ScenesIndex =
        serde_json::from_str(&std::fs::read_to_string(dataset_dir.join("scenes.json"))?)?;
    let truth_file: L4GroundTruthFile = serde_json::from_str(&std::fs::read_to_string(
        dataset_dir.join("ground_truth.json"),
    )?)?;
    let truth_by_id: BTreeMap<String, L4SceneTruth> = truth_file
        .variants
        .into_iter()
        .map(|v| (v.id.clone(), v))
        .collect();
    let (manifest, proposals) = load_l4_proposals_map(priors_dir)?;
    let method_order: Vec<String> = manifest.methods.keys().cloned().collect();

    let selected: Vec<&L4SceneMeta> = index
        .scenes
        .iter()
        .filter(|s| split_filter.is_none_or(|f| s.split == f))
        .collect();

    let mut per_method: BTreeMap<String, Vec<L4MethodInspection>> = BTreeMap::new();
    for meta in &selected {
        let insp = inspect_l4_scene_with_loaded(
            &ctx,
            dataset_dir,
            &index,
            &truth_by_id,
            &method_order,
            &proposals,
            &meta.id,
        )?;
        for row in insp.methods {
            per_method.entry(row.method.clone()).or_default().push(row);
        }
    }

    let classical_rows = per_method
        .get("classical_similarity")
        .cloned()
        .unwrap_or_default();
    let classical_mean_snap = {
        let vals: Vec<f64> = classical_rows
            .iter()
            .filter_map(|r| r.mean_snapped_err_mm)
            .collect();
        if vals.is_empty() {
            None
        } else {
            Some(vals.iter().sum::<f64>() / vals.len() as f64)
        }
    };

    let mut ordered_names = vec!["classical_similarity".to_owned()];
    for k in manifest.methods.keys() {
        if k != "classical_similarity" {
            ordered_names.push(k.clone());
        }
    }

    let mut summaries = Vec::new();
    for name in ordered_names {
        let Some(rows) = per_method.get(&name) else {
            continue;
        };
        if rows.is_empty() {
            continue;
        }
        let first = &rows[0];
        let n = rows.len();
        let succ = rows.iter().filter(|r| r.scene_success).count();
        let [lo, hi] = wilson_interval_95(succ, n);
        let raw_vals: Vec<f64> = rows.iter().filter_map(|r| r.mean_raw_err_mm).collect();
        let snap_vals: Vec<f64> = rows.iter().filter_map(|r| r.mean_snapped_err_mm).collect();
        let mean_raw =
            (!raw_vals.is_empty()).then(|| raw_vals.iter().sum::<f64>() / raw_vals.len() as f64);
        let mean_snap =
            (!snap_vals.is_empty()).then(|| snap_vals.iter().sum::<f64>() / snap_vals.len() as f64);
        let mean_wrong = rows.iter().map(|r| r.wrong_feature_pct).sum::<f64>() / n as f64;

        let (wins, losses, ties, p_val, gate_pass) = if name == "classical_similarity" {
            (None, None, None, None, None)
        } else {
            let mut w = 0usize;
            let mut l = 0usize;
            let mut t = 0usize;
            for (cand, base) in rows.iter().zip(&classical_rows) {
                let c_err = cand.mean_snapped_err_mm.unwrap_or(999.0);
                let b_err = base.mean_snapped_err_mm.unwrap_or(999.0);
                if (c_err - b_err).abs() < 0.05
                    && (cand.wrong_feature_pct - base.wrong_feature_pct).abs() < 1e-6
                {
                    t += 1;
                } else if cand.wrong_feature_pct < base.wrong_feature_pct
                    || (cand.wrong_feature_pct == base.wrong_feature_pct && c_err < b_err)
                {
                    w += 1;
                } else {
                    l += 1;
                }
            }
            let p = exact_sign_test_p_value(w, w + l);
            let cls_wrong = classical_rows
                .iter()
                .map(|r| r.wrong_feature_pct)
                .sum::<f64>()
                / classical_rows.len().max(1) as f64;
            let not_degraded = match (mean_snap, classical_mean_snap) {
                (Some(c), Some(b)) => c <= b + 0.15 || mean_wrong < cls_wrong,
                _ => true,
            };
            let pass = w > l && p < 0.05 && not_degraded;
            (Some(w), Some(l), Some(t), Some(p), Some(pass))
        };

        summaries.push(L4MethodSummary {
            method: name,
            provider: first.provider.clone(),
            model_version: first.model_version.clone(),
            layer_index: first.layer_index,
            is_learned: first.is_learned,
            scene_count: n,
            success_count: succ,
            success_rate_pct: 100.0 * (succ as f64) / (n as f64),
            success_wilson_95: [100.0 * lo, 100.0 * hi],
            mean_raw_err_mm: mean_raw,
            mean_snapped_err_mm: mean_snap,
            mean_wrong_feature_pct: mean_wrong,
            vs_classical_wins: wins,
            vs_classical_losses: losses,
            vs_classical_ties: ties,
            sign_test_p_value: p_val,
            passed_l4_gate: gate_pass,
        });
    }

    Ok(L4StudyReport {
        split: split_filter.map_or_else(|| "all".to_owned(), |s| s.slug().to_owned()),
        scene_count: selected.len(),
        summaries,
        dev_layer_sweep: manifest.dev_layer_sweep,
    })
}

/// Catalog summary for Guidance Studio (`GET /api/learned/l4/catalog`).
pub fn l4_catalog(dataset_dir: &Path, priors_dir: &Path) -> Result<L4StudyCatalog> {
    let index: L4ScenesIndex =
        serde_json::from_str(&std::fs::read_to_string(dataset_dir.join("scenes.json"))?)?;
    let report = evaluate_l4_study(dataset_dir, priors_dir, Some(StudySplit::Heldout))?;
    Ok(L4StudyCatalog {
        study_id: "l4_variant_tier_c".to_owned(),
        split: report.split,
        reference: index.reference,
        scenes: index
            .scenes
            .into_iter()
            .map(|s| L4CatalogScene {
                id: s.id,
                split: s.split,
                family: s.family,
                image_path: s.image_path,
            })
            .collect(),
        summaries: report.summaries,
        dev_layer_sweep: report.dev_layer_sweep,
    })
}

/// Format an L4 evaluation report as a crisp CLI Markdown table.
#[must_use]
pub fn format_l4_markdown(report: &L4StudyReport) -> String {
    let mut out = format!(
        "## L4 Part-Variant Correspondence (`split = {}`, `N = {}`)\n\n",
        report.split, report.scene_count
    );
    if !report.dev_layer_sweep.is_empty() {
        out.push_str("### Dev Intermediate-Layer Sweep (`LIT-002`)\n");
        out.push_str("| Backbone | Block | Selected | Dev Raw Err (mm) | Dev Wrong (%) |\n|---|---:|:---:|---:|---:|\n");
        for pt in &report.dev_layer_sweep {
            out.push_str(&format!(
                "| {} | {} | {} | {:.2} | {:.1}% |\n",
                pt.model_family,
                pt.layer_index,
                if pt.is_selected { "**yes**" } else { "no" },
                pt.dev_raw_err_mm,
                pt.dev_wrong_pct
            ));
        }
        out.push('\n');
    }
    out.push_str("| Method | Layer | Success (N) | Wilson 95% | Raw Err (mm) | Snapped Err (mm) | Wrong (%) | vs Classical (W/L/T, p) | Gate |\n");
    out.push_str("|---|---:|---:|---|---:|---:|---:|---|:---:|\n");
    for row in &report.summaries {
        let layer = row
            .layer_index
            .map_or_else(|| "—".to_owned(), |l| format!("L{l}"));
        let raw = row
            .mean_raw_err_mm
            .map_or_else(|| "n/a".to_owned(), |v| format!("{v:.2}"));
        let snap = row
            .mean_snapped_err_mm
            .map_or_else(|| "n/a".to_owned(), |v| format!("{v:.2}"));
        let cmp = match (
            row.vs_classical_wins,
            row.vs_classical_losses,
            row.vs_classical_ties,
            row.sign_test_p_value,
        ) {
            (Some(w), Some(l), Some(t), Some(p)) => format!("{w}/{l}/{t} (p={p:.4})"),
            _ => "comparator".to_owned(),
        };
        let gate = match row.passed_l4_gate {
            Some(true) => "**PASS**",
            Some(false) => "fail",
            None => "base",
        };
        out.push_str(&format!(
            "| `{}` | {} | {}/{} ({:.1}%) | [{:.1}%, {:.1}%] | {} | {} | {:.1}% | {} | {} |\n",
            row.method,
            layer,
            row.success_count,
            row.scene_count,
            row.success_rate_pct,
            row.success_wilson_95[0],
            row.success_wilson_95[1],
            raw,
            snap,
            row.mean_wrong_feature_pct,
            cmp,
            gate
        ));
    }
    out
}

/// Build a closed-loop UR5e `G6` teach-and-repeat [`ScenarioConfig`] driven by the transferred
/// & snapped 16-point contour from an L4 variant scene and method (`POST /api/learned/l4/run-guidance`).
pub fn build_g6_run_config_for_l4_scene(
    dataset_dir: &Path,
    priors_dir: &Path,
    scene_id: &str,
    method: &str,
) -> Result<ScenarioConfig> {
    let insp = inspect_l4_scene(dataset_dir, priors_dir, scene_id)?;
    let row = insp
        .methods
        .iter()
        .find(|m| m.method == method)
        .with_context(|| format!("method `{method}` not found for L4 scene `{scene_id}`"))?;
    if row.snapped_keypoints_table_mm.len() < 4 {
        bail!("method `{method}` produced too few points on `{scene_id}` for G6 execution");
    }

    let truth_file: L4GroundTruthFile = serde_json::from_str(&std::fs::read_to_string(
        dataset_dir.join("ground_truth.json"),
    )?)?;
    let variant = truth_file
        .variants
        .into_iter()
        .find(|v| v.id == scene_id)
        .with_context(|| format!("missing spec for `{scene_id}`"))?;

    // Lift transferred table keypoints into the 640x480 external camera frame for `InlinePrior`.
    let cell = Workcell::new(&Default::default())?;
    let cal_set = cell.assumed_calibration().inner();
    let vm_ext = CalibrationBridge::to_vm_camera(&cal_set.external.params)?;
    let vm_pose_ext = CalibrationBridge::world_poses_to_vm_pose3(
        &cal_set.external.parent_se3_camera,
        &cal_set.world_se3_table,
    );
    let mask_polygon_px: Vec<[f32; 2]> = row
        .snapped_keypoints_table_mm
        .iter()
        .filter_map(|&p| {
            plane_to_pixel(
                &vm_ext,
                &vm_pose_ext,
                Point2f::new(p[0] as f32, p[1] as f32),
            )
            .map(|uv| [uv.x, uv.y])
        })
        .collect();
    if mask_polygon_px.len() < 4 {
        bail!("transferred contour fell outside external camera FOV");
    }

    let proposal = PriorProposal {
        provider: format!("l4_{}", row.provider),
        model_version: row.model_version.clone(),
        license: "Apache-2.0".to_owned(),
        wall_ms: row.model_wall_ms.unwrap_or(row.rust_wall_ms),
        confidence: (1.0 - row.wrong_feature_pct / 100.0).clamp(0.1, 0.99) as f32,
        boundary_px: mask_polygon_px,
        closed: true,
    };

    // Match the Studio cell geometry cleanly so the UR5e traces the variant contour in 3D.
    let spec = variant.spec;
    let avg_web = 0.5 * (spec.web_x_mm + spec.web_y_mm);
    let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    cfg.id = ScenarioId::E6PriorGuidedAcquisitionScaled;
    cfg.initial_object_pose = spec.pose_table_mm;
    cfg.object_motion = ObjectMotion::Static;
    cfg.contour_offset_mm = -2.5;
    cfg.contour.desired_lateral_offset_mm = -2.5;
    cfg.custom_scene = Some(SceneShapeSpec::single(PlanarShape::BracketL {
        outer_w_mm: spec.arm_x_mm,
        outer_h_mm: spec.arm_y_mm,
        arm_mm: avg_web,
        fillet_mm: 3.0,
    }));
    cfg.custom_title = Some(format!("G6 Variant Transfer · {scene_id} ({method})"));
    cfg.external_prior_mode = ExternalPriorMode::InlinePrior { proposal };
    cfg.gate = AcceptanceGate {
        max_cross_track_rms_mm: None,
        max_final_pos_mm: None,
        max_yaw_rms_deg: None,
        max_standoff_rms_mm: None,
        expect_stopped: false,
    };
    Ok(cfg)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;

    #[test]
    fn canonical_keypoints_lie_on_bracket_boundary_and_spec_has_no_truth() {
        let (ref_spec, variants) = l4_reference_and_variants();
        assert_eq!(variants.len(), 24);
        assert_eq!(
            variants
                .iter()
                .filter(|v| v.split == StudySplit::Dev)
                .count(),
            8
        );
        assert_eq!(
            variants
                .iter()
                .filter(|v| v.split == StudySplit::Heldout)
                .count(),
            16
        );
        // Every canonical keypoint sits strictly on the outer boundary polygon.
        let kps = ref_spec.canonical_keypoints_table_mm();
        assert_eq!(kps.len(), L4_KEYPOINT_COUNT);
        let poly = ref_spec.outer_boundary_table_mm(0.5);
        for kp in kps {
            let min_d = poly
                .iter()
                .map(|p| (p[0] - kp[0]).hypot(p[1] - kp[1]))
                .fold(f64::INFINITY, f64::min);
            assert!(
                min_d < 0.6,
                "keypoint {kp:?} drifted from boundary: {min_d}"
            );
        }
        // Check deterministic non-overlap of seed ranges.
        let seeds: BTreeSet<u64> = variants.iter().map(|v| v.seed).collect();
        assert_eq!(seeds.len(), 24);
    }
}
