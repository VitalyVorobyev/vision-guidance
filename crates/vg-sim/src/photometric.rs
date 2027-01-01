//! Shared physical photometric renderer backed by `calib-light-physics` (`F24`)
//! with robot arm link occlusion and cast shadows (`F16`).
//!
//! Uses `calib-light-physics` for SI LED radiance/irradiance, Conductor & Dielectric
//! GGX BRDF with Fresnel `(Rs, Rp)` polarization filtering, thin-lens Depth-of-Field
//! CoC PSF convolution, and EMVA 1288 Poisson shot + Gaussian read noise readout.

use std::f64::consts::{PI, SQRT_2};
use std::ops::RangeInclusive;

use calib_light_physics::camera::{CameraSpec, imx287_with_8mm_smount};
use calib_light_physics::material::{DiffuseCoupling, SurfaceModel, TargetMaterial};
use calib_light_physics::optics::PointBlur;
use calib_light_physics::photometry::CameraPhotometry;
use calib_light_physics::radiometry::evaluate_surface_electrons_with_occluder_fn;
use calib_light_physics::sensor::{convolve_separable_aniso_serial, readout_pixel_emva1288};
use calib_light_physics::source::{BeamProfile, MountFrame, PolarizationState, ResolvedSource};
use calib_light_physics::units::{SpectralCurve, Tagged};
use nalgebra::{Isometry3, Point3, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::DeterministicRng;
use vg_core::frames::MM_PER_M;
use vision_metrology::Image;

use crate::lighting::CellRenderContext;
use crate::raster::Shading;
use crate::raster::{RayCache, RenderConfig};
use crate::shapes::{PlanarShape, SceneShapeSpec};
use crate::workcell::Workcell;

/// Physical material presets shared via `calib-light-physics`.
///
/// [`Self::to_target_material`] reflects at most the light it receives (diffuse plus specular
/// directional albedo ≤ 1 from 0° to 85°, `photometric_mesh_materials_conserve_energy`): the
/// two metals have no subsurface diffuse, their diffuse lobe is a sheen of Fresnel-reflected
/// light the finish scatters out of the GGX lobe, at most `(1 − specular_scale) · R(0°)`. The
/// planar renderer still uses [`Self::planar_legacy_material`] (backlog `F38`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum PhotometricMaterialPreset {
    /// Brushed steel.
    #[default]
    BrushedSteel,
    /// Machined aluminium.
    MachinedAluminum,
    /// Dark anodised surface.
    AnodizedDark,
    /// Matt ceramic.
    CeramicMatte,
    /// Glossy glass.
    GlossyGlass,
}

impl PhotometricMaterialPreset {
    /// Convert preset into a `calib-light-physics` [`TargetMaterial`].
    ///
    /// - `BrushedSteel`: upstream [`TargetMaterial::brushed_steel_default`] (iron `(n, k)`,
    ///   Johnson & Christy 1974; `R(0°)` 0.51 at 525 nm, GGX roughness 0.22, specular scale
    ///   0.85, sheen 0.07). Until 2026-12-10 it was upstream brushed *aluminium* constants
    ///   with a paint-like diffuse 0.28: directional albedo 1.055 at 0°.
    /// - `MachinedAluminum`: aluminium `(n, k)` at 525 nm (`R(0°)` 0.923), GGX roughness 0.14;
    ///   the turned finish scatters 10 % of the mirror reflection (specular scale 0.9) into a
    ///   sheen of 0.09 ≤ `0.1 · R(0°)`. Until 2026-12-10: specular scale 1.0 and diffuse 0.24,
    ///   directional albedo 1.162 at 0°.
    /// - `AnodizedDark`: dark dielectric (diffuse 0.065, Schlick `F0` 0.04 at scale 0.35).
    /// - `CeramicMatte`, `GlossyGlass`: the upstream presets.
    ///
    /// Used by the photometric mesh renderer.
    #[must_use]
    pub fn to_target_material(self) -> TargetMaterial {
        match self {
            Self::BrushedSteel => TargetMaterial::brushed_steel_default(),
            Self::MachinedAluminum => TargetMaterial {
                name: "Machined Aluminum".into(),
                surface_model: SurfaceModel::Conductor {
                    refractive_index_n: Tagged::assumed(
                        SpectralCurve::constant(0.86),
                        Some("Nominal aluminum refractive index at 525 nm".into()),
                    ),
                    extinction_k: Tagged::assumed(
                        SpectralCurve::constant(6.42),
                        Some("Nominal aluminum extinction coefficient at 525 nm".into()),
                    ),
                },
                white_diffuse: Tagged::assumed(
                    SpectralCurve::constant(0.09),
                    Some("Turning-mark sheen: at most (1 - specular_scale) * R0 = 0.092".into()),
                ),
                black_diffuse: Tagged::assumed(SpectralCurve::constant(0.025), None),
                specular_f0: Tagged::assumed(SpectralCurve::constant(0.88), None),
                ggx_roughness: Tagged::assumed(0.14, None),
                specular_scale: Tagged::assumed(
                    0.9,
                    Some("10 % of the mirror reflection scattered by the turning marks".into()),
                ),
                cross_pol_diffuse_factor: Tagged::assumed(0.42, None),
                cross_pol_specular_factor: Tagged::assumed(0.06, None),
                parallel_pol_specular_factor: Tagged::assumed(1.0, None),
                diffuse_coupling: DiffuseCoupling::Independent,
            },
            Self::AnodizedDark => TargetMaterial {
                name: "Anodized Dark Optical Table".into(),
                surface_model: SurfaceModel::EmpiricalDielectric,
                white_diffuse: Tagged::assumed(SpectralCurve::constant(0.065), None),
                black_diffuse: Tagged::assumed(SpectralCurve::constant(0.03), None),
                specular_f0: Tagged::assumed(SpectralCurve::constant(0.04), None),
                ggx_roughness: Tagged::assumed(0.45, None),
                specular_scale: Tagged::assumed(0.35, None),
                cross_pol_diffuse_factor: Tagged::assumed(0.50, None),
                cross_pol_specular_factor: Tagged::assumed(0.12, None),
                parallel_pol_specular_factor: Tagged::assumed(1.0, None),
                diffuse_coupling: DiffuseCoupling::Independent,
            },
            Self::CeramicMatte => TargetMaterial::ceramic_matte_default(),
            Self::GlossyGlass => TargetMaterial::glossy_glass_display_default(),
        }
    }

    /// The material the planar photometric renderer (`render_planar_image_photometric*`) uses:
    /// [`Self::to_target_material`] except for the two metals, which keep their values from
    /// before 2026-12-10 so that the planar E4 results (ADR 0014, `SIM-0010`, `SIM-0011`) stay
    /// bit-identical. Those values are not energy-conserving: `BrushedSteel` is upstream
    /// brushed aluminium with diffuse 0.28 (directional albedo 1.055 at 0°, 525 nm),
    /// `MachinedAluminum` has specular scale 1.0 and diffuse 0.24 (1.162). Correcting them
    /// moves the E4 photometric presets and studies and is backlog `F38`.
    #[must_use]
    pub fn planar_legacy_material(self) -> TargetMaterial {
        let mut m = self.to_target_material();
        match self {
            Self::BrushedSteel => {
                m = TargetMaterial::brushed_metal_default();
                m.name = "Brushed Steel Workpiece".into();
                m.white_diffuse = Tagged::assumed(
                    SpectralCurve::constant(0.28),
                    Some("Diffuse brushed steel base reflectance".into()),
                );
            }
            Self::MachinedAluminum => {
                m.white_diffuse = Tagged::assumed(SpectralCurve::constant(0.24), None);
                m.specular_scale = Tagged::assumed(1.0, None);
            }
            Self::AnodizedDark | Self::CeramicMatte | Self::GlossyGlass => {}
        }
        m
    }
}

/// Linear polarizer configuration for LED emitters and camera analyzer.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum PhotometricPolarization {
    /// No polarizers.
    #[default]
    Unpolarized,
    /// A polarizer on the light and a crossed one on the camera, which suppresses reflections.
    CrossPolarized,
    /// A polarizer on the light and a parallel one on the camera, which keeps reflections.
    ParallelPolarized,
}

impl PhotometricPolarization {
    /// Pair `(source_pol, camera_pol)` in `calib-light-physics` conventions.
    #[must_use]
    pub const fn to_states(self) -> (PolarizationState, PolarizationState) {
        match self {
            Self::Unpolarized => (
                PolarizationState::Unpolarized,
                PolarizationState::Unpolarized,
            ),
            Self::CrossPolarized => (
                PolarizationState::LinearVertical,
                PolarizationState::LinearHorizontal,
            ),
            Self::ParallelPolarized => (
                PolarizationState::LinearVertical,
                PolarizationState::LinearVertical,
            ),
        }
    }
}

/// Spatial arrangement of SI LED light emitters in the workcell.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum PhotometricLightRig {
    /// The panel light of the cell above the table.
    #[default]
    OverheadPanel,
    /// A ring of LEDs around the camera that takes the image.
    CoaxialRing,
    /// A ring of LEDs low above the table that lights the scene from the side.
    LowAngleDarkfield,
}

fn default_total_optical_power_w() -> f64 {
    18.0
}
fn default_ambient_w_m2() -> f64 {
    2.0
}
fn default_wavelength_nm() -> f64 {
    525.0
}
fn default_exposure_ms() -> f64 {
    2.0
}
fn default_f_number() -> f64 {
    4.0
}
fn default_focus_distance_m() -> f64 {
    0.35
}
fn default_true() -> bool {
    true
}
fn default_table_material() -> PhotometricMaterialPreset {
    PhotometricMaterialPreset::AnodizedDark
}

/// Physical radiometric, optical, polarization, and sensor parameters for [`super::raster::Shading::Photometric`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PhotometricConfig {
    /// Material of the part in contour and pose-reach runs.
    #[serde(default)]
    pub part_material: PhotometricMaterialPreset,
    /// Material of the table.
    #[serde(default = "default_table_material")]
    pub table_material: PhotometricMaterialPreset,
    /// Where the LEDs are.
    #[serde(default)]
    pub light_rig: PhotometricLightRig,
    /// Polarizers on the light and on the camera.
    #[serde(default)]
    pub polarization: PhotometricPolarization,
    /// Optical power of all LEDs together (W).
    #[serde(default = "default_total_optical_power_w")]
    pub total_optical_power_w: f64,
    /// Irradiance of the ambient light on the scene (W/m²).
    #[serde(default = "default_ambient_w_m2")]
    pub ambient_w_m2: f64,
    /// Wavelength of the light, from 380 to 900 nm.
    #[serde(default = "default_wavelength_nm")]
    pub wavelength_nm: f64,
    /// Exposure time that sets the brightness of the image (ms). At least 0.05. Motion blur has its
    /// own, `exposure_s` of the staged delay.
    #[serde(default = "default_exposure_ms")]
    pub exposure_ms: f64,
    /// Aperture of the lens as f-number (no unit). A larger one gives a darker image that is sharp
    /// over a larger range of distances. From 1.2 to 22.
    #[serde(default = "default_f_number")]
    pub f_number: f64,
    /// Distance from the camera at which the image is sharp, from 0.1 to 5 m.
    #[serde(default = "default_focus_distance_m")]
    pub focus_distance_m: f64,
    /// Blur the image as the lens does at the distance of the part.
    #[serde(default = "default_true")]
    pub enable_dof: bool,
    /// Add the shot noise and the readout noise of the sensor (EMVA 1288).
    #[serde(default = "default_true")]
    pub enable_emva1288_noise: bool,
    /// The arm of the robot hides parts of the image and casts shadows.
    #[serde(default = "default_true")]
    pub enable_arm_occlusion: bool,
    /// Material of the workpieces in an object-follow run, in place of the materials of their
    /// models. Absent: those of the models. Contour runs use `part_material`.
    ///
    /// The preset gives the BRDF, each model material keeps its own diffuse albedo. Without it a
    /// model material is the Blender-convention dielectric of the lit model. `None` is not
    /// serialised.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub object_material: Option<PhotometricMaterialPreset>,
}

impl PhotometricConfig {
    /// Wavelengths for which a run can be started (nm).
    pub const WAVELENGTH_NM: RangeInclusive<f64> = 380.0..=900.0;
    /// Shortest exposure with which a run can be started (ms).
    pub const MIN_EXPOSURE_MS: f64 = 0.05;
    /// f-numbers for which a run can be started.
    pub const F_NUMBER: RangeInclusive<f64> = 1.2..=22.0;
    /// Focus distances for which a run can be started (m).
    pub const FOCUS_DISTANCE_M: RangeInclusive<f64> = 0.1..=5.0;
}

impl Default for PhotometricConfig {
    fn default() -> Self {
        Self {
            part_material: PhotometricMaterialPreset::BrushedSteel,
            table_material: PhotometricMaterialPreset::AnodizedDark,
            light_rig: PhotometricLightRig::OverheadPanel,
            polarization: PhotometricPolarization::Unpolarized,
            total_optical_power_w: default_total_optical_power_w(),
            ambient_w_m2: default_ambient_w_m2(),
            wavelength_nm: default_wavelength_nm(),
            exposure_ms: default_exposure_ms(),
            f_number: default_f_number(),
            focus_distance_m: default_focus_distance_m(),
            enable_dof: true,
            enable_emva1288_noise: true,
            enable_arm_occlusion: true,
            object_material: None,
        }
    }
}

/// Summary radiometric & occlusion diagnostics for one photometric frame.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PhotometricFrameDiagnostics {
    pub mean_glare_fraction: f64,
    pub p95_glare_fraction: f64,
    pub mean_part_specular_e: f64,
    pub mean_part_diffuse_e: f64,
    pub saturated_fraction: f64,
    pub mean_coc_px: f64,
    pub mean_part_dn: f64,
    pub mean_table_dn: f64,
    pub arm_occluded_pixels: usize,
    pub arm_shadowed_pixels: usize,
}

/// World-frame capsule approximating one cylindrical robot arm link for occlusion & cast shadows (`F16`).
#[derive(Clone, Debug, PartialEq)]
pub struct ArmCapsule {
    pub name: String,
    pub a_world: Point3<f64>,
    pub b_world: Point3<f64>,
    pub radius_m: f64,
}

/// Arm occluder capsules for rendering `cell` at joint state `q` with `render_cfg`:
/// [`arm_capsules`] when the render is photometric with arm occlusion on, empty otherwise (and
/// for an empty `q`, a log step without a joint state).
#[must_use]
pub fn arm_capsules_for(cell: &Workcell, render_cfg: &RenderConfig, q: &[f64]) -> Vec<ArmCapsule> {
    if render_cfg.shading == Shading::Photometric
        && render_cfg.photometric.enable_arm_occlusion
        && !q.is_empty()
    {
        arm_capsules(cell, q)
    } else {
        Vec::new()
    }
}

/// The capsules of the cell file (`arm_capsules`) in the world at joint state `q`, in the order
/// of the file.
#[must_use]
pub fn arm_capsules(cell: &Workcell, q: &[f64]) -> Vec<ArmCapsule> {
    let robot = cell.robot();
    let links = robot.link_poses(q);
    let origin = |name: &str| {
        // Every link of a capsule is a link of the robot: `Cell::new` checks it.
        let link = robot.link_index(name)?;
        Some(Point3::from(links[link].translation.vector))
    };
    let capsules = cell.cell().spec().arm_capsules.iter();
    capsules
        .filter_map(|c| {
            Some(ArmCapsule {
                name: c.name.clone(),
                a_world: origin(&c.from_link)?,
                b_world: origin(&c.to_link)?,
                radius_m: c.radius_m,
            })
        })
        .collect()
}

/// Closest squared distance between point `p` and segment `AB`.
#[inline]
fn point_to_segment_dist_sq(p: Point3<f64>, a: Point3<f64>, b: Point3<f64>) -> f64 {
    let ab = b - a;
    let ab_len2 = ab.norm_squared();
    if ab_len2 <= 1e-12 {
        return (p - a).norm_squared();
    }
    let t = ((p - a).dot(&ab) / ab_len2).clamp(0.0, 1.0);
    let q = a + ab * t;
    (p - q).norm_squared()
}

/// Analytic ray-capsule intersection returning `(t_hit, unit_normal_world)` for `t_hit > 1e-4`.
#[must_use]
pub fn ray_hits_capsule(
    origin: Point3<f64>,
    dir_unit: Vector3<f64>,
    cap: &ArmCapsule,
) -> Option<(f64, Vector3<f64>)> {
    let ab = cap.b_world - cap.a_world;
    let ab_len = ab.norm();
    let r = cap.radius_m.max(1e-4);
    let r2 = r * r;

    let mut best_t = f64::INFINITY;
    let mut best_n = Vector3::z();

    if ab_len > 1e-6 {
        let v = ab / ab_len;
        let ao = origin - cap.a_world;
        let d_perp = dir_unit - dir_unit.dot(&v) * v;
        let ao_perp = ao - ao.dot(&v) * v;
        let qa = d_perp.norm_squared();
        if qa > 1e-12 {
            let qb = 2.0 * d_perp.dot(&ao_perp);
            let qc = ao_perp.norm_squared() - r2;
            let disc = qb * qb - 4.0 * qa * qc;
            if disc >= 0.0 {
                let sq = disc.sqrt();
                let inv2a = 0.5 / qa;
                for t in [(-qb - sq) * inv2a, (-qb + sq) * inv2a] {
                    if t > 1e-4 && t < best_t {
                        let p_hit = origin + dir_unit * t;
                        let h = (p_hit - cap.a_world).dot(&v);
                        if (0.0..=ab_len).contains(&h) {
                            let axis_pt = cap.a_world + v * h;
                            best_t = t;
                            best_n = (p_hit - axis_pt).normalize();
                        }
                    }
                }
            }
        }
    }

    for center in [cap.a_world, cap.b_world] {
        let oc = origin - center;
        let qb = 2.0 * dir_unit.dot(&oc);
        let qc = oc.norm_squared() - r2;
        let disc = qb * qb - 4.0 * qc;
        if disc >= 0.0 {
            let sq = disc.sqrt();
            for t in [0.5 * (-qb - sq), 0.5 * (-qb + sq)] {
                if t > 1e-4 && t < best_t {
                    let p_hit = origin + dir_unit * t;
                    best_t = t;
                    best_n = (p_hit - center).normalize();
                }
            }
        }
    }

    if best_t.is_finite() {
        Some((best_t, best_n))
    } else {
        None
    }
}

/// Test whether the segment `p0 -> p1` intersects any capsule (excluding endpoints).
#[must_use]
pub fn segment_hits_capsules(p0: Point3<f64>, p1: Point3<f64>, capsules: &[ArmCapsule]) -> bool {
    if capsules.is_empty() {
        return false;
    }
    let diff = p1 - p0;
    let len = diff.norm();
    if len <= 2e-3 {
        return false;
    }
    let dir = diff / len;
    let start = p0 + dir * 1e-3;
    let max_t = len - 2e-3;
    capsules.iter().any(|cap| {
        ray_hits_capsule(start, dir, cap).is_some_and(|(t_hit, _)| t_hit > 0.0 && t_hit < max_t)
    })
}

/// `value` inside `range`. A scenario with a value outside is refused before a run; this keeps the
/// optics model defined for a caller that did not check its settings.
fn limited(value: f64, range: &RangeInclusive<f64>) -> f64 {
    value.clamp(*range.start(), *range.end())
}

/// Build a `calib-light-physics` [`CameraSpec`] aligned with [`RayCache`] intrinsics and `PhotometricConfig`.
#[must_use]
pub fn build_camera_spec(
    width: usize,
    height: usize,
    intrinsics: [f64; 4],
    cfg: &PhotometricConfig,
) -> CameraSpec {
    let (_, cam_pol) = cfg.polarization.to_states();
    let mut cam = imx287_with_8mm_smount("vg_cam", "Vision Guidance Camera");
    cam.width_px = width.max(1) as u32;
    cam.height_px = height.max(1) as u32;
    cam.fx = intrinsics[0];
    cam.fy = intrinsics[1];
    cam.cx = intrinsics[2];
    cam.cy = intrinsics[3];
    cam.exposure_ms = cfg.exposure_ms.max(PhotometricConfig::MIN_EXPOSURE_MS);
    cam.f_number.value = limited(cfg.f_number, &PhotometricConfig::F_NUMBER);
    cam.focus_distance_m = limited(cfg.focus_distance_m, &PhotometricConfig::FOCUS_DISTANCE_M);
    cam.enable_dof = cfg.enable_dof;
    cam.polarizer = cam_pol;
    cam
}

/// Resolve world-frame LED [`ResolvedSource`] emitters for a [`PhotometricConfig`].
#[must_use]
pub fn resolve_photometric_sources(
    cell: &CellRenderContext,
    world_se3_camera: &Isometry3<f64>,
    cfg: &PhotometricConfig,
) -> Vec<ResolvedSource> {
    let (source_pol, _) = cfg.polarization.to_states();
    let power_total = cfg.total_optical_power_w.max(0.0);
    let wl_nm = limited(cfg.wavelength_nm, &PhotometricConfig::WAVELENGTH_NM);
    let world_se3_table = cell.world_se3_table();

    match cfg.light_rig {
        PhotometricLightRig::OverheadPanel => {
            let samples = cell.light_samples();
            let n = samples.len().max(1);
            let p_each = power_total / (n as f64);
            let emit_dir_table = cell.appearance().light.table_se3_light.rotation * -Vector3::z();
            let emit_world = (world_se3_table.rotation * emit_dir_table).normalize();
            samples
                .iter()
                .enumerate()
                .map(|(i, pt_table)| {
                    let pos_w = world_se3_table * pt_table;
                    ResolvedSource {
                        id: format!("panel_{i}"),
                        group_id: "overhead_panel".into(),
                        mount: MountFrame::World,
                        position_world_m: [pos_w.x, pos_w.y, pos_w.z],
                        aim_world: [emit_world.x, emit_world.y, emit_world.z],
                        effective_power_w: p_each,
                        wavelength_nm: wl_nm,
                        beam: BeamProfile::CosinePower { fwhm_deg: 90.0 },
                        polarization: source_pol,
                        emitter_radius_mm: 25.0,
                        is_secondary: false,
                    }
                })
                .collect()
        }
        PhotometricLightRig::CoaxialRing => {
            let n = 8_usize;
            let p_each = power_total / (n as f64);
            let radius = 0.045_f64;
            let aim_world = (world_se3_camera.rotation * Vector3::z()).normalize();
            (0..n)
                .map(|i| {
                    let phi = (i as f64) * 2.0 * PI / (n as f64);
                    let pos_cam = Point3::new(radius * phi.cos(), radius * phi.sin(), 0.01);
                    let pos_w = world_se3_camera * pos_cam;
                    ResolvedSource {
                        id: format!("coax_{i}"),
                        group_id: "coaxial_ring".into(),
                        mount: MountFrame::Camera {
                            camera_id: "vg_cam".into(),
                        },
                        position_world_m: [pos_w.x, pos_w.y, pos_w.z],
                        aim_world: [aim_world.x, aim_world.y, aim_world.z],
                        effective_power_w: p_each,
                        wavelength_nm: wl_nm,
                        beam: BeamProfile::CosinePower { fwhm_deg: 45.0 },
                        polarization: source_pol,
                        emitter_radius_mm: 3.0,
                        is_secondary: false,
                    }
                })
                .collect()
        }
        PhotometricLightRig::LowAngleDarkfield => {
            let n = 12_usize;
            let p_each = power_total / (n as f64);
            let radius = 0.26_f64;
            let z_ring_table = 0.045_f64;
            let target_w = *world_se3_table * Point3::origin();
            (0..n)
                .map(|i| {
                    let phi = (i as f64) * 2.0 * PI / (n as f64);
                    let pos_table =
                        Point3::new(radius * phi.cos(), radius * phi.sin(), z_ring_table);
                    let pos_w = *world_se3_table * pos_table;
                    let aim_w = (target_w - pos_w).normalize();
                    ResolvedSource {
                        id: format!("darkfield_{i}"),
                        group_id: "low_angle_darkfield".into(),
                        mount: MountFrame::World,
                        position_world_m: [pos_w.x, pos_w.y, pos_w.z],
                        aim_world: [aim_w.x, aim_w.y, aim_w.z],
                        effective_power_w: p_each,
                        wavelength_nm: wl_nm,
                        beam: BeamProfile::CosinePower { fwhm_deg: 50.0 },
                        polarization: source_pol,
                        emitter_radius_mm: 5.0,
                        is_secondary: false,
                    }
                })
                .collect()
        }
    }
}

#[derive(Clone, Copy)]
struct PhotometricLayer<'a> {
    shape: &'a PlanarShape,
    offset_mm: [f64; 2],
    z_order: i32,
}

fn build_photometric_layers(scene_shape: &SceneShapeSpec) -> Vec<PhotometricLayer<'_>> {
    let mut indexed: Vec<(i32, usize, PhotometricLayer<'_>)> =
        Vec::with_capacity(1 + scene_shape.distractors.len());
    indexed.push((
        0,
        0,
        PhotometricLayer {
            shape: &scene_shape.primary,
            offset_mm: [0.0, 0.0],
            z_order: 0,
        },
    ));
    for (idx, (shape, offset)) in scene_shape.distractors.iter().enumerate() {
        let style = scene_shape.distractor_style(idx);
        indexed.push((
            style.z_order,
            idx + 1,
            PhotometricLayer {
                shape,
                offset_mm: *offset,
                z_order: style.z_order,
            },
        ));
    }
    indexed.sort_by_key(|(z, idx, _)| (*z, *idx));
    indexed.into_iter().map(|(_, _, l)| l).collect()
}

#[inline]
fn coverage(sdf_mm: f64, inv_sigma_sqrt2: f64) -> f64 {
    0.5 * (1.0 + libm::erf(-sdf_mm * inv_sigma_sqrt2))
}

#[derive(Clone, Copy, Default)]
struct SampleElectronsResult {
    total_e: f64,
    specular_e: f64,
    arm_occluded: bool,
    arm_shadowed: bool,
    is_part: bool,
    is_table: bool,
}

/// The camera's blur for a point on the optical axis at depth `z_m`.
pub(crate) fn on_axis_blur(cam: &CameraSpec, z_m: f64, wavelength_nm: f64) -> PointBlur {
    cam.blur_model()
        .expect("`build_camera_spec` keeps the lens and focus in the optics model's domain")
        .point_blur_or_unresolved(&Point3::new(0.0, 0.0, z_m), wavelength_nm)
}

#[allow(clippy::too_many_arguments)]
fn eval_point_electrons(
    p_world: Point3<f64>,
    n_world: Vector3<f64>,
    wo_world: Vector3<f64>,
    cos_theta_cam: f64,
    z_cam_m: f64,
    white_fraction: f64,
    sources: &[ResolvedSource],
    arm_capsules: &[ArmCapsule],
    material: &TargetMaterial,
    cam_spec: &CameraSpec,
    photometry: &CameraPhotometry,
    cfg: &PhotometricConfig,
) -> (f64, f64, bool) {
    let mut any_arm_shadow = false;
    let rad = evaluate_surface_electrons_with_occluder_fn(
        p_world,
        n_world,
        wo_world,
        cos_theta_cam,
        z_cam_m,
        white_fraction,
        sources,
        |_, p0, p1| {
            // Note: `p0` is `p_src`, `p1` is `p_world` inside `evaluate_surface_electrons_with_occluder_fn`.
            if arm_capsules.is_empty() {
                false
            } else {
                segment_hits_capsules(p1, p0, arm_capsules)
            }
        },
        cfg.ambient_w_m2.max(0.0),
        cfg.wavelength_nm,
        material,
        cam_spec.polarizer,
        |c, _, wl| photometry.electrons_per_unit_radiance(c, wl),
    );
    if !arm_capsules.is_empty() && !sources.is_empty() {
        let p_mid = Point3::from(sources[sources.len() / 2].position_world_m);
        if segment_hits_capsules(p_world, p_mid, arm_capsules) {
            any_arm_shadow = true;
        }
    }
    let total = rad.active_diffuse_e + rad.active_specular_e + rad.ambient_e;
    (total, rad.active_specular_e, any_arm_shadow)
}

#[allow(clippy::too_many_arguments)]
fn sample_photometric_ray(
    ray_cam_unit_z: [f64; 3],
    world_se3_camera: &Isometry3<f64>,
    world_se3_object: &Isometry3<f64>,
    cell: &CellRenderContext,
    scene_shape: &SceneShapeSpec,
    layers: Option<&[PhotometricLayer<'_>]>,
    render_cfg: &RenderConfig,
    inv_sigma_sqrt2: f64,
    sources: &[ResolvedSource],
    visible_arm_capsules: &[&ArmCapsule],
    shadow_arm_capsules: &[ArmCapsule],
    part_mat: &TargetMaterial,
    table_mat: &TargetMaterial,
    cam_spec: &CameraSpec,
    photometry: &CameraPhotometry,
) -> SampleElectronsResult {
    let cam_origin = Point3::from(world_se3_camera.translation.vector);
    let dir_cam = Vector3::new(ray_cam_unit_z[0], ray_cam_unit_z[1], ray_cam_unit_z[2]).normalize();
    let dir_world = (world_se3_camera.rotation * dir_cam).normalize();
    let cos_theta_cam = dir_cam.z.clamp(0.05, 1.0);
    let wo_world = -dir_world;

    let world_se3_table = cell.world_se3_table();
    let table_se3_world = world_se3_table.inverse();
    let table_se3_obj = table_se3_world * world_se3_object;
    let obj_se3_table = table_se3_obj.inverse();
    let obj_se3_cam = world_se3_object.inverse() * world_se3_camera;

    let o_obj = Point3::from(obj_se3_cam.translation.vector);
    let ray_d_obj = obj_se3_cam.rotation * dir_cam;
    let t_top_plane = if ray_d_obj.z < -1e-6 && o_obj.z > 0.0 {
        Some(-o_obj.z / ray_d_obj.z)
    } else {
        None
    };

    // 1. Primary ray occlusion by robot arm links (`F16`)
    if !visible_arm_capsules.is_empty() {
        let mut closest_arm: Option<(f64, Vector3<f64>)> = None;
        for cap in visible_arm_capsules {
            if let Some((t_hit, n_hit)) = ray_hits_capsule(cam_origin, dir_world, cap)
                && closest_arm.is_none_or(|(best_t, _)| t_hit < best_t)
            {
                closest_arm = Some((t_hit, n_hit));
            }
        }
        if let Some((t_arm, n_arm)) = closest_arm {
            let max_plane_t = t_top_plane.unwrap_or(f64::INFINITY);
            if t_arm < max_plane_t + 0.005 {
                let p_hit = cam_origin + dir_world * t_arm;
                let z_cam_m = (dir_cam.z * t_arm).max(1e-3);
                let (total_e, spec_e, shadowed) = eval_point_electrons(
                    p_hit,
                    n_arm,
                    wo_world,
                    cos_theta_cam,
                    z_cam_m,
                    0.5,
                    sources,
                    shadow_arm_capsules,
                    table_mat,
                    cam_spec,
                    photometry,
                    &render_cfg.photometric,
                );
                return SampleElectronsResult {
                    total_e,
                    specular_e: spec_e,
                    arm_occluded: true,
                    arm_shadowed: shadowed,
                    is_part: false,
                    is_table: false,
                };
            }
        }
    }

    // Intersect top work plane (`z_obj = 0`) and tabletop (`z_table = -thickness`)
    let o_tab = Point3::from((table_se3_world * world_se3_camera).translation.vector);
    let d_tab = (table_se3_world * world_se3_camera).rotation * dir_cam;

    if ray_d_obj.z >= -1e-6 || o_obj.z <= 0.0 || d_tab.z >= -1e-6 {
        let p_bg = cam_origin + dir_world * 0.6;
        let (total_e, spec_e, shadowed) = eval_point_electrons(
            p_bg,
            Vector3::z(),
            wo_world,
            cos_theta_cam,
            0.6,
            0.5,
            sources,
            shadow_arm_capsules,
            table_mat,
            cam_spec,
            photometry,
            &render_cfg.photometric,
        );
        return SampleElectronsResult {
            total_e,
            specular_e: spec_e,
            arm_occluded: false,
            arm_shadowed: shadowed,
            is_part: false,
            is_table: true,
        };
    }

    let t_top = -o_obj.z / ray_d_obj.z;
    let p_top_obj = o_obj + ray_d_obj * t_top;
    let q_top_mm = [p_top_obj.x * MM_PER_M, p_top_obj.y * MM_PER_M];
    let p_top_world = *world_se3_object * p_top_obj;
    let n_part_world = (world_se3_object.rotation * Vector3::z()).normalize();
    let z_cam_top = (dir_cam.z * t_top).max(1e-3);

    let (c_top, contact_shadow) = if let Some(sorted) = layers {
        let mut c_accum = 0.0_f64;
        let mut shadow = 1.0_f64;
        for (idx, layer) in sorted.iter().enumerate() {
            let pt = [
                q_top_mm[0] - layer.offset_mm[0],
                q_top_mm[1] - layer.offset_mm[1],
            ];
            let s_top = layer.shape.sdf_mm(pt);
            let c_i = coverage(s_top, inv_sigma_sqrt2);
            if c_i > 1e-6 {
                for upper in &sorted[idx + 1..] {
                    if upper.z_order > layer.z_order {
                        let d_u = upper.shape.sdf_mm([
                            q_top_mm[0] - upper.offset_mm[0],
                            q_top_mm[1] - upper.offset_mm[1],
                        ]);
                        if d_u > 0.0 && d_u < 3.5 {
                            shadow = shadow.min(0.78 + 0.22 * (d_u / 3.5));
                        }
                    }
                }
                c_accum = 1.0 - (1.0 - c_accum) * (1.0 - c_i);
            }
        }
        (c_accum, shadow)
    } else {
        let s_top = scene_shape.combined_sdf_mm(q_top_mm);
        (coverage(s_top, inv_sigma_sqrt2), 1.0)
    };

    let mut total_e = 0.0;
    let mut specular_e = 0.0;
    let mut shadowed_any = false;

    if c_top > 1e-6 {
        let tex = if render_cfg.fg_texture_amp_dn != 0.0 {
            let f = 2.0 * PI * render_cfg.texture_freq_per_mm;
            let raw = (f * q_top_mm[0] + 0.35 * (0.5 * f * q_top_mm[1]).sin()).sin()
                * (f * q_top_mm[1]).cos();
            raw * (render_cfg.fg_texture_amp_dn / 255.0)
        } else {
            0.0
        };
        let white_frac = (0.85 * cell.part_albedo(q_top_mm) + tex).clamp(0.05, 1.0);
        let (e_p, s_p, sh_p) = eval_point_electrons(
            p_top_world,
            n_part_world,
            wo_world,
            cos_theta_cam,
            z_cam_top,
            white_frac,
            sources,
            shadow_arm_capsules,
            part_mat,
            cam_spec,
            photometry,
            &render_cfg.photometric,
        );
        total_e += c_top * e_p * contact_shadow;
        specular_e += c_top * s_p * contact_shadow;
        shadowed_any |= sh_p;
    }

    let c_below = 1.0 - c_top;
    if c_below > 1e-6 {
        let thickness = cell.thickness_m();
        let t_tab = (-thickness - o_tab.z) / d_tab.z;
        let p_tab = o_tab + d_tab * t_tab;
        let p_tab_world = *world_se3_table * p_tab;
        let n_table_world = (world_se3_table.rotation * Vector3::z()).normalize();
        let z_cam_tab = (dir_cam.z * t_tab).max(1e-3);

        let p_tab_obj = obj_se3_table * p_tab;
        let q_tab_mm = [p_tab_obj.x * MM_PER_M, p_tab_obj.y * MM_PER_M];
        let s_tab = scene_shape.combined_sdf_mm(q_tab_mm);
        let a_tab = coverage(s_tab, inv_sigma_sqrt2);
        let c_wall = (a_tab - c_top).max(0.0);
        let c_table = (1.0 - c_top.max(a_tab)).max(0.0);

        if c_wall > 1e-6 {
            let eps = 1e-3;
            let gx = scene_shape.combined_sdf_mm([q_tab_mm[0] + eps, q_tab_mm[1]])
                - scene_shape.combined_sdf_mm([q_tab_mm[0] - eps, q_tab_mm[1]]);
            let gy = scene_shape.combined_sdf_mm([q_tab_mm[0], q_tab_mm[1] + eps])
                - scene_shape.combined_sdf_mm([q_tab_mm[0], q_tab_mm[1] - eps]);
            let n_obj = Vector3::new(gx, gy, 0.0);
            let n_wall_w = if n_obj.norm() > 1e-12 {
                (world_se3_object.rotation * n_obj.normalize()).normalize()
            } else {
                n_part_world
            };
            let p_wall_world = *world_se3_table * (p_tab + Vector3::new(0.0, 0.0, 0.5 * thickness));
            let white_frac = (0.75 * cell.part_albedo(q_tab_mm)).clamp(0.05, 1.0);
            let (e_w, s_w, sh_w) = eval_point_electrons(
                p_wall_world,
                n_wall_w,
                wo_world,
                cos_theta_cam,
                z_cam_tab,
                white_frac,
                sources,
                shadow_arm_capsules,
                part_mat,
                cam_spec,
                photometry,
                &render_cfg.photometric,
            );
            total_e += c_wall * e_w;
            specular_e += c_wall * s_w;
            shadowed_any |= sh_w;
        }

        if c_table > 1e-6 {
            let albedo = if cell.on_table(&p_tab) {
                cell.table_albedo()
                    .sample([p_tab.x * MM_PER_M, p_tab.y * MM_PER_M])
            } else {
                cell.appearance().floor_albedo / 0.35
            };
            let tex = if render_cfg.bg_texture_amp_dn != 0.0 {
                let f = 2.0 * PI * render_cfg.texture_freq_per_mm;
                let raw = (f * q_tab_mm[0] + 0.35 * (0.5 * f * q_tab_mm[1]).sin()).sin()
                    * (f * q_tab_mm[1]).cos();
                raw * (render_cfg.bg_texture_amp_dn / 255.0)
            } else {
                0.0
            };
            let white_frac = (0.75 * albedo + tex).clamp(0.02, 1.0);
            let ao = if s_tab > 0.0 {
                cell.contact_occlusion(s_tab)
            } else {
                0.55
            };
            let vis = if cell.on_table(&p_tab) {
                cell.panel_visibility(&p_tab, s_tab, |x, y| {
                    let qt = obj_se3_table * Point3::new(x, y, 0.0);
                    scene_shape.combined_sdf_mm([qt.x * MM_PER_M, qt.y * MM_PER_M])
                })
            } else {
                1.0
            };
            let (e_t, s_t, sh_t) = eval_point_electrons(
                p_tab_world,
                n_table_world,
                wo_world,
                cos_theta_cam,
                z_cam_tab,
                white_frac,
                sources,
                shadow_arm_capsules,
                table_mat,
                cam_spec,
                photometry,
                &render_cfg.photometric,
            );
            let shade_att = 0.25 + 0.75 * vis * ao;
            total_e += c_table * e_t * shade_att;
            specular_e += c_table * s_t * vis;
            shadowed_any |= sh_t;
        }
    }

    SampleElectronsResult {
        total_e,
        specular_e,
        arm_occluded: false,
        arm_shadowed: shadowed_any,
        is_part: c_top >= 0.5,
        is_table: c_top < 0.5,
    }
}

/// Render a physical [`Shading::Photometric`] frame using
/// shared `calib-light-physics` optics/radiometry/sensor models and optional robot arm capsules,
/// returning both the deterministic `Image<u8>` and radiometric diagnostics.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn render_planar_image_photometric_with_diagnostics(
    cache: &RayCache,
    cell: &CellRenderContext,
    camera_poses: &[Isometry3<f64>],
    world_se3_object: &Isometry3<f64>,
    scene_shape: &SceneShapeSpec,
    cfg: &RenderConfig,
    arm_capsules: &[ArmCapsule],
    rng: &mut DeterministicRng,
) -> (Image<u8>, PhotometricFrameDiagnostics) {
    let w = cache.width();
    let h = cache.height();
    let p_cfg = &cfg.photometric;
    let cam_spec = build_camera_spec(w, h, cache.intrinsics(), p_cfg);
    let photometry = cam_spec.photometry();
    let part_mat = p_cfg.part_material.planar_legacy_material();
    let table_mat = p_cfg.table_material.planar_legacy_material();

    let layers =
        (!scene_shape.distractor_styles.is_empty()).then(|| build_photometric_layers(scene_shape));
    let inv_sigma_sqrt2 = 1.0 / (cfg.edge_sigma_mm.max(RenderConfig::MIN_EDGE_SIGMA_MM) * SQRT_2);

    let ref_cam = camera_poses
        .first()
        .copied()
        .unwrap_or_else(Isometry3::identity);
    let cam_origin_ref = Point3::from(ref_cam.translation.vector);

    let shadow_capsules = if p_cfg.enable_arm_occlusion {
        arm_capsules
    } else {
        &[]
    };
    // Skip capsules within `radius + 0.06 m` of camera center so EIH never self-occludes its own wrist.
    let visible_capsules: Vec<&ArmCapsule> = shadow_capsules
        .iter()
        .filter(|c| {
            let min_d = c.radius_m + 0.06;
            point_to_segment_dist_sq(cam_origin_ref, c.a_world, c.b_world) >= min_d * min_d
        })
        .collect();

    let per_pose_sources: Vec<Vec<ResolvedSource>> = camera_poses
        .iter()
        .map(|cam_pose| resolve_photometric_sources(cell, cam_pose, p_cfg))
        .collect();
    let inv_n_blur = 1.0 / (camera_poses.len().max(1) as f64);

    let mut raw_e = vec![0.0_f64; w * h];
    let mut glare_fracs = Vec::new();
    let mut part_spec_e_sum = 0.0_f64;
    let mut part_diff_e_sum = 0.0_f64;
    let mut part_sample_count = 0_usize;
    let mut is_part_mask = vec![false; w * h];
    let mut is_table_mask = vec![false; w * h];
    let mut arm_occluded_pixels = 0_usize;
    let mut arm_shadowed_pixels = 0_usize;

    let bg_fallback_e = p_cfg.ambient_w_m2.max(0.0) * 150.0;

    for y in 0..h {
        let row_off = y * w;
        for x in 0..w {
            let idx = row_off + x;
            let occluded_rect = cfg.occlusion_rect_px.is_some_and(|[u0, v0, u1, v1]| {
                let xu = x as u32;
                let yv = y as u32;
                xu >= u0 && xu <= u1 && yv >= v0 && yv <= v1
            });
            if occluded_rect {
                raw_e[idx] = bg_fallback_e;
                arm_occluded_pixels += 1;
                continue;
            }

            let ray = cache.rays_cam()[idx];
            let mut sum_e = 0.0;
            let mut sum_spec_e = 0.0;
            let mut occ_any = false;
            let mut sh_any = false;
            let mut part_vote = false;
            let mut table_vote = false;

            for (cam_pose, sources) in camera_poses.iter().zip(per_pose_sources.iter()) {
                let sample = sample_photometric_ray(
                    ray,
                    cam_pose,
                    world_se3_object,
                    cell,
                    scene_shape,
                    layers.as_deref(),
                    cfg,
                    inv_sigma_sqrt2,
                    sources,
                    &visible_capsules,
                    shadow_capsules,
                    &part_mat,
                    &table_mat,
                    &cam_spec,
                    &photometry,
                );
                sum_e += sample.total_e;
                sum_spec_e += sample.specular_e;
                occ_any |= sample.arm_occluded;
                sh_any |= sample.arm_shadowed;
                part_vote |= sample.is_part;
                table_vote |= sample.is_table;
            }

            let mean_e = sum_e * inv_n_blur;
            raw_e[idx] = mean_e;
            if occ_any {
                arm_occluded_pixels += 1;
            }
            if sh_any {
                arm_shadowed_pixels += 1;
            }
            is_part_mask[idx] = part_vote && !occ_any;
            is_table_mask[idx] = table_vote && !part_vote && !occ_any;
            if part_vote && !occ_any && mean_e > 1e-6 {
                let spec_e = sum_spec_e * inv_n_blur;
                part_spec_e_sum += spec_e;
                part_diff_e_sum += (mean_e - spec_e).max(0.0);
                part_sample_count += 1;
                glare_fracs.push((spec_e / mean_e).clamp(0.0, 1.0));
            }
        }
    }

    // Optical thin-lens PSF + CoC blur at nominal object Z depth before EMVA 1288 sensor noise.
    let z_obj_cam = ((world_se3_object.inverse() * ref_cam).translation.vector.z)
        .abs()
        .clamp(0.15, 2.0);
    let (psf_sx, psf_sy, mean_coc_px) = if p_cfg.enable_dof {
        let blur = on_axis_blur(&cam_spec, z_obj_cam, p_cfg.wavelength_nm);
        let (sx, sy) = blur.kernel_sigmas_px();
        (sx, sy, blur.coc_px)
    } else {
        (0.0, 0.0, 0.0)
    };
    let blurred_e = if p_cfg.enable_dof && (psf_sx > 0.05 || psf_sy > 0.05) {
        convolve_separable_aniso_serial(&raw_e, w, h, psf_sx, psf_sy, cam_spec.dof_model.psf_kernel)
    } else {
        raw_e
    };

    let mut data = Vec::with_capacity(w * h);
    let mut sat_part_count = 0_usize;
    let mut part_count = 0_usize;
    let mut part_dn_sum = 0.0;
    let mut table_count = 0_usize;
    let mut table_dn_sum = 0.0;

    for (idx, &sig_e) in blurred_e.iter().enumerate() {
        let readout = readout_pixel_emva1288(
            sig_e,
            &cam_spec,
            p_cfg.enable_emva1288_noise,
            rng.inner_mut(),
        );
        data.push(readout.gray_u8);
        if is_part_mask[idx] {
            part_count += 1;
            part_dn_sum += f64::from(readout.gray_u8);
            if readout.saturated {
                sat_part_count += 1;
            }
        } else if is_table_mask[idx] {
            table_count += 1;
            table_dn_sum += f64::from(readout.gray_u8);
        }
    }

    let mean_glare_fraction = if glare_fracs.is_empty() {
        0.0
    } else {
        glare_fracs.iter().sum::<f64>() / (glare_fracs.len() as f64)
    };
    let p95_glare_fraction = if glare_fracs.is_empty() {
        0.0
    } else {
        glare_fracs.sort_by(|a, b| a.total_cmp(b));
        vg_core::stats::percentile_rounded_index(&glare_fracs, 0.95)
    };

    let diag = PhotometricFrameDiagnostics {
        mean_glare_fraction,
        p95_glare_fraction,
        mean_part_specular_e: if part_sample_count > 0 {
            part_spec_e_sum / part_sample_count as f64
        } else {
            0.0
        },
        mean_part_diffuse_e: if part_sample_count > 0 {
            part_diff_e_sum / part_sample_count as f64
        } else {
            0.0
        },
        saturated_fraction: if part_count > 0 {
            sat_part_count as f64 / part_count as f64
        } else {
            0.0
        },
        mean_coc_px,
        mean_part_dn: if part_count > 0 {
            part_dn_sum / part_count as f64
        } else {
            0.0
        },
        mean_table_dn: if table_count > 0 {
            table_dn_sum / table_count as f64
        } else {
            0.0
        },
        arm_occluded_pixels,
        arm_shadowed_pixels,
    };

    let image = Image::from_vec(w, h, data).expect("matching buffer size");
    (image, diag)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_lens_setting_a_config_can_ask_for_has_a_blur_model() {
        for f_number in [0.0, 1.2, 4.0, 1e6] {
            for focus_distance_m in [0.0, 0.1, 5.0, 1e6] {
                let cfg = PhotometricConfig {
                    f_number,
                    focus_distance_m,
                    enable_dof: true,
                    ..PhotometricConfig::default()
                };
                let cam = build_camera_spec(320, 240, [400.0, 400.0, 160.0, 120.0], &cfg);
                let (sx, sy) = on_axis_blur(&cam, 0.3, 525.0).kernel_sigmas_px();
                assert!(
                    sx.is_finite() && sy.is_finite(),
                    "{f_number} {focus_distance_m}"
                );
            }
        }
    }
    use crate::cell::Cell;
    use crate::raster::Shading;
    use crate::shapes::PlanarShape;
    use crate::workcell::Workcell;

    #[test]
    fn arm_capsules_only_for_photometric_renders_with_arm_occlusion_and_a_joint_state() {
        let cell = Workcell::nominal(Cell::built_in()).unwrap();
        let mut cfg = RenderConfig {
            shading: Shading::Photometric,
            ..RenderConfig::default()
        };
        assert_eq!(
            arm_capsules_for(&cell, &cfg, cell.home_q()),
            arm_capsules(&cell, cell.home_q())
        );
        assert!(!arm_capsules_for(&cell, &cfg, cell.home_q()).is_empty());
        assert!(arm_capsules_for(&cell, &cfg, &[]).is_empty());
        cfg.photometric.enable_arm_occlusion = false;
        assert!(arm_capsules_for(&cell, &cfg, cell.home_q()).is_empty());
        cfg.photometric.enable_arm_occlusion = true;
        cfg.shading = Shading::Lit;
        assert!(arm_capsules_for(&cell, &cfg, cell.home_q()).is_empty());
    }

    #[test]
    fn photometric_render_is_deterministic() {
        let cell = Workcell::nominal(Cell::built_in()).unwrap();
        let poses = cell.resolve_true_poses(cell.home_q());
        let ext = cell.true_calibration().inner().external_camera().unwrap();
        let cache = RayCache::build(&ext.params, ext.resolution).unwrap();
        let shape = SceneShapeSpec::single(PlanarShape::default_kidney());

        let cfg = RenderConfig {
            shading: Shading::Photometric,
            ..RenderConfig::default()
        };

        let mut rng_a = DeterministicRng::new(42);
        let mut rng_b = DeterministicRng::new(42);
        let (img_a, diag_a) = render_planar_image_photometric_with_diagnostics(
            &cache,
            cell.render_context(),
            &[poses.world_se3_cam_ext],
            &poses.world_se3_table,
            &shape,
            &cfg,
            &[],
            &mut rng_a,
        );
        let (img_b, diag_b) = render_planar_image_photometric_with_diagnostics(
            &cache,
            cell.render_context(),
            &[poses.world_se3_cam_ext],
            &poses.world_se3_table,
            &shape,
            &cfg,
            &[],
            &mut rng_b,
        );
        assert_eq!(img_a.data(), img_b.data());
        assert_eq!(diag_a, diag_b);
        assert!(
            diag_a.mean_part_dn > diag_a.mean_table_dn + 25.0,
            "part {} should be clearly brighter than table {}",
            diag_a.mean_part_dn,
            diag_a.mean_table_dn
        );
    }

    #[test]
    fn cross_polarization_suppresses_metallic_glare() {
        let cell = Workcell::nominal(Cell::built_in()).unwrap();
        let poses = cell.resolve_true_poses(cell.home_q());
        let eih = cell.true_calibration().inner().wrist_camera().unwrap();
        let cache = RayCache::build(&eih.params, eih.resolution).unwrap();
        let shape = SceneShapeSpec::single(PlanarShape::default_kidney());

        let mut cfg_unpol = RenderConfig {
            shading: Shading::Photometric,
            photometric: PhotometricConfig {
                part_material: PhotometricMaterialPreset::MachinedAluminum,
                light_rig: PhotometricLightRig::CoaxialRing,
                polarization: PhotometricPolarization::Unpolarized,
                total_optical_power_w: 14.0,
                enable_dof: false,
                enable_emva1288_noise: false,
                enable_arm_occlusion: false,
                ..PhotometricConfig::default()
            },
            ..RenderConfig::default()
        };
        let mut rng = DeterministicRng::new(7);
        let (_, d_unpol) = render_planar_image_photometric_with_diagnostics(
            &cache,
            cell.render_context(),
            &[poses.world_se3_cam_eih],
            &poses.world_se3_table,
            &shape,
            &cfg_unpol,
            &[],
            &mut rng,
        );

        cfg_unpol.photometric.polarization = PhotometricPolarization::CrossPolarized;
        let mut rng2 = DeterministicRng::new(7);
        let (_, d_cross) = render_planar_image_photometric_with_diagnostics(
            &cache,
            cell.render_context(),
            &[poses.world_se3_cam_eih],
            &poses.world_se3_table,
            &shape,
            &cfg_unpol,
            &[],
            &mut rng2,
        );

        assert!(
            d_unpol.mean_glare_fraction > 0.15,
            "expected substantial unpolarized metallic glare, got {}",
            d_unpol.mean_glare_fraction
        );
        assert!(
            d_cross.mean_part_specular_e < d_unpol.mean_part_specular_e * 0.15,
            "expected >85% specular photon suppression: cross={} vs unpol={}",
            d_cross.mean_part_specular_e,
            d_unpol.mean_part_specular_e
        );
        assert!(
            d_cross.mean_glare_fraction < d_unpol.mean_glare_fraction,
            "expected lower glare fraction: cross={} vs unpol={}",
            d_cross.mean_glare_fraction,
            d_unpol.mean_glare_fraction
        );
        assert!(
            d_cross.saturated_fraction <= d_unpol.saturated_fraction,
            "expected <= saturation: cross={} vs unpol={}",
            d_cross.saturated_fraction,
            d_unpol.saturated_fraction
        );
    }

    #[test]
    fn ur5e_arm_capsules_cast_shadows_and_occlude_external_view() {
        let cell = Workcell::nominal(Cell::built_in()).unwrap();
        let poses = cell.resolve_true_poses(cell.home_q());
        let ext = cell.true_calibration().inner().external_camera().unwrap();
        let cache = RayCache::build(&ext.params, ext.resolution).unwrap();
        let shape = SceneShapeSpec::single(PlanarShape::default_kidney());

        let capsules = arm_capsules(&cell, cell.home_q());
        assert!(
            capsules.len() >= 4,
            "expected 4 UR5e arm capsules, got {}",
            capsules.len()
        );

        // Place an extra test bar right above the table center to guarantee both shadow + view occlusion.
        let t_center = poses.world_se3_table.translation.vector;
        let bar = ArmCapsule {
            name: "test_arm_bar".into(),
            a_world: Point3::new(t_center.x - 0.10, t_center.y, t_center.z + 0.16),
            b_world: Point3::new(t_center.x + 0.10, t_center.y, t_center.z + 0.16),
            radius_m: 0.035,
        };

        let cfg = RenderConfig {
            shading: Shading::Photometric,
            photometric: PhotometricConfig {
                enable_dof: false,
                enable_emva1288_noise: false,
                enable_arm_occlusion: true,
                ..PhotometricConfig::default()
            },
            ..RenderConfig::default()
        };

        let mut rng0 = DeterministicRng::new(9);
        let (img_clear, _) = render_planar_image_photometric_with_diagnostics(
            &cache,
            cell.render_context(),
            &[poses.world_se3_cam_ext],
            &poses.world_se3_table,
            &shape,
            &cfg,
            &[],
            &mut rng0,
        );

        let mut all_caps = capsules;
        all_caps.push(bar);
        let mut rng1 = DeterministicRng::new(9);
        let (img_occ, diag_occ) = render_planar_image_photometric_with_diagnostics(
            &cache,
            cell.render_context(),
            &[poses.world_se3_cam_ext],
            &poses.world_se3_table,
            &shape,
            &cfg,
            &all_caps,
            &mut rng1,
        );

        assert!(
            diag_occ.arm_occluded_pixels > 0,
            "expected arm occlusion pixels > 0"
        );
        assert!(
            diag_occ.arm_shadowed_pixels > 0,
            "expected arm cast-shadow pixels > 0"
        );
        assert_ne!(img_clear.data(), img_occ.data());
    }

    #[test]
    fn e4_eih_photometric_diagnostics_sanity() {
        let cell = Workcell::nominal(Cell::built_in()).unwrap();
        let poses = cell.resolve_true_poses(cell.home_q());
        let eih = cell.true_calibration().inner().wrist_camera().unwrap();
        let cache = RayCache::build(&eih.params, eih.resolution).unwrap();
        let shape = SceneShapeSpec::single(PlanarShape::default_kidney());
        let capsules = arm_capsules(&cell, cell.home_q());

        for pol in [
            PhotometricPolarization::Unpolarized,
            PhotometricPolarization::CrossPolarized,
        ] {
            let cfg = RenderConfig {
                shading: Shading::Photometric,
                photometric: PhotometricConfig {
                    part_material: PhotometricMaterialPreset::BrushedSteel,
                    table_material: PhotometricMaterialPreset::AnodizedDark,
                    light_rig: PhotometricLightRig::CoaxialRing,
                    polarization: pol,
                    total_optical_power_w: 0.85,
                    ..PhotometricConfig::default()
                },
                ..RenderConfig::default()
            };
            let mut rng = DeterministicRng::new(407);
            let (_, diag) = render_planar_image_photometric_with_diagnostics(
                &cache,
                cell.render_context(),
                &[poses.world_se3_cam_eih],
                &poses.world_se3_table,
                &shape,
                &cfg,
                &capsules,
                &mut rng,
            );
            match pol {
                PhotometricPolarization::Unpolarized => {
                    assert!(
                        diag.saturated_fraction > 0.50,
                        "expected heavy coaxial glare saturation, got {}",
                        diag.saturated_fraction
                    );
                }
                PhotometricPolarization::CrossPolarized => {
                    assert!(
                        diag.saturated_fraction < 0.15,
                        "expected cross-pol glare saturation < 15%, got {}",
                        diag.saturated_fraction
                    );
                    assert!(
                        diag.mean_part_dn > diag.mean_table_dn + 60.0,
                        "expected crisp part-table contrast under cross-pol: part={} table={}",
                        diag.mean_part_dn,
                        diag.mean_table_dn
                    );
                }
                PhotometricPolarization::ParallelPolarized => {}
            }
        }
    }
}
