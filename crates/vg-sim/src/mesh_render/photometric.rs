//! The photometric shading model of the mesh renderer (`Shading::Photometric` on posed
//! meshes, ADR 0014 addendum).
//!
//! The geometry pass (visibility, normals, sub-sample silhouettes) is the lit model's; only
//! the shading of each sub-sample group and the readout differ:
//!
//! - **Radiometry.** Every shaded point is evaluated with
//!   [`evaluate_surface_electrons_with_occluder_fn`] of `calib-light-physics`, once per
//!   source of the light rig ([`resolve_photometric_sources`]) so that each source carries its
//!   own visibility, plus once for the room ambient. The camera's electrons per unit radiance
//!   ([`CameraSpec::electrons_per_unit_radiance`]) are computed once per point and passed in.
//!   Nothing of the physics is re-implemented here. The panel is not an area emitter
//!   upstream: it is its stratified samples, each a point source whose emitter radius `r`
//!   only widens the GGX lobe (`α_eff = √(α² + (δ/2)²)`, `δ = atan(r / d)`) while its
//!   irradiance stays inverse-square, so the energy per sample is kept. Disks of the area of
//!   a sample's share on a square grid cover only π/4 of the panel, and a convex glossy face
//!   mirrored the 16 samples as separate spots (ripple 22 % on the housing's dome). The
//!   emitter radius is therefore [`PANEL_DISK_SPREAD`] times that of the equal-area disk
//!   (about 196 mm for 16 samples of the 0.8 × 0.6 m panel): neighbouring highlights overlap
//!   (ripple 2 %), at the price of a mirrored panel about one sample spacing blurrier than
//!   its true outline. A heuristic, not an area light (backlog `F40`).
//! - **Sampling.** As in the lit model, a pixel whose sub-samples see one smooth surface is
//!   shaded once, at its centre ray, and a pixel on a silhouette once per owner. To save
//!   about half of the upstream evaluations, pixels between the nodes of a 2-pixel lattice
//!   interpolate the lattice's diffuse irradiance per unit reflectance and its specular term
//!   when the neighbours lie on the same surface, at nearly the same depth, with half vectors
//!   within a tenth of the effective lobe width (roughness and source size; a highlight peak
//!   is cut by at most about 2 %, [`LATTICE_LOBE_FRACTION`]), and agree in value
//!   ([`shade_rows`]); the reflectance itself (table texture, stripe markings) is evaluated
//!   per pixel; the matte background uses a 4-pixel lattice. Measured against shading every
//!   pixel, after the lens PSF and without clipping (`photometric_lattice_matches_exact_shading`,
//!   8-bit grey levels of the default sensor): on the housing showcase view at 0.4 ms a mean
//!   of 0.0021 levels and at most 0.63 (0.47 near image edges); at 2 ms a mean of 0.0061 and
//!   at most 1.57 (72 pixels above one level), largest relative error 3.0 % where brighter
//!   than 10 levels. One level is about 129 e⁻; the shot noise at full well (33 ke⁻, 255
//!   levels) is about 182 e⁻, 1.4 levels, so the largest errors at 2 ms exceed it.
//! - **Materials.** A workpiece's BRDF is the scene's [`PhotometricConfig::object_material`]
//!   preset when one is set (conductor Fresnel `(n, k)`, GGX roughness, polarisation
//!   factors), otherwise the Blender-convention dielectric the lit model uses
//!   (`EmpiricalDielectric`, Schlick `F0 = 0.08 · specular`, upstream `α = roughness²`).
//!   Platforms are matte, robot links and the held box are Blender dielectrics from their
//!   [`crate::OccluderSurface`]. Every material reflects at most what it receives, at every
//!   angle: a dielectric keeps the model's diffuse albedo (`albedo · albedo_scale`) with
//!   upstream [`DiffuseCoupling::FresnelComplement`] (the diffuse lobe gets only the light
//!   the specular interface transmits, as in Blender's Principled BSDF); a metal has no
//!   subsurface diffuse, so its diffuse is the preset's sheen (0.09 for machined aluminium),
//!   darker only where the model's albedo is lower. The tabletop and the floor use
//!   [`PhotometricConfig::table_material`] as it is, with the planar photometric path's
//!   white fractions (`0.75 · relative albedo`).
//! - **Shadows** (with `MeshScene::shadows`, for the overhead panel rig). The panel is the
//!   cell's stratified samples (16 by default); each is one source. The shadow lights are
//!   the samples the lit masks use (all of them up to 32, else every `⌈n / 32⌉`-th); each
//!   source takes the shadows of its nearest shadow light ([`panel_source_lights`]). Per
//!   source: the tabletop and the platform tops read the lit model's shadow masks bit by
//!   bit (bilinear per light); workpiece faces read one shadow map per light
//!   ([`vg_core::DepthRaster`] from the light sample, over the workpieces' bounding sphere,
//!   about 1 mm texels, cast by every workpiece's tracker mesh and the platforms;
//!   2 × 2 bilinear percentage-closer filtering) — this is the self-shadowing and
//!   object-to-object shadowing the lit model lacks; the robot's capsules and held box shadow
//!   workpieces and the box exactly per light. The penumbra is therefore the sum of 16 hard
//!   shadows from the panel's sample points, each softened over one map texel: its width
//!   follows the panel size, its profile is a 16-step staircase. The shadow-map test's depth
//!   bias (two map texels plus [`MAP_BIAS_M`], about 2.5 mm at the housing) is a known limit:
//!   a feature that stands less than that above the face behind it casts no self-shadow.
//! - **Readout.** Photo-electrons are blurred by the thin-lens PSF at the depth of the first
//!   workpiece ([`CameraSpec::effective_psf_aniso_px`]; [`convolve_separable_aniso_banded`],
//!   the upstream convolution split into row bands over the render threads, bit-identical to
//!   the serial one), then each pixel is read out by [`readout_pixel_emva1288`] (Poisson shot
//!   noise, Gaussian read noise, dark current, full-well clipping, gain, black level, 12-bit
//!   ADC, 8-bit output). Each image row draws from its own `ChaCha8` stream forked from the
//!   frame's generator in row order, so the rows can be read out in parallel and the image does
//!   not depend on the thread count.

use std::borrow::Cow;
use std::ops::Range;
use std::slice;

use calib_light_physics::material::{DiffuseCoupling, SurfaceModel, TargetMaterial};
use calib_light_physics::photometry::CameraPhotometry;
use calib_light_physics::radiometry::evaluate_surface_electrons_with_occluder_fn;
use calib_light_physics::sensor::{convolve_separable_aniso_banded, readout_pixel_emva1288};
use calib_light_physics::source::{PolarizationState, ResolvedSource};
use calib_light_physics::units::{SpectralCurve, Tagged};
use nalgebra::{Isometry3, Matrix3, Point3, Vector3};
use vg_core::{DepthRaster, DeterministicRng, RasterIntrinsics};
use vision_metrology::Image;

use super::frame::{Frame, Geom, Surface, SurfaceKind, platform_faces, surface_hit};
use super::shadow::{run_workers, shadow_lights};
use super::{MeshScene, NO_HIT, Renderer, look_at};
use crate::lighting::CellRenderContext;
use crate::photometric::{
    PhotometricConfig, PhotometricMaterialPreset, build_camera_spec, on_axis_blur,
    resolve_photometric_sources,
};
use crate::raster::{MAX_SUPERSAMPLE, RayCache};

/// Most shadow lights (bits of a shadow-mask texel).
const MAX_LIGHTS: usize = 32;
/// Target shadow-map texel at the workpieces (metres).
const MAP_TEXEL_M: f64 = 1.0e-3;
/// Smallest and largest shadow-map side (texels).
const MAP_MIN_PX: usize = 64;
const MAP_MAX_PX: usize = 512;
/// Depth bias of the shadow-map test beyond `2 · texel` (metres): covers the tracker mesh
/// that casts against the finer render mesh that receives (mesh-derived models' decimation
/// tolerance is tens of micrometres).
const MAP_BIAS_M: f64 = 0.5e-3;
/// Distance of the background point along a ray that misses the table plane (metres), as the
/// planar photometric renderer.
const SKY_DISTANCE_M: f64 = 0.6;
/// A shadow caster: vertices (table frame) and triangles.
type Caster<'m> = (Vec<Vector3<f64>>, &'m [[u32; 3]]);

/// Source group of the overhead panel rig ([`resolve_photometric_sources`]).
const PANEL_GROUP: &str = "overhead_panel";
/// Emitter radius of a panel sample over that of the disk of its equal share of the panel
/// (see the module documentation). At 2 the 16 samples' highlights on the housing's dome
/// merge: the peak-to-valley ripple of the highlight falls from 22 % (equal-area disks) to
/// 2 % (`photometric_dome_highlight_has_no_sample_grid`).
const PANEL_DISK_SPREAD: f64 = 2.0;
/// Salt of the per-row readout streams.
const READOUT_SALT: u64 = 0x454D_5641_1288;

/// What the readout needs to know about a frame: the depth (camera `z`, metres) the depth of
/// field is evaluated at — the first workpiece's origin — if there is a workpiece.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct FrameInfo {
    pub(super) focus_depth_m: Option<f64>,
}

impl FrameInfo {
    pub(super) fn of(scene: &MeshScene<'_>, world_se3_cam: &Isometry3<f64>) -> Self {
        let cam_se3_world = world_se3_cam.inverse();
        Self {
            focus_depth_m: scene
                .objects
                .first()
                .map(|o| (cam_se3_world * o.world_se3_object).translation.vector.z),
        }
    }
}

/// Light rig, materials and shadow maps of one frame.
pub(super) struct PhotoFrame {
    photometry: CameraPhotometry,
    wavelength_nm: f64,
    ambient_w_m2: f64,
    camera_pol: PolarizationState,
    /// The rig's sources in the table frame.
    sources: Vec<ResolvedSource>,
    /// Shadow light (mask bit and map) of each source; `None`: no cast shadow.
    source_light: Vec<Option<usize>>,
    n_lights: usize,
    /// Parallel to `Frame::surfaces`; the white diffuse reflectance is the largest albedo on
    /// the surface.
    materials: Vec<TargetMaterial>,
    table: TargetMaterial,
    /// One per shadow light when there are workpieces and shadows are on, else empty.
    maps: Vec<LightMap>,
}

impl PhotoFrame {
    #[allow(clippy::too_many_arguments)]
    pub(super) fn build(
        r: &Renderer<'_>,
        cfg: &PhotometricConfig,
        cell: &CellRenderContext,
        scene: &MeshScene<'_>,
        surfaces: &[Surface],
        table_se3_world: &Isometry3<f64>,
        world_se3_cam: &Isometry3<f64>,
    ) -> Self {
        let cam = build_camera_spec(r.cache.width(), r.cache.height(), r.cache.intrinsics(), cfg);
        // A panel sample stands for its share of the panel: [`PANEL_DISK_SPREAD`] times the
        // emitter disk of equal area, so that the neighbouring samples' lobes overlap and a
        // glossy workpiece mirrors one continuous panel instead of a grid of spots. Upstream
        // the disk only widens the GGX lobe; the irradiance stays that of a point source.
        let panel = cell.appearance().light.size_m;
        let panel_disk_mm = 1e3
            * (panel[0] * panel[1]
                / cell.light_samples().len().max(1) as f64
                / std::f64::consts::PI)
                .sqrt();
        let sources: Vec<ResolvedSource> = resolve_photometric_sources(cell, world_se3_cam, cfg)
            .into_iter()
            .map(|mut s| {
                if s.group_id == PANEL_GROUP {
                    s.emitter_radius_mm =
                        s.emitter_radius_mm.max(PANEL_DISK_SPREAD * panel_disk_mm);
                }
                let p = table_se3_world * Point3::from(s.position_world_m);
                let a = table_se3_world.rotation * Vector3::from(s.aim_world);
                s.position_world_m = [p.x, p.y, p.z];
                s.aim_world = [a.x, a.y, a.z];
                s
            })
            .collect();
        let lights = if scene.shadows {
            shadow_lights(cell)
        } else {
            Vec::new()
        };
        let lights = &lights[..lights.len().min(MAX_LIGHTS)];
        let source_light = panel_source_lights(&sources, lights);
        let materials = surfaces.iter().map(|s| surface_material(s, cfg)).collect();
        let maps = if lights.is_empty() || scene.objects.is_empty() {
            Vec::new()
        } else {
            build_light_maps(scene, table_se3_world, lights, r.threads)
        };
        Self {
            wavelength_nm: cfg.wavelength_nm,
            ambient_w_m2: cfg.ambient_w_m2.max(0.0),
            camera_pol: cam.polarizer,
            photometry: cam.photometry(),
            sources,
            source_light,
            n_lights: lights.len(),
            materials,
            table: cfg.table_material.to_target_material(),
            maps,
        }
    }

    /// Diffuse plus ambient and specular photo-electrons `(d, s)` at a located point;
    /// `vis[i]` is the lit share of shadow light `i`.
    fn radiance(&self, at: &Located<'_>, vis: &[f64]) -> (f64, f64) {
        let cos_cam = at.cos_cam.clamp(0.05, 1.0);
        let z_cam = at.z_cam.max(1e-3);
        let k_e = self
            .photometry
            .electrons_per_unit_radiance(cos_cam, self.wavelength_nm);
        // Upstream takes one `cos_theta_cam` for two things: the argument of the electrons
        // callback (ignored here: the off-axis vignetting is already in `k_e`) and, for the
        // ambient term, the view cosine of the Fresnel-complement coupling and the cover
        // transmittance. It gets the view cosine `n · wo`, not the off-axis cosine.
        let cos_view = at.n_tab.dot(&at.wo).clamp(0.0, 1.0);
        let per_radiance = |_: f64, _: f64, _: f64| k_e;
        let (mut diffuse, mut specular) = (0.0, 0.0);
        for (src, light) in self.sources.iter().zip(&self.source_light) {
            let v = light.map_or(1.0, |k| vis[k]);
            if v <= 0.0 {
                continue;
            }
            let e = evaluate_surface_electrons_with_occluder_fn(
                at.p_tab,
                at.n_tab,
                at.wo,
                cos_view,
                z_cam,
                at.white,
                slice::from_ref(src),
                |_, _, _| false,
                0.0,
                self.wavelength_nm,
                at.material,
                self.camera_pol,
                per_radiance,
            );
            diffuse += v * e.active_diffuse_e;
            specular += v * e.active_specular_e;
        }
        if self.ambient_w_m2 > 0.0 {
            diffuse += evaluate_surface_electrons_with_occluder_fn(
                at.p_tab,
                at.n_tab,
                at.wo,
                cos_view,
                z_cam,
                at.white,
                &[],
                |_, _, _| false,
                self.ambient_w_m2,
                self.wavelength_nm,
                at.material,
                self.camera_pol,
                per_radiance,
            )
            .ambient_e;
        }
        (diffuse, specular)
    }

    /// The lit share of every shadow light at a located point.
    fn visibility(&self, frame: &Frame<'_>, at: &Located<'_>, vis: &mut [f64]) {
        vis.fill(1.0);
        match at.receiver {
            Receiver::None => {}
            Receiver::Table => {
                if let Some(m) = frame.table_mask {
                    frame.masks[m].light_visibility(&at.p_tab, vis);
                }
            }
            Receiver::Surface(si) => {
                let surface = &frame.surfaces[si];
                if let Some(m) = surface.receiver {
                    frame.masks[m].light_visibility(&at.p_tab, vis);
                }
                if surface.kind == SurfaceKind::Object {
                    for (v, map) in vis.iter_mut().zip(&self.maps) {
                        *v *= map.visibility(&at.p_tab.coords, &at.n_tab);
                    }
                }
                if let (Some(which), Some(casters)) = (surface.robot_shadow, &frame.robot_casters) {
                    let blocked = casters.blocked_lights(&at.p_tab, which);
                    for (k, v) in vis.iter_mut().enumerate() {
                        if blocked & (1 << k) != 0 {
                            *v = 0.0;
                        }
                    }
                }
            }
        }
    }

    /// The point the sub-samples owned by `id` see along the normalised ray `(xn, yn)`:
    /// a primitive's surface or the background (tabletop, floor or, for a ray that misses
    /// the table plane, a point [`SKY_DISTANCE_M`] along it, as the planar photometric
    /// renderer).
    fn locate<'s>(&'s self, frame: &Frame<'_>, id: u32, xn: f64, yn: f64) -> Located<'s> {
        let d = Vector3::new(xn, yn, 1.0);
        let cos_cam = 1.0 / d.norm();
        let up = Vector3::z();
        if id != NO_HIT {
            let prim = &frame.prims[id as usize];
            let surface = &frame.surfaces[prim.surface];
            let (p_cam, n_tab, _) = surface_hit(frame, prim, &d);
            let p_tab = Point3::from(frame.tab_rot_cam * p_cam + frame.eye_tab.coords);
            let white = match &surface.marking {
                None => 1.0,
                Some((k, obj_se3_cam)) => {
                    k.factor(&(obj_se3_cam * Point3::from(p_cam)).coords) / (1.0 + k.amplitude)
                }
            };
            return Located {
                key: prim.surface as u32,
                p_tab,
                n_tab,
                wo: (frame.eye_tab - p_tab).try_normalize(1e-12).unwrap_or(up),
                z_cam: p_cam.z,
                cos_cam,
                white,
                material: &self.materials[prim.surface],
                receiver: Receiver::Surface(prim.surface),
            };
        }
        let cell = frame.cell;
        let o = frame.eye_tab;
        let dt = frame.table_se3_cam.rotation * d;
        if dt.z >= -1e-9 || o.z <= 0.0 {
            let dir = dt.normalize();
            return Located {
                key: KEY_SKY,
                p_tab: o + dir * SKY_DISTANCE_M,
                n_tab: up,
                wo: -dir,
                z_cam: SKY_DISTANCE_M * cos_cam,
                cos_cam,
                white: 0.5,
                material: &self.table,
                receiver: Receiver::None,
            };
        }
        // `d` has unit camera z, so the ray parameter is the camera depth.
        let lambda = (-cell.thickness_m() - o.z) / dt.z;
        let p_tab = o + dt * lambda;
        let (key, p, z_cam, white, receiver) = if cell.on_table(&p_tab) {
            let albedo = cell.table_albedo().sample([p_tab.x * 1e3, p_tab.y * 1e3]);
            (KEY_TABLE, p_tab, lambda, 0.75 * albedo, Receiver::Table)
        } else {
            let lambda = (cell.floor_z_table_m() - o.z) / dt.z;
            let white = 0.75 * cell.appearance().floor_albedo / 0.35;
            (KEY_FLOOR, o + dt * lambda, lambda, white, Receiver::None)
        };
        Located {
            key,
            p_tab: p,
            n_tab: up,
            wo: (o - p).try_normalize(1e-12).unwrap_or(up),
            z_cam,
            cos_cam,
            white: white.clamp(0.02, 1.0),
            material: &self.table,
            receiver,
        }
    }

    /// Photo-electrons at a located point, and the diffuse share per unit diffuse
    /// reflectance `g` and the specular `s` the interpolation of [`shade_rows`] uses
    /// (`g = None` where the reflectance is zero).
    fn shade(&self, frame: &Frame<'_>, at: &Located<'_>) -> (f64, Option<f64>, f64) {
        let mut vis_buf = [1.0_f64; MAX_LIGHTS];
        let vis = &mut vis_buf[..self.n_lights];
        self.visibility(frame, at, vis);
        let (d, s) = self.radiance(at, vis);
        let rho = diffuse_reflectance(at, self.wavelength_nm);
        (d + s, (rho > 1e-9).then_some(d / rho), s)
    }
}

/// The shadow light of each source: a panel sample reads the visibility of the nearest
/// shadow light (itself when the panel has at most [`MAX_LIGHTS`] samples; with more, the
/// shadow lights are a subset of the samples and each sample takes its nearest one's
/// shadow, so no sample shines through a shadow). Other rigs' sources cast no shadow.
pub(super) fn panel_source_lights(
    sources: &[ResolvedSource],
    lights: &[Point3<f64>],
) -> Vec<Option<usize>> {
    sources
        .iter()
        .map(|s| {
            if s.group_id != PANEL_GROUP {
                return None;
            }
            let p = Point3::from(s.position_world_m);
            lights
                .iter()
                .enumerate()
                .map(|(i, l)| (i, (l - p).norm_squared()))
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .map(|(i, _)| i)
        })
        .collect()
}

/// Background keys of [`Located::key`] (surfaces use their index).
const KEY_TABLE: u32 = u32::MAX - 1;
const KEY_FLOOR: u32 = u32::MAX - 2;
const KEY_SKY: u32 = u32::MAX - 3;

/// Which shadows a located point receives.
#[derive(Clone, Copy)]
enum Receiver {
    None,
    Table,
    Surface(usize),
}

/// A shaded point: what it is, where, and how it is seen.
struct Located<'m> {
    /// Surface index, or one of the background keys.
    key: u32,
    p_tab: Point3<f64>,
    /// Shading normal (table frame), towards the camera.
    n_tab: Vector3<f64>,
    /// Unit direction to the camera.
    wo: Vector3<f64>,
    z_cam: f64,
    cos_cam: f64,
    /// White fraction of `material`.
    white: f64,
    material: &'m TargetMaterial,
    receiver: Receiver,
}

/// Diffuse reflectance of a located point at `wavelength_nm` (the upstream white/black mix).
fn diffuse_reflectance(at: &Located<'_>, wavelength_nm: f64) -> f64 {
    let w = at.white.clamp(0.0, 1.0);
    let m = at.material;
    let rho_w = m.white_diffuse.value.sample(wavelength_nm).clamp(0.0, 1.0);
    let rho_b = m.black_diffuse.value.sample(wavelength_nm).clamp(0.0, 1.0);
    w * rho_w + (1.0 - w) * rho_b
}

/// The photometric material of a surface (see the module documentation).
pub(super) fn surface_material(s: &Surface, cfg: &PhotometricConfig) -> TargetMaterial {
    let albedo_max = (s.albedo * s.marking.map_or(1.0, |(k, _)| 1.0 + k.amplitude)).max(0.0);
    let mut material = match (s.kind, cfg.object_material) {
        (SurfaceKind::Object, Some(preset)) => preset.to_target_material(),
        _ => blender_dielectric(s.roughness, s.specular),
    };
    let diffuse = if matches!(material.surface_model, SurfaceModel::Conductor { .. }) {
        // A metal has no subsurface diffuse: its sheen is the preset's, never the model's
        // paint-like albedo (only darker where the model is darker).
        let sheen = material.white_diffuse.value.sample(cfg.wavelength_nm);
        albedo_max.min(sheen)
    } else {
        // The diffuse lobe takes only the light the specular interface does not reflect, so
        // a model albedo up to one stays energy-conserving at every angle.
        material.diffuse_coupling = DiffuseCoupling::FresnelComplement;
        albedo_max
    };
    material.white_diffuse = Tagged::assumed(
        SpectralCurve::constant(diffuse.clamp(0.0, 1.0)),
        Some("model albedo".into()),
    );
    material.black_diffuse = Tagged::assumed(SpectralCurve::constant(0.0), None);
    material
}

/// The lit model's Blender-convention material as an upstream empirical dielectric: Schlick
/// Fresnel with `F0 = 0.08 · specular`, GGX with `α = roughness²` (the upstream convention
/// too), depolarising diffuse, no specular lobe when `specular = 0`. The diffuse reflectance
/// is set by the caller.
fn blender_dielectric(roughness: f64, specular: f64) -> TargetMaterial {
    let mut m = PhotometricMaterialPreset::CeramicMatte.to_target_material();
    m.name = "blender_dielectric".into();
    m.surface_model = SurfaceModel::EmpiricalDielectric;
    m.specular_f0 = Tagged::assumed(
        SpectralCurve::constant((0.08 * specular).clamp(0.0, 1.0)),
        Some("Blender specular level: F0 = 0.08 * specular".into()),
    );
    m.ggx_roughness = Tagged::assumed(roughness, Some("Blender roughness".into()));
    m.specular_scale = Tagged::assumed(if specular > 0.0 { 1.0 } else { 0.0 }, None);
    m.cross_pol_diffuse_factor = Tagged::assumed(0.5, Some("depolarising diffuse".into()));
    m.cross_pol_specular_factor = Tagged::assumed(0.05, None);
    m.parallel_pol_specular_factor = Tagged::assumed(1.0, None);
    m
}

/// A shadow map of the workpieces seen from one panel sample.
struct LightMap {
    /// `light_se3_table` as rotation matrix and translation.
    rot: Matrix3<f64>,
    trans: Vector3<f64>,
    raster: DepthRaster,
    fx: f64,
    c: f64,
    /// Receiver points move this far along their normal before the test (metres).
    normal_offset_m: f64,
    /// Depth tolerance of the test (metres).
    bias_m: f64,
}

impl LightMap {
    /// Lit share (2 × 2 bilinear percentage-closer filter) of the table-frame point `p` with
    /// shading normal `n`.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    fn visibility(&self, p: &Vector3<f64>, n: &Vector3<f64>) -> f64 {
        let q = self.rot * (p + n * self.normal_offset_m) + self.trans;
        if q.z <= 1e-6 {
            return 1.0;
        }
        let u = self.fx * q.x / q.z + self.c;
        let v = self.fx * q.y / q.z + self.c;
        let (u0, v0) = (u.floor(), v.floor());
        let size = self.raster.intrinsics().width as f64;
        if !(u0 >= -1.0 && v0 >= -1.0 && u0 < size && v0 < size) {
            return 1.0;
        }
        let (tx, ty) = (u - u0, v - v0);
        let lit = |du: f64, dv: f64| -> f64 {
            let (uu, vv) = (u0 + du, v0 + dv);
            if uu < 0.0 || vv < 0.0 {
                return 1.0;
            }
            match self.raster.depth_at(uu as usize, vv as usize) {
                Some(depth) if q.z > depth + self.bias_m => 0.0,
                _ => 1.0,
            }
        };
        let top = lit(0.0, 0.0) * (1.0 - tx) + lit(1.0, 0.0) * tx;
        let bottom = lit(0.0, 1.0) * (1.0 - tx) + lit(1.0, 1.0) * tx;
        top * (1.0 - ty) + bottom * ty
    }
}

/// One shadow map per light (table-frame points), over the bounding sphere of the
/// workpieces, cast by the workpieces' tracker meshes and the platforms. The lights are split
/// over `threads` workers; the maps do not depend on the split.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
fn build_light_maps(
    scene: &MeshScene<'_>,
    table_se3_world: &Isometry3<f64>,
    lights: &[Point3<f64>],
    threads: usize,
) -> Vec<LightMap> {
    // Casters in the table frame.
    let mut casters: Vec<Caster<'_>> = Vec::new();
    let (mut lo, mut hi) = (
        Vector3::repeat(f64::INFINITY),
        Vector3::repeat(f64::NEG_INFINITY),
    );
    for inst in &scene.objects {
        let table_se3_obj = table_se3_world * inst.world_se3_object;
        let pts: Vec<Vector3<f64>> = inst
            .model
            .positions_obj_m
            .iter()
            .map(|p| (table_se3_obj * Point3::from(*p)).coords)
            .collect();
        for p in &pts {
            lo = lo.inf(p);
            hi = hi.sup(p);
        }
        casters.push((pts, &inst.model.triangles));
    }
    let faces: Vec<[u32; 3]> = platform_faces()
        .iter()
        .map(|f| f.map(|i| i as u32))
        .collect();
    for (spec, world_se3_object) in &scene.platforms {
        let table_se3_obj = table_se3_world * world_se3_object;
        let pts = spec
            .corners_obj_m()
            .iter()
            .map(|p| (table_se3_obj * Point3::from(*p)).coords)
            .collect();
        casters.push((pts, &faces));
    }
    let centre = Point3::from(0.5 * (lo + hi));
    let radius = casters[..scene.objects.len()]
        .iter()
        .flat_map(|(pts, _)| pts.iter())
        .map(|p| (p - centre.coords).norm())
        .fold(0.0, f64::max)
        + 2e-3;
    let side = ((2.0 * radius / MAP_TEXEL_M).ceil() as usize).clamp(MAP_MIN_PX, MAP_MAX_PX);
    let workers = threads.clamp(1, lights.len());
    let per = lights.len().div_ceil(workers);
    let mut maps: Vec<LightMap> = run_workers(workers, |w| {
        lights[(w * per).min(lights.len())..((w + 1) * per).min(lights.len())]
            .iter()
            .map(|light| {
                let dist = (centre - light).norm().max(radius * 1.05);
                let tan_half = (radius / dist).asin().tan() * 1.02;
                let fx = 0.5 * side as f64 / tan_half;
                let c = 0.5 * (side as f64 - 1.0);
                let table_se3_light = look_at(light, &centre, &Vector3::x());
                let light_se3_table = table_se3_light.inverse();
                let mut raster = DepthRaster::new(RasterIntrinsics {
                    width: side,
                    height: side,
                    fx,
                    fy: fx,
                    cx: c,
                    cy: c,
                });
                for (pts, tris) in &casters {
                    raster.rasterize(&light_se3_table, pts, tris, 1e-3);
                }
                let texel = dist / fx;
                LightMap {
                    rot: light_se3_table.rotation.to_rotation_matrix().into_inner(),
                    trans: light_se3_table.translation.vector,
                    raster,
                    fx,
                    c,
                    normal_offset_m: texel,
                    bias_m: 2.0 * texel + MAP_BIAS_M,
                }
            })
            .collect::<Vec<_>>()
    })
    .into_iter()
    .flatten()
    .collect();
    maps.truncate(lights.len());
    maps
}

/// GGX width of `m`'s specular lobe lit by a source of angular radius `half_angle_rad`: the
/// upstream `TargetMaterial::ggx_alpha` (private upstream, mirrored here only to bound the
/// lattice; the shading itself is upstream's): `roughness²` (roughness clamped to
/// `0.02..=1`) widened in quadrature by half the angular radius (capped at 0.75 rad), at
/// most 1.
fn lobe_alpha(m: &TargetMaterial, half_angle_rad: f64) -> f64 {
    let rough = m.ggx_roughness.value.clamp(0.02, 1.0);
    let base = rough * rough;
    let half = (0.5 * half_angle_rad.max(0.0)).min(0.75);
    (base * base + half * half).sqrt().min(1.0)
}

/// How far the half vectors at a pixel `at` may move for a lattice node to stand in for it
/// (see [`LATTICE_LOBE_FRACTION`]).
struct AngleTol {
    /// The largest angle (radians) by which the half vector of any source may move.
    tol: f64,
    /// Distance to the nearest source (metres).
    d_min: f64,
    /// The least `|wi + wo| / 2` over the sources: a half vector moves by at most
    /// `(|Δwi| + |Δwo|) / (2 · this)`.
    bisector: f64,
}

/// The [`AngleTol`] of a pixel at `at`.
fn lattice_angle_tol(photo: &PhotoFrame, at: &Located<'_>) -> AngleTol {
    let m = at.material;
    if m.specular_scale.value <= 0.0 {
        return AngleTol {
            tol: LATTICE_MAX_NORMAL_RAD,
            d_min: f64::INFINITY,
            bisector: 1.0,
        };
    }
    // The narrowest lobe over the sources: the smallest angular radius `atan(r / d)`.
    let (mut ratio, mut d_min, mut bisector) = (f64::INFINITY, f64::INFINITY, 1.0_f64);
    for src in &photo.sources {
        let to_src = Point3::from(src.position_world_m) - at.p_tab;
        let d = to_src.norm().max(1e-6);
        ratio = ratio.min(src.emitter_radius_mm.max(0.0) * 1e-3 / d);
        d_min = d_min.min(d);
        bisector = bisector.min(0.5 * (to_src / d + at.wo).norm());
    }
    let half = if ratio.is_finite() { ratio.atan() } else { 0.0 };
    AngleTol {
        tol: (LATTICE_LOBE_FRACTION * lobe_alpha(m, half)).min(LATTICE_MAX_NORMAL_RAD),
        d_min,
        bisector,
    }
}

/// A shading-lattice sample of [`shade_rows`].
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Node {
    /// The pixel was shaded on the lattice (exactly, or per owner on a silhouette).
    done: bool,
    /// Shaded exactly on one owner, with a non-zero diffuse reflectance.
    valid: bool,
    key: u32,
    z_cam: f64,
    p_tab: Point3<f64>,
    n_tab: Vector3<f64>,
    /// Unit direction to the camera.
    wo: Vector3<f64>,
    /// Diffuse plus ambient photo-electrons per unit diffuse reflectance.
    g: f64,
    /// Specular photo-electrons.
    s: f64,
    /// White diffuse reflectance of the material (to compare `g` in electrons).
    rho_white: f64,
}

/// Lattice neighbours are on one smooth surface: depth within this (metres) ...
const LATTICE_DEPTH_TOL_M: f64 = 2e-3;
/// ... and, for a material with a specular lobe, the half vector of every source within
/// this fraction of the lobe's GGX width `α_eff` (roughness widened by the source's angular
/// size, [`lobe_alpha`] of the narrowest source) of the pixel's own: the normals' angle plus
/// `(|Δwo| + |Δwi|) / |wi + wo|`, the most the bisector of the view direction `wo` and the
/// direction to a source `wi` turns when they turn by `|Δwo|` (the angle between the view
/// directions) and `|Δwi| ≤ atan(|Δp| / (d_min − |Δp|))`. The neighbour's specular then
/// stands in for the pixel's even at the peak of the lobe: GGX
/// `D(θ_h) / D(0) = 1 / (cos⁴θ_h (1 + tan²θ_h / α²)²) ≥ 1 / (1 + k²)²` for
/// `tan θ_h ≤ k · α`, so a highlight peak on an interpolated pixel is cut by at most
/// `1 − 1 / (1 + 0.1²)² ≈ 2 %` (to first order in the slowly varying Fresnel and geometry
/// terms). Off the peak the value test below bounds the error: neighbours on a flank differ
/// by far more than [`LATTICE_REL_TOL`].
const LATTICE_LOBE_FRACTION: f64 = 0.1;
/// At most 0.1 rad (about 6°), also the normal tolerance of a matte material.
const LATTICE_MAX_NORMAL_RAD: f64 = 0.1;
/// Triangles of one surface whose face normals are within about 18° share a pixel's shading.
const PIXEL_NORMAL_COS: f64 = 0.95;
/// Neighbouring lattice values that differ by more than this many photo-electrons, or by
/// more than [`LATTICE_REL_TOL`] of the larger, are not interpolated (an eighth of an 8-bit
/// grey level of the default sensor is about 16 e⁻).
const LATTICE_ABS_TOL_E: f64 = 64.0;
const LATTICE_REL_TOL: f64 = 0.005;
/// Pitch (pixels) of the coarse lattice of the matte background: tabletop, floor, sky and
/// platforms.
const COARSE_PITCH: usize = 4;

/// Whether a pixel at `at` may interpolate the lattice nodes `near`: all shaded exactly on its
/// surface, within [`LATTICE_DEPTH_TOL_M`] of its depth, with half vectors close to its own
/// ([`LATTICE_LOBE_FRACTION`], [`lattice_angle_tol`]), and agreeing within
/// [`LATTICE_ABS_TOL_E`] or [`LATTICE_REL_TOL`].
fn lattice_agrees(photo: &PhotoFrame, near: &[Node], at: &Located<'_>) -> bool {
    let AngleTol {
        tol,
        d_min,
        bisector,
    } = lattice_angle_tol(photo, at);
    let specular = at.material.specular_scale.value > 0.0;
    let smooth = near.iter().all(|nd| {
        nd.valid && nd.key == at.key && (nd.z_cam - at.z_cam).abs() <= LATTICE_DEPTH_TOL_M && {
            let normal = nd.n_tab.angle(&at.n_tab);
            let moved = if specular {
                let dp = (nd.p_tab - at.p_tab).norm();
                if d_min > dp && bisector > 0.05 {
                    let source = (dp / (d_min - dp)).atan();
                    (nd.wo.angle(&at.wo) + source) / (2.0 * bisector)
                } else {
                    std::f64::consts::PI
                }
            } else {
                0.0
            };
            normal + moved <= tol
        }
    });
    smooth && {
        let spread = |f: &dyn Fn(&Node) -> f64| {
            let (lo, hi) = near
                .iter()
                .map(f)
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), v| {
                    (a.min(v), b.max(v))
                });
            hi - lo <= LATTICE_ABS_TOL_E.max(LATTICE_REL_TOL * hi.abs())
        };
        spread(&|nd| nd.g * nd.rho_white) && spread(&|nd| nd.s)
    }
}

/// Photo-electrons of the image rows `rows` into `out`, from their sub-sample owners `ids`.
///
/// A pixel whose sub-samples have more than one owner is shaded once per owner at the mean
/// ray of its sub-samples (the lit model's sampling), unless the owners are triangles of one
/// surface within [`LATTICE_DEPTH_TOL_M`] in depth and [`PIXEL_NORMAL_COS`] in face normal (a
/// smooth render mesh crossed by a triangle edge): such a pixel is shaded once, on its first
/// sub-sample's triangle (barycentrics extrapolated to the pixel-centre ray). The others are
/// shaded at the pixel-centre ray, exactly on a lattice — even columns and the last one, even
/// rows of the band and its last one — and in between by interpolating the lattice's diffuse
/// share per unit reflectance and its specular (the reflectance itself, which carries the
/// table texture and stripe markings, is evaluated at the pixel). A pixel is interpolated only
/// when its two or four lattice neighbours were shaded exactly, belong to its surface, lie
/// within [`LATTICE_DEPTH_TOL_M`] of its depth with half vectors close to its own
/// ([`LATTICE_LOBE_FRACTION`]), and agree within [`LATTICE_ABS_TOL_E`] or [`LATTICE_REL_TOL`];
/// otherwise it is shaded exactly too. The matte background (tabletop, floor, sky and
/// platforms), whose light varies slowly, uses a coarser lattice: every [`COARSE_PITCH`]-th
/// column and row of the band and the last ones, bilinear in between, under the same
/// conditions. With `exact`, every pixel is shaded exactly (the grouping of smooth triangles
/// still applies).
#[allow(clippy::too_many_arguments)]
pub(super) fn shade_rows(
    r: &Renderer<'_>,
    frame: &Frame<'_>,
    photo: &PhotoFrame,
    ids: &[u32],
    depth: &[f64],
    rows: Range<usize>,
    out: &mut [f64],
    nodes: &mut Vec<Node>,
    exact: bool,
) {
    let w = r.cache.width();
    let n_rows = rows.len();
    let rays = &r.cache.rays_cam()[rows.start * w..rows.end * w];
    let ss2 = r.ss2;
    let inv_ss2 = 1.0 / ss2 as f64;
    // One owner, or several triangles of one smooth surface (render meshes are fine: many
    // pixels straddle two of their triangles), which are shaded as one.
    let owner = |i: usize| -> Option<u32> {
        let owners = &ids[i * ss2..(i + 1) * ss2];
        let first = owners[0];
        if owners.iter().all(|&id| id == first) {
            return Some(first);
        }
        if first == NO_HIT || owners.contains(&NO_HIT) {
            return None;
        }
        let face_normal = |id: u32| match &frame.prims[id as usize].geom {
            Geom::Tri { n_tab, .. } => Some(*n_tab),
            Geom::Cap { .. } => None,
        };
        let surface = frame.prims[first as usize].surface;
        let n0 = face_normal(first)?;
        let depths = &depth[i * ss2..(i + 1) * ss2];
        let (lo, hi) = depths
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), &z| {
                (a.min(z), b.max(z))
            });
        let smooth = hi - lo <= LATTICE_DEPTH_TOL_M
            && owners.iter().all(|&id| {
                frame.prims[id as usize].surface == surface
                    && face_normal(id).is_some_and(|n| n.dot(&n0) >= PIXEL_NORMAL_COS)
            });
        smooth.then_some(first)
    };
    let mixed = |i: usize| -> f64 {
        let mut done = [false; MAX_SUPERSAMPLE * MAX_SUPERSAMPLE];
        let owners = &ids[i * ss2..(i + 1) * ss2];
        let base = rows.start * w * ss2 + i * ss2;
        let mut acc = 0.0;
        for k in 0..ss2 {
            if done[k] {
                continue;
            }
            let id = owners[k];
            let (mut sx, mut sy, mut count) = (0.0, 0.0, 0usize);
            for k2 in k..ss2 {
                if owners[k2] == id {
                    done[k2] = true;
                    let [xn, yn] = r.sub_rays[base + k2];
                    sx += xn;
                    sy += yn;
                    count += 1;
                }
            }
            let at = photo.locate(frame, id, sx / count as f64, sy / count as f64);
            acc += photo.shade(frame, &at).0 * count as f64;
        }
        acc * inv_ss2
    };
    let lattice_row = |ly: usize| exact || ly.is_multiple_of(2) || ly + 1 == n_rows;
    let lattice_col = |x: usize| exact || x.is_multiple_of(2) || x + 1 == w;
    // The matte background and its coarse lattice (a subset of the fine one).
    let coarse_owner = |id: u32| {
        id == NO_HIT
            || frame.surfaces[frame.prims[id as usize].surface].kind == SurfaceKind::Platform
    };
    let coarse_span = |v: usize, n: usize| -> (usize, usize) {
        if v.is_multiple_of(COARSE_PITCH) || v + 1 == n {
            (v, v)
        } else {
            let a = v - v % COARSE_PITCH;
            (a, (a + COARSE_PITCH).min(n - 1))
        }
    };
    nodes.clear();
    nodes.resize(w * n_rows, Node::default());
    // The lattice, shaded exactly.
    for ly in (0..n_rows).filter(|&ly| lattice_row(ly)) {
        for x in (0..w).filter(|&x| lattice_col(x)) {
            let i = ly * w + x;
            let Some(id) = owner(i) else {
                out[i] = mixed(i);
                nodes[i].done = true;
                continue;
            };
            if !exact
                && coarse_owner(id)
                && (coarse_span(ly, n_rows).0 != ly || coarse_span(x, w).0 != x)
            {
                continue;
            }
            let at = photo.locate(frame, id, rays[i][0], rays[i][1]);
            let (e, g, s) = photo.shade(frame, &at);
            out[i] = e;
            nodes[i].done = true;
            if let Some(g) = g {
                nodes[i] = Node {
                    done: true,
                    valid: true,
                    key: at.key,
                    z_cam: at.z_cam,
                    p_tab: at.p_tab,
                    n_tab: at.n_tab,
                    wo: at.wo,
                    g,
                    s,
                    rho_white: at.material.white_diffuse.value.sample(photo.wavelength_nm),
                };
            }
        }
    }
    if exact {
        return;
    }
    // Between the lattice points.
    let mut near = [Node::default(); 4];
    let mut weight = [0.0_f64; 4];
    for ly in 0..n_rows {
        let ys: &[usize] = if lattice_row(ly) {
            &[ly][..]
        } else {
            &[ly - 1, ly + 1][..]
        };
        for x in 0..w {
            let i = ly * w + x;
            if nodes[i].done {
                continue;
            }
            let Some(id) = owner(i) else {
                out[i] = mixed(i);
                continue;
            };
            let at = photo.locate(frame, id, rays[i][0], rays[i][1]);
            if coarse_owner(id) {
                // Bilinear on the coarse lattice.
                let (y0, y1) = coarse_span(ly, n_rows);
                let (x0, x1) = coarse_span(x, w);
                let frac = |v: usize, a: usize, b: usize| {
                    if b == a {
                        0.0
                    } else {
                        (v - a) as f64 / (b - a) as f64
                    }
                };
                let (ty, tx) = (frac(ly, y0, y1), frac(x, x0, x1));
                let mut k = 0;
                for (yy, wy) in [(y0, 1.0 - ty), (y1, ty)] {
                    for (xx, wx) in [(x0, 1.0 - tx), (x1, tx)] {
                        near[k] = nodes[yy * w + xx];
                        weight[k] = wy * wx;
                        k += 1;
                    }
                }
                out[i] = if lattice_agrees(photo, &near, &at) {
                    let g: f64 = near.iter().zip(&weight).map(|(nd, wt)| wt * nd.g).sum();
                    let s: f64 = near.iter().zip(&weight).map(|(nd, wt)| wt * nd.s).sum();
                    g * diffuse_reflectance(&at, photo.wavelength_nm) + s
                } else {
                    photo.shade(frame, &at).0
                };
                continue;
            }
            let xs: &[usize] = if lattice_col(x) {
                &[x][..]
            } else {
                &[x - 1, x + 1][..]
            };
            let mut k = 0;
            for &yy in ys {
                for &xx in xs {
                    near[k] = nodes[yy * w + xx];
                    k += 1;
                }
            }
            let near = &near[..k];
            out[i] = if lattice_agrees(photo, near, &at) {
                let inv = 1.0 / k as f64;
                let g = near.iter().map(|nd| nd.g).sum::<f64>() * inv;
                let s = near.iter().map(|nd| nd.s).sum::<f64>() * inv;
                g * diffuse_reflectance(&at, photo.wavelength_nm) + s
            } else {
                photo.shade(frame, &at).0
            };
        }
    }
}

/// The photo-electrons `electrons` (row-major) blurred by the thin-lens PSF at the frame's
/// focus depth (unchanged when the blur is off or below 0.05 px), on `threads` row bands.
pub(super) fn blur<'e>(
    cache: &RayCache,
    cfg: &PhotometricConfig,
    electrons: &'e [f64],
    info: &FrameInfo,
    threads: usize,
) -> Cow<'e, [f64]> {
    let (w, h) = (cache.width(), cache.height());
    let cam = build_camera_spec(w, h, cache.intrinsics(), cfg);
    let (sx, sy) = if cfg.enable_dof {
        let z = info
            .focus_depth_m
            .unwrap_or(cam.focus_distance_m)
            .clamp(0.05, 5.0);
        on_axis_blur(&cam, z, cfg.wavelength_nm).kernel_sigmas_px()
    } else {
        (0.0, 0.0)
    };
    if sx > 0.05 || sy > 0.05 {
        let workers = if cfg!(target_arch = "wasm32") {
            1
        } else {
            threads.clamp(1, h.max(1))
        };
        Cow::Owned(convolve_separable_aniso_banded(
            electrons,
            w,
            h,
            sx,
            sy,
            cam.dof_model.psf_kernel,
            workers,
        ))
    } else {
        Cow::Borrowed(electrons)
    }
}

/// The 8-bit image of the photo-electrons `electrons` (row-major): thin-lens PSF at the
/// frame's focus depth ([`blur`]), then the EMVA 1288 readout of every pixel, row `y` drawing
/// from the `y`-th stream forked from `rng`.
pub(super) fn read_out(
    cache: &RayCache,
    cfg: &PhotometricConfig,
    electrons: &[f64],
    info: &FrameInfo,
    threads: usize,
    rng: &mut DeterministicRng,
) -> Image<u8> {
    let (w, h) = (cache.width(), cache.height());
    let cam = build_camera_spec(w, h, cache.intrinsics(), cfg);
    let workers = if cfg!(target_arch = "wasm32") {
        1
    } else {
        threads.clamp(1, h.max(1))
    };
    let signal = blur(cache, cfg, electrons, info, threads);
    let streams: Vec<DeterministicRng> =
        (0..h).map(|y| rng.fork(READOUT_SALT ^ y as u64)).collect();
    let noise = cfg.enable_emva1288_noise;
    // Row band `k` of the image, each row from its own stream (a clone: every stream is used
    // once), so the bands can be read out on any number of threads.
    let rows_per = h.div_ceil(workers).max(1);
    let bands = run_workers(h.div_ceil(rows_per), |k| {
        let rows = k * rows_per..((k + 1) * rows_per).min(h);
        let mut band = Vec::with_capacity(rows.len() * w);
        for y in rows {
            let mut stream = streams[y].clone();
            band.extend(
                signal[y * w..(y + 1) * w]
                    .iter()
                    .map(|&e| readout_pixel_emva1288(e, &cam, noise, stream.inner_mut()).gray_u8),
            );
        }
        band
    });
    let data = bands.concat();
    Image::from_vec(w, h, data).expect("matching buffer size")
}

#[cfg(test)]
mod tests {
    use super::super::tests::{cell, g7_camera, housing_scene, housing_view, photometric_cfg};
    use super::*;
    use crate::photometric::PhotometricLightRig;
    use nalgebra::UnitQuaternion;

    /// A pixel at the specular peak of one source whose two lattice neighbours have normals
    /// tilted symmetrically by the most [`lattice_agrees`] accepts: the neighbours' mean
    /// specular (upstream BRDF) is at most about 2 % below the pixel's, under the coaxial
    /// ring (3 mm emitters, `α_eff ≈ α`) as under the panel. With the former tolerance
    /// (half the roughness-only `α`, whatever the source) the coaxial peak was cut by a third.
    #[test]
    fn lattice_cuts_a_highlight_peak_by_at_most_two_percent() {
        let wc = cell();
        let cache = RayCache::build(&g7_camera(), [640, 480]).unwrap();
        let (model, pose, cam) = housing_view(&wc);
        let scene = housing_scene(&model, pose, false);
        for rig in [
            PhotometricLightRig::CoaxialRing,
            PhotometricLightRig::OverheadPanel,
        ] {
            let mut cfg = photometric_cfg(false);
            cfg.photometric.as_mut().unwrap().light_rig = rig;
            let r = Renderer::new(&cache, &cfg);
            let frame = r.build_frame(wc.render_context(), &cam, &scene);
            let photo = frame.photo.as_ref().unwrap();
            let obj = frame
                .surfaces
                .iter()
                .position(|s| s.kind == SurfaceKind::Object)
                .unwrap();
            let material = &photo.materials[obj];
            // A point 0.45 m along the optical axis, normal on the bisector of the view
            // direction and the first source: the peak of that source's lobe.
            let p_tab = frame.eye_tab + frame.tab_rot_cam * Vector3::new(0.0, 0.0, 0.45);
            let wo = (frame.eye_tab - p_tab).normalize();
            let wi = (Point3::from(photo.sources[0].position_world_m) - p_tab).normalize();
            let n = (wi + wo).normalize();
            let axis = nalgebra::Unit::new_normalize(n.cross(&Vector3::x()));
            let at = |n_tab: Vector3<f64>| Located {
                key: obj as u32,
                p_tab,
                n_tab,
                wo,
                z_cam: 0.45,
                cos_cam: 1.0,
                white: 1.0,
                material,
                receiver: Receiver::None,
            };
            let tilt = |t: f64| UnitQuaternion::from_axis_angle(&axis, t) * n;
            let node = |n_tab: Vector3<f64>| Node {
                done: true,
                valid: true,
                key: obj as u32,
                z_cam: 0.45,
                p_tab,
                n_tab,
                wo,
                g: 1.0,
                s: 1.0,
                rho_white: 1.0,
            };
            let accepts = |t: f64| lattice_agrees(photo, &[node(tilt(t)), node(tilt(-t))], &at(n));
            assert!(accepts(0.0));
            // The largest accepted tilt, to 1 µrad.
            let (mut lo, mut hi) = (0.0, 0.2);
            assert!(!accepts(hi));
            while hi - lo > 1e-6 {
                let mid = 0.5 * (lo + hi);
                if accepts(mid) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            let specular = |n_tab: Vector3<f64>| photo.radiance(&at(n_tab), &[]).1;
            let cut = |t: f64| 1.0 - 0.5 * (specular(tilt(t)) + specular(tilt(-t))) / specular(n);
            let rough = material.ggx_roughness.value;
            let former = 0.5 * rough * rough;
            println!(
                "{rig:?}: largest accepted tilt {:.2} mrad, peak cut {:.2} %; at the former \
                 tolerance ({:.2} mrad) {:.1} %",
                1e3 * lo,
                100.0 * cut(lo),
                1e3 * former,
                100.0 * cut(former)
            );
            assert!(lo > 0.0, "{rig:?}: nothing interpolates");
            assert!(cut(lo) <= 0.021, "{rig:?}: peak cut {}", cut(lo));
        }
    }

    /// The ambient term's Fresnel-complement coupling uses the view cosine `n · wo`: a
    /// dielectric seen at grazing incidence (`n · wo = 0.1`) on the optical axis gets the
    /// upstream coupling of that angle, not that of the camera's on-axis ray (which gave it
    /// about 2.4 times too much ambient light with specular 0.4).
    #[test]
    fn ambient_coupling_uses_the_view_cosine() {
        let wc = cell();
        let cache = RayCache::build(&g7_camera(), [640, 480]).unwrap();
        let (model, pose, cam) = housing_view(&wc);
        let scene = housing_scene(&model, pose, false);
        let cfg = photometric_cfg(false);
        let r = Renderer::new(&cache, &cfg);
        let mut frame = r.build_frame(wc.render_context(), &cam, &scene);
        let photo = frame.photo.as_mut().unwrap();
        // The ambient alone.
        photo.sources.clear();
        photo.source_light.clear();
        assert!(photo.ambient_w_m2 > 0.0);
        let mut material = blender_dielectric(0.5, 0.4);
        material.diffuse_coupling = DiffuseCoupling::FresnelComplement;
        material.white_diffuse = Tagged::assumed(SpectralCurve::constant(0.8), None);
        let wo = Vector3::z();
        let ambient = |n_tab: Vector3<f64>| {
            let at = Located {
                key: 0,
                p_tab: Point3::origin(),
                n_tab,
                wo,
                z_cam: 0.45,
                cos_cam: 1.0,
                white: 1.0,
                material: &material,
                receiver: Receiver::None,
            };
            photo.radiance(&at, &[]).0
        };
        let grazing = Vector3::new((1.0_f64 - 0.01).sqrt(), 0.0, 0.1);
        let ratio = ambient(grazing) / ambient(wo);
        let wl = photo.wavelength_nm;
        let expected = material.diffuse_coupling_factor(0.75, 0.1, wl)
            / material.diffuse_coupling_factor(0.75, 1.0, wl);
        println!("ambient at n·wo = 0.1 against 1: {ratio:.4} (upstream coupling {expected:.4})");
        assert!(
            (ratio - expected).abs() < 1e-12 * expected,
            "{ratio} vs {expected}"
        );
        assert!(expected < 0.5, "{expected}");
    }
}
