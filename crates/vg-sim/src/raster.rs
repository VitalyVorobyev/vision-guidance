//! Fast tier B planar image synthesis with precomputed camera rays (`RayCache`),
//! Gaussian-blurred SDF edges, optional illumination gradients, occlusion, and
//! deterministic `ChaCha8Rng` sensor noise.
//!
//! Two shading models ([`Shading`]): `Lit` (the default, ADR 0012) shades a textured
//! tabletop, a brushed part of real thickness with side walls, its soft shadow and the
//! specular reflection of the cell's overhead panel light; `Flat` is the original
//! two-level model, kept bit-identical for the L1 learned-prior study.

use std::f64::consts::SQRT_2;
use std::sync::OnceLock;

use etendue_core::calibration::CameraParams;
use nalgebra::{Isometry3, Point2, Point3, Translation3, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::MM_PER_M;
use vg_core::{CalibrationBridge, DeterministicRng};
use vision_metrology::Image;

use crate::error::Result;
use crate::lighting::CellRenderContext;
use crate::photometric::{
    ArmCapsule, PhotometricConfig, render_planar_image_photometric_with_diagnostics,
};
use crate::shapes::{PlanarShape, SceneShapeSpec};

fn default_texture_freq() -> f64 {
    0.15
}

fn default_motion_blur_samples() -> usize {
    1
}

/// Localized specular glare spot in object coordinates (mm), saturating toward 255 DN.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct GlareSpot {
    /// Center in object plane XY (mm).
    pub center_obj_mm: [f64; 2],
    /// Gaussian radius `sigma` on the object plane, at least 0.5 mm.
    pub radius_mm: f64,
    /// Additive peak intensity (DN).
    pub peak_dn: f64,
    /// Width `sigma` of the reflection as an angle (rad): the spot gets weaker as the view tilts
    /// away from the vertical. Absent: equally bright from every direction.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub specular_lobe_rad: Option<f64>,
}

impl GlareSpot {
    /// Smallest allowed [`Self::radius_mm`].
    pub const MIN_RADIUS_MM: f64 = 0.5;
}

/// How [`render_planar_image`] turns the scene into grey levels.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum Shading {
    /// The panel light and the ambient light of the cell on a textured table and a brushed part
    /// with side walls, a soft contact shadow and the reflection of the panel. `bg_dn` and `fg_dn`
    /// are the grey levels of the table and of the part at the centre of the table.
    ///
    /// The model is described in ADR 0012.
    #[default]
    Lit,
    /// Flat grey levels for the part and for the background, on one plane.
    ///
    /// The learned-prior study uses it: its recorded results depend on this model.
    Flat,
    /// Physical light, materials, lens and sensor, as set in `photometric`. The arm of the robot
    /// can hide parts of the image and cast shadows.
    ///
    /// Backed by `calib-light-physics`.
    Photometric,
}

/// Rendering appearance and noise parameters for tier B grayscale synthesis.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct RenderConfig {
    /// Grey level of the background (DN, 0 to 255). Not used with `photometric` shading.
    pub bg_dn: f64,
    /// Grey level of the part (DN, 0 to 255). Not used with `photometric` shading.
    pub fg_dn: f64,
    /// Width `sigma` of the blur of the edges, on the plane of the part (mm). At least 0.02.
    pub edge_sigma_mm: f64,
    /// Change of the brightness along the X axis of the part (DN/m). Not used with `photometric`
    /// shading.
    pub grad_x_dn_per_m: f64,
    /// Random error of every pixel, as a standard deviation (DN). Not used with `photometric`
    /// shading.
    pub noise_std_dn: f64,
    /// Rectangle of the image that is hidden during the whole run, `[u_min, v_min, u_max, v_max]`
    /// (px).
    pub occlusion_rect_px: Option<[u32; 4]>,
    /// Amplitude of deterministic procedural foreground surface texture (DN).
    #[serde(default)]
    pub fg_texture_amp_dn: f64,
    /// Amplitude of deterministic procedural background clutter texture (DN).
    #[serde(default)]
    pub bg_texture_amp_dn: f64,
    /// Spatial frequency for procedural surface texture (cycles / mm).
    #[serde(default = "default_texture_freq")]
    pub texture_freq_per_mm: f64,
    /// Glare spots on the part. Not used with `photometric` shading.
    #[serde(default)]
    pub glare_spots: Vec<GlareSpot>,
    /// Number of images that are averaged over the exposure to show motion blur (1 = none). Only
    /// the shift of the camera blurs the image, not its rotation or the motion of the part.
    #[serde(default = "default_motion_blur_samples")]
    pub motion_blur_samples: usize,
    /// How the scene becomes grey levels.
    #[serde(default)]
    pub shading: Shading,
    /// Light, materials, lens and sensor for `photometric` shading.
    #[serde(default)]
    pub photometric: PhotometricConfig,
    /// With `lit` shading in an object-follow run: blur the image by the lens of `photometric`
    /// (aperture, focus, wavelength).
    ///
    /// The point spread is that at the depth of the first workpiece and comes before the noise, as
    /// in the photometric readout. The `g7-photometric` study isolates the lens with it. The planar
    /// renderers ignore it. Not serialised when off.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub lit_lens_psf: bool,
}

impl RenderConfig {
    /// Smallest blur of the edges with which a run can be started (mm).
    pub const MIN_EDGE_SIGMA_MM: f64 = 0.02;
}

impl Default for RenderConfig {
    fn default() -> Self {
        Self {
            bg_dn: 42.0,
            fg_dn: 192.0,
            edge_sigma_mm: 0.24,
            grad_x_dn_per_m: 15.0,
            noise_std_dn: 2.0,
            occlusion_rect_px: None,
            fg_texture_amp_dn: 0.0,
            bg_texture_amp_dn: 0.0,
            texture_freq_per_mm: default_texture_freq(),
            glare_spots: Vec::new(),
            motion_blur_samples: default_motion_blur_samples(),
            shading: Shading::Lit,
            photometric: PhotometricConfig::default(),
            lit_lens_psf: false,
        }
    }
}

/// Precomputed camera-frame normalized rays (`z = 1` plane) for every pixel `(x, y)`
/// under `PixelCentre::Integer`.
#[derive(Clone, Debug)]
pub struct RayCache {
    width: usize,
    height: usize,
    /// `[fx, fy, cx, cy]` pinhole intrinsics matching the cached rays.
    intrinsics: [f64; 4],
    /// `[dx/dz, dy/dz, 1.0]` per pixel in row-major order.
    rays_cam: Vec<[f64; 3]>,
    /// The camera the rays were built from (for the mesh renderer's forward projection
    /// and sub-pixel rays).
    params: CameraParams,
    /// Lazily built sub-pixel rays for supersampling factors `1..=MAX_SUPERSAMPLE`
    /// (index `n − 1`), see [`RayCache::subpixel_rays`].
    sub_rays: [OnceLock<SubpixelRays>; MAX_SUPERSAMPLE],
}

/// Sub-pixel rays of one supersampling factor and the bounds of each pixel tile's rays.
#[derive(Clone, Debug)]
struct SubpixelRays {
    rays: Vec<[f64; 2]>,
    tile_bounds: Vec<[f64; 4]>,
}

/// Largest per-axis supersampling factor of [`RayCache::subpixel_rays`].
pub const MAX_SUPERSAMPLE: usize = 4;

/// Side (pixels) of the square pixel tiles whose sub-sample ray bounds the mesh renderer
/// uses to skip or fill whole tiles.
pub(crate) const SUBPIXEL_TILE_PX: usize = 8;

/// Offset (pixels, from the pixel centre) of sub-sample `k` of an `n × n` supersampled pixel.
///
/// The pattern is a sheared grid: sub-sample `(i, j)` (`k = j·n + i`) sits at
/// `x = (i + (j + ½)/n)/n − ½`, `y = (j + (i + ½)/n)/n − ½`. Every sub-sample has its own
/// column and row (`n²` distinct x and y positions), so the coverage of a near-horizontal or
/// near-vertical edge is resolved in steps of `1/n²` of a pixel instead of `1/n`.
#[must_use]
pub fn subpixel_offset(n: usize, k: usize) -> [f64; 2] {
    let n_f = n as f64;
    let (i, j) = ((k % n) as f64, (k / n) as f64);
    [
        (i + (j + 0.5) / n_f) / n_f - 0.5,
        (j + (i + 0.5) / n_f) / n_f - 0.5,
    ]
}

/// Most pixels of all cameras of a cell together: one 4096 x 3072 sensor and some small ones fit.
/// The rays of a camera take 88 bytes per pixel with 2 x 2 sub-samples and 280 with
/// [`MAX_SUPERSAMPLE`], so the rays of a cell take at most 4 GB.
pub const MAX_CELL_PIXELS: u64 = 14_000_000;

/// Number of pixels of an image.
pub(crate) const fn pixels([width, height]: [u32; 2]) -> u64 {
    width as u64 * height as u64
}

impl RayCache {
    /// Precompute per-pixel unit-depth camera rays from `CameraParams` and `resolution`.
    pub fn build(params: &CameraParams, resolution: [u32; 2]) -> Result<Self> {
        let model = CalibrationBridge::to_calib_camera(params)?;
        let width = resolution[0] as usize;
        let height = resolution[1] as usize;
        let intrinsics = [
            params.intrinsics.fx,
            params.intrinsics.fy,
            params.intrinsics.cx,
            params.intrinsics.cy,
        ];
        let mut rays_cam = Vec::with_capacity(width * height);
        for y in 0..height {
            for x in 0..width {
                let ray = model.backproject_pixel(&Point2::new(x as f64, y as f64));
                let dir = ray.direction;
                let inv_z = if dir.z.abs() > 1e-12 {
                    1.0 / dir.z
                } else {
                    1.0
                };
                rays_cam.push([dir.x * inv_z, dir.y * inv_z, 1.0]);
            }
        }
        Ok(Self {
            width,
            height,
            intrinsics,
            rays_cam,
            params: params.clone(),
            sub_rays: std::array::from_fn(|_| OnceLock::new()),
        })
    }

    /// The camera parameters this cache was built from.
    #[must_use]
    pub const fn camera_params(&self) -> &CameraParams {
        &self.params
    }

    /// Exact undistorted normalised rays `[x/z, y/z]` of the `n × n` sub-samples of every
    /// pixel ([`subpixel_offset`]), `n²` consecutive entries per pixel in row-major pixel
    /// order. Built on first use for each `n` (clamped to `1..=MAX_SUPERSAMPLE`) and kept.
    #[must_use]
    pub fn subpixel_rays(&self, n: usize) -> &[[f64; 2]] {
        &self.subpixel_set(n).rays
    }

    /// Bounds `[x0, x1, y0, y1]` (normalised coordinates) of the sub-sample rays of each
    /// [`SUBPIXEL_TILE_PX`]-square pixel tile, row-major over tiles.
    #[must_use]
    pub(crate) fn subpixel_tile_bounds(&self, n: usize) -> &[[f64; 4]] {
        &self.subpixel_set(n).tile_bounds
    }

    fn subpixel_set(&self, n: usize) -> &SubpixelRays {
        let n = n.clamp(1, MAX_SUPERSAMPLE);
        self.sub_rays[n - 1].get_or_init(|| {
            let model = CalibrationBridge::to_calib_camera(&self.params)
                .expect("camera model was built by RayCache::build");
            let offsets: Vec<[f64; 2]> = (0..n * n).map(|k| subpixel_offset(n, k)).collect();
            let mut rays = Vec::with_capacity(self.width * self.height * n * n);
            let tiles_x = self.width.div_ceil(SUBPIXEL_TILE_PX);
            let tiles_y = self.height.div_ceil(SUBPIXEL_TILE_PX);
            let mut tile_bounds = vec![
                [
                    f64::INFINITY,
                    f64::NEG_INFINITY,
                    f64::INFINITY,
                    f64::NEG_INFINITY
                ];
                tiles_x * tiles_y
            ];
            for y in 0..self.height {
                for x in 0..self.width {
                    let tile =
                        &mut tile_bounds[(y / SUBPIXEL_TILE_PX) * tiles_x + x / SUBPIXEL_TILE_PX];
                    for o in &offsets {
                        let px = Point2::new(x as f64 + o[0], y as f64 + o[1]);
                        let dir = model.backproject_pixel(&px).direction;
                        let inv_z = if dir.z.abs() > 1e-12 {
                            1.0 / dir.z
                        } else {
                            1.0
                        };
                        let ray = [dir.x * inv_z, dir.y * inv_z];
                        *tile = [
                            tile[0].min(ray[0]),
                            tile[1].max(ray[0]),
                            tile[2].min(ray[1]),
                            tile[3].max(ray[1]),
                        ];
                        rays.push(ray);
                    }
                }
            }
            SubpixelRays { rays, tile_bounds }
        })
    }

    /// Memory that the rays take (bytes). It grows when [`Self::subpixel_rays`] builds a set.
    #[must_use]
    pub fn heap_bytes(&self) -> usize {
        let sub = self.sub_rays.iter().filter_map(OnceLock::get);
        size_of_val(self.rays_cam.as_slice())
            + sub
                .map(|s| size_of_val(s.rays.as_slice()) + size_of_val(s.tile_bounds.as_slice()))
                .sum::<usize>()
    }

    /// What [`Self::heap_bytes`] is at most for a camera of this resolution, with one set of
    /// `supersample` × `supersample` sub-pixel rays or none.
    #[must_use]
    pub fn max_heap_bytes(resolution: [u32; 2], supersample: Option<usize>) -> u64 {
        let sub = supersample.map_or(0, |n| {
            let n = n.clamp(1, MAX_SUPERSAMPLE) as u64;
            let tiles = resolution.map(|r| r.div_ceil(SUBPIXEL_TILE_PX as u32));
            pixels(resolution) * n * n * size_of::<[f64; 2]>() as u64
                + pixels(tiles) * size_of::<[f64; 4]>() as u64
        });
        pixels(resolution) * size_of::<[f64; 3]>() as u64 + sub
    }

    /// Image width in pixels.
    #[must_use]
    pub const fn width(&self) -> usize {
        self.width
    }

    /// Image height in pixels.
    #[must_use]
    pub const fn height(&self) -> usize {
        self.height
    }

    /// Pinhole intrinsics `[fx, fy, cx, cy]` used to build this cache.
    #[must_use]
    pub const fn intrinsics(&self) -> [f64; 4] {
        self.intrinsics
    }

    /// Precomputed `[dx/dz, dy/dz, 1.0]` camera rays in row-major order.
    #[must_use]
    pub fn rays_cam(&self) -> &[[f64; 3]] {
        &self.rays_cam
    }
}

#[inline]
fn sample_surface_intensity(
    ray: [f64; 3],
    obj_se3_cam: &Isometry3<f64>,
    scene_shape: &SceneShapeSpec,
    cfg: &RenderConfig,
    inv_sigma_sqrt2: f64,
    contrast: f64,
) -> f64 {
    let rot = obj_se3_cam.rotation.to_rotation_matrix();
    let origin = obj_se3_cam.translation.vector;
    let dz = rot[(2, 0)] * ray[0] + rot[(2, 1)] * ray[1] + rot[(2, 2)] * ray[2];
    if dz.abs() <= 1e-9 || (-origin.z / dz) <= 0.0 {
        return cfg.bg_dn;
    }

    let t = -origin.z / dz;
    let dx = rot[(0, 0)] * ray[0] + rot[(0, 1)] * ray[1] + rot[(0, 2)] * ray[2];
    let dy = rot[(1, 0)] * ray[0] + rot[(1, 1)] * ray[1] + rot[(1, 2)] * ray[2];
    let px_m = origin.x + t * dx;
    let py_m = origin.y + t * dy;
    let px_mm = px_m * MM_PER_M;
    let py_mm = py_m * MM_PER_M;

    let d_mm = scene_shape.combined_sdf_mm([px_mm, py_mm]);
    let alpha = 0.5 * (1.0 + libm::erf(-d_mm * inv_sigma_sqrt2));
    let val = cfg.bg_dn + cfg.grad_x_dn_per_m * px_m + contrast * alpha;
    add_texture_and_glare(val, cfg, alpha, [px_m, py_m], origin)
}

#[derive(Clone, Copy)]
struct RenderLayer<'a> {
    shape: &'a PlanarShape,
    offset_mm: [f64; 2],
    fg_dn_offset: f64,
    z_order: i32,
}

fn build_sorted_layers(scene_shape: &SceneShapeSpec) -> Vec<RenderLayer<'_>> {
    let mut indexed: Vec<(i32, usize, RenderLayer<'_>)> =
        Vec::with_capacity(1 + scene_shape.distractors.len());
    indexed.push((
        0,
        0,
        RenderLayer {
            shape: &scene_shape.primary,
            offset_mm: [0.0, 0.0],
            fg_dn_offset: 0.0,
            z_order: 0,
        },
    ));
    for (idx, (shape, offset)) in scene_shape.distractors.iter().enumerate() {
        let style = scene_shape.distractor_style(idx);
        indexed.push((
            style.z_order,
            idx + 1,
            RenderLayer {
                shape,
                offset_mm: *offset,
                fg_dn_offset: style.fg_dn_offset,
                z_order: style.z_order,
            },
        ));
    }
    indexed.sort_by_key(|(z, idx, _)| (*z, *idx));
    indexed.into_iter().map(|(_, _, l)| l).collect()
}

#[inline]
fn sample_layered_surface_intensity(
    ray: [f64; 3],
    obj_se3_cam: &Isometry3<f64>,
    layers: &[RenderLayer<'_>],
    cfg: &RenderConfig,
    inv_sigma_sqrt2: f64,
) -> f64 {
    let rot = obj_se3_cam.rotation.to_rotation_matrix();
    let origin = obj_se3_cam.translation.vector;
    let dz = rot[(2, 0)] * ray[0] + rot[(2, 1)] * ray[1] + rot[(2, 2)] * ray[2];
    if dz.abs() <= 1e-9 || (-origin.z / dz) <= 0.0 {
        return cfg.bg_dn;
    }

    let t = -origin.z / dz;
    let dx = rot[(0, 0)] * ray[0] + rot[(0, 1)] * ray[1] + rot[(0, 2)] * ray[2];
    let dy = rot[(1, 0)] * ray[0] + rot[(1, 1)] * ray[1] + rot[(1, 2)] * ray[2];
    let px_m = origin.x + t * dx;
    let py_m = origin.y + t * dy;
    let px_mm = px_m * MM_PER_M;
    let py_mm = py_m * MM_PER_M;

    let mut val = cfg.bg_dn + cfg.grad_x_dn_per_m * px_m;
    let mut alpha_total = 0.0_f64;
    for layer in layers {
        let d_mm = layer
            .shape
            .sdf_mm([px_mm - layer.offset_mm[0], py_mm - layer.offset_mm[1]]);
        let alpha_i = coverage(d_mm, inv_sigma_sqrt2);
        if alpha_i > 1e-9 {
            let fg_i =
                (cfg.fg_dn + layer.fg_dn_offset).clamp(15.0, 245.0) + cfg.grad_x_dn_per_m * px_m;
            val = val * (1.0 - alpha_i) + fg_i * alpha_i;
            alpha_total = 1.0 - (1.0 - alpha_total) * (1.0 - alpha_i);
        }
    }
    add_texture_and_glare(val, cfg, alpha_total, [px_m, py_m], origin)
}

/// The legacy appearance knobs shared by both shading models, added to `val` in their
/// original order: the procedural sine texture (weighted by the part coverage `alpha`) and
/// the glare spots, at the object-frame plane point `p_m` seen from the object-frame camera
/// position `origin`.
#[inline]
fn add_texture_and_glare(
    mut val: f64,
    cfg: &RenderConfig,
    alpha: f64,
    p_m: [f64; 2],
    origin: Vector3<f64>,
) -> f64 {
    let [px_m, py_m] = p_m;
    let px_mm = px_m * MM_PER_M;
    let py_mm = py_m * MM_PER_M;
    if cfg.fg_texture_amp_dn != 0.0 || cfg.bg_texture_amp_dn != 0.0 {
        let f = 2.0 * std::f64::consts::PI * cfg.texture_freq_per_mm;
        let tex = (f * px_mm + 0.35 * (0.5 * f * py_mm).sin()).sin() * (f * py_mm).cos();
        let amp = alpha * cfg.fg_texture_amp_dn + (1.0 - alpha) * cfg.bg_texture_amp_dn;
        val += amp * tex;
    }

    for g in &cfg.glare_spots {
        let dx_g = px_mm - g.center_obj_mm[0];
        let dy_g = py_mm - g.center_obj_mm[1];
        let r_sq = dx_g * dx_g + dy_g * dy_g;
        let two_sig_sq = 2.0 * g.radius_mm.max(GlareSpot::MIN_RADIUS_MM).powi(2);
        let angular_atten = if let Some(lobe_rad) = g.specular_lobe_rad {
            let view_dist = (origin.x - px_m)
                .hypot(origin.y - py_m)
                .hypot(origin.z)
                .max(1e-6);
            let theta = (origin.z.abs() / view_dist).clamp(-1.0, 1.0).acos();
            let sigma_a = lobe_rad.max(0.02);
            (-0.5 * (theta / sigma_a).powi(2)).exp()
        } else {
            1.0
        };
        val += g.peak_dn * angular_atten * (-r_sq / two_sig_sq).exp();
    }

    val
}

/// Per motion-blur sample geometry of the lit model.
struct LitPose {
    table_se3_cam: Isometry3<f64>,
    obj_se3_table: Isometry3<f64>,
    obj_se3_cam: Isometry3<f64>,
    table_se3_obj: Isometry3<f64>,
    /// True when the workpiece sits flush on the horizontal table `z = 0` plane.
    is_coplanar_with_table: bool,
    /// Camera position in the object frame (for the legacy glare lobes).
    origin_obj: Vector3<f64>,
    /// Object `+X` (the brush direction) in the table frame.
    brush_x_table: Vector3<f64>,
}

impl LitPose {
    fn new(
        cell: &CellRenderContext,
        world_se3_camera: &Isometry3<f64>,
        world_se3_object: &Isometry3<f64>,
    ) -> Self {
        let table_se3_world = cell.world_se3_table().inverse();
        let table_se3_obj = table_se3_world * world_se3_object;
        let obj_se3_cam = world_se3_object.inverse() * world_se3_camera;
        let obj_z_in_table = table_se3_obj.rotation * Vector3::z();
        let is_coplanar_with_table =
            table_se3_obj.translation.vector.z.abs() < 1e-12 && obj_z_in_table.z > 1.0 - 1e-12;
        Self {
            table_se3_cam: table_se3_world * world_se3_camera,
            obj_se3_table: table_se3_obj.inverse(),
            obj_se3_cam,
            table_se3_obj,
            is_coplanar_with_table,
            origin_obj: obj_se3_cam.translation.vector,
            brush_x_table: table_se3_obj.rotation * Vector3::x(),
        }
    }
}

#[inline]
fn coverage(sdf_mm: f64, inv_sigma_sqrt2: f64) -> f64 {
    0.5 * (1.0 + libm::erf(-sdf_mm * inv_sigma_sqrt2))
}

/// One pixel of the lit model when the part rests on an elevated or tilted 3D object plane,
/// giving genuine 3D stereo parallax and view-dependent glare while leaving coplanar table
/// parts on the exact legacy path.
#[inline]
fn sample_elevated_lit_intensity(
    ray: [f64; 3],
    lp: &LitPose,
    cell: &CellRenderContext,
    scene_shape: &SceneShapeSpec,
    cfg: &RenderConfig,
    inv_sigma_sqrt2: f64,
) -> f64 {
    let o_obj = Point3::from(lp.obj_se3_cam.translation.vector);
    let d_obj = lp.obj_se3_cam.rotation * Vector3::new(ray[0], ray[1], ray[2]);
    let o_tab = Point3::from(lp.table_se3_cam.translation.vector);
    let d_tab = lp.table_se3_cam.rotation * Vector3::new(ray[0], ray[1], ray[2]);
    if d_obj.z >= -1e-9 || o_obj.z <= 0.0 || d_tab.z >= -1e-9 {
        return cfg.bg_dn;
    }

    let p_top_obj = o_obj + d_obj * (-o_obj.z / d_obj.z);
    let q_top_mm = [p_top_obj.x * MM_PER_M, p_top_obj.y * MM_PER_M];
    let s_top = scene_shape.combined_sdf_mm(q_top_mm);
    let c_top = coverage(s_top, inv_sigma_sqrt2);
    let p_top_tab = lp.table_se3_obj * p_top_obj;

    let mut val = 0.0;
    if c_top > 1e-9 {
        let albedo = cell.part_albedo(q_top_mm);
        let n_top_tab = lp.table_se3_obj.rotation * Vector3::z();
        let tilt_cos = n_top_tab.z.clamp(0.4, 1.0);
        let diffuse = cfg.fg_dn * cell.shade_horizontal(&p_top_tab, 1.0, 1.0) * albedo * tilt_cos;
        let spec = cell.appearance().part.specular_peak_dn
            * cell.specular_ratio(&p_top_tab, &o_tab, &lp.brush_x_table);
        val += c_top * (diffuse + spec);
    }

    let c_below = 1.0 - c_top;
    if c_below > 1e-9 {
        let thickness = cell.thickness_m();
        let p_bot_obj = o_obj + d_obj * ((-thickness - o_obj.z) / d_obj.z);
        let q_bot_mm = [p_bot_obj.x * MM_PER_M, p_bot_obj.y * MM_PER_M];
        let s_bot = scene_shape.combined_sdf_mm(q_bot_mm);
        let a_bot = coverage(s_bot, inv_sigma_sqrt2);
        let c_wall = (a_bot - c_top).max(0.0);
        let c_bg = (1.0 - c_top.max(a_bot)).max(0.0);

        if c_wall > 1e-9 {
            let eps = 1e-3;
            let gx = scene_shape.combined_sdf_mm([q_bot_mm[0] + eps, q_bot_mm[1]])
                - scene_shape.combined_sdf_mm([q_bot_mm[0] - eps, q_bot_mm[1]]);
            let gy = scene_shape.combined_sdf_mm([q_bot_mm[0], q_bot_mm[1] + eps])
                - scene_shape.combined_sdf_mm([q_bot_mm[0], q_bot_mm[1] - eps]);
            let n_obj = Vector3::new(gx, gy, 0.0);
            let n_table = if n_obj.norm() > 1e-12 {
                lp.table_se3_obj.rotation * n_obj.normalize()
            } else {
                Vector3::x()
            };
            let p_wall_tab =
                lp.table_se3_obj * (p_bot_obj + Vector3::new(0.0, 0.0, 0.5 * thickness));
            let dn_wall =
                cfg.fg_dn * cell.shade_wall(&p_wall_tab, &n_table) * cell.part_albedo(q_bot_mm);
            val += c_wall * dn_wall;
        }

        if c_bg > 1e-9 {
            let p_tab = o_tab + d_tab * ((-thickness - o_tab.z) / d_tab.z);
            if cell.on_table(&p_tab) {
                let p_tab_obj = lp.obj_se3_table * p_tab;
                let s_tab =
                    scene_shape.combined_sdf_mm([p_tab_obj.x * MM_PER_M, p_tab_obj.y * MM_PER_M]);
                let visibility = cell.panel_visibility(&p_tab, s_tab, |x, y| {
                    let qt = lp.obj_se3_table * Point3::new(x, y, 0.0);
                    scene_shape.combined_sdf_mm([qt.x * MM_PER_M, qt.y * MM_PER_M])
                });
                let occlusion = if s_tab > 0.0 {
                    cell.contact_occlusion(s_tab)
                } else {
                    0.5
                };
                let albedo = cell
                    .table_albedo()
                    .sample([p_tab.x * MM_PER_M, p_tab.y * MM_PER_M]);
                val += c_bg
                    * cfg.bg_dn
                    * cell.shade_horizontal(&p_tab, visibility, occlusion)
                    * albedo;
            } else {
                let p_floor = o_tab + d_tab * ((cell.floor_z_table_m() - o_tab.z) / d_tab.z);
                val += c_bg * cell.floor_dn() * cell.shade_horizontal(&p_floor, 1.0, 1.0);
            }
        }
    }

    val += cfg.grad_x_dn_per_m * p_top_obj.x;
    add_texture_and_glare(val, cfg, c_top, [p_top_obj.x, p_top_obj.y], lp.origin_obj)
}

/// One pixel of the lit model (ADR 0012). Geometry in the table frame: the part's top
/// face is the work plane `z = 0`, the tabletop is `z = -thickness`, the floor lies below.
#[inline]
fn sample_lit_intensity(
    ray: [f64; 3],
    lp: &LitPose,
    cell: &CellRenderContext,
    scene_shape: &SceneShapeSpec,
    cfg: &RenderConfig,
    inv_sigma_sqrt2: f64,
) -> f64 {
    if !lp.is_coplanar_with_table {
        return sample_elevated_lit_intensity(ray, lp, cell, scene_shape, cfg, inv_sigma_sqrt2);
    }
    let o = Point3::from(lp.table_se3_cam.translation.vector);
    let d = lp.table_se3_cam.rotation * Vector3::new(ray[0], ray[1], ray[2]);
    if d.z >= -1e-9 || o.z <= 0.0 {
        return cfg.bg_dn;
    }
    let sdf_at_table = |p: &Point3<f64>| -> (Point3<f64>, f64) {
        let q = lp.obj_se3_table * p;
        (
            q,
            scene_shape.combined_sdf_mm([q.x * MM_PER_M, q.y * MM_PER_M]),
        )
    };

    // Top face of the parts (the work plane).
    let p_top = o + d * (-o.z / d.z);
    let (q_top, s_top) = sdf_at_table(&p_top);
    let c_top = coverage(s_top, inv_sigma_sqrt2);
    let mut val = 0.0;
    if c_top > 1e-9 {
        let albedo = cell.part_albedo([q_top.x * MM_PER_M, q_top.y * MM_PER_M]);
        let diffuse = cfg.fg_dn * cell.shade_horizontal(&p_top, 1.0, 1.0) * albedo;
        let spec = cell.appearance().part.specular_peak_dn
            * cell.specular_ratio(&p_top, &o, &lp.brush_x_table);
        val += c_top * (diffuse + spec);
    }

    // What the ray meets below the work plane: a side wall, the tabletop or the floor.
    let c_below = 1.0 - c_top;
    if c_below > 1e-9 {
        let thickness = cell.thickness_m();
        let p_tab = o + d * ((-thickness - o.z) / d.z);
        if cell.on_table(&p_tab) {
            let (q_tab, s_tab) = sdf_at_table(&p_tab);
            let a_tab = coverage(s_tab, inv_sigma_sqrt2);
            let c_wall = (a_tab - c_top).max(0.0);
            let c_tab = 1.0 - c_top.max(a_tab);
            if c_wall > 1e-9 {
                let q_mm = [q_tab.x * MM_PER_M, q_tab.y * MM_PER_M];
                let eps = 1e-3;
                let gx = scene_shape.combined_sdf_mm([q_mm[0] + eps, q_mm[1]])
                    - scene_shape.combined_sdf_mm([q_mm[0] - eps, q_mm[1]]);
                let gy = scene_shape.combined_sdf_mm([q_mm[0], q_mm[1] + eps])
                    - scene_shape.combined_sdf_mm([q_mm[0], q_mm[1] - eps]);
                let n_obj = Vector3::new(gx, gy, 0.0);
                let n_table = if n_obj.norm() > 1e-12 {
                    lp.obj_se3_table.rotation.inverse() * n_obj.normalize()
                } else {
                    Vector3::x()
                };
                let p_wall = p_tab + Vector3::new(0.0, 0.0, 0.5 * thickness);
                let dn_wall =
                    cfg.fg_dn * cell.shade_wall(&p_wall, &n_table) * cell.part_albedo(q_mm);
                val += c_wall * dn_wall;
            }
            if c_tab > 1e-9 {
                let visibility = cell.panel_visibility(&p_tab, s_tab, |x, y| {
                    sdf_at_table(&Point3::new(x, y, 0.0)).1
                });
                let occlusion = if s_tab > 0.0 {
                    cell.contact_occlusion(s_tab)
                } else {
                    0.5
                };
                let albedo = cell
                    .table_albedo()
                    .sample([p_tab.x * MM_PER_M, p_tab.y * MM_PER_M]);
                val += c_tab
                    * cfg.bg_dn
                    * cell.shade_horizontal(&p_tab, visibility, occlusion)
                    * albedo;
            }
        } else {
            let p_floor = o + d * ((cell.floor_z_table_m() - o.z) / d.z);
            val += c_below * cell.floor_dn() * cell.shade_horizontal(&p_floor, 1.0, 1.0);
        }
    }

    val += cfg.grad_x_dn_per_m * q_top.x;
    add_texture_and_glare(val, cfg, c_top, [q_top.x, q_top.y], lp.origin_obj)
}

/// Layered lit intensity with per-part grey levels, painter's z-occlusion, and contact
/// shadows where an upper part sits directly atop or beside a lower part (`Q1b`).
#[inline]
fn sample_layered_lit_intensity(
    ray: [f64; 3],
    lp: &LitPose,
    cell: &CellRenderContext,
    layers: &[RenderLayer<'_>],
    scene_shape: &SceneShapeSpec,
    cfg: &RenderConfig,
    inv_sigma_sqrt2: f64,
) -> f64 {
    let o = Point3::from(lp.table_se3_cam.translation.vector);
    let d = lp.table_se3_cam.rotation * Vector3::new(ray[0], ray[1], ray[2]);
    if d.z >= -1e-9 || o.z <= 0.0 {
        return cfg.bg_dn;
    }

    let p_top = o + d * (-o.z / d.z);
    let q_top = lp.obj_se3_table * p_top;
    let q_top_mm = [q_top.x * MM_PER_M, q_top.y * MM_PER_M];

    let thickness = cell.thickness_m();
    let p_tab = o + d * ((-thickness - o.z) / d.z);
    let q_tab = lp.obj_se3_table * p_tab;
    let q_tab_mm = [q_tab.x * MM_PER_M, q_tab.y * MM_PER_M];
    let on_table = cell.on_table(&p_tab);

    let mut val = cell.table_or_floor_dn(&o, &d, cfg.bg_dn, |p_tab| {
        let s_tab_min = scene_shape.combined_sdf_mm(q_tab_mm);
        let visibility = cell.panel_visibility(p_tab, s_tab_min, |x, y| {
            let qt = lp.obj_se3_table * Point3::new(x, y, 0.0);
            scene_shape.combined_sdf_mm([qt.x * MM_PER_M, qt.y * MM_PER_M])
        });
        let occlusion = if s_tab_min > 0.0 {
            cell.contact_occlusion(s_tab_min)
        } else {
            0.5
        };
        (visibility, occlusion)
    });

    let mut c_top_total = 0.0_f64;
    let spec_ratio = cell.specular_ratio(&p_top, &o, &lp.brush_x_table);
    let part_spec = cell.appearance().part.specular_peak_dn * spec_ratio;

    for (idx, layer) in layers.iter().enumerate() {
        let pt_top = [
            q_top_mm[0] - layer.offset_mm[0],
            q_top_mm[1] - layer.offset_mm[1],
        ];
        let s_top = layer.shape.sdf_mm(pt_top);
        let c_top = coverage(s_top, inv_sigma_sqrt2);

        if on_table && c_top < 1.0 - 1e-9 {
            let pt_tab = [
                q_tab_mm[0] - layer.offset_mm[0],
                q_tab_mm[1] - layer.offset_mm[1],
            ];
            let s_tab = layer.shape.sdf_mm(pt_tab);
            let a_tab = coverage(s_tab, inv_sigma_sqrt2);
            let c_wall = (a_tab - c_top).max(0.0);
            if c_wall > 1e-9 {
                let eps = 1e-3;
                let gx = layer.shape.sdf_mm([pt_tab[0] + eps, pt_tab[1]])
                    - layer.shape.sdf_mm([pt_tab[0] - eps, pt_tab[1]]);
                let gy = layer.shape.sdf_mm([pt_tab[0], pt_tab[1] + eps])
                    - layer.shape.sdf_mm([pt_tab[0], pt_tab[1] - eps]);
                let n_obj = Vector3::new(gx, gy, 0.0);
                let n_table = if n_obj.norm() > 1e-12 {
                    lp.obj_se3_table.rotation.inverse() * n_obj.normalize()
                } else {
                    Vector3::x()
                };
                let p_wall = p_tab + Vector3::new(0.0, 0.0, 0.5 * thickness);
                let fg_i = (cfg.fg_dn + layer.fg_dn_offset).clamp(15.0, 245.0);
                let dn_wall =
                    fg_i * cell.shade_wall(&p_wall, &n_table) * cell.part_albedo(q_tab_mm);
                let frac = (c_wall / (1.0 - c_top)).clamp(0.0, 1.0);
                val = val * (1.0 - frac) + dn_wall * frac;
            }
        }

        if c_top > 1e-9 {
            // Soft contact shadow cast onto this lower layer by any upper overlapping layer.
            let mut shadow = 1.0_f64;
            for upper in &layers[idx + 1..] {
                if upper.z_order > layer.z_order {
                    let d_upper = upper.shape.sdf_mm([
                        q_top_mm[0] - upper.offset_mm[0],
                        q_top_mm[1] - upper.offset_mm[1],
                    ]);
                    if d_upper > 0.0 && d_upper < 3.5 {
                        shadow = shadow.min(0.78 + 0.22 * (d_upper / 3.5));
                    }
                }
            }
            let albedo = cell.part_albedo(q_top_mm);
            let fg_i = (cfg.fg_dn + layer.fg_dn_offset).clamp(15.0, 245.0);
            let diffuse = fg_i * cell.shade_horizontal(&p_top, shadow, 1.0) * albedo;
            let top_val = diffuse + part_spec;
            val = val * (1.0 - c_top) + top_val * c_top;
            c_top_total = 1.0 - (1.0 - c_top_total) * (1.0 - c_top);
        }
    }

    val += cfg.grad_x_dn_per_m * q_top.x;
    add_texture_and_glare(val, cfg, c_top_total, [q_top.x, q_top.y], lp.origin_obj)
}

/// Render a deterministic `u8` grayscale frame with optional linear camera motion blur
/// over `exposure_s` (`motion_blur_samples > 1`) and optional robot arm capsules (`F16`).
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn render_planar_image_with_occluders(
    cache: &RayCache,
    cell: &CellRenderContext,
    world_se3_camera: &Isometry3<f64>,
    world_se3_object: &Isometry3<f64>,
    scene_shape: &SceneShapeSpec,
    cfg: &RenderConfig,
    cam_vel_world_m_s: [f64; 3],
    exposure_s: f64,
    arm_capsules: &[ArmCapsule],
    rng: &mut DeterministicRng,
) -> Image<u8> {
    let n_blur = cfg.motion_blur_samples.max(1);

    let camera_poses: Vec<Isometry3<f64>> = if n_blur > 1 && exposure_s > 1e-6 {
        (0..n_blur)
            .map(|k| {
                let frac = (k as f64 / (n_blur - 1) as f64) - 0.5;
                let shift = Translation3::new(
                    cam_vel_world_m_s[0] * exposure_s * frac,
                    cam_vel_world_m_s[1] * exposure_s * frac,
                    cam_vel_world_m_s[2] * exposure_s * frac,
                );
                Isometry3::from_parts(
                    shift * world_se3_camera.translation,
                    world_se3_camera.rotation,
                )
            })
            .collect()
    } else {
        vec![*world_se3_camera]
    };

    if cfg.shading == Shading::Photometric {
        return render_planar_image_photometric_with_diagnostics(
            cache,
            cell,
            &camera_poses,
            world_se3_object,
            scene_shape,
            cfg,
            arm_capsules,
            rng,
        )
        .0;
    }

    let inv_sigma_sqrt2 = 1.0 / (cfg.edge_sigma_mm.max(RenderConfig::MIN_EDGE_SIGMA_MM) * SQRT_2);
    let contrast = cfg.fg_dn - cfg.bg_dn;
    let sample_poses: Vec<Isometry3<f64>> = camera_poses
        .iter()
        .map(|cam_t| world_se3_object.inverse() * cam_t)
        .collect();
    let lit_poses: Vec<LitPose> = match cfg.shading {
        Shading::Lit => camera_poses
            .iter()
            .map(|cam_t| LitPose::new(cell, cam_t, world_se3_object))
            .collect(),
        Shading::Flat | Shading::Photometric => Vec::new(),
    };
    let inv_n_blur = 1.0 / sample_poses.len() as f64;
    let layers =
        (!scene_shape.distractor_styles.is_empty()).then(|| build_sorted_layers(scene_shape));

    let mut data = Vec::with_capacity(cache.width * cache.height);

    for y in 0..cache.height {
        let row_off = y * cache.width;
        for x in 0..cache.width {
            let occluded = cfg.occlusion_rect_px.is_some_and(|[u0, v0, u1, v1]| {
                let xu = x as u32;
                let yv = y as u32;
                xu >= u0 && xu <= u1 && yv >= v0 && yv <= v1
            });

            let base_dn = if occluded {
                cfg.bg_dn
            } else {
                let ray = cache.rays_cam[row_off + x];
                let mut accum = 0.0;
                match (cfg.shading, layers.as_deref()) {
                    (Shading::Flat, None) => {
                        for pose in &sample_poses {
                            accum += sample_surface_intensity(
                                ray,
                                pose,
                                scene_shape,
                                cfg,
                                inv_sigma_sqrt2,
                                contrast,
                            );
                        }
                    }
                    (Shading::Flat, Some(sorted)) => {
                        for pose in &sample_poses {
                            accum += sample_layered_surface_intensity(
                                ray,
                                pose,
                                sorted,
                                cfg,
                                inv_sigma_sqrt2,
                            );
                        }
                    }
                    (Shading::Lit, None) => {
                        for lp in &lit_poses {
                            accum += sample_lit_intensity(
                                ray,
                                lp,
                                cell,
                                scene_shape,
                                cfg,
                                inv_sigma_sqrt2,
                            );
                        }
                    }
                    (Shading::Lit, Some(sorted)) => {
                        for lp in &lit_poses {
                            accum += sample_layered_lit_intensity(
                                ray,
                                lp,
                                cell,
                                sorted,
                                scene_shape,
                                cfg,
                                inv_sigma_sqrt2,
                            );
                        }
                    }
                    (Shading::Photometric, _) => unreachable!("handled above"),
                }
                accum * inv_n_blur
            };

            let noisy = base_dn + rng.normal(0.0, cfg.noise_std_dn);
            data.push(noisy.round().clamp(0.0, 255.0) as u8);
        }
    }

    Image::from_vec(cache.width, cache.height, data).expect("matching buffer size")
}

/// Render a deterministic `u8` grayscale frame with optional linear camera motion blur
/// over `exposure_s` (`motion_blur_samples > 1`).
///
/// `cell` supplies the table, light and materials of the lit and photometric models; the flat model
/// ignores it.
#[must_use]
#[allow(clippy::too_many_arguments)]
fn render_planar_image_with_motion(
    cache: &RayCache,
    cell: &CellRenderContext,
    world_se3_camera: &Isometry3<f64>,
    world_se3_object: &Isometry3<f64>,
    scene_shape: &SceneShapeSpec,
    cfg: &RenderConfig,
    cam_vel_world_m_s: [f64; 3],
    exposure_s: f64,
    rng: &mut DeterministicRng,
) -> Image<u8> {
    render_planar_image_with_occluders(
        cache,
        cell,
        world_se3_camera,
        world_se3_object,
        scene_shape,
        cfg,
        cam_vel_world_m_s,
        exposure_s,
        &[],
        rng,
    )
}

/// Render a deterministic `u8` grayscale frame of `scene_shape` at `world_se3_object`
/// as viewed by a camera at `world_se3_camera`, in the cell described by `cell`.
#[must_use]
pub fn render_planar_image(
    cache: &RayCache,
    cell: &CellRenderContext,
    world_se3_camera: &Isometry3<f64>,
    world_se3_object: &Isometry3<f64>,
    scene_shape: &SceneShapeSpec,
    cfg: &RenderConfig,
    rng: &mut DeterministicRng,
) -> Image<u8> {
    render_planar_image_with_motion(
        cache,
        cell,
        world_se3_camera,
        world_se3_object,
        scene_shape,
        cfg,
        [0.0; 3],
        0.0,
        rng,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cell::Cell;
    use crate::shapes::PlanarShape;
    use crate::workcell::Workcell;

    #[test]
    fn renders_high_contrast_kidney_image_deterministically() {
        let cell = Workcell::nominal(Cell::built_in()).unwrap();
        let poses = cell.resolve_true_poses(cell.home_q());
        let ext = cell.true_calibration().inner().external_camera().unwrap();
        let cache = RayCache::build(&ext.params, ext.resolution).unwrap();
        let shape = SceneShapeSpec::single(PlanarShape::default_kidney());

        let mut rng_a = DeterministicRng::new(77);
        let mut rng_b = DeterministicRng::new(77);
        let img_a = render_planar_image(
            &cache,
            cell.render_context(),
            &poses.world_se3_cam_ext,
            &poses.world_se3_table,
            &shape,
            &RenderConfig::default(),
            &mut rng_a,
        );
        let img_b = render_planar_image(
            &cache,
            cell.render_context(),
            &poses.world_se3_cam_ext,
            &poses.world_se3_table,
            &shape,
            &RenderConfig::default(),
            &mut rng_b,
        );
        assert_eq!(img_a.data(), img_b.data());

        let min_dn = *img_a.data().iter().min().unwrap();
        let max_dn = *img_a.data().iter().max().unwrap();
        assert!(min_dn < 70 && max_dn > 160);
    }

    #[test]
    fn texture_glare_and_motion_blur_render_deterministically() {
        let cell = Workcell::nominal(Cell::built_in()).unwrap();
        let poses = cell.resolve_true_poses(cell.home_q());
        let eih = cell.true_calibration().inner().wrist_camera().unwrap();
        let cache = RayCache::build(&eih.params, eih.resolution).unwrap();
        let shape = SceneShapeSpec::single(PlanarShape::default_kidney());

        let cfg = RenderConfig {
            bg_dn: 75.0,
            fg_dn: 130.0,
            fg_texture_amp_dn: 10.0,
            bg_texture_amp_dn: 8.0,
            glare_spots: vec![GlareSpot {
                center_obj_mm: [20.0, -5.0],
                radius_mm: 12.0,
                peak_dn: 200.0,
                specular_lobe_rad: None,
            }],
            motion_blur_samples: 5,
            ..RenderConfig::default()
        };

        let mut rng_a = DeterministicRng::new(91);
        let mut rng_b = DeterministicRng::new(91);
        let img_a = render_planar_image_with_motion(
            &cache,
            cell.render_context(),
            &poses.world_se3_cam_eih,
            &poses.world_se3_table,
            &shape,
            &cfg,
            [0.05, 0.0, 0.0],
            0.015,
            &mut rng_a,
        );
        let img_b = render_planar_image_with_motion(
            &cache,
            cell.render_context(),
            &poses.world_se3_cam_eih,
            &poses.world_se3_table,
            &shape,
            &cfg,
            [0.05, 0.0, 0.0],
            0.015,
            &mut rng_b,
        );
        assert_eq!(img_a.data(), img_b.data());
        assert_eq!(*img_a.data().iter().max().unwrap(), 255);
    }

    #[test]
    fn empty_distractor_styles_is_bit_identical_to_union_rendering() {
        let cell = Workcell::nominal(Cell::built_in()).unwrap();
        let poses = cell.resolve_true_poses(cell.home_q());
        let ext = cell.true_calibration().inner().external_camera().unwrap();
        let cache = RayCache::build(&ext.params, ext.resolution).unwrap();
        let plate = PlanarShape::Plate {
            width_mm: 70.0,
            height_mm: 50.0,
            corner_radius_mm: 5.0,
        };
        let shape = SceneShapeSpec {
            primary: PlanarShape::default_kidney(),
            distractors: vec![(plate, [95.0, 20.0])],
            distractor_styles: Vec::new(),
        };
        for shading in [Shading::Flat, Shading::Lit] {
            let cfg = RenderConfig {
                shading,
                noise_std_dn: 0.0,
                ..RenderConfig::default()
            };
            let mut rng_a = DeterministicRng::new(11);
            let mut rng_b = DeterministicRng::new(11);
            let img_a = render_planar_image(
                &cache,
                cell.render_context(),
                &poses.world_se3_cam_ext,
                &poses.world_se3_table,
                &shape,
                &cfg,
                &mut rng_a,
            );
            let img_b = render_planar_image(
                &cache,
                cell.render_context(),
                &poses.world_se3_cam_ext,
                &poses.world_se3_table,
                &shape,
                &cfg,
                &mut rng_b,
            );
            assert_eq!(img_a.data(), img_b.data());
        }
    }

    #[test]
    fn overlapping_parts_respect_z_order_and_grey_level() {
        use crate::shapes::PartRenderStyle;

        let cell = Workcell::nominal(Cell::built_in()).unwrap();
        let poses = cell.resolve_true_poses(cell.home_q());
        let ext = cell.true_calibration().inner().external_camera().unwrap();
        let cache = RayCache::build(&ext.params, ext.resolution).unwrap();

        let plate = PlanarShape::Plate {
            width_mm: 60.0,
            height_mm: 60.0,
            corner_radius_mm: 4.0,
        };
        let make_scene = |z_order: i32| SceneShapeSpec {
            primary: plate.clone(),
            distractors: vec![(plate.clone(), [20.0, 0.0])],
            distractor_styles: vec![PartRenderStyle {
                fg_dn_offset: -50.0,
                z_order,
            }],
        };
        let cfg = RenderConfig {
            shading: Shading::Flat,
            bg_dn: 60.0,
            fg_dn: 180.0,
            grad_x_dn_per_m: 0.0,
            noise_std_dn: 0.0,
            ..RenderConfig::default()
        };

        // Centre pixel hits object x=+10mm (inside both primary [-30,30] and distractor [-10,50]).
        let mut rng = DeterministicRng::new(1);
        let img_front = render_planar_image(
            &cache,
            cell.render_context(),
            &poses.world_se3_cam_ext,
            &poses.world_se3_table,
            &make_scene(1),
            &cfg,
            &mut rng,
        );
        let img_back = render_planar_image(
            &cache,
            cell.render_context(),
            &poses.world_se3_cam_ext,
            &poses.world_se3_table,
            &make_scene(-1),
            &cfg,
            &mut rng,
        );
        // Primary sits centred under external camera at the home pose; sample near overlap (x=+10 mm).
        let overlap_col = cache.width() / 2 + 13;
        let mid_row = cache.height() / 2;
        let px_front = img_front.data()[mid_row * cache.width() + overlap_col];
        let px_back = img_back.data()[mid_row * cache.width() + overlap_col];
        assert!(
            px_front < 145,
            "z_order=+1 distractor should be darker ({px_front})"
        );
        assert!(
            px_back > 165,
            "z_order=-1 should leave primary on top ({px_back})"
        );
    }

    #[test]
    fn elevated_tilted_part_produces_stereo_parallax_matching_3d_projection() {
        let cell = Workcell::nominal(Cell::built_in()).unwrap();
        let poses = cell.resolve_true_poses(cell.home_q());
        let wrist_stereo = cell.true_calibration().inner().wrist_stereo().unwrap();
        let cache_l =
            RayCache::build(&wrist_stereo.left.params, wrist_stereo.left.resolution).unwrap();
        let cache_r =
            RayCache::build(&wrist_stereo.right.params, wrist_stereo.right.resolution).unwrap();
        let shape = SceneShapeSpec::single(PlanarShape::Plate {
            width_mm: 40.0,
            height_mm: 30.0,
            corner_radius_mm: 2.0,
        });
        let world_se3_obj = poses.world_se3_table
            * Isometry3::from_parts(
                Translation3::new(0.0, 0.0, 0.030),
                nalgebra::UnitQuaternion::from_euler_angles(
                    8.0_f64.to_radians(),
                    -6.0_f64.to_radians(),
                    0.0,
                ),
            );
        let cfg = RenderConfig {
            noise_std_dn: 0.0,
            ..RenderConfig::default()
        };
        let mut rng_l = DeterministicRng::new(5);
        let mut rng_r = DeterministicRng::new(5);
        let img_l = render_planar_image(
            &cache_l,
            cell.render_context(),
            &poses.world_se3_cam_eih_stereo.unwrap().0,
            &world_se3_obj,
            &shape,
            &cfg,
            &mut rng_l,
        );
        let img_r = render_planar_image(
            &cache_r,
            cell.render_context(),
            &poses.world_se3_cam_eih_stereo.unwrap().1,
            &world_se3_obj,
            &shape,
            &cfg,
            &mut rng_r,
        );

        let intensity_centroid_u = |img: &Image<u8>| -> f64 {
            let mut sum_w = 0.0;
            let mut sum_u = 0.0;
            for y in 0..img.height() {
                for x in 0..img.width() {
                    let px = f64::from(img.data()[y * img.width() + x]);
                    if px > 125.0 {
                        let w = px - 125.0;
                        sum_w += w;
                        sum_u += w * x as f64;
                    }
                }
            }
            sum_u / sum_w
        };

        let u_l = intensity_centroid_u(&img_l);
        let u_r = intensity_centroid_u(&img_r);
        let cam_l = CalibrationBridge::to_calib_camera(&wrist_stereo.left.params).unwrap();
        let cam_r = CalibrationBridge::to_calib_camera(&wrist_stereo.right.params).unwrap();
        let p_obj = Point3::origin();
        let p_l = poses.world_se3_cam_eih_stereo.unwrap().0.inverse() * (world_se3_obj * p_obj);
        let p_r = poses.world_se3_cam_eih_stereo.unwrap().1.inverse() * (world_se3_obj * p_obj);
        let proj_l = cam_l.project_point(&p_l).unwrap();
        let proj_r = cam_r.project_point(&p_r).unwrap();
        let measured_disp = u_l - u_r;
        let expected_disp = proj_l.x - proj_r.x;
        assert!(
            measured_disp.abs() > 8.0,
            "expected large stereo disparity for +30mm elevated plate, got {measured_disp:.2} px"
        );
        assert!(
            (measured_disp - expected_disp).abs() < 0.8,
            "measured disparity {measured_disp:.3} px vs projected {expected_disp:.3} px"
        );
    }
}
