//! Tier B renderer for posed 3D workpiece meshes on carrier platforms (G7).
//!
//! The cell — tabletop, floor, overhead panel light, room ambient, sensor noise — is the lit
//! cell of ADR 0012 ([`crate::raster::Shading::Lit`]); this module adds real 3D geometry to
//! it: [`vg_core::ObjectModel`] meshes in full 6-DoF poses, the box-shaped
//! [`PlatformSpec`] slabs that carry them and, optionally, the robot arm and a box it holds
//! ([`MeshScene::robot`], [`crate::mesh_occluders`]), tessellated into triangles.
//!
//! # Passes
//!
//! 1. **Geometry.** Every triangle is projected through the distorted camera model to find
//!    its pixel bounding box (edges sampled every few pixels, plus a margin for the bulge of
//!    a straight edge under distortion). Inside it, each sub-sample's exact undistorted
//!    normalised ray ([`RayCache::subpixel_rays`]) is tested against the triangle with the
//!    Möller–Trumbore test of [`vg_core::ray_triangle_normalized`] (per-triangle terms
//!    hoisted; 8 × 8-pixel tiles entirely outside or inside the triangle are skipped or
//!    filled without per-ray edge tests): the nearest hit wins, ties go to the earlier
//!    primitive (objects in order, then platforms, then the robot). Silhouettes are therefore exact under
//!    lens distortion, up to the sub-sample pattern ([`crate::raster::subpixel_offset`]:
//!    with 2 × 2 sub-samples an edge is placed to ±⅛ px per row). A model's analytic
//!    [`ObjectPrimitive::SphereCap`](vg_core::ObjectPrimitive::SphereCap) replaces the mesh faces that approximate it (faces of the
//!    cap's material whose vertices lie on the sphere): the dome is ray-traced as a true
//!    sphere, so its silhouette and rim are the analytic curves a model-based tracker uses.
//!    A mesh-derived model with a [`vg_core::RenderMesh`] is drawn from that finer mesh
//!    instead of its tracker mesh, so the image does not come from the facets the tracker
//!    matches.
//! 2. **Shading.** Lambertian diffuse from the panel ([`CellRenderContext::irradiance_oriented`],
//!    exact and normal-aware) plus room ambient weighted by the hemisphere a face sees, times
//!    the material albedo; plus the panel's specular reflection
//!    ([`CellRenderContext::specular_shade_n`]). Flat faces use their face normal with the
//!    direct irradiance interpolated from the face's vertices; render-mesh faces interpolate
//!    their per-vertex normals (Phong) and evaluate the irradiance at each vertex normal; the
//!    sphere cap uses the analytic sphere normal. Within one pixel, sub-samples that hit the same primitive are
//!    shaded once at their mean ray.
//! 3. **Background.** Pixels and sub-samples that hit no primitive are shaded exactly as the
//!    lit planar renderer shades the bare tabletop and floor (shared
//!    `CellRenderContext::table_or_floor_dn`), at the pixel-centre ray when the whole pixel
//!    is background. An empty scene therefore renders bit-for-bit like a lit planar frame
//!    whose part is out of view.
//! 4. **Shadows** (optional). Objects and platforms cast shadows of the panel onto the
//!    tabletop, and objects onto their platform's top: for each of the cell's stratified panel
//!    samples the occluding faces are projected from the sample onto the receiving plane and
//!    rasterised into a 2 mm mask (an object with a render mesh casts it from that mesh);
//!    the visibility is the bilinear lit fraction. Objects do not shadow themselves or the
//!    floor. The robot's capsules and held box cast onto the tabletop and the platform tops
//!    through the same masks (each is convex, so its shadow from a panel sample is the convex
//!    hull of its projected vertices, filled row by row). On the workpieces' faces, and on
//!    the held box's faces from the capsules, the robot's shadow is evaluated per shaded
//!    point: the share of the same panel samples whose segment to the point misses every
//!    (exact, untessellated) capsule and the box. The robot receives no other shadow (a link
//!    is not shadowed by another link or by the box), and nothing shadows the floor or the
//!    platforms' sides.
//! 5. **Output.** Sub-samples are box-averaged; optional motion blur averages renders at
//!    sub-exposure times ([`render_mesh_scene_blurred`]); then seeded Gaussian noise is added
//!    in row-major order exactly like the planar renderer, and the value is quantised to `u8`.
//!
//! The geometry, shadow and shading passes can split each frame over worker threads
//! ([`MeshRenderConfig::threads`]): the workers take 8-row bands from a queue and rasterise
//! and shade each on its own while another thread draws the noise; the image is the same for
//! every thread count.
//!
//! Two shading models share the geometry pass: the lit model above (`Shading::Lit`, the
//! default) and the photometric model (`Shading::Photometric`, ADR 0014 addendum): SI
//! radiometry, GGX / Fresnel BRDFs and polarisation from `calib-light-physics` per source of
//! the light rig, per-source cast shadows (the shadow masks above on the tabletop and the
//! platform tops, per-light shadow maps on the workpieces), then the thin-lens PSF and the
//! EMVA 1288 sensor readout instead of additive noise. See [`MeshRenderConfig::photometric`].
//! `Shading::Flat` is rejected by [`MeshRenderConfig::from_render_config`]. The legacy planar
//! knobs (illumination ramp, procedural textures, glare spots, pixel occluder) are not
//! applied.
//!
//! # Materials
//!
//! [`ObjectMaterial`](vg_core::ObjectMaterial) values follow the convention of the Blender
//! scenes the assets come from (Principled BSDF): the GGX roughness is `α = roughness²` and
//! the normal-incidence Fresnel reflectance is `F0 = 0.08 · specular` (`0.5` ↔ 4 %). An
//! albedo `ρ` renders at `ρ · exposure_dn_per_albedo` DN under the nominal irradiance of the
//! table centre, the same scale as the table (`bg_dn`) and the floor. Platforms are matte.

use etendue_core::calibration::CameraModel;
use nalgebra::{Isometry3, Point3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::{CalibrationBridge, DeterministicRng, ObjectModel};
use vision_metrology::Image;

use crate::disturbance::PlatformSpec;
use crate::error::{Result, SimError};
use crate::lighting::CellRenderContext;
use crate::mesh_occluders::RobotOccluders;
use crate::photometric::PhotometricConfig;
use crate::raster::{MAX_SUPERSAMPLE, RayCache, RenderConfig, Shading};

mod build;
mod frame;
mod intersect;
mod photometric;
mod rasterise;
mod shade;
mod shadow;

use frame::Frame;
use shade::vertex_irradiance;

/// Sub-sample owner marker: no primitive.
const NO_HIT: u32 = u32::MAX;

/// One posed workpiece.
#[derive(Clone, Debug)]
pub struct MeshInstance<'a> {
    /// The model to draw (the simulator's copy, possibly perturbed from the nominal one).
    pub model: &'a ObjectModel,
    /// Pose of the object frame in the world.
    pub world_se3_object: Isometry3<f64>,
    /// Multiplier on every material albedo (`1.0` = as modelled).
    pub albedo_scale: f64,
    /// Optional printed stripe marking on one material (`None` = plain finish).
    pub marking: Option<StripeMarking>,
}

impl<'a> MeshInstance<'a> {
    /// `model` at `world_se3_object` with its modelled albedo.
    #[must_use]
    pub const fn new(model: &'a ObjectModel, world_se3_object: Isometry3<f64>) -> Self {
        Self {
            model,
            world_se3_object,
            albedo_scale: 1.0,
            marking: None,
        }
    }
}

/// A printed stripe marking on the faces of one material: the albedo is multiplied by
/// `1 + amplitude` where `sin(2π·x / period_m)` is positive and by `1 − amplitude` where it is
/// negative (`x` = object-frame coordinate along `+X`). Over a region symmetric about `x = 0`
/// the mean albedo is unchanged, so a part with this marking has the same mean brightness as
/// the plain part but a different appearance (simulation only).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct StripeMarking {
    /// Material index the marking is printed on.
    pub material: usize,
    /// Stripe period along object `+X` (m).
    pub period_m: f64,
    /// Relative albedo modulation in `[0, 1)`.
    pub amplitude: f64,
}

impl StripeMarking {
    /// Albedo factor at the object-frame point `p_obj`.
    #[must_use]
    pub fn factor(&self, p_obj: &Vector3<f64>) -> f64 {
        let s = (std::f64::consts::TAU * p_obj.x / self.period_m.max(1e-9)).sin();
        if s >= 0.0 {
            1.0 + self.amplitude
        } else {
            1.0 - self.amplitude
        }
    }
}

/// What [`render_mesh_scene`] draws on top of the lit cell.
#[derive(Clone, Debug, Default)]
pub struct MeshScene<'a> {
    /// Workpieces, in tie-break order.
    pub objects: Vec<MeshInstance<'a>>,
    /// Carrier slabs: the spec and the `world_se3_object` of the object each carries (the
    /// slab's top face is that object's `z = 0`).
    pub platforms: Vec<(PlatformSpec, Isometry3<f64>)>,
    /// Cast shadows of the panel light onto the tabletop and the platform tops.
    pub shadows: bool,
    /// The robot arm and a held box, drawn after the platforms (default: none, which renders
    /// exactly as before robot occluders existed).
    pub robot: RobotOccluders,
}

/// Sampling, exposure and noise of [`render_mesh_scene`].
#[derive(Clone, Debug, PartialEq)]
pub struct MeshRenderConfig {
    /// Grey level of the tabletop at the nominal irradiance (DN), as `RenderConfig::bg_dn`.
    pub bg_dn: f64,
    /// Sub-samples per pixel along each axis (`2` → 4 per pixel), clamped to `1..=4`.
    pub supersample: u8,
    /// Seeded additive Gaussian readout noise standard deviation (DN).
    pub noise_std_dn: f64,
    /// Exposure time (s) spanned by the motion-blur samples of [`render_mesh_scene_blurred`];
    /// `0` turns motion blur off.
    pub exposure_s: f64,
    /// Number of motion-blur renders averaged over the exposure (`1` = none).
    pub blur_samples: u8,
    /// Worker threads that split each frame into row bands (`1` = render on the calling
    /// thread, `0` = one per available core). The image does not depend on it. Keep `1`
    /// when frames are already rendered in parallel (Monte Carlo workers). Ignored on wasm.
    pub threads: usize,
    /// `Some`: shade with the photometric model (`Shading::Photometric`) and read the frame
    /// out through the EMVA 1288 sensor of this configuration; `bg_dn` and `noise_std_dn`
    /// are then unused. `None` (default): the lit model.
    pub photometric: Option<PhotometricConfig>,
    /// Lit model only (`photometric` is `None`): `Some` blurs the frame by the thin-lens PSF
    /// of this configuration at the first workpiece's depth before the noise, as the
    /// photometric readout does ([`RenderConfig::lit_lens_psf`]). Default `None`.
    pub lit_lens_psf: Option<PhotometricConfig>,
}

impl Default for MeshRenderConfig {
    fn default() -> Self {
        Self {
            bg_dn: 42.0,
            supersample: 2,
            noise_std_dn: 2.0,
            exposure_s: 0.0,
            blur_samples: 1,
            threads: 1,
            photometric: None,
            lit_lens_psf: None,
        }
    }
}

impl MeshRenderConfig {
    /// The mesh-renderer settings matching a planar [`RenderConfig`]: its `bg_dn`, noise and
    /// motion-blur sample count, with 2 × 2 supersampling and the given exposure; with
    /// [`Shading::Photometric`], also its [`PhotometricConfig`].
    ///
    /// # Errors
    /// [`SimError::Unsupported`] for [`Shading::Flat`], which the mesh renderer does not
    /// implement.
    pub fn from_render_config(cfg: &RenderConfig, exposure_s: f64) -> Result<Self> {
        let photometric = match cfg.shading {
            Shading::Lit => None,
            Shading::Photometric => Some(cfg.photometric.clone()),
            Shading::Flat => {
                return Err(SimError::Unsupported(format!(
                    "the mesh renderer implements Shading::Lit and Shading::Photometric, not {:?}",
                    cfg.shading
                )));
            }
        };
        Ok(Self {
            bg_dn: cfg.bg_dn,
            noise_std_dn: cfg.noise_std_dn,
            exposure_s,
            blur_samples: u8::try_from(cfg.motion_blur_samples.clamp(1, 255)).unwrap_or(u8::MAX),
            lit_lens_psf: (cfg.shading == Shading::Lit && cfg.lit_lens_psf)
                .then(|| cfg.photometric.clone()),
            photometric,
            ..Self::default()
        })
    }

    fn supersample_n(&self) -> usize {
        usize::from(self.supersample).clamp(1, MAX_SUPERSAMPLE)
    }

    fn worker_threads(&self) -> usize {
        if cfg!(target_arch = "wasm32") {
            1
        } else if self.threads == 0 {
            std::thread::available_parallelism().map_or(1, std::num::NonZero::get)
        } else {
            self.threads
        }
    }
}

/// Render `scene` in the lit cell `cell` from a camera at `world_se3_cam` (one exposure
/// instant: `exposure_s` and `blur_samples` are ignored, see [`render_mesh_scene_blurred`]).
#[must_use]
pub fn render_mesh_scene(
    cache: &RayCache,
    cell: &CellRenderContext,
    world_se3_cam: &Isometry3<f64>,
    scene: &MeshScene<'_>,
    cfg: &MeshRenderConfig,
    rng: &mut DeterministicRng,
) -> Image<u8> {
    let renderer = Renderer::new(cache, cfg);
    if let Some(p_cfg) = &cfg.photometric {
        let (linear, info) = renderer.render_linear_with_info(cell, world_se3_cam, scene);
        return photometric::read_out(cache, p_cfg, &linear, &info, renderer.threads, rng);
    }
    if let Some(lens) = &cfg.lit_lens_psf {
        let (linear, info) = renderer.render_linear_with_info(cell, world_se3_cam, scene);
        let blurred = photometric::blur(cache, lens, &linear, &info, renderer.threads);
        return quantise(cache, &blurred, cfg.noise_std_dn, rng);
    }
    if renderer.threads == 1 {
        let linear = renderer.render_linear(cell, world_se3_cam, scene);
        return quantise(cache, &linear, cfg.noise_std_dn, rng);
    }
    // The noise does not depend on the image: draw it, in the same order, on its own thread
    // while the workers render the frame.
    let n = cache.width() * cache.height();
    let (linear, noise) = std::thread::scope(|scope| {
        let noise = scope.spawn(|| draw_noise(n, cfg.noise_std_dn, rng));
        let linear = renderer.render_linear(cell, world_se3_cam, scene);
        (linear, noise.join().expect("noise worker"))
    });
    add_noise_and_quantise(cache, &linear, &noise)
}

/// Render with motion blur: `scene_at(Δt)` gives the camera pose and the posed scene at the
/// offset `Δt` (s) from the middle of the exposure. With `exposure_s > 0` and
/// `blur_samples > 1`, the frame averages `blur_samples` renders at evenly spaced offsets
/// over `[−exposure_s/2, +exposure_s/2]` (the planar renderer's spacing); otherwise it is the
/// single render at `Δt = 0`. Noise is added once, after averaging.
#[must_use]
pub fn render_mesh_scene_blurred<'a, F>(
    cache: &RayCache,
    cell: &CellRenderContext,
    cfg: &MeshRenderConfig,
    rng: &mut DeterministicRng,
    scene_at: F,
) -> Image<u8>
where
    F: Fn(f64) -> (Isometry3<f64>, MeshScene<'a>),
{
    let n = usize::from(cfg.blur_samples.max(1));
    let offsets: Vec<f64> = if n > 1 && cfg.exposure_s > 1e-6 {
        (0..n)
            .map(|k| cfg.exposure_s * (k as f64 / (n - 1) as f64 - 0.5))
            .collect()
    } else {
        vec![0.0]
    };
    let renderer = Renderer::new(cache, cfg);
    let mut accum = vec![0.0; cache.width() * cache.height()];
    // The photometric readout focuses the lens for the middle of the exposure.
    let mut info = photometric::FrameInfo::default();
    for (k, dt) in offsets.iter().enumerate() {
        let (cam, scene) = scene_at(*dt);
        let (linear, frame_info) = renderer.render_linear_with_info(cell, &cam, &scene);
        if k == offsets.len() / 2 {
            info = frame_info;
        }
        for (a, v) in accum.iter_mut().zip(linear) {
            *a += v;
        }
    }
    let inv = 1.0 / offsets.len() as f64;
    for a in &mut accum {
        *a *= inv;
    }
    if let Some(p_cfg) = &cfg.photometric {
        return photometric::read_out(cache, p_cfg, &accum, &info, renderer.threads, rng);
    }
    if let Some(lens) = &cfg.lit_lens_psf {
        let blurred = photometric::blur(cache, lens, &accum, &info, renderer.threads);
        return quantise(cache, &blurred, cfg.noise_std_dn, rng);
    }
    quantise(cache, &accum, cfg.noise_std_dn, rng)
}

/// Add seeded noise in row-major order and quantise, exactly like the planar renderer.
fn quantise(
    cache: &RayCache,
    linear: &[f64],
    noise_std_dn: f64,
    rng: &mut DeterministicRng,
) -> Image<u8> {
    add_noise_and_quantise(cache, linear, &draw_noise(linear.len(), noise_std_dn, rng))
}

/// `n` seeded Gaussian noise samples (DN), one per pixel in row-major order.
fn draw_noise(n: usize, noise_std_dn: f64, rng: &mut DeterministicRng) -> Vec<f64> {
    (0..n).map(|_| rng.normal(0.0, noise_std_dn)).collect()
}

fn add_noise_and_quantise(cache: &RayCache, linear: &[f64], noise: &[f64]) -> Image<u8> {
    let data = linear
        .iter()
        .zip(noise)
        .map(|(&v, &e)| (v + e).round().clamp(0.0, 255.0) as u8)
        .collect();
    Image::from_vec(cache.width(), cache.height(), data).expect("matching buffer size")
}

/// Per-call state shared by all blur samples: the camera and its sub-pixel rays.
struct Renderer<'c> {
    cache: &'c RayCache,
    camera: CameraModel,
    sub_rays: &'c [[f64; 2]],
    /// Normalised bounds of the sub-sample rays of each pixel tile.
    tiles: &'c [[f64; 4]],
    ss2: usize,
    bg_dn: f64,
    /// Largest normalised radius projected exactly (larger radii are clamped to it).
    r_lim: f64,
    /// Worker threads per pass (`≥ 1`).
    threads: usize,
    /// The photometric model's settings (`None`: lit).
    photometric: Option<PhotometricConfig>,
    /// Shade every pixel of the photometric model exactly (no lattice interpolation; the
    /// tests' reference).
    photo_exact: bool,
}

/// Rows per band of [`Renderer::render_linear`].
const BAND_ROWS: usize = 8;

/// Per-worker buffers of [`Renderer::render_band`].
#[derive(Default)]
struct BandScratch {
    /// Nearest depth and owner per sub-sample of the band.
    depth: Vec<f64>,
    ids: Vec<u32>,
    /// [`vertex_irradiance`] of the primitives seen so far, by primitive index.
    vertex_e: Vec<Option<[f64; 3]>>,
    /// The photometric model's shading lattice.
    photo_nodes: Vec<photometric::Node>,
}

impl<'c> Renderer<'c> {
    fn new(cache: &'c RayCache, cfg: &MeshRenderConfig) -> Self {
        let n = cfg.supersample_n();
        let camera = CalibrationBridge::to_calib_camera(cache.camera_params())
            .expect("camera model was built by RayCache::build");
        let (w, h) = (cache.width(), cache.height());
        let rays = cache.rays_cam();
        let border = (0..w)
            .flat_map(|x| [x, (h - 1) * w + x])
            .chain((0..h).flat_map(|y| [y * w, y * w + w - 1]));
        let r_max = border
            .map(|i| rays[i][0].hypot(rays[i][1]))
            .fold(0.0, f64::max);
        Self {
            cache,
            camera,
            sub_rays: cache.subpixel_rays(n),
            tiles: cache.subpixel_tile_bounds(n),
            ss2: n * n,
            bg_dn: cfg.bg_dn,
            r_lim: 1.25 * r_max,
            threads: cfg.worker_threads(),
            photometric: cfg.photometric.clone(),
            photo_exact: false,
        }
    }

    /// Noise-free grey levels (DN, not clamped) in row-major order.
    ///
    /// The image is cut into bands of [`BAND_ROWS`] rows, which the worker threads take from
    /// a queue (objects fill only some rows, and cores differ in speed); each band is
    /// rasterised and shaded on its own.
    fn render_linear(
        &self,
        cell: &CellRenderContext,
        world_se3_cam: &Isometry3<f64>,
        scene: &MeshScene<'_>,
    ) -> Vec<f64> {
        self.render_linear_with_info(cell, world_se3_cam, scene).0
    }

    /// [`Self::render_linear`] (photo-electrons per pixel under the photometric model) and
    /// what the photometric readout needs to know about the frame.
    fn render_linear_with_info(
        &self,
        cell: &CellRenderContext,
        world_se3_cam: &Isometry3<f64>,
        scene: &MeshScene<'_>,
    ) -> (Vec<f64>, photometric::FrameInfo) {
        let frame = self.build_frame(cell, world_se3_cam, scene);
        let info = photometric::FrameInfo::of(scene, world_se3_cam);
        (self.render_frame(&frame), info)
    }

    /// Rasterise and shade a built frame, band by band.
    fn render_frame(&self, frame: &Frame<'_>) -> Vec<f64> {
        let (w, h) = (self.cache.width(), self.cache.height());
        let mut out = vec![0.0; w * h];
        let bands = out.chunks_mut(BAND_ROWS * w).enumerate();
        let workers = self.threads.clamp(1, h.div_ceil(BAND_ROWS).max(1));
        if workers == 1 {
            let mut scratch = BandScratch::default();
            for (i, band) in bands {
                self.render_band(frame, i * BAND_ROWS, band, &mut scratch);
            }
            return out;
        }
        // Workers take the next band as they finish one (cores differ in speed).
        let bands = std::sync::Mutex::new(bands);
        let next = || bands.lock().expect("band queue").next();
        std::thread::scope(|scope| {
            for _ in 0..workers {
                scope.spawn(|| {
                    let mut scratch = BandScratch::default();
                    while let Some((i, band)) = next() {
                        self.render_band(frame, i * BAND_ROWS, band, &mut scratch);
                    }
                });
            }
        });
        out
    }

    /// Rasterise and shade the rows of `out` (row-major grey levels), from image row `row0`.
    fn render_band(
        &self,
        frame: &Frame<'_>,
        row0: usize,
        out: &mut [f64],
        scratch: &mut BandScratch,
    ) {
        let w = self.cache.width();
        let rows = row0..row0 + out.len() / w;
        let n_sub = out.len() * self.ss2;
        scratch.depth.clear();
        scratch.depth.resize(n_sub, f64::INFINITY);
        scratch.ids.clear();
        scratch.ids.resize(n_sub, NO_HIT);
        self.rasterise_band(frame, rows.clone(), &mut scratch.depth, &mut scratch.ids);
        if let Some(photo) = &frame.photo {
            photometric::shade_rows(
                self,
                frame,
                photo,
                &scratch.ids,
                &scratch.depth,
                rows,
                out,
                &mut scratch.photo_nodes,
                self.photo_exact,
            );
            return;
        }
        // Direct irradiance at the vertices of the triangles seen in these rows (computed
        // once per worker; the same values whichever worker computes them).
        if scratch.vertex_e.len() != frame.prims.len() {
            scratch.vertex_e = vec![None; frame.prims.len()];
        }
        for &id in &scratch.ids {
            if id != NO_HIT && scratch.vertex_e[id as usize].is_none() {
                scratch.vertex_e[id as usize] = Some(vertex_irradiance(frame, id as usize));
            }
        }
        self.shade_rows(frame, &scratch.ids, &scratch.vertex_e, rows, out);
    }
}

/// A camera pose at `eye` looking at `target` (OpenCV axes: `+Z` forward, `+Y` down in the
/// image), with image `+X` as close as possible to the world direction `right`.
#[must_use]
pub fn look_at(eye: &Point3<f64>, target: &Point3<f64>, right: &Vector3<f64>) -> Isometry3<f64> {
    let z = (target - eye).normalize();
    let y = z
        .cross(right)
        .try_normalize(1e-12)
        .unwrap_or_else(|| z.cross(&Vector3::y()).normalize());
    let x = y.cross(&z);
    let rot = nalgebra::Rotation3::from_basis_unchecked(&[x, y, z]);
    Isometry3::from_parts(
        nalgebra::Translation3::from(eye.coords),
        UnitQuaternion::from_rotation_matrix(&rot),
    )
}

#[cfg(test)]
mod tests;
