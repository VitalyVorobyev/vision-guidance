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
//!    [`ObjectPrimitive::SphereCap`] replaces the mesh faces that approximate it (faces of the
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

use std::ops::Range;

use etendue_core::calibration::CameraModel;
use nalgebra::{Isometry3, Matrix3, Point3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::{CalibrationBridge, DeterministicRng, ObjectModel, ObjectPrimitive, RenderMesh};
use vision_metrology::Image;

use crate::disturbance::PlatformSpec;
use crate::error::{Result, SimError};
use crate::lighting::CellRenderContext;
use crate::mesh_occluders::{
    OccluderSurface, RobotOccluders, RobotShadow, RobotShadowCasters, box_mesh, capsule_mesh,
};
use crate::photometric::PhotometricConfig;
use crate::raster::{MAX_SUPERSAMPLE, RayCache, RenderConfig, SUBPIXEL_TILE_PX, Shading};

#[path = "mesh_photometric.rs"]
mod photometric;

/// Sub-sample owner marker: no primitive.
const NO_HIT: u32 = u32::MAX;
/// Platforms lose depth ties against objects resting on them by this margin (metres).
const PLATFORM_DEPTH_BIAS_M: f64 = 1e-6;
/// Fresnel reflectance at normal incidence per unit of the material's `specular` value.
const SPECULAR_F0_PER_UNIT: f64 = 0.08;
/// Primitives with a vertex nearer than this (camera z, metres) are tested over the whole image.
const NEAR_M: f64 = 1e-3;
/// Pixel bounding boxes are grown by this margin (pixels): sub-sample offsets and the bulge of
/// a straight edge between two edge samples under distortion.
const BBOX_MARGIN_PX: f64 = 2.0;
/// Edges are sampled through the distorted projection about every this many pixels.
const EDGE_SAMPLE_PX: f64 = 8.0;
/// Shadow mask texel (metres).
const SHADOW_TEXEL_M: f64 = 2e-3;
/// Largest shadow mask side (texels).
const SHADOW_MAX_TEXELS: usize = 2048;
/// Mesh vertices within this distance of a sphere-cap primitive belong to it (metres).
const SPHERE_TOL_M: f64 = 5e-6;
/// Side of the octahedral lookup table of the direct irradiance on a sphere cap.
const CAP_LUT_N: usize = 65;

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

/// What a surface belongs to (read by the photometric model).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SurfaceKind {
    /// A workpiece material: receives the per-light shadow maps.
    Object,
    /// A platform face.
    Platform,
    /// A robot link or the held box.
    Robot,
}

/// Material of a group of faces in one frame.
#[derive(Clone, Copy, Debug)]
struct Surface {
    /// `exposure_dn_per_albedo · albedo · albedo_scale`.
    albedo_dn: f64,
    /// The material as given (Blender convention), read by the photometric model:
    /// `albedo · albedo_scale`, perceptual roughness and specular level.
    albedo: f64,
    roughness: f64,
    specular: f64,
    kind: SurfaceKind,
    /// GGX roughness `α`.
    alpha: f64,
    /// Fresnel reflectance at normal incidence (`0` = matte).
    f0: f64,
    /// Index of the shadow mask this surface receives, if any.
    receiver: Option<usize>,
    /// Robot casters whose exact shadows this surface receives, if any.
    robot_shadow: Option<RobotShadow>,
    /// Stripe marking and the camera-to-object transform it is evaluated in.
    marking: Option<(StripeMarking, Isometry3<f64>)>,
}

#[derive(Clone, Debug)]
enum Geom {
    /// Camera-frame triangle with its face normal in the table frame, turned towards the
    /// camera.
    Tri {
        a: Vector3<f64>,
        b: Vector3<f64>,
        c: Vector3<f64>,
        n_tab: Vector3<f64>,
        /// Vertex normals in the table frame (turned with the face) for smooth shading, on
        /// the triangles of a model's render mesh; `None`: flat shading with `n_tab`.
        vn_tab: Option<[Vector3<f64>; 3]>,
        fast: FastTri,
    },
    /// Analytic sphere cap: the part of the sphere with object `z ≥ z_min`.
    Cap {
        centre_cam: Vector3<f64>,
        radius: f64,
        /// Object `+Z` in the camera frame.
        up_cam: Vector3<f64>,
        /// Object origin in the camera frame.
        origin_cam: Vector3<f64>,
        z_min: f64,
        /// Direct irradiance over normals (octahedral table).
        lut: Vec<f64>,
    },
}

#[derive(Clone, Debug)]
struct Prim {
    geom: Geom,
    surface: usize,
    bias: f64,
    /// Bounds of the primitive in normalised coordinates `[x0, x1, y0, y1]`.
    nbox: [f64; 4],
    /// Inclusive pixel bounds `[u0, u1, v0, v1]`, `None` when off-image.
    pbox: Option<[usize; 4]>,
}

/// Everything about one exposure instant.
struct Frame<'r> {
    cell: &'r CellRenderContext,
    table_se3_cam: Isometry3<f64>,
    /// Rotation of `table_se3_cam` as a matrix (faster per pixel than the quaternion).
    tab_rot_cam: Matrix3<f64>,
    eye_tab: Point3<f64>,
    exposure_dn: f64,
    surfaces: Vec<Surface>,
    prims: Vec<Prim>,
    masks: Vec<ShadowMask>,
    /// Mask of the tabletop, if shadows are on.
    table_mask: Option<usize>,
    /// Exact robot casters for surfaces without a mask, if shadows are on and there is a robot.
    robot_casters: Option<RobotShadowCasters>,
    /// The robot's primitives (read by the tests).
    #[cfg_attr(not(test), allow(dead_code))]
    robot_prims: Range<usize>,
    /// Light rig, materials and per-light shadow maps of the photometric model (`None`: lit).
    photo: Option<photometric::PhotoFrame>,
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

    /// Pose the scene, build its primitives and shadow masks.
    fn build_frame<'r>(
        &self,
        cell: &'r CellRenderContext,
        world_se3_cam: &Isometry3<f64>,
        scene: &MeshScene<'_>,
    ) -> Frame<'r> {
        let table_se3_world = cell.world_se3_table().inverse();
        let table_se3_cam = table_se3_world * world_se3_cam;
        let cam_se3_world = world_se3_cam.inverse();
        let eye_tab = Point3::from(table_se3_cam.translation.vector);
        let exposure_dn = cell.appearance().exposure_dn_per_albedo;
        let mut surfaces = Vec::new();
        let mut prims = Vec::new();
        // Shadow casters in the table frame, wound outwards, and what each belongs to.
        let mut occluders: Vec<Occluder> = Vec::new();
        // Workpieces receive the robot's exact shadows.
        let robot_casters = (scene.shadows && !scene.robot.is_empty())
            .then(|| RobotShadowCasters::new(&scene.robot, &table_se3_world, shadow_lights(cell)));
        let object_robot_shadow = robot_casters.as_ref().map(|_| RobotShadow::All);

        for inst in &scene.objects {
            let model = inst.model;
            let cam_se3_obj = cam_se3_world * inst.world_se3_object;
            let table_se3_obj = table_se3_world * inst.world_se3_object;
            let first_surface = surfaces.len();
            let obj_se3_cam = cam_se3_obj.inverse();
            surfaces.extend(model.materials.iter().enumerate().map(|(i, m)| {
                Surface {
                    albedo_dn: exposure_dn * m.albedo * inst.albedo_scale,
                    albedo: m.albedo * inst.albedo_scale,
                    roughness: m.roughness,
                    specular: m.specular,
                    kind: SurfaceKind::Object,
                    alpha: m.roughness * m.roughness,
                    f0: SPECULAR_F0_PER_UNIT * m.specular,
                    receiver: None,
                    robot_shadow: object_robot_shadow,
                    marking: inst
                        .marking
                        .filter(|k| k.material == i)
                        .map(|k| (k, obj_se3_cam)),
                }
            }));
            let verts_cam: Vec<Vector3<f64>> = model
                .positions_obj_m
                .iter()
                .map(|p| (cam_se3_obj * Point3::from(*p)).coords)
                .collect();
            if let Some(rm) = &model.render_mesh {
                self.push_render_mesh(
                    rm,
                    &cam_se3_obj,
                    &table_se3_obj,
                    &table_se3_cam,
                    first_surface,
                    &mut prims,
                    scene.shadows.then_some((&mut occluders, Caster::Object)),
                    false,
                );
            }
            let on_cap = cap_faces(model);
            let flat_triangles = if model.render_mesh.is_some() {
                &[][..]
            } else {
                &model.triangles[..]
            };
            for (ti, tri) in flat_triangles.iter().enumerate() {
                let [ia, ib, ic] = tri.map(|i| i as usize);
                let [pa, pb, pc] = [ia, ib, ic].map(|i| model.positions_obj_m[i]);
                if scene.shadows {
                    occluders.push((
                        [pa, pb, pc].map(|p| table_se3_obj * Point3::from(p)),
                        Caster::Object,
                    ));
                }
                if on_cap[ti] {
                    continue;
                }
                let n_obj = (pb - pa).cross(&(pc - pa));
                let Some(n_obj) = n_obj.try_normalize(1e-18) else {
                    continue;
                };
                let (a, b, c) = (verts_cam[ia], verts_cam[ib], verts_cam[ic]);
                let mut n_tab = table_se3_obj.rotation * n_obj;
                let a_tab = table_se3_cam * Point3::from(a);
                if n_tab.dot(&(eye_tab - a_tab)) < 0.0 {
                    n_tab = -n_tab;
                }
                let surface = first_surface + usize::from(model.face_material[ti]);
                prims.push(self.tri_prim(a, b, c, n_tab, surface, 0.0));
            }
            for prim in &model.primitives {
                let ObjectPrimitive::SphereCap {
                    center_obj_m,
                    radius_m,
                    z_min_m,
                    material,
                } = prim;
                prims.push(self.cap_prim(
                    cell,
                    &cam_se3_obj,
                    &table_se3_cam,
                    center_obj_m,
                    *radius_m,
                    *z_min_m,
                    first_surface + material,
                ));
            }
        }

        let mut platform_frames = Vec::new();
        for (spec, world_se3_object) in &scene.platforms {
            let cam_se3_obj = cam_se3_world * world_se3_object;
            let table_se3_obj = table_se3_world * world_se3_object;
            let corners = spec.corners_obj_m();
            let receiver = scene.shadows.then_some(platform_frames.len());
            platform_frames.push((table_se3_obj.inverse(), platform_top_bounds(spec)));
            let top = surfaces.len();
            let matte = |receiver| Surface {
                albedo_dn: exposure_dn * spec.albedo,
                albedo: spec.albedo,
                roughness: 1.0,
                specular: 0.0,
                kind: SurfaceKind::Platform,
                alpha: 1.0,
                f0: 0.0,
                receiver,
                robot_shadow: None,
                marking: None,
            };
            surfaces.push(matte(receiver));
            surfaces.push(matte(None));
            let centre = corners.iter().sum::<Vector3<f64>>() / 8.0;
            for (fi, face) in platform_faces().iter().enumerate() {
                let [pa, mut pb, mut pc] = face.map(|i| corners[i]);
                // Wind every face outwards.
                if (pb - pa)
                    .cross(&(pc - pa))
                    .dot(&((pa + pb + pc) / 3.0 - centre))
                    < 0.0
                {
                    std::mem::swap(&mut pb, &mut pc);
                }
                let Some(n_obj) = (pb - pa).cross(&(pc - pa)).try_normalize(1e-18) else {
                    continue;
                };
                if scene.shadows {
                    occluders.push((
                        [pa, pb, pc].map(|p| table_se3_obj * Point3::from(p)),
                        Caster::Platform,
                    ));
                }
                let [a, b, c] = [pa, pb, pc].map(|p| (cam_se3_obj * Point3::from(p)).coords);
                let mut n_tab = table_se3_obj.rotation * n_obj;
                let a_tab = table_se3_cam * Point3::from(a);
                if n_tab.dot(&(eye_tab - a_tab)) < 0.0 {
                    n_tab = -n_tab;
                }
                let surface = if fi < 2 { top } else { top + 1 };
                prims.push(self.tri_prim(a, b, c, n_tab, surface, PLATFORM_DEPTH_BIAS_M));
            }
        }

        // The robot: tessellated capsules and box, in the world frame, after the platforms.
        let robot_start = prims.len();
        let mut robot_hulls: Vec<ConvexCaster> = Vec::new();
        if !scene.robot.is_empty() {
            let occluder_surface = |s: &OccluderSurface, robot_shadow| Surface {
                albedo_dn: exposure_dn * s.albedo,
                albedo: s.albedo,
                roughness: s.roughness,
                specular: s.specular,
                kind: SurfaceKind::Robot,
                alpha: s.roughness * s.roughness,
                f0: SPECULAR_F0_PER_UNIT * s.specular,
                receiver: None,
                robot_shadow,
                marking: None,
            };
            let arm = surfaces.len();
            surfaces.push(occluder_surface(&scene.robot.arm_surface, None));
            let mut meshes: Vec<(RenderMesh, usize)> = scene
                .robot
                .capsules
                .iter()
                .map(|cap| (capsule_mesh(cap), arm))
                .collect();
            if let Some(held) = &scene.robot.held_box {
                let shadow = robot_casters.as_ref().map(|_| RobotShadow::CapsulesOnly);
                meshes.push((box_mesh(held), surfaces.len()));
                surfaces.push(occluder_surface(&held.surface, shadow));
            }
            for (mesh, surface) in &meshes {
                self.push_render_mesh(
                    mesh,
                    &cam_se3_world,
                    &table_se3_world,
                    &table_se3_cam,
                    *surface,
                    &mut prims,
                    None,
                    true,
                );
            }
            // Each capsule and the box is convex: its shadow from a panel sample is the
            // convex hull of its projected vertices.
            if scene.shadows {
                robot_hulls = meshes
                    .into_iter()
                    .map(|(mesh, _)| ConvexCaster {
                        pts: mesh
                            .positions_obj_m
                            .iter()
                            .map(|p| table_se3_world * Point3::from(*p))
                            .collect(),
                        tris: mesh.triangles,
                    })
                    .collect();
            }
        }
        let robot_prims = robot_start..prims.len();

        let mut masks = Vec::new();
        let mut table_mask = None;
        if scene.shadows && !(occluders.is_empty() && robot_hulls.is_empty()) {
            let lights = shadow_lights(cell);
            let objects: Vec<[Point3<f64>; 3]> = occluders
                .iter()
                .filter(|(_, caster)| *caster == Caster::Object)
                .map(|(t, _)| *t)
                .collect();
            let all: Vec<[Point3<f64>; 3]> = occluders.iter().map(|(t, _)| *t).collect();
            // Platform tops receive the shadows of the workpieces and the robot.
            let mut receivers: Vec<Receiver<'_>> = platform_frames
                .iter()
                .map(|(recv_se3_table, top)| {
                    (
                        *recv_se3_table,
                        0.0,
                        &objects[..],
                        &robot_hulls[..],
                        Some(*top),
                    )
                })
                .collect();
            table_mask = Some(receivers.len());
            receivers.push((
                Isometry3::identity(),
                -cell.thickness_m(),
                &all[..],
                &robot_hulls[..],
                None,
            ));
            masks = ShadowMask::build_all(&receivers, &lights, self.threads);
        }

        let photo = self.photometric.as_ref().map(|p_cfg| {
            photometric::PhotoFrame::build(
                self,
                p_cfg,
                cell,
                scene,
                &surfaces,
                &table_se3_world,
                world_se3_cam,
            )
        });
        Frame {
            cell,
            table_se3_cam,
            tab_rot_cam: table_se3_cam.rotation.to_rotation_matrix().into_inner(),
            eye_tab,
            exposure_dn,
            surfaces,
            prims,
            masks,
            table_mask,
            robot_casters,
            robot_prims,
            photo,
        }
    }

    /// The triangles of a model's render mesh, smooth-shaded with its vertex normals, and
    /// (with `occluders`) its shadow casters of the given kind. With `cull_behind`, triangles
    /// entirely behind the camera (which no ray can hit) get no primitive.
    #[allow(clippy::too_many_arguments)]
    fn push_render_mesh(
        &self,
        rm: &RenderMesh,
        cam_se3_obj: &Isometry3<f64>,
        table_se3_obj: &Isometry3<f64>,
        table_se3_cam: &Isometry3<f64>,
        first_surface: usize,
        prims: &mut Vec<Prim>,
        mut occluders: Option<(&mut Vec<Occluder>, Caster)>,
        cull_behind: bool,
    ) {
        let eye_tab = Point3::from(table_se3_cam.translation.vector);
        let verts_cam: Vec<Vector3<f64>> = rm
            .positions_obj_m
            .iter()
            .map(|p| (cam_se3_obj * Point3::from(*p)).coords)
            .collect();
        let normals_tab: Vec<Vector3<f64>> = rm
            .normals_obj
            .iter()
            .map(|n| table_se3_obj.rotation * n)
            .collect();
        for (ti, tri) in rm.triangles.iter().enumerate() {
            let [ia, ib, ic] = tri.map(|i| i as usize);
            let [pa, pb, pc] = [ia, ib, ic].map(|i| rm.positions_obj_m[i]);
            if let Some((occ, caster)) = occluders.as_mut() {
                occ.push((
                    [pa, pb, pc].map(|p| table_se3_obj * Point3::from(p)),
                    *caster,
                ));
            }
            let Some(n_obj) = (pb - pa).cross(&(pc - pa)).try_normalize(1e-18) else {
                continue;
            };
            let (a, b, c) = (verts_cam[ia], verts_cam[ib], verts_cam[ic]);
            if cull_behind && a.z <= 0.0 && b.z <= 0.0 && c.z <= 0.0 {
                continue;
            }
            let mut n_tab = table_se3_obj.rotation * n_obj;
            let mut vn = [normals_tab[ia], normals_tab[ib], normals_tab[ic]];
            if n_tab.dot(&(eye_tab - table_se3_cam * Point3::from(a))) < 0.0 {
                n_tab = -n_tab;
                vn = vn.map(|n| -n);
            }
            let surface = first_surface + usize::from(rm.face_material[ti]);
            let mut prim = self.tri_prim(a, b, c, n_tab, surface, 0.0);
            if let Geom::Tri { vn_tab, .. } = &mut prim.geom {
                *vn_tab = Some(vn);
            }
            prims.push(prim);
        }
    }

    fn tri_prim(
        &self,
        a: Vector3<f64>,
        b: Vector3<f64>,
        c: Vector3<f64>,
        n_tab: Vector3<f64>,
        surface: usize,
        bias: f64,
    ) -> Prim {
        let pts = [a, b, c];
        let fast = FastTri::new(&a, &b, &c);
        Prim {
            nbox: normalised_box(&pts),
            pbox: fast.and_then(|_| self.pixel_box(&pts, &[(0, 1), (1, 2), (2, 0)])),
            geom: Geom::Tri {
                a,
                b,
                c,
                n_tab,
                vn_tab: None,
                fast: fast.unwrap_or(FastTri::EMPTY),
            },
            surface,
            bias,
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn cap_prim(
        &self,
        cell: &CellRenderContext,
        cam_se3_obj: &Isometry3<f64>,
        table_se3_cam: &Isometry3<f64>,
        centre_obj: &Vector3<f64>,
        radius: f64,
        z_min: f64,
        surface: usize,
    ) -> Prim {
        // Bounding box of the cap in the object frame.
        let half = if centre_obj.z >= z_min {
            radius
        } else {
            (radius * radius - (z_min - centre_obj.z).powi(2))
                .max(0.0)
                .sqrt()
        };
        let z_top = centre_obj.z + radius;
        let corners: Vec<Vector3<f64>> = (0..8)
            .map(|k| {
                let p = Point3::new(
                    centre_obj.x + if k & 1 == 0 { -half } else { half },
                    centre_obj.y + if k & 2 == 0 { -half } else { half },
                    if k & 4 == 0 { z_min } else { z_top },
                );
                (cam_se3_obj * p).coords
            })
            .collect();
        let edges = [
            (0, 1),
            (1, 3),
            (3, 2),
            (2, 0),
            (4, 5),
            (5, 7),
            (7, 6),
            (6, 4),
            (0, 4),
            (1, 5),
            (2, 6),
            (3, 7),
        ];
        let centre_cam = (cam_se3_obj * Point3::from(*centre_obj)).coords;
        let up_cam = cam_se3_obj.rotation * Vector3::z();
        let origin_cam = cam_se3_obj.translation.vector;
        // Irradiance table at the middle of the cap.
        let mid_obj = Point3::new(centre_obj.x, centre_obj.y, 0.5 * (z_min + z_top));
        let mid_tab = table_se3_cam * (cam_se3_obj * mid_obj);
        let step = 2.0 / (CAP_LUT_N - 1) as f64;
        let mut lut = Vec::with_capacity(CAP_LUT_N * CAP_LUT_N);
        for j in 0..CAP_LUT_N {
            for i in 0..CAP_LUT_N {
                let n = octa_decode(-1.0 + i as f64 * step, -1.0 + j as f64 * step);
                lut.push(cell.irradiance_oriented(&mid_tab, &n));
            }
        }
        Prim {
            nbox: normalised_box(&corners),
            pbox: self.pixel_box(&corners, &edges),
            geom: Geom::Cap {
                centre_cam,
                radius,
                up_cam,
                origin_cam,
                z_min,
                lut,
            },
            surface,
            bias: 0.0,
        }
    }

    /// Pixel bounds of the image of a convex polytope given by camera-frame points and the
    /// edges of its outline candidates: edges are sampled in normalised coordinates (where
    /// they are straight), projected through the distortion model, and the box is grown by
    /// [`BBOX_MARGIN_PX`]. A point too close to the camera makes the whole image the box.
    fn pixel_box(&self, pts: &[Vector3<f64>], edges: &[(usize, usize)]) -> Option<[usize; 4]> {
        let (w, h) = (self.cache.width(), self.cache.height());
        let full = Some([0, w - 1, 0, h - 1]);
        if pts.iter().any(|p| p.z < NEAR_M) {
            return full;
        }
        let fx = self.cache.intrinsics()[0];
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        let mut add = |xn: f64, yn: f64| -> bool {
            let r = xn.hypot(yn);
            let s = if r > self.r_lim { self.r_lim / r } else { 1.0 };
            match self.camera.project_point(&Point3::new(xn * s, yn * s, 1.0)) {
                Some(px) => {
                    lo = [lo[0].min(px.x), lo[1].min(px.y)];
                    hi = [hi[0].max(px.x), hi[1].max(px.y)];
                    true
                }
                None => false,
            }
        };
        let norm: Vec<[f64; 2]> = pts.iter().map(|p| [p.x / p.z, p.y / p.z]).collect();
        for n in &norm {
            if !add(n[0], n[1]) {
                return full;
            }
        }
        for &(i, j) in edges {
            let (a, b) = (norm[i], norm[j]);
            let len_px = (b[0] - a[0]).hypot(b[1] - a[1]) * fx;
            let segs = (len_px / EDGE_SAMPLE_PX).ceil().clamp(1.0, 64.0) as usize;
            for s in 1..segs {
                let t = s as f64 / segs as f64;
                if !add(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])) {
                    return full;
                }
            }
        }
        let u0 = (lo[0] - BBOX_MARGIN_PX).floor().max(0.0);
        let v0 = (lo[1] - BBOX_MARGIN_PX).floor().max(0.0);
        let u1 = (hi[0] + BBOX_MARGIN_PX).ceil().min(w as f64 - 1.0);
        let v1 = (hi[1] + BBOX_MARGIN_PX).ceil().min(h as f64 - 1.0);
        (u0 <= u1 && v0 <= v1).then_some([u0 as usize, u1 as usize, v0 as usize, v1 as usize])
    }

    /// Rasterise every primitive into the image rows `rows`, whose sub-samples `depth` and
    /// `ids` hold.
    fn rasterise_band(
        &self,
        frame: &Frame<'_>,
        rows: Range<usize>,
        depth: &mut [f64],
        ids: &mut [u32],
    ) {
        let offset = rows.start * self.cache.width() * self.ss2;
        for (pid, prim) in frame.prims.iter().enumerate() {
            let Some(mut pbox) = prim.pbox else {
                continue;
            };
            pbox[2] = pbox[2].max(rows.start);
            pbox[3] = pbox[3].min(rows.end - 1);
            if pbox[2] > pbox[3] {
                continue;
            }
            let target = (&mut depth[..], &mut ids[..]);
            match &prim.geom {
                Geom::Tri { fast, .. } => {
                    self.raster_tri(fast, prim.bias, pbox, pid, offset, target);
                }
                Geom::Cap {
                    centre_cam,
                    radius,
                    up_cam,
                    origin_cam,
                    z_min,
                    ..
                } => self.raster_prim(prim, pbox, pid, offset, target, |xn, yn| {
                    ray_cap(centre_cam, *radius, up_cam, origin_cam, *z_min, xn, yn)
                }),
            }
        }
    }

    /// Rasterise one triangle tile by tile: tiles whose sub-sample rays all lie outside an
    /// edge are skipped, tiles entirely inside need only the depth. `offset` is the index of
    /// the first sub-sample held by `depth` and `ids`.
    fn raster_tri(
        &self,
        tri: &FastTri,
        bias: f64,
        pbox: [usize; 4],
        pid: usize,
        offset: usize,
        (depth, ids): (&mut [f64], &mut [u32]),
    ) {
        let w = self.cache.width();
        let tiles_x = w.div_ceil(SUBPIXEL_TILE_PX);
        for ty in pbox[2] / SUBPIXEL_TILE_PX..=pbox[3] / SUBPIXEL_TILE_PX {
            let v0 = (ty * SUBPIXEL_TILE_PX).max(pbox[2]);
            let v1 = (ty * SUBPIXEL_TILE_PX + SUBPIXEL_TILE_PX - 1).min(pbox[3]);
            for tx in pbox[0] / SUBPIXEL_TILE_PX..=pbox[1] / SUBPIXEL_TILE_PX {
                let full = match tri.classify(&self.tiles[ty * tiles_x + tx]) {
                    TileCover::Outside => continue,
                    TileCover::Inside => true,
                    TileCover::Partial => false,
                };
                let u0 = (tx * SUBPIXEL_TILE_PX).max(pbox[0]);
                let u1 = (tx * SUBPIXEL_TILE_PX + SUBPIXEL_TILE_PX - 1).min(pbox[1]);
                for v in v0..=v1 {
                    let start = (v * w + u0) * self.ss2;
                    let end = (v * w + u1 + 1) * self.ss2;
                    for (i, &[xn, yn]) in self.sub_rays[start..end].iter().enumerate() {
                        let det = tri.det(xn, yn);
                        if !full && !tri.inside(xn, yn, det) {
                            continue;
                        }
                        // `tn/det + bias < depth` without the division (`det > 0`).
                        let j = start + i - offset;
                        if tri.tn + bias * det < depth[j] * det {
                            depth[j] = tri.tn / det + bias;
                            ids[j] = pid as u32;
                        }
                    }
                }
            }
        }
    }

    /// Test the sub-samples in `pbox` against one primitive and keep the nearest hits.
    fn raster_prim(
        &self,
        prim: &Prim,
        pbox: [usize; 4],
        pid: usize,
        offset: usize,
        (depth, ids): (&mut [f64], &mut [u32]),
        hit: impl Fn(f64, f64) -> Option<f64>,
    ) {
        let w = self.cache.width();
        let [x0, x1, y0, y1] = prim.nbox;
        for v in pbox[2]..=pbox[3] {
            for u in pbox[0]..=pbox[1] {
                let base = (v * w + u) * self.ss2;
                for (i, &[xn, yn]) in self.sub_rays[base..base + self.ss2].iter().enumerate() {
                    if xn < x0 || xn > x1 || yn < y0 || yn > y1 {
                        continue;
                    }
                    if let Some(t) = hit(xn, yn) {
                        let t = t + prim.bias;
                        let j = base + i - offset;
                        if t < depth[j] {
                            depth[j] = t;
                            ids[j] = pid as u32;
                        }
                    }
                }
            }
        }
    }

    /// Box-averaged grey levels of the image rows `rows` into `out`, from their sub-sample
    /// owners `ids` and the vertex irradiance of the triangles they hit.
    fn shade_rows(
        &self,
        frame: &Frame<'_>,
        ids: &[u32],
        vertex_e: &[Option<[f64; 3]>],
        rows: Range<usize>,
        out: &mut [f64],
    ) {
        let w = self.cache.width();
        let rays = &self.cache.rays_cam()[rows.start * w..rows.end * w];
        let inv_ss2 = 1.0 / self.ss2 as f64;
        let mut done = [false; MAX_SUPERSAMPLE * MAX_SUPERSAMPLE];
        let shade = |id: u32, xn: f64, yn: f64| {
            if id == NO_HIT {
                self.background(frame, xn, yn)
            } else {
                let e = vertex_e[id as usize].unwrap_or([0.0; 3]);
                shade_prim(frame, id as usize, &e, xn, yn)
            }
        };
        for ((i, ray), px) in rays.iter().enumerate().zip(out.iter_mut()) {
            let local = i * self.ss2;
            let base = rows.start * w * self.ss2 + local;
            let owners = &ids[local..local + self.ss2];
            let first = owners[0];
            if owners.iter().all(|&id| id == first) {
                // One owner: shade once along the pixel-centre ray (the sub-sample pattern
                // is centred on it).
                *px = shade(first, ray[0], ray[1]);
                continue;
            }
            done[..self.ss2].fill(false);
            let mut acc = 0.0;
            for k in 0..self.ss2 {
                if done[k] {
                    continue;
                }
                let id = owners[k];
                let (mut sx, mut sy, mut count) = (0.0, 0.0, 0usize);
                for k2 in k..self.ss2 {
                    if owners[k2] == id {
                        done[k2] = true;
                        let [xn, yn] = self.sub_rays[base + k2];
                        sx += xn;
                        sy += yn;
                        count += 1;
                    }
                }
                let (xn, yn) = (sx / count as f64, sy / count as f64);
                acc += shade(id, xn, yn) * count as f64;
            }
            *px = acc * inv_ss2;
        }
    }

    /// The lit planar renderer's tabletop / floor along the normalised ray `(xn, yn)`.
    fn background(&self, frame: &Frame<'_>, xn: f64, yn: f64) -> f64 {
        let o = frame.eye_tab;
        let d = frame.table_se3_cam.rotation * Vector3::new(xn, yn, 1.0);
        if d.z >= -1e-9 || o.z <= 0.0 {
            return self.bg_dn;
        }
        frame.cell.table_or_floor_dn(&o, &d, self.bg_dn, |p_tab| {
            let visibility = frame
                .table_mask
                .map_or(1.0, |m| frame.masks[m].visibility(p_tab));
            (visibility, 1.0)
        })
    }
}

/// Direct irradiance at the three vertices of primitive `pid` (zeros for a sphere cap).
fn vertex_irradiance(frame: &Frame<'_>, pid: usize) -> [f64; 3] {
    match &frame.prims[pid].geom {
        Geom::Tri {
            a,
            b,
            c,
            n_tab,
            vn_tab: None,
            ..
        } => [a, b, c].map(|v| {
            let p = frame.table_se3_cam * Point3::from(*v);
            frame.cell.irradiance_oriented(&p, n_tab)
        }),
        Geom::Tri {
            a,
            b,
            c,
            vn_tab: Some(vn),
            ..
        } => [(a, &vn[0]), (b, &vn[1]), (c, &vn[2])].map(|(v, n)| {
            let p = frame.table_se3_cam * Point3::from(*v);
            frame.cell.irradiance_oriented(&p, n)
        }),
        Geom::Cap { .. } => [0.0; 3],
    }
}

/// Where on a primitive a shaded ray lands: barycentric weights `(w0, w1, w2)` on a
/// triangle, or the sphere cap.
enum HitWeights {
    Tri([f64; 3]),
    Cap,
}

/// The point (camera frame) and shading normal (table frame, Phong-interpolated on a render
/// mesh) of primitive `prim` along the normalised ray `d = (xn, yn, 1)`.
fn surface_hit(
    frame: &Frame<'_>,
    prim: &Prim,
    d: &Vector3<f64>,
) -> (Vector3<f64>, Vector3<f64>, HitWeights) {
    match &prim.geom {
        Geom::Tri {
            a,
            b,
            c,
            n_tab,
            vn_tab,
            ..
        } => {
            let (t, w1, w2) = ray_plane_barycentric(a, b, c, d);
            let (w1, w2) = (w1.clamp(0.0, 1.0), w2.clamp(0.0, 1.0));
            let w0 = (1.0 - w1 - w2).max(0.0);
            // Smooth shading interpolates the vertex normals (Phong).
            let n = vn_tab.map_or(*n_tab, |vn| {
                (vn[0] * w0 + vn[1] * w1 + vn[2] * w2)
                    .try_normalize(1e-12)
                    .unwrap_or(*n_tab)
            });
            (d * t, n, HitWeights::Tri([w0, w1, w2]))
        }
        Geom::Cap {
            centre_cam, radius, ..
        } => {
            let a = d.norm_squared();
            let b = d.dot(centre_cam);
            let disc = b * b - a * (centre_cam.norm_squared() - radius * radius);
            let p = if disc >= 0.0 {
                d * ((b - disc.sqrt()) / a)
            } else {
                // Numerically just outside the silhouette: the nearest sphere point.
                let q = d * (b / a);
                centre_cam + (q - centre_cam).normalize() * *radius
            };
            let n_tab = frame.tab_rot_cam * ((p - centre_cam) / *radius);
            (p, n_tab, HitWeights::Cap)
        }
    }
}

/// Grey level of the primitive `pid` along the normalised ray `(xn, yn)`; `vertex_e` is its
/// [`vertex_irradiance`].
fn shade_prim(frame: &Frame<'_>, pid: usize, vertex_e: &[f64; 3], xn: f64, yn: f64) -> f64 {
    let prim = &frame.prims[pid];
    let surface = &frame.surfaces[prim.surface];
    let d = Vector3::new(xn, yn, 1.0);
    let (p_cam, n_tab, weights) = surface_hit(frame, prim, &d);
    let e_direct = match (weights, &prim.geom) {
        (HitWeights::Tri([w0, w1, w2]), _) => {
            let e = vertex_e;
            w0 * e[0] + w1 * e[1] + w2 * e[2]
        }
        (HitWeights::Cap, Geom::Cap { lut, .. }) => octa_lookup(lut, &n_tab),
        (HitWeights::Cap, Geom::Tri { .. }) => unreachable!("a cap hit is on a cap"),
    };
    let p_tab = Point3::from(frame.tab_rot_cam * p_cam + frame.eye_tab.coords);
    let mut visibility = surface
        .receiver
        .map_or(1.0, |m| frame.masks[m].visibility(&p_tab));
    if let (Some(which), Some(casters)) = (surface.robot_shadow, &frame.robot_casters) {
        visibility *= casters.visibility(&p_tab, which);
    }
    let albedo_dn = match &surface.marking {
        None => surface.albedo_dn,
        Some((k, obj_se3_cam)) => {
            surface.albedo_dn * k.factor(&(obj_se3_cam * Point3::from(p_cam)).coords)
        }
    };
    let mut dn = albedo_dn * frame.cell.shade_from_direct(e_direct, &n_tab, visibility);
    if surface.f0 > 0.0 {
        dn += frame.exposure_dn
            * surface.f0
            * visibility
            * frame
                .cell
                .specular_shade_n(&p_tab, &frame.eye_tab, &n_tab, surface.alpha);
    }
    dn
}

/// How a pixel tile's sub-sample rays relate to a triangle.
enum TileCover {
    Outside,
    Inside,
    Partial,
}

/// [`vg_core::ray_triangle_normalized`] with the per-triangle work hoisted out.
///
/// With the ray origin at the camera centre, every quantity of the Möller–Trumbore test is
/// linear in the ray `d = (x, y, 1)`: `det = d·m`, `w1·det = d·g1`, `w2·det = d·q` with
/// `m = e2 × e1`, `g1 = a × e2`, `q = e1 × a`, and the depth `t = (e2·q) / det`. The sign is
/// normalised so that a hit has `det > 0`; the triangle is then hit exactly where the three
/// edge functions `d·g1`, `d·q` and `d·(m − g1 − q)` are non-negative — the same inclusive
/// test as `ray_triangle_normalized`, so silhouettes are exact under distortion and shared
/// edges leave no cracks.
#[derive(Clone, Copy, Debug)]
struct FastTri {
    m: [f64; 3],
    g1: [f64; 3],
    q: [f64; 3],
    tn: f64,
}

impl FastTri {
    /// A triangle that is never hit.
    const EMPTY: Self = Self {
        m: [0.0; 3],
        g1: [0.0; 3],
        q: [0.0; 3],
        tn: 0.0,
    };

    /// `None` for a degenerate triangle or one whose plane contains the camera centre.
    fn new(a: &Vector3<f64>, b: &Vector3<f64>, c: &Vector3<f64>) -> Option<Self> {
        let (e1, e2) = (b - a, c - a);
        let m = e2.cross(&e1);
        let g1 = a.cross(&e2);
        let q = e1.cross(a);
        let tn = e2.dot(&q);
        if tn.abs() <= 1e-30 || tn.is_nan() || m.norm_squared() < 1e-36 {
            return None;
        }
        let s = tn.signum();
        Some(Self {
            m: (m * s).into(),
            g1: (g1 * s).into(),
            q: (q * s).into(),
            tn: tn * s,
        })
    }

    #[inline]
    fn det(&self, x: f64, y: f64) -> f64 {
        self.m[0] * x + self.m[1] * y + self.m[2]
    }

    /// Whether the ray `(x, y)` with determinant `det` hits the triangle.
    #[inline]
    fn inside(&self, x: f64, y: f64, det: f64) -> bool {
        let n1 = self.g1[0] * x + self.g1[1] * y + self.g1[2];
        let n2 = self.q[0] * x + self.q[1] * y + self.q[2];
        n1 >= 0.0 && n2 >= 0.0 && n1 + n2 <= det && det > 0.0
    }

    /// Depth of the hit of the ray `(x, y)`, if it hits.
    #[cfg(test)]
    fn hit(&self, x: f64, y: f64) -> Option<f64> {
        let det = self.det(x, y);
        self.inside(x, y, det).then(|| self.tn / det)
    }

    /// Classify a box `[x0, x1, y0, y1]` of normalised rays from the extremes of the three
    /// (linear) edge functions over it.
    fn classify(&self, b: &[f64; 4]) -> TileCover {
        let third = [
            self.m[0] - self.g1[0] - self.q[0],
            self.m[1] - self.g1[1] - self.q[1],
            self.m[2] - self.g1[2] - self.q[2],
        ];
        let mut inside = true;
        for f in [&self.g1, &self.q, &third] {
            let (lo_x, hi_x) = if f[0] >= 0.0 {
                (f[0] * b[0], f[0] * b[1])
            } else {
                (f[0] * b[1], f[0] * b[0])
            };
            let (lo_y, hi_y) = if f[1] >= 0.0 {
                (f[1] * b[2], f[1] * b[3])
            } else {
                (f[1] * b[3], f[1] * b[2])
            };
            let (lo, hi) = (lo_x + lo_y + f[2], hi_x + hi_y + f[2]);
            // Margins keep rounding at the box corners from deciding a sub-sample.
            let tol = 1e-12 * (f[0].abs() + f[1].abs() + f[2].abs());
            if hi < -tol {
                return TileCover::Outside;
            }
            inside &= lo > tol;
        }
        if inside {
            TileCover::Inside
        } else {
            TileCover::Partial
        }
    }
}

/// Möller–Trumbore without the inside tests: `(t, w1, w2)` of the ray `t·d` on the plane of
/// the triangle (used to shade a pixel at the mean ray of the sub-samples that hit it).
fn ray_plane_barycentric(
    a: &Vector3<f64>,
    b: &Vector3<f64>,
    c: &Vector3<f64>,
    d: &Vector3<f64>,
) -> (f64, f64, f64) {
    let e1 = b - a;
    let e2 = c - a;
    let p = d.cross(&e2);
    let det = e1.dot(&p);
    if det.abs() < 1e-18 {
        return (a.z, 0.0, 0.0);
    }
    let inv = 1.0 / det;
    let s = -a;
    let w1 = s.dot(&p) * inv;
    let q = s.cross(&e1);
    let w2 = d.dot(&q) * inv;
    (e2.dot(&q) * inv, w1, w2)
}

/// Nearest hit depth of the normalised ray `(xn, yn)` with the sphere cap.
#[inline]
fn ray_cap(
    centre: &Vector3<f64>,
    radius: f64,
    up: &Vector3<f64>,
    origin: &Vector3<f64>,
    z_min: f64,
    xn: f64,
    yn: f64,
) -> Option<f64> {
    let d = Vector3::new(xn, yn, 1.0);
    let a = d.norm_squared();
    let b = d.dot(centre);
    let disc = b * b - a * (centre.norm_squared() - radius * radius);
    if disc < 0.0 {
        return None;
    }
    let t = (b - disc.sqrt()) / a;
    (t > 0.0 && up.dot(&(d * t - origin)) >= z_min).then_some(t)
}

/// Which triangles of `model` its sphere-cap primitives replace.
fn cap_faces(model: &ObjectModel) -> Vec<bool> {
    let mut on_cap = vec![false; model.triangles.len()];
    for prim in &model.primitives {
        let ObjectPrimitive::SphereCap {
            center_obj_m,
            radius_m,
            material,
            ..
        } = prim;
        for (ti, tri) in model.triangles.iter().enumerate() {
            if usize::from(model.face_material[ti]) == *material
                && tri.iter().all(|&i| {
                    ((model.positions_obj_m[i as usize] - center_obj_m).norm() - radius_m).abs()
                        < SPHERE_TOL_M
                })
            {
                on_cap[ti] = true;
            }
        }
    }
    on_cap
}

/// What a shadow-casting triangle belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Caster {
    Object,
    Platform,
}

/// A convex shadow caster in the table frame: its vertices and its triangles (wound
/// outwards; used for a panel sample the hull projection does not apply to).
struct ConvexCaster {
    pts: Vec<Point3<f64>>,
    tris: Vec<[u32; 3]>,
}

/// A shadow-casting triangle in the table frame, wound outwards, and what it belongs to.
type Occluder = ([Point3<f64>; 3], Caster);

/// Bounds of camera-frame points in normalised coordinates (unbounded if one is near or
/// behind the camera).
fn normalised_box(pts: &[Vector3<f64>]) -> [f64; 4] {
    if pts.iter().any(|p| p.z < NEAR_M) {
        return [
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
        ];
    }
    pts.iter().fold(
        [
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        ],
        |b, p| {
            let (x, y) = (p.x / p.z, p.y / p.z);
            [b[0].min(x), b[1].max(x), b[2].min(y), b[3].max(y)]
        },
    )
}

/// Bounds `[lo, hi]` of a platform's top face in its object frame, grown by two shadow
/// texels (the bilinear lookup's reach).
fn platform_top_bounds(spec: &PlatformSpec) -> [[f64; 2]; 2] {
    let c = spec.corners_obj_m();
    let m = 2.0 * SHADOW_TEXEL_M;
    let (x, y) = (c[2].x.abs() + m, c[2].y.abs() + m);
    [[-x, -y], [x, y]]
}

/// The five visible faces of a platform slab as triangles over
/// [`PlatformSpec::corners_obj_m`]: the top first, then the four sides (no bottom).
fn platform_faces() -> [[usize; 3]; 10] {
    let mut faces = [[0; 3]; 10];
    faces[0] = [0, 1, 2];
    faces[1] = [0, 2, 3];
    for i in 0..4 {
        let j = (i + 1) % 4;
        faces[2 + 2 * i] = [4 + i, 4 + j, j];
        faces[3 + 2 * i] = [4 + i, j, i];
    }
    faces
}

/// Panel samples used for shadows: the cell's stratified samples, every `⌈n / 32⌉`-th when
/// there are more than 32 (the photometric model maps each sample to its nearest one).
fn shadow_lights(cell: &CellRenderContext) -> Vec<Point3<f64>> {
    let all = cell.light_samples();
    let step = all.len().div_ceil(32).max(1);
    all.iter().step_by(step).copied().collect()
}

/// Octahedral map of a unit vector to `[-1, 1]²`.
fn octa_encode(n: &Vector3<f64>) -> [f64; 2] {
    let s = n.x.abs() + n.y.abs() + n.z.abs();
    let (x, y) = (n.x / s, n.y / s);
    if n.z >= 0.0 {
        [x, y]
    } else {
        let sign = |v: f64| if v >= 0.0 { 1.0 } else { -1.0 };
        [(1.0 - y.abs()) * sign(x), (1.0 - x.abs()) * sign(y)]
    }
}

/// Inverse of [`octa_encode`].
fn octa_decode(u: f64, v: f64) -> Vector3<f64> {
    let z = 1.0 - u.abs() - v.abs();
    let sign = |a: f64| if a >= 0.0 { 1.0 } else { -1.0 };
    let (x, y) = if z >= 0.0 {
        (u, v)
    } else {
        ((1.0 - v.abs()) * sign(u), (1.0 - u.abs()) * sign(v))
    };
    Vector3::new(x, y, z).normalize()
}

/// Bilinear lookup of an octahedral table at unit vector `n`.
fn octa_lookup(lut: &[f64], n: &Vector3<f64>) -> f64 {
    let [u, v] = octa_encode(n);
    let scale = 0.5 * (CAP_LUT_N - 1) as f64;
    let fx = ((u + 1.0) * scale).clamp(0.0, (CAP_LUT_N - 1) as f64);
    let fy = ((v + 1.0) * scale).clamp(0.0, (CAP_LUT_N - 1) as f64);
    let (i0, j0) = (
        (fx as usize).min(CAP_LUT_N - 2),
        (fy as usize).min(CAP_LUT_N - 2),
    );
    let (tx, ty) = (fx - i0 as f64, fy - j0 as f64);
    let at = |i: usize, j: usize| lut[j * CAP_LUT_N + i];
    let top = at(i0, j0) * (1.0 - tx) + at(i0 + 1, j0) * tx;
    let bottom = at(i0, j0 + 1) * (1.0 - tx) + at(i0 + 1, j0 + 1) * tx;
    top * (1.0 - ty) + bottom * ty
}

/// Lit fraction of the panel over a receiving plane, from the shadows of occluding triangles
/// projected from each panel sample.
#[derive(Clone, Debug)]
struct ShadowMask {
    /// Receiver frame from the table frame; the plane is `z = const` in it.
    recv_se3_table: Isometry3<f64>,
    /// Rotation of `recv_se3_table` as a matrix.
    rot: Matrix3<f64>,
    origin: [f64; 2],
    nx: usize,
    ny: usize,
    texel: f64,
    /// Lit fraction per texel (row-major, `y` rows).
    lit: Vec<f32>,
    /// Shadowed lights per texel (bit `i` = light `i`), for the photometric model's
    /// per-source visibility.
    bits: Vec<u32>,
}

/// A shadow receiver: `recv_se3_table`, the plane `z = z0` in that frame, the occluding
/// triangles (table frame, wound outwards), the convex casters, and the bounds
/// `[lo, hi]` (receiver frame) outside which the convex casters' shadows are not needed.
type Receiver<'a> = (
    Isometry3<f64>,
    f64,
    &'a [[Point3<f64>; 3]],
    &'a [ConvexCaster],
    Option<[[f64; 2]; 2]>,
);

/// Shadow triangles cast from a range of lights: `(light index, projected triangle)` and
/// the bounds `[lo, hi]` of their vertices.
type CastShadows = (Vec<(usize, [[f64; 2]; 3])>, [[f64; 2]; 2]);

/// Convex shadow polygons (counter-clockwise) cast from a range of lights, by light index.
type CastPolygons = Vec<(usize, Vec<[f64; 2]>)>;

impl ShadowMask {
    /// One mask per receiver `(recv_se3_table, z0, occluders)`: project the occluders (table
    /// frame, wound outwards) from every light onto the plane `z = z0` of the frame
    /// `recv_se3_table` and rasterise their shadows. The lights are split over `threads`
    /// workers, which project and then rasterise their lights' shadows for every receiver
    /// (two parallel rounds in all); the masks do not depend on the split.
    fn build_all(
        receivers: &[Receiver<'_>],
        lights_tab: &[Point3<f64>],
        threads: usize,
    ) -> Vec<Self> {
        let n_lights = lights_tab.len().max(1);
        let workers = threads.clamp(1, n_lights);
        let per = n_lights.div_ceil(workers);
        let chunk = |i: usize| i * per..((i + 1) * per).min(n_lights);
        let lights: Vec<Vec<Point3<f64>>> = receivers
            .iter()
            .map(|(recv, ..)| lights_tab.iter().map(|s| recv * s).collect())
            .collect();
        // Round 1: shadow triangles and their bounds, per worker and receiver.
        let cast: Vec<Vec<(CastShadows, CastPolygons)>> = run_workers(workers, |w| {
            receivers
                .iter()
                .zip(&lights)
                .map(|((recv, z0, occ, hulls, clip), lights)| {
                    let mut cast = cast_shadows(recv, *z0, lights, chunk(w), occ);
                    let polygons = cast_convex_shadows(
                        recv,
                        *z0,
                        lights,
                        chunk(w),
                        (hulls, clip.as_ref()),
                        &mut cast,
                    );
                    (cast, polygons)
                })
                .collect()
        });
        // The texel grid of each receiver covers the shadows of all lights.
        let layouts: Vec<Option<MaskLayout>> = (0..receivers.len())
            .map(|r| {
                MaskLayout::covering(cast.iter().map(|c| {
                    let ((tris, bounds), polygons) = &c[r];
                    (!tris.is_empty() || !polygons.is_empty(), bounds)
                }))
            })
            .collect();
        // Round 2: every worker rasterises its lights' shadows into its own bit planes.
        let bits: Vec<Vec<Vec<u32>>> = run_workers(workers, |w| {
            layouts
                .iter()
                .zip(&cast[w])
                .map(|(layout, ((shadows, _), polygons))| {
                    layout.as_ref().map_or_else(Vec::new, |l| {
                        let mut bits = vec![0u32; l.nx * l.ny];
                        for (li, q) in shadows {
                            raster_triangle_2d(
                                &mut bits,
                                l.nx,
                                l.ny,
                                l.origin,
                                l.texel,
                                q,
                                1 << li,
                            );
                        }
                        for (li, poly) in polygons {
                            raster_convex_2d(&mut bits, l, poly, 1 << li);
                        }
                        bits
                    })
                })
                .collect()
        });
        let inv = 1.0 / n_lights as f32;
        receivers
            .iter()
            .zip(layouts)
            .enumerate()
            .map(|(r, ((recv_se3_table, ..), layout))| {
                let Some(l) = layout else {
                    return Self {
                        recv_se3_table: *recv_se3_table,
                        rot: Matrix3::identity(),
                        origin: [0.0; 2],
                        nx: 0,
                        ny: 0,
                        texel: SHADOW_TEXEL_M,
                        lit: Vec::new(),
                        bits: Vec::new(),
                    };
                };
                let mut all = vec![0u32; l.nx * l.ny];
                for worker_bits in &bits {
                    all.iter_mut()
                        .zip(&worker_bits[r])
                        .for_each(|(x, y)| *x |= y);
                }
                Self {
                    recv_se3_table: *recv_se3_table,
                    rot: recv_se3_table.rotation.to_rotation_matrix().into_inner(),
                    origin: l.origin,
                    nx: l.nx,
                    ny: l.ny,
                    texel: l.texel,
                    lit: all
                        .iter()
                        .map(|b| 1.0 - b.count_ones() as f32 * inv)
                        .collect(),
                    bits: all,
                }
            })
            .collect()
    }

    /// Bilinear lit fraction at a table-frame point on (or projected onto) the plane.
    fn visibility(&self, p_tab: &Point3<f64>) -> f64 {
        if self.lit.is_empty() {
            return 1.0;
        }
        let q = self.rot * p_tab.coords + self.recv_se3_table.translation.vector;
        let fx = (q.x - self.origin[0]) / self.texel - 0.5;
        let fy = (q.y - self.origin[1]) / self.texel - 0.5;
        if !(fx >= 0.0 && fy >= 0.0) {
            return 1.0;
        }
        let (i0, j0) = (fx as usize, fy as usize);
        if i0 + 1 >= self.nx || j0 + 1 >= self.ny {
            return 1.0;
        }
        let (tx, ty) = (fx - i0 as f64, fy - j0 as f64);
        let at = |i: usize, j: usize| f64::from(self.lit[j * self.nx + i]);
        let top = at(i0, j0) * (1.0 - tx) + at(i0 + 1, j0) * tx;
        let bottom = at(i0, j0 + 1) * (1.0 - tx) + at(i0 + 1, j0 + 1) * tx;
        top * (1.0 - ty) + bottom * ty
    }

    /// Bilinear lit fraction of each light at a table-frame point on the plane:
    /// `out[i]` for light `i` (left at `1` where the mask has no shadow).
    fn light_visibility(&self, p_tab: &Point3<f64>, out: &mut [f64]) {
        if self.bits.is_empty() {
            return;
        }
        let q = self.rot * p_tab.coords + self.recv_se3_table.translation.vector;
        let fx = (q.x - self.origin[0]) / self.texel - 0.5;
        let fy = (q.y - self.origin[1]) / self.texel - 0.5;
        if !(fx >= 0.0 && fy >= 0.0) {
            return;
        }
        let (i0, j0) = (fx as usize, fy as usize);
        if i0 + 1 >= self.nx || j0 + 1 >= self.ny {
            return;
        }
        let (tx, ty) = (fx - i0 as f64, fy - j0 as f64);
        let corners = [
            (self.bits[j0 * self.nx + i0], (1.0 - tx) * (1.0 - ty)),
            (self.bits[j0 * self.nx + i0 + 1], tx * (1.0 - ty)),
            (self.bits[(j0 + 1) * self.nx + i0], (1.0 - tx) * ty),
            (self.bits[(j0 + 1) * self.nx + i0 + 1], tx * ty),
        ];
        if corners.iter().all(|(b, _)| *b == 0) {
            return;
        }
        for (li, v) in out.iter_mut().enumerate().take(32) {
            let shadowed: f64 = corners
                .iter()
                .filter(|(b, _)| b & (1 << li) != 0)
                .map(|(_, w)| w)
                .sum();
            *v *= 1.0 - shadowed;
        }
    }
}

/// Texel grid of a shadow mask.
struct MaskLayout {
    origin: [f64; 2],
    nx: usize,
    ny: usize,
    texel: f64,
}

impl MaskLayout {
    /// The grid covering the shadows `cast` (whether there is any, and their bounds; 2 mm
    /// texels, at most [`SHADOW_MAX_TEXELS`] a side, two texels of margin), or `None` when
    /// there is no shadow.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    fn covering<'a>(cast: impl Iterator<Item = (bool, &'a [[f64; 2]; 2])>) -> Option<Self> {
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        let mut any = false;
        for (non_empty, [l, h]) in cast {
            any |= non_empty;
            lo = [lo[0].min(l[0]), lo[1].min(l[1])];
            hi = [hi[0].max(h[0]), hi[1].max(h[1])];
        }
        if !any {
            return None;
        }
        let extent = (hi[0] - lo[0]).max(hi[1] - lo[1]) + 4.0 * SHADOW_TEXEL_M;
        let texel = SHADOW_TEXEL_M.max(extent / SHADOW_MAX_TEXELS as f64);
        let origin = [lo[0] - 2.0 * texel, lo[1] - 2.0 * texel];
        let nx = ((hi[0] - origin[0]) / texel).ceil() as usize + 2;
        let ny = ((hi[1] - origin[1]) / texel).ceil() as usize + 2;
        Some(Self {
            origin,
            nx,
            ny,
            texel,
        })
    }
}

/// Shadows of `occluders` (table frame) on the plane `z = z0` of `recv_se3_table` cast from
/// the lights `lights_recv[light_range]` (receiver frame).
fn cast_shadows(
    recv_se3_table: &Isometry3<f64>,
    z0: f64,
    lights_recv: &[Point3<f64>],
    light_range: Range<usize>,
    occluders: &[[Point3<f64>; 3]],
) -> CastShadows {
    let mut shadows = Vec::new();
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    let lights = lights_recv.get(light_range.clone()).unwrap_or_default();
    for tri in occluders {
        let v = tri.map(|p| recv_se3_table * p);
        let heights = v.map(|p| p.z - z0);
        let h_max = heights.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let h_min = heights.iter().copied().fold(f64::INFINITY, f64::min);
        if h_max <= 1e-9 || h_min < -1e-6 {
            continue;
        }
        let n = (v[1] - v[0]).cross(&(v[2] - v[0]));
        let centroid = Point3::from((v[0].coords + v[1].coords + v[2].coords) / 3.0);
        for (li, s) in (light_range.start..).zip(lights) {
            let hs = s.z - z0;
            if hs <= h_max + 1e-9 || n.dot(&(s - centroid)) <= 0.0 {
                continue;
            }
            let q = v.map(|p| {
                let lambda = hs / (s.z - p.z);
                [s.x + lambda * (p.x - s.x), s.y + lambda * (p.y - s.y)]
            });
            for p in &q {
                lo = [lo[0].min(p[0]), lo[1].min(p[1])];
                hi = [hi[0].max(p[0]), hi[1].max(p[1])];
            }
            shadows.push((li, q));
        }
    }
    (shadows, [lo, hi])
}

/// The shadows of the convex casters `hulls` (table frame) on the plane `z = z0` of
/// `recv_se3_table` from the lights `lights_recv[light_range]` (receiver frame). When every
/// vertex of a caster lies between the plane and the light, its shadow is the convex hull of
/// its projected vertices (returned); otherwise its triangles are added to `cast` one by one
/// with the rules of [`cast_shadows`]. Shadows that miss `clip` are dropped. The bounds of
/// `cast` grow to cover the rest (within `clip`).
fn cast_convex_shadows(
    recv_se3_table: &Isometry3<f64>,
    z0: f64,
    lights_recv: &[Point3<f64>],
    light_range: Range<usize>,
    (hulls, clip): (&[ConvexCaster], Option<&[[f64; 2]; 2]>),
    (shadows, [lo, hi]): &mut CastShadows,
) -> CastPolygons {
    let lights = lights_recv.get(light_range.clone()).unwrap_or_default();
    // Grow the bounds by the shadow `q` (clipped); `false` if it misses `clip`.
    let mut grow = |q: &[[f64; 2]]| {
        let (mut l, mut h) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for p in q {
            l = [l[0].min(p[0]), l[1].min(p[1])];
            h = [h[0].max(p[0]), h[1].max(p[1])];
        }
        if let Some([cl, ch]) = clip {
            l = [l[0].max(cl[0]), l[1].max(cl[1])];
            h = [h[0].min(ch[0]), h[1].min(ch[1])];
            if l[0] > h[0] || l[1] > h[1] {
                return false;
            }
        }
        *lo = [lo[0].min(l[0]), lo[1].min(l[1])];
        *hi = [hi[0].max(h[0]), hi[1].max(h[1])];
        true
    };
    let mut polygons = Vec::new();
    let mut projected: Vec<[f64; 2]> = Vec::new();
    for hull in hulls {
        let v: Vec<Point3<f64>> = hull.pts.iter().map(|p| recv_se3_table * p).collect();
        let h_min = v.iter().map(|p| p.z - z0).fold(f64::INFINITY, f64::min);
        let h_max = v.iter().map(|p| p.z - z0).fold(f64::NEG_INFINITY, f64::max);
        if h_max <= 1e-9 {
            continue;
        }
        for (li, s) in (light_range.start..).zip(lights) {
            let hs = s.z - z0;
            if h_min >= -1e-6 && hs > h_max + 1e-9 {
                projected.clear();
                projected.extend(v.iter().map(|p| {
                    let lambda = hs / (s.z - p.z);
                    [s.x + lambda * (p.x - s.x), s.y + lambda * (p.y - s.y)]
                }));
                let outline = convex_hull_2d(&mut projected);
                if outline.len() >= 3 && grow(&outline) {
                    polygons.push((li, outline));
                }
                continue;
            }
            for tri in &hull.tris {
                let t = tri.map(|i| v[i as usize]);
                let heights = t.map(|p| p.z - z0);
                let t_max = heights.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                let t_min = heights.iter().copied().fold(f64::INFINITY, f64::min);
                if t_max <= 1e-9 || t_min < -1e-6 || hs <= t_max + 1e-9 {
                    continue;
                }
                let n = (t[1] - t[0]).cross(&(t[2] - t[0]));
                let centroid = Point3::from((t[0].coords + t[1].coords + t[2].coords) / 3.0);
                if n.dot(&(s - centroid)) <= 0.0 {
                    continue;
                }
                let q = t.map(|p| {
                    let lambda = hs / (s.z - p.z);
                    [s.x + lambda * (p.x - s.x), s.y + lambda * (p.y - s.y)]
                });
                if grow(&q) {
                    shadows.push((li, q));
                }
            }
        }
    }
    polygons
}

/// Convex hull of 2D points, counter-clockwise without collinear points (Andrew's monotone
/// chain; sorts `pts`).
fn convex_hull_2d(pts: &mut [[f64; 2]]) -> Vec<[f64; 2]> {
    pts.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };
    let mut hull: Vec<[f64; 2]> = Vec::with_capacity(pts.len() + 1);
    for pass in 0..2 {
        let start = hull.len();
        let iter: Box<dyn Iterator<Item = &[f64; 2]>> = if pass == 0 {
            Box::new(pts.iter())
        } else {
            Box::new(pts.iter().rev())
        };
        for &p in iter {
            while hull.len() >= start + 2
                && cross(hull[hull.len() - 2], hull[hull.len() - 1], p) <= 0.0
            {
                hull.pop();
            }
            hull.push(p);
        }
        hull.pop();
    }
    hull
}

/// `job(0..workers)` on `workers` scoped threads (on this thread when `workers == 1`), in
/// order.
fn run_workers<T: Send>(workers: usize, job: impl Fn(usize) -> T + Sync) -> Vec<T> {
    if workers <= 1 {
        return vec![job(0)];
    }
    std::thread::scope(|scope| {
        let job = &job;
        let handles: Vec<_> = (0..workers).map(|w| scope.spawn(move || job(w))).collect();
        handles
            .into_iter()
            .map(|h| h.join().expect("shadow worker"))
            .collect()
    })
}

/// Set `bit` in every texel of the grid `l` whose centre lies in the convex polygon `poly`
/// (counter-clockwise, edges inclusive), row by row: in each row the centres inside are the
/// interval where every edge function is non-negative.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
fn raster_convex_2d(bits: &mut [u32], l: &MaskLayout, poly: &[[f64; 2]], bit: u32) {
    let (y_min, y_max) = poly
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| {
            (a.min(p[1]), b.max(p[1]))
        });
    let j0 = ((y_min - l.origin[1]) / l.texel - 0.5).ceil().max(0.0);
    let j1 = ((y_max - l.origin[1]) / l.texel - 0.5)
        .floor()
        .min(l.ny as f64 - 1.0);
    if j1 < j0 {
        return;
    }
    for j in j0 as usize..=j1 as usize {
        let y = l.origin[1] + (j as f64 + 0.5) * l.texel;
        // Edge `a → b` keeps `(b − a) × (p − a) ≥ 0`, linear in `x`: `c0 + c1·x ≥ 0`.
        let (mut x_lo, mut x_hi) = (f64::NEG_INFINITY, f64::INFINITY);
        for (k, a) in poly.iter().enumerate() {
            let b = poly[(k + 1) % poly.len()];
            let c1 = -(b[1] - a[1]);
            let c0 = (b[0] - a[0]) * (y - a[1]) + (b[1] - a[1]) * a[0];
            if c1 > 0.0 {
                x_lo = x_lo.max(-c0 / c1);
            } else if c1 < 0.0 {
                x_hi = x_hi.min(-c0 / c1);
            } else if c0 < 0.0 {
                x_hi = f64::NEG_INFINITY;
            }
        }
        let i0 = ((x_lo - l.origin[0]) / l.texel - 0.5).ceil().max(0.0);
        let i1 = ((x_hi - l.origin[0]) / l.texel - 0.5)
            .floor()
            .min(l.nx as f64 - 1.0);
        if i1 < i0 {
            continue;
        }
        for cell in &mut bits[j * l.nx + i0 as usize..=j * l.nx + i1 as usize] {
            *cell |= bit;
        }
    }
}

/// Set `bit` in every texel whose centre lies in the 2D triangle `q` (either winding).
fn raster_triangle_2d(
    bits: &mut [u32],
    nx: usize,
    ny: usize,
    origin: [f64; 2],
    texel: f64,
    q: &[[f64; 2]; 3],
    bit: u32,
) {
    let edge = |a: [f64; 2], b: [f64; 2], x: f64, y: f64| {
        (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])
    };
    let area = edge(q[0], q[1], q[2][0], q[2][1]);
    if area.abs() < 1e-18 {
        return;
    }
    let sign = area.signum();
    let xs = [q[0][0], q[1][0], q[2][0]];
    let ys = [q[0][1], q[1][1], q[2][1]];
    let to_i = |x: f64| (x - origin[0]) / texel - 0.5;
    let to_j = |y: f64| (y - origin[1]) / texel - 0.5;
    let i0 = to_i(xs.iter().copied().fold(f64::INFINITY, f64::min))
        .ceil()
        .max(0.0) as usize;
    let i1 = to_i(xs.iter().copied().fold(f64::NEG_INFINITY, f64::max))
        .floor()
        .min(nx as f64 - 1.0);
    let j0 = to_j(ys.iter().copied().fold(f64::INFINITY, f64::min))
        .ceil()
        .max(0.0) as usize;
    let j1 = to_j(ys.iter().copied().fold(f64::NEG_INFINITY, f64::max))
        .floor()
        .min(ny as f64 - 1.0);
    if i1 < 0.0 || j1 < 0.0 {
        return;
    }
    let (i1, j1) = (i1 as usize, j1 as usize);
    for j in j0..=j1 {
        let y = origin[1] + (j as f64 + 0.5) * texel;
        for i in i0..=i1 {
            let x = origin[0] + (i as f64 + 0.5) * texel;
            if sign * edge(q[0], q[1], x, y) >= 0.0
                && sign * edge(q[1], q[2], x, y) >= 0.0
                && sign * edge(q[2], q[0], x, y) >= 0.0
            {
                bits[j * nx + i] |= bit;
            }
        }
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
mod tests {
    use super::*;
    use crate::mesh_occluders::{HeldPlateSpec, robot_occluders};
    use crate::photometric::ArmCapsule;
    use crate::raster::render_planar_image;
    use crate::shapes::{PlanarShape, SceneShapeSpec};
    use crate::workcell::{Workcell, default_camera_params};
    use etendue_core::calibration::{BrownConrady5, CameraParams, DistortionParams};
    use nalgebra::Translation3;

    #[test]
    fn stripe_marking_keeps_the_mean_over_a_symmetric_region() {
        let k = StripeMarking {
            material: 1,
            period_m: 0.012,
            amplitude: 0.4,
        };
        // Sample x uniformly over a region symmetric about 0 (not on a stripe boundary).
        let n = 2000;
        #[allow(clippy::cast_precision_loss)]
        let mean = (0..n)
            .map(|i| {
                k.factor(&Vector3::new(
                    -0.03 + 0.06 * (i as f64 + 0.5) / n as f64,
                    0.0,
                    0.0,
                ))
            })
            .sum::<f64>()
            / f64::from(n);
        assert!((mean - 1.0).abs() < 1e-9, "{mean}");
        assert!((k.factor(&Vector3::new(0.003, 0.0, 0.0)) - 1.4).abs() < 1e-12);
        assert!((k.factor(&Vector3::new(-0.003, 0.0, 0.0)) - 0.6).abs() < 1e-12);
    }
    use std::collections::BTreeMap;
    use vg_core::{ObjectMaterial, ObjectSymmetry, WorkpieceAssetId};

    /// The G7 wrist camera: the workcell's eye-in-hand lens at 640 × 480.
    pub(super) fn g7_camera() -> CameraParams {
        default_camera_params(1040.0, [640, 480])
    }

    pub(super) fn cell() -> Workcell {
        Workcell::new(&Default::default()).unwrap()
    }

    /// `table_se3_object` of an object resting on a platform 40 mm above the work plane,
    /// tilted by `tilt_deg` about object X and yawed by `yaw_deg`.
    fn object_pose(wc: &Workcell, tilt_deg: f64, yaw_deg: f64) -> Isometry3<f64> {
        let table = *wc.render_context().world_se3_table();
        table
            * Isometry3::from_parts(
                Translation3::new(0.01, -0.02, 0.040),
                UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw_deg.to_radians())
                    * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), tilt_deg.to_radians()),
            )
    }

    /// A camera `dist_m` from `target` (world), looking down with a small oblique tilt.
    fn camera_over(target: &Point3<f64>, dist_m: f64) -> Isometry3<f64> {
        let dir = Vector3::new(0.08, -0.12, 1.0).normalize();
        look_at(&(target + dir * dist_m), target, &Vector3::x())
    }

    fn scene_for<'a>(
        model: &'a ObjectModel,
        world_se3_object: Isometry3<f64>,
        shadows: bool,
    ) -> MeshScene<'a> {
        MeshScene {
            objects: vec![MeshInstance::new(model, world_se3_object)],
            platforms: vec![(PlatformSpec::default(), world_se3_object)],
            shadows,
            robot: RobotOccluders::default(),
        }
    }

    fn noise_free() -> MeshRenderConfig {
        MeshRenderConfig {
            noise_std_dn: 0.0,
            ..MeshRenderConfig::default()
        }
    }

    fn linear(
        cache: &RayCache,
        wc: &Workcell,
        cam: &Isometry3<f64>,
        scene: &MeshScene<'_>,
        cfg: &MeshRenderConfig,
    ) -> Vec<f64> {
        Renderer::new(cache, cfg).render_linear(wc.render_context(), cam, scene)
    }

    /// Pixel (rounded) of an object-frame point, if inside the image.
    fn pixel_of(
        camera: &CameraModel,
        cam: &Isometry3<f64>,
        world_se3_object: &Isometry3<f64>,
        p_obj: &Vector3<f64>,
    ) -> Option<(usize, usize)> {
        let p_cam = cam.inverse() * (world_se3_object * Point3::from(*p_obj));
        let px = camera.project_point(&p_cam)?;
        let (u, v) = (px.x.round(), px.y.round());
        (u >= 0.0 && v >= 0.0 && u < 640.0 && v < 480.0).then_some((u as usize, v as usize))
    }

    #[test]
    fn empty_scene_matches_the_lit_planar_background_bit_for_bit() {
        let wc = cell();
        let params = g7_camera();
        let cache = RayCache::build(&params, [640, 480]).unwrap();
        let table = *wc.render_context().world_se3_table();
        // Oblique enough that the floor is in view as well as the table.
        let cam = look_at(
            &(table * Point3::new(0.05, -0.55, 0.45)),
            &(table * Point3::new(0.1, -0.1, 0.0)),
            &Vector3::x(),
        );
        // The planar part is placed 1000 km away: its coverage, shadow and contact
        // occlusion are exactly 0, 1 and 1.
        let far_part = table * Translation3::new(1.0e6, 0.0, 0.0);
        let planar_cfg = RenderConfig {
            grad_x_dn_per_m: 0.0,
            ..RenderConfig::default()
        };
        let mut rng_a = DeterministicRng::new(42);
        let planar = render_planar_image(
            &cache,
            wc.render_context(),
            &cam,
            &far_part,
            &SceneShapeSpec::single(PlanarShape::default_kidney()),
            &planar_cfg,
            &mut rng_a,
        );
        for shadows in [false, true] {
            let cfg = MeshRenderConfig::from_render_config(&planar_cfg, 0.0).unwrap();
            let mut rng_b = DeterministicRng::new(42);
            let scene = MeshScene {
                shadows,
                ..MeshScene::default()
            };
            let mesh =
                render_mesh_scene(&cache, wc.render_context(), &cam, &scene, &cfg, &mut rng_b);
            assert_eq!(planar.data(), mesh.data(), "shadows = {shadows}");
        }
        let table_se3_cam = table.inverse() * cam;
        let floor_px = cache
            .rays_cam()
            .iter()
            .filter(|r| {
                let o = table_se3_cam.translation.vector;
                let d = table_se3_cam.rotation * Vector3::new(r[0], r[1], r[2]);
                let p = o + d * ((-wc.render_context().thickness_m() - o.z) / d.z);
                d.z < 0.0 && !wc.render_context().on_table(&Point3::from(p))
            })
            .count();
        assert!(floor_px > 1000, "the floor is in view ({floor_px} px)");
    }

    #[test]
    fn fast_triangle_test_agrees_with_the_core_kernel() {
        let mut rng = DeterministicRng::new(9);
        let mut v = |z: f64| {
            Vector3::new(
                rng.uniform_range(-0.2, 0.2),
                rng.uniform_range(-0.2, 0.2),
                z + rng.uniform_range(-0.05, 0.05),
            )
        };
        let mut checked = 0;
        for _ in 0..200 {
            let (a, b, c) = (v(0.3), v(0.3), v(0.3));
            let Some(fast) = FastTri::new(&a, &b, &c) else {
                continue;
            };
            for i in 0..400 {
                let (x, y) = (
                    -0.8 + 1.6 * f64::from(i % 20) / 19.0,
                    -0.8 + 1.6 * f64::from(i / 20) / 19.0,
                );
                let core = vg_core::ray_triangle_normalized(&a, &b, &c, x, y);
                match (fast.hit(x, y), core) {
                    (Some(t), Some((tc, _, _))) => assert!((t - tc).abs() < 1e-12),
                    (None, None) => {}
                    (f, c) => panic!("disagreement at ({x}, {y}): {f:?} vs {c:?}"),
                }
                checked += 1;
            }
            // Tile classification never contradicts the per-ray test.
            let tile = [-0.05, 0.02, 0.01, 0.06];
            let cover = fast.classify(&tile);
            for i in 0..100 {
                let x = tile[0] + (tile[1] - tile[0]) * f64::from(i % 10) / 9.0;
                let y = tile[2] + (tile[3] - tile[2]) * f64::from(i / 10) / 9.0;
                match cover {
                    TileCover::Outside => assert!(fast.hit(x, y).is_none()),
                    TileCover::Inside => assert!(fast.hit(x, y).is_some()),
                    TileCover::Partial => {}
                }
            }
        }
        assert!(checked > 50_000);
    }

    #[test]
    fn flat_shading_is_rejected_and_photometric_carries_its_config() {
        let flat = RenderConfig {
            shading: Shading::Flat,
            ..RenderConfig::default()
        };
        assert!(MeshRenderConfig::from_render_config(&flat, 0.0).is_err());
        let lit = MeshRenderConfig::from_render_config(&RenderConfig::default(), 0.0).unwrap();
        assert_eq!(lit.photometric, None);
        let photometric = RenderConfig {
            shading: Shading::Photometric,
            ..RenderConfig::default()
        };
        let cfg = MeshRenderConfig::from_render_config(&photometric, 0.0).unwrap();
        assert_eq!(cfg.photometric, Some(photometric.photometric));
    }

    /// Mean and max |error| (px) of the rendered silhouette edge of a large triangle against
    /// the analytic projection of its 3D edge, over the image rows it crosses.
    fn silhouette_error(params: &CameraParams, supersample: u8) -> (f64, f64, usize) {
        let wc = cell();
        let cache = RayCache::build(params, [640, 480]).unwrap();
        let camera = CalibrationBridge::to_calib_camera(params).unwrap();
        let table = *wc.render_context().world_se3_table();
        let world_se3_object = table * Translation3::new(0.0, 0.0, 0.05);
        let cam = look_at(
            &(world_se3_object * Point3::new(0.0, 0.0, 0.30)),
            &(world_se3_object * Point3::origin()),
            &Vector3::x(),
        );
        // A bright triangle 2 mm above a matte platform; its edge `a → b` runs nearly
        // vertically through the right half of the image, where distortion bends it.
        let a = Vector3::new(0.072, -0.10, 0.002);
        let b = Vector3::new(0.082, 0.10, 0.002);
        let model = ObjectModel {
            id: WorkpieceAssetId::DomeFixture.into(),
            materials: vec![ObjectMaterial {
                name: "white".into(),
                albedo: 0.7,
                roughness: 0.9,
                specular: 0.0,
            }],
            positions_obj_m: vec![a, b, Vector3::new(-0.10, 0.0, 0.002)],
            triangles: vec![[0, 1, 2]],
            face_material: vec![0],
            edges: Vec::new(),
            primitives: Vec::new(),
            landmarks: BTreeMap::new(),
            symmetry: ObjectSymmetry::None { near_cyclic: None },
            occluding_contours: None,
            render_mesh: None,
            tolerance_m: None,
            yaw_edge_fraction: None,
        };
        let scene = MeshScene {
            objects: vec![MeshInstance::new(&model, world_se3_object)],
            platforms: vec![(
                PlatformSpec {
                    half_x_mm: 200.0,
                    half_y_mm: 200.0,
                    thickness_mm: 10.0,
                    albedo: 0.2,
                },
                world_se3_object,
            )],
            shadows: false,
            robot: RobotOccluders::default(),
        };
        let cfg = MeshRenderConfig {
            supersample,
            ..noise_free()
        };
        let img = linear(&cache, &wc, &cam, &scene, &cfg);
        let project = |p: &Vector3<f64>| {
            camera
                .project_point(&(cam.inverse() * (world_se3_object * Point3::from(*p))))
                .unwrap()
        };
        let (pa, pb) = (project(&a), project(&b));
        let (mut sum, mut max, mut n) = (0.0, 0.0_f64, 0usize);
        let v_lo = pa.y.min(pb.y).ceil() as usize + 3;
        let v_hi = pa.y.max(pb.y).floor() as usize - 3;
        for v in v_lo.max(2)..=v_hi.min(477) {
            // Analytic crossing of the projected edge with the row centre (bisection on s).
            let (mut s0, mut s1) = (0.0, 1.0);
            let row = v as f64;
            let below = |s: f64| project(&(a + (b - a) * s)).y < row;
            let increasing = project(&a).y < project(&b).y;
            for _ in 0..60 {
                let m = 0.5 * (s0 + s1);
                if below(m) == increasing {
                    s0 = m;
                } else {
                    s1 = m;
                }
            }
            let u_true = project(&(a + (b - a) * (0.5 * (s0 + s1)))).x;
            // Coverage integral over a window across the edge: the bright side is on the left.
            let uc = u_true.round() as usize;
            let at = |u: usize| img[v * 640 + u];
            let i_in = (5..8).map(|k| at(uc - k)).sum::<f64>() / 3.0;
            let i_out = (5..8).map(|k| at(uc + k)).sum::<f64>() / 3.0;
            let (start, end) = (uc - 4, uc + 4);
            let cov: f64 = (start..=end)
                .map(|u| (at(u) - i_out) / (i_in - i_out))
                .sum();
            let u_meas = start as f64 - 0.5 + cov;
            let err = (u_meas - u_true).abs();
            sum += err;
            max = max.max(err);
            n += 1;
        }
        (sum / n as f64, max, n)
    }

    #[test]
    fn silhouette_matches_the_analytic_projection_under_distortion() {
        let mut strong = g7_camera();
        strong.distortion = DistortionParams::BrownConrady5 {
            params: BrownConrady5 {
                k1: -0.25,
                k2: 0.06,
                k3: 0.0,
                p1: 0.002,
                p2: -0.001,
                iters: 20,
            },
        };
        for (name, params) in [("g7", g7_camera()), ("strong", strong)] {
            for ss in [2u8, 4] {
                let (mean, max, rows) = silhouette_error(&params, ss);
                println!(
                    "silhouette {name} ss={ss}: mean {mean:.4} px, max {max:.4} px over {rows} rows"
                );
                assert!(rows > 300, "{rows} rows measured");
                // The coverage of an `n × n` sheared grid is quantised in steps of `1/n²`
                // of a pixel: the row error is about `1/(2n²)` at most, `1/(4n²)` on average.
                let (mean_gate, max_gate) = if ss == 2 { (0.09, 0.2) } else { (0.03, 0.08) };
                assert!(mean < mean_gate, "{name} ss={ss}: mean error {mean} px");
                assert!(max < max_gate, "{name} ss={ss}: max error {max} px");
            }
        }
    }

    #[test]
    fn same_seed_is_identical_and_seeds_differ_only_by_noise() {
        let wc = cell();
        let params = g7_camera();
        let cache = RayCache::build(&params, [640, 480]).unwrap();
        let model = ObjectModel::builtin(WorkpieceAssetId::DomeFixture);
        let pose = object_pose(&wc, 10.0, 20.0);
        let cam = camera_over(&(pose * model.center_obj_m()), 0.30);
        let scene = scene_for(model, pose, true);
        let cfg = MeshRenderConfig::default();
        let render = |seed: u64| {
            let mut rng = DeterministicRng::new(seed);
            render_mesh_scene(&cache, wc.render_context(), &cam, &scene, &cfg, &mut rng)
        };
        let (a, a2, b) = (render(7), render(7), render(8));
        assert_eq!(a.data(), a2.data());
        assert_ne!(a.data(), b.data());
        let mut rng_seq = DeterministicRng::new(7);
        let _ = render_mesh_scene(
            &cache,
            wc.render_context(),
            &cam,
            &scene,
            &cfg,
            &mut rng_seq,
        );
        let after = rng_seq.uniform_range(0.0, 1.0);
        for threads in [3, 0] {
            let mut rng = DeterministicRng::new(7);
            let threaded = render_mesh_scene(
                &cache,
                wc.render_context(),
                &cam,
                &scene,
                &MeshRenderConfig {
                    threads,
                    ..cfg.clone()
                },
                &mut rng,
            );
            assert_eq!(a.data(), threaded.data(), "threads = {threads}");
            // The generator ends in the same state: later draws do not depend on threads.
            assert_eq!(rng.uniform_range(0.0, 1.0).to_bits(), after.to_bits());
        }
        let clean = linear(&cache, &wc, &cam, &scene, &noise_free());
        // Away from saturation, both frames scatter around the same noise-free image.
        let (mut d_mean, mut d_sq, mut n) = (0.0, 0.0, 0.0);
        for ((&va, &vb), &c) in a.data().iter().zip(b.data()).zip(&clean) {
            if c > 10.0 && c < 245.0 {
                let d = f64::from(va) - f64::from(vb);
                d_mean += d;
                d_sq += d * d;
                n += 1.0;
            }
        }
        let (d_mean, d_std) = (d_mean / n, (d_sq / n).sqrt());
        assert!(d_mean.abs() < 0.05, "mean difference {d_mean}");
        // Two independent N(0, 2²) draws (plus rounding): std ≈ 2·√2.
        assert!((d_std - 2.0 * 2.0_f64.sqrt()).abs() < 0.15, "std {d_std}");
    }

    #[test]
    fn dome_cap_is_brighter_than_the_plate_and_holes_show_the_platform() {
        let wc = cell();
        let params = g7_camera();
        let camera = CalibrationBridge::to_calib_camera(&params).unwrap();
        let cache = RayCache::build(&params, [640, 480]).unwrap();
        let model = ObjectModel::builtin(WorkpieceAssetId::DomeFixture);
        let pose = object_pose(&wc, 10.0, 20.0);
        let cam = camera_over(&(pose * model.center_obj_m()), 0.30);
        let img = linear(
            &cache,
            &wc,
            &cam,
            &scene_for(model, pose, true),
            &noise_free(),
        );
        let sample = |p: Vector3<f64>| {
            let (u, v) = pixel_of(&camera, &cam, &pose, &p).expect("in view");
            img[v * 640 + u]
        };
        let cap: f64 = [[0.0, 0.0], [12.0, 5.0], [-10.0, -12.0], [-15.0, 14.0]]
            .iter()
            .map(|[x, y]| {
                let r = 0.039_584_f64;
                let (x, y) = (x * 1e-3, y * 1e-3);
                sample(Vector3::new(
                    x,
                    y,
                    0.004_416 + (r * r - x * x - y * y).sqrt(),
                ))
            })
            .sum::<f64>()
            / 4.0;
        let plate: f64 = [[45.0, 0.0], [0.0, -45.0], [-55.0, 10.0], [10.0, 55.0]]
            .iter()
            .map(|[x, y]| {
                let z = if f64::abs(*x).max(f64::abs(*y)) > 51.0 {
                    0.0035
                } else {
                    0.007
                };
                sample(Vector3::new(x * 1e-3, y * 1e-3, z))
            })
            .sum::<f64>()
            / 4.0;
        // Through-holes: the matte platform top shows at the bottom of each hole.
        let hole: f64 = [[50.0, 50.0], [-50.0, 50.0], [50.0, -50.0], [-50.0, -50.0]]
            .iter()
            .map(|[x, y]| sample(Vector3::new(x * 1e-3, y * 1e-3, 0.0)))
            .sum::<f64>()
            / 4.0;
        println!("dome: cap {cap:.1} DN, plate {plate:.1} DN, hole bottom {hole:.1} DN");
        assert!(cap > 3.0 * plate, "cap {cap} vs plate {plate}");
        assert!(cap > 60.0 && plate < 40.0, "cap {cap}, plate {plate}");
        assert!(hole > 2.0 * plate, "hole {hole} vs plate {plate}");
    }

    /// A mesh-derived model is drawn from its finer render mesh with interpolated normals: its
    /// curved surfaces shade smoothly where the tracker mesh's facets would show as steps,
    /// and the frames stay independent of the thread count.
    #[test]
    fn render_mesh_shades_smoothly_and_replaces_the_tracker_facets() {
        let wc = cell();
        let params = g7_camera();
        let camera = CalibrationBridge::to_calib_camera(&params).unwrap();
        let cache = RayCache::build(&params, [640, 480]).unwrap();
        let smooth = ObjectModel::builtin(WorkpieceAssetId::TurnedHousing);
        assert!(smooth.render_mesh.is_some());
        let faceted = ObjectModel {
            render_mesh: None,
            tolerance_m: None,
            yaw_edge_fraction: None,
            ..smooth.clone()
        };
        let pose = object_pose(&wc, 0.0, 30.0);
        let cam = camera_over(&(pose * smooth.center_obj_m()), 0.45);
        let render = |m: &ObjectModel, threads: usize| {
            let cfg = MeshRenderConfig {
                threads,
                ..noise_free()
            };
            linear(&cache, &wc, &cam, &scene_for(m, pose, true), &cfg)
        };
        let img_smooth = render(smooth, 0);
        assert_eq!(
            img_smooth,
            render(smooth, 1),
            "thread count changes the frame"
        );
        let img_faceted = render(&faceted, 0);
        assert_ne!(img_smooth, img_faceted);
        // Roughness of the shading along a line over the spherical cap (r ≤ 24 mm of 30).
        let roughness = |img: &[f64]| {
            let (r, z_top, z_apex) = (0.030_f64, 0.058_f64, 0.070_f64);
            let h = z_apex - z_top;
            let rs = (r * r + h * h) / (2.0 * h);
            let line: Vec<f64> = (0..=96)
                .filter_map(|k| {
                    let x = -0.024 + 0.048 * f64::from(k) / 96.0;
                    let z = z_apex - rs + (rs * rs - x * x).sqrt();
                    pixel_of(&camera, &cam, &pose, &Vector3::new(x, 0.0, z))
                        .map(|(u, v)| img[v * 640 + u])
                })
                .collect();
            assert_eq!(line.len(), 97, "cap in view");
            line.windows(3)
                .map(|w| (w[0] - 2.0 * w[1] + w[2]).abs())
                .sum::<f64>()
        };
        let (rs, rf) = (roughness(&img_smooth), roughness(&img_faceted));
        println!("cap shading roughness: render mesh {rs:.1}, tracker facets {rf:.1}");
        assert!(rs < 0.5 * rf, "render mesh {rs} vs facets {rf}");
    }

    /// A stripe marking is a property of the material, so it is printed on a render mesh as on
    /// the tracker facets: the frame changes, an unmarked instance renders as before.
    #[test]
    fn stripe_marking_is_printed_on_a_render_mesh() {
        let wc = cell();
        let cache = RayCache::build(&g7_camera(), [640, 480]).unwrap();
        let model = ObjectModel::builtin(WorkpieceAssetId::TurnedHousing);
        assert!(model.render_mesh.is_some());
        let pose = object_pose(&wc, 0.0, 30.0);
        let cam = camera_over(&(pose * model.center_obj_m()), 0.45);
        let plain = scene_for(model, pose, false);
        let mut marked = scene_for(model, pose, false);
        marked.objects[0].marking = Some(StripeMarking {
            material: 0,
            period_m: 0.012,
            amplitude: 0.4,
        });
        let a = linear(&cache, &wc, &cam, &plain, &noise_free());
        let b = linear(&cache, &wc, &cam, &marked, &noise_free());
        let changed = a
            .iter()
            .zip(&b)
            .filter(|(x, y)| (*x - *y).abs() > 1.0)
            .count();
        assert!(changed > 1000, "{changed} pixels changed");
        let again = linear(&cache, &wc, &cam, &plain, &noise_free());
        assert_eq!(a, again);
    }

    #[test]
    fn snowflake_white_beads_are_brighter_than_blue_and_apertures_darkest() {
        let wc = cell();
        let params = g7_camera();
        let camera = CalibrationBridge::to_calib_camera(&params).unwrap();
        let cache = RayCache::build(&params, [640, 480]).unwrap();
        let model = ObjectModel::builtin(WorkpieceAssetId::BeadSnowflake);
        let pose = object_pose(&wc, 6.0, -15.0);
        let cam = camera_over(&(pose * model.center_obj_m()), 0.30);
        let img = linear(
            &cache,
            &wc,
            &cam,
            &scene_for(model, pose, true),
            &noise_free(),
        );
        let mut sums = [0.0; 3];
        let mut counts = [0usize; 3];
        for (tri, &mat) in model.triangles.iter().zip(&model.face_material) {
            let [a, b, c] = tri.map(|i| model.positions_obj_m[i as usize]);
            if a.z < 0.004 || b.z < 0.004 || c.z < 0.004 {
                continue; // top faces only
            }
            let centroid = (a + b + c) / 3.0;
            if let Some((u, v)) = pixel_of(&camera, &cam, &pose, &centroid) {
                sums[usize::from(mat)] += img[v * 640 + u];
                counts[usize::from(mat)] += 1;
            }
        }
        let [blue, white, aperture] = [0, 1, 2].map(|m| sums[m] / counts[m] as f64);
        println!("snowflake: white {white:.1} DN, blue {blue:.1} DN, aperture {aperture:.1} DN");
        assert!(counts.iter().all(|&c| c > 50), "{counts:?}");
        assert!(white > 4.0 * blue, "white {white} vs blue {blue}");
        assert!(aperture < blue, "aperture {aperture} vs blue {blue}");
    }

    #[test]
    fn objects_shadow_the_table_and_their_platform() {
        let wc = cell();
        let params = g7_camera();
        let cache = RayCache::build(&params, [640, 480]).unwrap();
        let model = ObjectModel::builtin(WorkpieceAssetId::DomeFixture);
        let pose = object_pose(&wc, 0.0, 0.0);
        let cam = camera_over(&(pose * model.center_obj_m()), 0.45);
        let lit = linear(
            &cache,
            &wc,
            &cam,
            &scene_for(model, pose, false),
            &noise_free(),
        );
        let shadowed = linear(
            &cache,
            &wc,
            &cam,
            &scene_for(model, pose, true),
            &noise_free(),
        );
        let darker = lit
            .iter()
            .zip(&shadowed)
            .filter(|(l, s)| *s < &(*l - 2.0))
            .count();
        let brighter = lit.iter().zip(&shadowed).filter(|(l, s)| *s > l).count();
        assert_eq!(brighter, 0, "shadows only darken");
        assert!(darker > 5_000, "{darker} pixels in shadow");
    }

    fn fnv1a64(bytes: &[u8]) -> u64 {
        bytes.iter().fold(0xcbf2_9ce4_8422_2325, |h, &b| {
            (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
        })
    }

    /// The external overhead camera of the default workcell (640 × 480) and its true pose.
    fn external_camera(wc: &Workcell) -> (CameraParams, Isometry3<f64>) {
        let ext = &wc.true_calibration().inner().external;
        let q = crate::workcell::DEFAULT_INITIAL_Q;
        (
            ext.params.clone(),
            wc.resolve_true_poses(&q).world_se3_cam_ext,
        )
    }

    /// Frames without robot occluders, hashed on the code before robot occluders existed:
    /// the occluders change nothing (primitive order, RNG draws, bytes) when absent. Like the
    /// golden log hashes, values are per platform (system `libm`); others are skipped.
    #[test]
    fn frames_without_robot_occluders_are_unchanged() {
        let wc = cell();
        let wrist = RayCache::build(&g7_camera(), [640, 480]).unwrap();
        let (ext_params, ext_cam) = external_camera(&wc);
        let ext = RayCache::build(&ext_params, [640, 480]).unwrap();
        let dome = ObjectModel::builtin(WorkpieceAssetId::DomeFixture);
        let housing = ObjectModel::builtin(WorkpieceAssetId::TurnedHousing);
        let dome_pose = object_pose(&wc, 10.0, 20.0);
        let housing_pose = object_pose(&wc, 0.0, 30.0);
        let centre_pose = *wc.render_context().world_se3_table()
            * Isometry3::from_parts(
                Translation3::new(0.02, -0.03, 0.040),
                UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 0.3),
            );
        let cases = [
            (
                &wrist,
                camera_over(&(dome_pose * dome.center_obj_m()), 0.30),
                scene_for(dome, dome_pose, true),
                11,
            ),
            (
                &wrist,
                camera_over(&(housing_pose * housing.center_obj_m()), 0.45),
                scene_for(housing, housing_pose, true),
                12,
            ),
            (&ext, ext_cam, scene_for(dome, centre_pose, true), 13),
            (&ext, ext_cam, scene_for(dome, centre_pose, false), 14),
        ];
        let hashes: Vec<u64> = cases
            .iter()
            .map(|(cache, cam, scene, seed)| {
                let mut rng = DeterministicRng::new(*seed);
                let img = render_mesh_scene(
                    cache,
                    wc.render_context(),
                    cam,
                    scene,
                    &MeshRenderConfig::default(),
                    &mut rng,
                );
                fnv1a64(img.data())
            })
            .collect();
        println!("frame hashes: {hashes:#018x?}");
        let platform = format!("{}-{}", std::env::consts::ARCH, std::env::consts::OS);
        let expected: &[u64] = match platform.as_str() {
            "aarch64-macos" => &[
                0x6bf1_7698_e1c1_3a3f,
                0xa007_df42_1fab_49d1,
                0x68b6_0c25_9703_50ac,
                0x5887_3e50_fc40_4f1a,
            ],
            _ => {
                println!("no recorded frame hashes for {platform}; skipped");
                return;
            }
        };
        assert_eq!(hashes, expected);
    }

    /// A 120 × 90 × 6 mm plate held flat on the flange.
    fn held_plate() -> HeldPlateSpec {
        HeldPlateSpec {
            half_extents_m: [0.06, 0.045, 0.003],
            tool0_se3_plate: Isometry3::translation(0.0, 0.0, 0.003),
            surface: OccluderSurface::TARGET_PLATE,
        }
    }

    /// The external overhead camera of the default workcell with the arm in its default
    /// posture (wrist straight down, 0.39 m over the table centre) holding [`held_plate`]; a
    /// dome on its platform under the plate and a snowflake further out.
    struct ArmView {
        wc: Workcell,
        cache: RayCache,
        camera: CameraModel,
        cam: Isometry3<f64>,
        objects: [(&'static ObjectModel, Isometry3<f64>); 2],
        robot: RobotOccluders,
    }

    fn arm_view() -> ArmView {
        let wc = cell();
        let (params, cam) = external_camera(&wc);
        let table = *wc.render_context().world_se3_table();
        let at = |x: f64, y: f64, yaw: f64| {
            table
                * Isometry3::from_parts(
                    Translation3::new(x, y, 0.040),
                    UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw),
                )
        };
        let robot = robot_occluders(
            &wc,
            &crate::workcell::DEFAULT_INITIAL_Q,
            Some(&held_plate()),
        );
        ArmView {
            cache: RayCache::build(&params, [640, 480]).unwrap(),
            camera: CalibrationBridge::to_calib_camera(&params).unwrap(),
            cam,
            objects: [
                (
                    ObjectModel::builtin(WorkpieceAssetId::DomeFixture),
                    at(0.02, -0.03, 0.3),
                ),
                (
                    ObjectModel::builtin(WorkpieceAssetId::BeadSnowflake),
                    at(0.12, 0.10, 0.5),
                ),
            ],
            wc,
            robot,
        }
    }

    impl ArmView {
        fn scene(&self, arm: bool, shadows: bool) -> MeshScene<'static> {
            MeshScene {
                objects: self
                    .objects
                    .iter()
                    .map(|(m, p)| MeshInstance::new(m, *p))
                    .collect(),
                platforms: self
                    .objects
                    .iter()
                    .map(|(_, p)| (PlatformSpec::default(), *p))
                    .collect(),
                shadows,
                robot: if arm {
                    self.robot.clone()
                } else {
                    RobotOccluders::default()
                },
            }
        }

        /// Noise-free grey levels and sub-sample owners of the whole image, and the frame.
        fn render(&self, scene: &MeshScene<'_>) -> (Vec<f64>, Vec<u32>, Frame<'_>) {
            let r = Renderer::new(&self.cache, &noise_free());
            let frame = r.build_frame(self.wc.render_context(), &self.cam, scene);
            let mut out = vec![0.0; 640 * 480];
            let mut scratch = BandScratch::default();
            r.render_band(&frame, 0, &mut out, &mut scratch);
            (out, scratch.ids, frame)
        }

        /// Owner of the first sub-sample of the pixel nearest a world point, if in view.
        fn pixel(&self, p_world: &Point3<f64>) -> Option<usize> {
            let px = self.camera.project_point(&(self.cam.inverse() * p_world))?;
            let (u, v) = (px.x.round(), px.y.round());
            (u >= 0.0 && v >= 0.0 && u < 640.0 && v < 480.0).then(|| v as usize * 640 + u as usize)
        }
    }

    /// Whether every sub-sample of pixel `i` has the same owner, and that owner.
    fn sole_owner(ids: &[u32], i: usize) -> Option<u32> {
        let o = &ids[i * 4..i * 4 + 4];
        o.iter().all(|&x| x == o[0]).then_some(o[0])
    }

    /// Whether every sub-sample of pixel `i` is owned by a primitive with `pred`.
    fn all_owned(ids: &[u32], i: usize, pred: impl Fn(u32) -> bool) -> bool {
        ids[i * 4..i * 4 + 4].iter().all(|&x| pred(x))
    }

    #[test]
    fn arm_and_plate_occlude_and_shadow_the_overhead_view() {
        let view = arm_view();
        let (off, off_ids, off_frame) = view.render(&view.scene(false, true));
        let (on, on_ids, on_frame) = view.render(&view.scene(true, true));
        assert!(off_frame.robot_prims.is_empty());
        let robot = on_frame.robot_prims.clone();
        let is_robot = |id: u32| robot.contains(&(id as usize));
        let n_materials: usize = view.objects.iter().map(|(m, _)| m.materials.len()).sum();
        let is_object =
            |f: &Frame<'_>, id: u32| id != NO_HIT && f.prims[id as usize].surface < n_materials;

        // (a) The arm is drawn where its capsules project: samples along every capsule axis
        // in view are owned by robot primitives.
        let (mut in_view, mut on_arm, mut capsules_seen) = (0, 0, 0);
        for cap in &view.robot.capsules {
            let mut seen = false;
            for k in 1..20 {
                let p = cap.a_world + (cap.b_world - cap.a_world) * (f64::from(k) / 20.0);
                if let Some(i) = view.pixel(&p) {
                    seen = true;
                    in_view += 1;
                    on_arm += usize::from(all_owned(&on_ids, i, is_robot));
                }
            }
            capsules_seen += usize::from(seen);
        }
        println!("arm: {on_arm}/{in_view} axis samples of {capsules_seen} capsules on the arm");
        assert!(
            capsules_seen >= 2 && in_view >= 20,
            "{capsules_seen} {in_view}"
        );
        assert_eq!(on_arm, in_view);
        // The plate's corners show beside the wrist (its upward face is plate −Z: the flange
        // points down).
        let held = view.robot.held_box.unwrap();
        let plate_surface = on_frame.surfaces.len() - 1;
        let corners_on_plate = [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)]
            .iter()
            .filter(|(sx, sy)| {
                let p = held.world_se3_box * Point3::new(sx * 0.055, sy * 0.04, -0.003);
                let i = view.pixel(&p).expect("plate in view");
                all_owned(&on_ids, i, |id| {
                    id != NO_HIT && on_frame.prims[id as usize].surface == plate_surface
                })
            })
            .count();
        assert!(
            corners_on_plate >= 2,
            "{corners_on_plate} plate corners seen"
        );

        // (b) Workpiece pixels behind the arm and plate are replaced by them.
        let n = 640 * 480;
        let hidden: Vec<usize> = (0..n)
            .filter(|&i| {
                sole_owner(&off_ids, i).is_some_and(|id| is_object(&off_frame, id))
                    && all_owned(&on_ids, i, is_robot)
            })
            .collect();
        let dome_centre = view.objects[0].1 * view.objects[0].0.center_obj_m();
        let dome_px = view.pixel(&dome_centre).unwrap();
        println!("{} workpiece pixels hidden by the robot", hidden.len());
        assert!(hidden.len() > 2_000, "{}", hidden.len());
        assert!(
            hidden.contains(&dome_px),
            "the dome centre is behind the plate"
        );
        let changed = hidden
            .iter()
            .filter(|&&i| (on[i] - off[i]).abs() > 1.0)
            .count();
        assert!(
            changed * 10 > hidden.len() * 9,
            "{changed} of {}",
            hidden.len()
        );

        // (c) The robot shadows the table: background pixels (table) in both frames get
        // darker. Only the shadow mask's texel grid moves elsewhere (it now covers the arm's
        // shadow too), which shifts the bilinear edges of the workpieces' own shadows by a
        // fraction of a 2 mm texel.
        let table_px: Vec<usize> = (0..n)
            .filter(|&i| {
                sole_owner(&off_ids, i) == Some(NO_HIT) && sole_owner(&on_ids, i) == Some(NO_HIT)
            })
            .collect();
        let darker = table_px.iter().filter(|&&i| on[i] < off[i] - 2.0).count();
        let brighter = table_px.iter().filter(|&&i| on[i] > off[i] + 1.0).count();
        let mean_drop = table_px
            .iter()
            .filter(|&&i| on[i] < off[i] - 2.0)
            .map(|&i| off[i] - on[i])
            .sum::<f64>()
            / darker.max(1) as f64;
        println!(
            "table: {darker} px darker (mean {mean_drop:.1} DN), {brighter} brighter by > 1 DN, of {}",
            table_px.len()
        );
        assert!(
            darker > 5_000,
            "{darker} table pixels in the robot's shadow"
        );
        assert!(brighter * 100 < darker, "{brighter} brighter");

        // Without shadows the arm only occludes: the visible table is unchanged.
        let (off_ns, off_ns_ids, _) = view.render(&view.scene(false, false));
        let (on_ns, on_ns_ids, _) = view.render(&view.scene(true, false));
        for i in 0..n {
            if sole_owner(&off_ns_ids, i) == Some(NO_HIT)
                && sole_owner(&on_ns_ids, i) == Some(NO_HIT)
            {
                assert_eq!(off_ns[i].to_bits(), on_ns[i].to_bits(), "pixel {i}");
            }
        }

        // Workpieces in the robot's shadow get darker, and none get brighter.
        let obj_px: Vec<usize> = (0..n)
            .filter(|&i| {
                sole_owner(&off_ids, i).is_some_and(|id| is_object(&off_frame, id))
                    && sole_owner(&on_ids, i) == sole_owner(&off_ids, i)
            })
            .collect();
        let obj_darker = obj_px.iter().filter(|&&i| on[i] < off[i] - 2.0).count();
        let obj_brighter = obj_px.iter().filter(|&&i| on[i] > off[i] + 1e-9).count();
        println!(
            "workpieces: {obj_darker} px darker of {} visible",
            obj_px.len()
        );
        assert_eq!(obj_brighter, 0);
        assert!(obj_darker > 200, "{obj_darker}");
    }

    /// A convex caster's shadow, filled as the hull of its projected vertices, is the union
    /// of its light-facing triangles' shadows, up to texel centres on the outline.
    #[test]
    fn convex_shadow_matches_the_triangle_shadows() {
        let wc = cell();
        let lights = shadow_lights(wc.render_context());
        let cap = ArmCapsule {
            name: "test".into(),
            a_world: Point3::new(-0.10, 0.05, 0.25),
            b_world: Point3::new(0.15, -0.02, 0.40),
            radius_m: 0.038,
        };
        // Built in the table frame directly.
        let mesh = capsule_mesh(&cap);
        let tris: Vec<[Point3<f64>; 3]> = mesh
            .triangles
            .iter()
            .map(|t| t.map(|i| Point3::from(mesh.positions_obj_m[i as usize])))
            .collect();
        let hull = [ConvexCaster {
            pts: mesh
                .positions_obj_m
                .iter()
                .map(|p| Point3::from(*p))
                .collect(),
            tris: mesh.triangles.clone(),
        }];
        let id = Isometry3::identity();
        let by_tris = ShadowMask::build_all(&[(id, 0.0, &tris[..], &[], None)], &lights, 1);
        let by_hull = ShadowMask::build_all(&[(id, 0.0, &[], &hull[..], None)], &lights, 3);
        let (a, b) = (&by_tris[0], &by_hull[0]);
        assert_eq!((a.nx, a.ny, a.origin), (b.nx, b.ny, b.origin));
        let shadowed = a.lit.iter().filter(|&&l| l < 1.0).count();
        let differ = a.lit.iter().zip(&b.lit).filter(|(x, y)| x != y).count();
        println!("{differ} of {shadowed} shadowed texels differ");
        assert!(shadowed > 10_000);
        assert!(differ * 1000 < shadowed, "{differ} of {shadowed}");
    }

    #[test]
    fn convex_hull_2d_drops_interior_and_collinear_points() {
        let mut pts = vec![
            [0.0, 0.0],
            [2.0, 0.0],
            [1.0, 0.0],
            [2.0, 2.0],
            [0.0, 2.0],
            [1.0, 1.0],
            [0.5, 1.5],
            [2.0, 2.0],
        ];
        let hull = convex_hull_2d(&mut pts);
        assert_eq!(hull, vec![[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]]);
        // Fill: the 4 x 4 texel centres of a 10 x 10 grid inside the square, as two triangles.
        let l = MaskLayout {
            origin: [-0.5, -0.5],
            nx: 10,
            ny: 10,
            texel: 0.5,
        };
        let mut bits = vec![0u32; 100];
        raster_convex_2d(&mut bits, &l, &hull, 1);
        let mut tri_bits = vec![0u32; 100];
        for t in [[hull[0], hull[1], hull[2]], [hull[0], hull[2], hull[3]]] {
            raster_triangle_2d(&mut tri_bits, 10, 10, l.origin, l.texel, &t, 1);
        }
        assert_eq!(bits, tri_bits);
        assert_eq!(bits.iter().filter(|&&b| b == 1).count(), 16);
    }

    #[test]
    fn arm_frames_are_independent_of_the_thread_count() {
        let view = arm_view();
        let scene = view.scene(true, true);
        let render = |threads: usize| {
            let mut rng = DeterministicRng::new(21);
            let img = render_mesh_scene(
                &view.cache,
                view.wc.render_context(),
                &view.cam,
                &scene,
                &MeshRenderConfig {
                    threads,
                    ..MeshRenderConfig::default()
                },
                &mut rng,
            );
            (img, rng.uniform_range(0.0, 1.0).to_bits())
        };
        let (one, after) = render(1);
        for threads in [2, 5, 0] {
            let (many, after_many) = render(threads);
            assert_eq!(one.data(), many.data(), "threads = {threads}");
            assert_eq!(after, after_many, "threads = {threads}");
        }
    }

    /// An empty `RobotOccluders` (whatever its surface) is no robot: same bytes and RNG state.
    #[test]
    fn empty_robot_renders_as_no_robot() {
        let view = arm_view();
        let render = |scene: &MeshScene<'_>| {
            let mut rng = DeterministicRng::new(5);
            let img = render_mesh_scene(
                &view.cache,
                view.wc.render_context(),
                &view.cam,
                scene,
                &MeshRenderConfig::default(),
                &mut rng,
            );
            (img, rng.uniform_range(0.0, 1.0).to_bits())
        };
        let plain = view.scene(false, true);
        let mut empty = view.scene(false, true);
        empty.robot = RobotOccluders {
            capsules: Vec::new(),
            arm_surface: OccluderSurface::TARGET_PLATE,
            held_box: None,
        };
        let (a, ra) = render(&plain);
        let (b, rb) = render(&empty);
        assert_eq!(a.data(), b.data());
        assert_eq!(ra, rb);
        let (c, _) = render(&view.scene(true, true));
        assert_ne!(a.data(), c.data());
    }

    #[test]
    fn motion_blur_averages_sub_exposure_poses() {
        let wc = cell();
        let params = g7_camera();
        let cache = RayCache::build(&params, [640, 480]).unwrap();
        let model = ObjectModel::builtin(WorkpieceAssetId::DomeFixture);
        let pose = object_pose(&wc, 5.0, 0.0);
        let cam = camera_over(&(pose * model.center_obj_m()), 0.30);
        let cfg = MeshRenderConfig {
            exposure_s: 0.02,
            blur_samples: 5,
            ..noise_free()
        };
        let moving = |dt: f64| {
            let p =
                Isometry3::from_parts(Translation3::new(0.5 * dt, 0.0, 0.0), Default::default())
                    * pose;
            (cam, scene_for(model, p, false))
        };
        let mut rng = DeterministicRng::new(1);
        let blurred =
            render_mesh_scene_blurred(&cache, wc.render_context(), &cfg, &mut rng, moving);
        let mut rng = DeterministicRng::new(1);
        let sharp = render_mesh_scene(
            &cache,
            wc.render_context(),
            &cam,
            &scene_for(model, pose, false),
            &cfg,
            &mut rng,
        );
        let mut rng = DeterministicRng::new(1);
        let still = render_mesh_scene_blurred(&cache, wc.render_context(), &cfg, &mut rng, |_| {
            (cam, scene_for(model, pose, false))
        });
        assert_eq!(sharp.data(), still.data(), "a static scene does not blur");
        // 10 mm of travel at ~1040 px / 0.3 m smears edges over ~35 px: intermediate grey
        // levels appear where the sharp frame has a step.
        let changed = sharp
            .data()
            .iter()
            .zip(blurred.data())
            .filter(|(a, b)| a.abs_diff(**b) > 5)
            .count();
        assert!(changed > 5_000, "{changed} pixels changed by blur");
    }

    /// Timing in release:
    /// `cargo test --release -p vg-sim mesh_render::tests::timing -- --ignored --nocapture`.
    #[test]
    #[ignore = "timing; run in release"]
    fn timing() {
        let wc = cell();
        let params = g7_camera();
        let cache = RayCache::build(&params, [640, 480]).unwrap();
        let _ = cache.subpixel_rays(2);
        for id in WorkpieceAssetId::ALL {
            let model = ObjectModel::builtin(id);
            let pose = object_pose(&wc, 10.0, 20.0);
            let cam = camera_over(&(pose * model.center_obj_m()), 0.30);
            for shadows in [false, true] {
                let scene = scene_for(model, pose, shadows);
                for threads in [1, 4, 0] {
                    let cfg = MeshRenderConfig {
                        threads,
                        ..MeshRenderConfig::default()
                    };
                    let mut rng = DeterministicRng::new(3);
                    let n = 30;
                    let t0 = std::time::Instant::now();
                    for _ in 0..n {
                        let img = render_mesh_scene(
                            &cache,
                            wc.render_context(),
                            &cam,
                            &scene,
                            &cfg,
                            &mut rng,
                        );
                        std::hint::black_box(img);
                    }
                    let ms = t0.elapsed().as_secs_f64() * 1e3 / f64::from(n);
                    println!(
                        "{id:?} ({} triangles), 640x480, 2x2 supersampling, shadows {shadows}, threads {threads}: {ms:.2} ms/frame",
                        model.triangles.len()
                    );
                }
                let cfg = MeshRenderConfig::default();
                let r = Renderer::new(&cache, &cfg);
                let t = std::time::Instant::now();
                let frame = r.build_frame(wc.render_context(), &cam, &scene);
                let t_build = t.elapsed();
                // The whole image as one band, on this thread.
                let t = std::time::Instant::now();
                let mut out = vec![0.0; cache.width() * cache.height()];
                let mut scratch = BandScratch::default();
                r.render_band(&frame, 0, &mut out, &mut scratch);
                let t_band = t.elapsed();
                let ids = &scratch.ids;
                let hit = ids.iter().filter(|&&i| i != NO_HIT).count();
                println!(
                    "  build {t_build:?}, raster + vertex irradiance + shade {t_band:?}; {:.0} % sub-samples on geometry",
                    100.0 * hit as f64 / ids.len() as f64
                );
            }
        }
        let mut rng = DeterministicRng::new(3);
        let t0 = std::time::Instant::now();
        let n = 20;
        for _ in 0..n {
            let img = render_planar_image(
                &cache,
                wc.render_context(),
                &camera_over(
                    &(wc.render_context().world_se3_table() * Point3::origin()),
                    0.3,
                ),
                wc.render_context().world_se3_table(),
                &SceneShapeSpec::single(PlanarShape::default_kidney()),
                &RenderConfig::default(),
                &mut rng,
            );
            std::hint::black_box(img);
        }
        println!(
            "reference: lit planar renderer, same camera: {:.2} ms/frame",
            t0.elapsed().as_secs_f64() * 1e3 / f64::from(n)
        );
    }

    /// Example frames: `VG_MESH_PNG_DIR=<dir> cargo test --release -p vg-sim
    /// mesh_render::tests::write_example_pngs -- --ignored --nocapture`.
    #[test]
    #[ignore = "writes PNG files"]
    fn write_example_pngs() {
        let dir = std::env::var("VG_MESH_PNG_DIR")
            .map_or_else(|_| std::env::temp_dir(), std::path::PathBuf::from);
        let write = |name: &str, img: &Image<u8>| {
            let path = dir.join(name);
            let file = std::fs::File::create(&path).unwrap();
            let mut enc = png::Encoder::new(std::io::BufWriter::new(file), 640, 480);
            enc.set_color(png::ColorType::Grayscale);
            enc.set_depth(png::BitDepth::Eight);
            enc.write_header()
                .unwrap()
                .write_image_data(img.data())
                .unwrap();
            println!("wrote {}", path.display());
        };
        // The external overhead camera with and without the arm holding a plate.
        let view = arm_view();
        for (arm, name) in [
            (false, "mesh_render_overhead.png"),
            (true, "mesh_render_overhead_arm.png"),
        ] {
            let mut rng = DeterministicRng::new(1);
            let img = render_mesh_scene(
                &view.cache,
                view.wc.render_context(),
                &view.cam,
                &view.scene(arm, true),
                &MeshRenderConfig::default(),
                &mut rng,
            );
            write(name, &img);
        }
        let wc = cell();
        let params = g7_camera();
        let cache = RayCache::build(&params, [640, 480]).unwrap();
        for (id, tilt) in [
            (WorkpieceAssetId::DomeFixture, 10.0),
            (WorkpieceAssetId::BeadSnowflake, 6.0),
        ] {
            let model = ObjectModel::builtin(id);
            let pose = object_pose(&wc, tilt, 20.0);
            let cam = camera_over(&(pose * model.center_obj_m()), 0.30);
            let mut rng = DeterministicRng::new(1);
            let img = render_mesh_scene(
                &cache,
                wc.render_context(),
                &cam,
                &scene_for(model, pose, true),
                &MeshRenderConfig::default(),
                &mut rng,
            );
            write(&format!("mesh_render_{}.png", id.slug()), &img);
        }
        // The turned housing, lit and photometric (machined aluminium).
        let (scene_model, pose, cam) = housing_view(&wc);
        let scene = housing_scene(&scene_model, pose, true);
        for (cfg, name) in [
            (MeshRenderConfig::default(), "mesh_render_housing_lit.png"),
            (photometric_cfg(true), "mesh_render_housing_photometric.png"),
        ] {
            let mut rng = DeterministicRng::new(1);
            let img = render_mesh_scene(&cache, wc.render_context(), &cam, &scene, &cfg, &mut rng);
            write(name, &img);
        }
    }

    /// The turned housing on its 240 mm dark platform, tilted 5°, from 0.45 m.
    pub(super) fn housing_view(wc: &Workcell) -> (ObjectModel, Isometry3<f64>, Isometry3<f64>) {
        let model = ObjectModel::builtin(WorkpieceAssetId::TurnedHousing).clone();
        let pose = object_pose(wc, 5.0, 20.0);
        let cam = camera_over(&(pose * model.center_obj_m()), 0.45);
        (model, pose, cam)
    }

    pub(super) fn housing_scene(
        model: &ObjectModel,
        pose: Isometry3<f64>,
        shadows: bool,
    ) -> MeshScene<'_> {
        MeshScene {
            objects: vec![MeshInstance::new(model, pose)],
            platforms: vec![(
                PlatformSpec {
                    half_x_mm: 120.0,
                    half_y_mm: 120.0,
                    thickness_mm: 12.0,
                    albedo: 0.15,
                },
                pose,
            )],
            shadows,
            robot: RobotOccluders::default(),
        }
    }

    /// Photometric settings of the housing showcase: machined aluminium under the overhead
    /// panel, focused at the stand-off.
    pub(super) fn photometric_cfg(noise: bool) -> MeshRenderConfig {
        MeshRenderConfig {
            photometric: Some(PhotometricConfig {
                object_material: Some(
                    crate::photometric::PhotometricMaterialPreset::MachinedAluminum,
                ),
                focus_distance_m: 0.45,
                enable_emva1288_noise: noise,
                ..PhotometricConfig::default()
            }),
            ..MeshRenderConfig::default()
        }
    }

    #[test]
    #[ignore = "timing, run with --release --nocapture"]
    fn photometric_timing() {
        let wc = cell();
        let cache = RayCache::build(&g7_camera(), [640, 480]).unwrap();
        let (model, pose, cam) = housing_view(&wc);
        let scene = housing_scene(&model, pose, true);
        let best_of = |f: &mut dyn FnMut()| {
            (0..5)
                .map(|_| {
                    let t = std::time::Instant::now();
                    f();
                    t.elapsed().as_secs_f64() * 1e3
                })
                .fold(f64::INFINITY, f64::min)
        };
        for threads in [1, 0] {
            for (name, base) in [
                ("lit", MeshRenderConfig::default()),
                ("photometric", photometric_cfg(true)),
            ] {
                let cfg = MeshRenderConfig { threads, ..base };
                let mut rng = DeterministicRng::new(3);
                let ms = best_of(&mut || {
                    std::hint::black_box(render_mesh_scene(
                        &cache,
                        wc.render_context(),
                        &cam,
                        &scene,
                        &cfg,
                        &mut rng,
                    ));
                });
                println!("housing {name}, threads {threads}: {ms:.1} ms");
            }
            let cfg = MeshRenderConfig {
                threads,
                ..photometric_cfg(true)
            };
            let r = Renderer::new(&cache, &cfg);
            let mut exact_r = Renderer::new(&cache, &cfg);
            exact_r.photo_exact = true;
            let frame = r.build_frame(wc.render_context(), &cam, &scene);
            let build = best_of(&mut || {
                std::hint::black_box(r.build_frame(wc.render_context(), &cam, &scene));
            });
            let shade = best_of(&mut || {
                std::hint::black_box(r.render_frame(&frame));
            });
            let exact = best_of(&mut || {
                std::hint::black_box(exact_r.render_frame(&frame));
            });
            println!("  build {build:.1} ms, shade {shade:.1} ms (exact {exact:.1} ms)");
        }
    }

    /// The lit model with the photometric lens PSF (`lit_lens_psf`, an isolation arm of the
    /// `g7-photometric` study): the same mean grey level, softer edges.
    #[test]
    fn lit_lens_psf_blurs_the_lit_frame() {
        let wc = cell();
        let cache = RayCache::build(&g7_camera(), [640, 480]).unwrap();
        let (model, pose, cam) = housing_view(&wc);
        let scene = housing_scene(&model, pose, true);
        let render = |lens: Option<PhotometricConfig>| {
            let cfg = MeshRenderConfig {
                noise_std_dn: 0.0,
                lit_lens_psf: lens,
                ..MeshRenderConfig::default()
            };
            let mut rng = DeterministicRng::new(5);
            render_mesh_scene(&cache, wc.render_context(), &cam, &scene, &cfg, &mut rng)
        };
        let sharp = render(None);
        let soft = render(photometric_cfg(false).photometric);
        let (w, h) = (sharp.width(), sharp.height());
        let mean = |img: &Image<u8>| {
            img.data().iter().map(|&v| f64::from(v)).sum::<f64>() / (w * h) as f64
        };
        let max_step = |img: &Image<u8>| {
            let d = img.data();
            (0..h)
                .flat_map(|y| (1..w).map(move |x| (y, x)))
                .map(|(y, x)| (i32::from(d[y * w + x]) - i32::from(d[y * w + x - 1])).abs())
                .max()
                .unwrap()
        };
        println!(
            "lit {:.3} DN, largest step {}; with the lens PSF {:.3} DN, largest step {}",
            mean(&sharp),
            max_step(&sharp),
            mean(&soft),
            max_step(&soft)
        );
        assert_ne!(sharp.data(), soft.data());
        assert!((mean(&sharp) - mean(&soft)).abs() < 0.5);
        assert!(max_step(&soft) < max_step(&sharp));
    }

    /// The shading lattice against shading every pixel exactly, compared after the lens PSF
    /// and without clipping at full well, in 8-bit grey levels of the default sensor: on the
    /// housing showcase view (workpiece, platform and table) at the default 2 ms and at the
    /// preset's 0.4 ms exposure, under the coaxial ring (3 mm emitters: the narrowest
    /// specular lobes, `α_eff ≈ α`), and on the overhead view of the dome and the snowflake,
    /// where the matte background on the coarse 4-pixel lattice (tabletop, floor, platforms)
    /// fills most of the frame. Separately bounded: pixels near image edges (within 2 px of an
    /// exact-image gradient of at least 6 grey levels per pixel, the tracker's
    /// `min_gradient`), where the tracker samples.
    #[test]
    fn photometric_lattice_matches_exact_shading() {
        struct Case<'a> {
            name: &'a str,
            exposure_ms: f64,
            rig: crate::photometric::PhotometricLightRig,
            /// Bounds: mean and max error over the frame, pixels off by more than a level,
            /// max error near edges (grey levels), largest relative error where the exact
            /// image is brighter than 10 levels.
            mean: f64,
            max: f64,
            over: usize,
            edge_max: f64,
            rel: f64,
        }
        let check = |case: &Case<'_>,
                     cache: &RayCache,
                     ctx: &CellRenderContext,
                     cam: &Isometry3<f64>,
                     scene: &MeshScene<'_>|
         -> f64 {
            let mut cfg = photometric_cfg(false);
            let p_cfg = cfg.photometric.as_mut().unwrap();
            p_cfg.exposure_ms = case.exposure_ms;
            p_cfg.light_rig = case.rig;
            let p_cfg = p_cfg.clone();
            let (w, h) = (cache.width(), cache.height());
            let r = Renderer::new(cache, &cfg);
            let mut exact_r = Renderer::new(cache, &cfg);
            exact_r.photo_exact = true;
            let frame = r.build_frame(ctx, cam, scene);
            let info = photometric::FrameInfo::of(scene, cam);
            let lattice =
                photometric::blur(cache, &p_cfg, &r.render_frame(&frame), &info, 0).into_owned();
            let exact = photometric::blur(cache, &p_cfg, &exact_r.render_frame(&frame), &info, 0)
                .into_owned();
            // Share of pixels whose first sub-sample sees the matte background.
            let mut out = vec![0.0; w * h];
            let mut scratch = BandScratch::default();
            r.render_band(&frame, 0, &mut out, &mut scratch);
            let n_sub = scratch.ids.len() / (w * h);
            let background = (0..w * h)
                .filter(|&i| {
                    let id = scratch.ids[i * n_sub];
                    id == NO_HIT
                        || frame.surfaces[frame.prims[id as usize].surface].kind
                            == SurfaceKind::Platform
                })
                .count() as f64
                / (w * h) as f64;
            // Photo-electrons per 8-bit grey level of the default sensor.
            let spec = crate::photometric::build_camera_spec(w, h, cache.intrinsics(), &p_cfg);
            let per_level = 4095.0 / 255.0 / spec.gain_dn_per_e.value;
            let full = spec.full_well_e.value;
            let levels: Vec<f64> = lattice
                .iter()
                .zip(&exact)
                .map(|(a, b)| (a - b).abs() / per_level)
                .collect();
            // Edge pixels: the exact image as the sensor clips it, central differences.
            let grey = |i: usize| exact[i].min(full) / per_level;
            let mut strong = vec![false; w * h];
            for y in 1..h - 1 {
                for x in 1..w - 1 {
                    let i = y * w + x;
                    let gx = 0.5 * (grey(i + 1) - grey(i - 1));
                    let gy = 0.5 * (grey(i + w) - grey(i - w));
                    strong[i] = gx.hypot(gy) >= 6.0;
                }
            }
            let near_edge = |i: usize| {
                let (x, y) = (i % w, i / w);
                (y.saturating_sub(2)..(y + 3).min(h))
                    .any(|yy| (x.saturating_sub(2)..(x + 3).min(w)).any(|xx| strong[yy * w + xx]))
            };
            let edge: Vec<f64> = (0..w * h)
                .filter(|&i| near_edge(i))
                .map(|i| levels[i])
                .collect();
            let mean = levels.iter().sum::<f64>() / levels.len() as f64;
            let max = levels.iter().copied().fold(0.0, f64::max);
            let over = levels.iter().filter(|&&l| l > 1.0).count();
            let edge_max = edge.iter().copied().fold(0.0, f64::max);
            let edge_mean = edge.iter().sum::<f64>() / edge.len().max(1) as f64;
            let peak = exact.iter().copied().fold(0.0, f64::max) / per_level;
            // Relative error where the exact image is brighter than 10 grey levels.
            let rel = levels
                .iter()
                .zip(&exact)
                .filter(|&(_, &e)| e >= 10.0 * per_level)
                .map(|(l, &e)| l * per_level / e)
                .fold(0.0, f64::max);
            println!(
                "{}: background {:.1} % of pixels; lattice vs exact after the PSF, unclipped: \
                 mean {mean:.4} levels, max {max:.2}, {over} pixels off by more than a level; \
                 {} edge pixels: mean {edge_mean:.4}, max {edge_max:.2}; brightest pixel \
                 {peak:.0} levels; largest relative error above 10 levels {:.2} %",
                case.name,
                100.0 * background,
                edge.len(),
                100.0 * rel,
            );
            assert!(mean < case.mean, "{}: mean {mean}", case.name);
            assert!(max < case.max, "{}: max {max}", case.name);
            assert!(
                over <= case.over,
                "{}: {over} pixels off by more than a level",
                case.name
            );
            assert!(!edge.is_empty(), "{}: no edge pixels", case.name);
            assert!(
                edge_max < case.edge_max,
                "{}: edge max {edge_max}",
                case.name
            );
            assert!(rel < case.rel, "{}: relative {rel}", case.name);
            background
        };
        use crate::photometric::PhotometricLightRig::{CoaxialRing, OverheadPanel};
        let wc = cell();
        let cache = RayCache::build(&g7_camera(), [640, 480]).unwrap();
        let (model, pose, cam) = housing_view(&wc);
        let scene = housing_scene(&model, pose, true);
        // Bounds about 1.5 times the errors measured on 2026-12-10 (in brackets).
        for case in [
            Case {
                name: "housing, panel, 2 ms",
                exposure_ms: 2.0,
                rig: OverheadPanel,
                mean: 0.01,    // 0.0061
                max: 2.5,      // 1.57
                over: 120,     // 72
                edge_max: 2.0, // 1.26
                rel: 0.045,    // 3.0 %
            },
            Case {
                name: "housing, panel, 0.4 ms",
                exposure_ms: 0.4,
                rig: OverheadPanel,
                mean: 0.004,   // 0.0021
                max: 1.0,      // 0.63
                over: 5,       // 0
                edge_max: 0.8, // 0.47
                rel: 0.04,     // 2.5 %
            },
            // The coaxial highlights reach about 40,000 levels (160 times full well), so the
            // absolute errors are large where the sensor clips; the relative bound is the test.
            Case {
                name: "housing, coaxial ring, 0.4 ms",
                exposure_ms: 0.4,
                rig: CoaxialRing,
                mean: 0.06,     // 0.0362
                max: 1000.0,    // 647
                over: 1200,     // 801
                edge_max: 40.0, // 24.7
                rel: 0.04,      // 2.7 %
            },
        ] {
            check(&case, &cache, wc.render_context(), &cam, &scene);
        }
        let view = arm_view();
        let background = check(
            &Case {
                name: "overhead, panel, 2 ms",
                exposure_ms: 2.0,
                rig: OverheadPanel,
                mean: 0.004,   // 0.0020
                max: 1.5,      // 0.98
                over: 5,       // 0
                edge_max: 1.5, // 0.98
                rel: 0.03,     // 1.8 %
            },
            &view.cache,
            view.wc.render_context(),
            &view.cam,
            &view.scene(false, true),
        );
        assert!(background > 0.8, "background share {background}");
    }

    /// Mean photo-electrons over a pixel box of an exactly shaded photometric frame.
    fn box_mean(img: &[f64], w: usize, (x, y): (usize, usize), r: usize) -> f64 {
        let mut sum = 0.0;
        for yy in y - r..=y + r {
            for xx in x - r..=x + r {
                sum += img[yy * w + xx];
            }
        }
        sum / ((2 * r + 1) * (2 * r + 1)) as f64
    }

    /// Photo-electrons of an exactly shaded photometric frame, without readout.
    fn photo_electrons(
        wc: &Workcell,
        cache: &RayCache,
        cam: &Isometry3<f64>,
        scene: &MeshScene<'_>,
    ) -> Vec<f64> {
        let cfg = photometric_cfg(false);
        let mut r = Renderer::new(cache, &cfg);
        r.photo_exact = true;
        let frame = r.build_frame(wc.render_context(), cam, scene);
        r.render_frame(&frame)
    }

    /// The housing's body and bosses shadow its own flange: object pixels there are darker
    /// with shadows on than off, while the top of the cap, open to the whole panel, is not.
    #[test]
    fn photometric_self_shadow_darkens_occluded_geometry() {
        let wc = cell();
        let cache = RayCache::build(&g7_camera(), [640, 480]).unwrap();
        let (model, pose, cam) = housing_view(&wc);
        // Without the platform and table in the comparison: object pixels only.
        let scene = |shadows| MeshScene {
            objects: vec![MeshInstance::new(&model, pose)],
            platforms: Vec::new(),
            shadows,
            robot: RobotOccluders::default(),
        };
        let bare = photo_electrons(
            &wc,
            &cache,
            &cam,
            &MeshScene {
                objects: Vec::new(),
                ..scene(true)
            },
        );
        let lit = photo_electrons(&wc, &cache, &cam, &scene(false));
        let shadowed = photo_electrons(&wc, &cache, &cam, &scene(true));
        let on_object = |i: usize| (lit[i] - bare[i]).abs() > 1e-9 * bare[i].max(1.0);
        let darker = (0..lit.len())
            .filter(|&i| on_object(i) && shadowed[i] < 0.9 * lit[i])
            .count();
        assert!(
            darker > 200,
            "only {darker} object pixels darkened by self-shadowing"
        );
        assert!(
            shadowed
                .iter()
                .zip(&lit)
                .all(|(s, l)| *s <= *l + 1e-6 * l.max(1.0))
        );
        // The top of the cap, at the image centre, is lit by the whole panel either way.
        let w = cache.width();
        let c = (w / 2, cache.height() / 2);
        let (a, b) = (box_mean(&lit, w, c, 2), box_mean(&shadowed, w, c, 2));
        assert!((a - b).abs() <= 0.02 * a, "{a} vs {b}");
    }

    /// Peak-to-valley ripple of the brightest highlight within `radius` pixels of the image
    /// centre: along the row and the column through its peak, over the run of pixels above a
    /// quarter of the peak, `1 − mean(valleys) / mean(peaks)` of the profile's local extrema
    /// (0 for a single smooth peak). Also returns the peak and the summed electrons of the
    /// highlight's 121 × 121 window.
    fn highlight_ripple(img: &[f64], w: usize, h: usize, radius: usize) -> (f64, f64, f64) {
        let (cx, cy) = (w / 2, h / 2);
        let mut best = (0, 0, f64::NEG_INFINITY);
        for y in cy - radius..cy + radius {
            for x in cx - radius..cx + radius {
                if img[y * w + x] > best.2 {
                    best = (x, y, img[y * w + x]);
                }
            }
        }
        let (px, py, peak) = best;
        let ripple_of = |profile: &[f64], at: usize| -> (Vec<f64>, Vec<f64>) {
            let floor = 0.25 * peak;
            let (mut lo, mut hi) = (at, at);
            while lo > 0 && profile[lo - 1] > floor {
                lo -= 1;
            }
            while hi + 1 < profile.len() && profile[hi + 1] > floor {
                hi += 1;
            }
            let (mut peaks, mut valleys) = (Vec::new(), Vec::new());
            for i in lo + 1..hi {
                let (a, b, c) = (profile[i - 1], profile[i], profile[i + 1]);
                if b > a && b >= c {
                    peaks.push(b);
                } else if b < a && b <= c {
                    valleys.push(b);
                }
            }
            (peaks, valleys)
        };
        let row: Vec<f64> = (0..w).map(|x| img[py * w + x]).collect();
        let col: Vec<f64> = (0..h).map(|y| img[y * w + px]).collect();
        let (mut peaks, mut valleys) = ripple_of(&row, px);
        let (p2, v2) = ripple_of(&col, py);
        peaks.extend(p2);
        valleys.extend(v2);
        let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
        let ripple = if valleys.is_empty() {
            0.0
        } else {
            1.0 - mean(&valleys) / mean(&peaks)
        };
        let mut sum = 0.0;
        for y in py.saturating_sub(60)..(py + 61).min(h) {
            for x in px.saturating_sub(60)..(px + 61).min(w) {
                sum += img[y * w + x];
            }
        }
        (ripple, peak, sum)
    }

    /// The highlight of the panel on the housing's dome, and on the dome fixture, is one
    /// smooth spot, not the grid of the panel's 4 × 4 samples.
    #[test]
    fn photometric_dome_highlight_has_no_sample_grid() {
        let wc = cell();
        let cache = RayCache::build(&g7_camera(), [640, 480]).unwrap();
        let (model, pose, cam) = housing_view(&wc);
        let e = photo_electrons(&wc, &cache, &cam, &housing_scene(&model, pose, true));
        let (ripple, peak, sum) = highlight_ripple(&e, 640, 480, 80);
        println!(
            "housing dome highlight: ripple {ripple:.3}, peak {peak:.0} e-, window sum {sum:.4e} e-"
        );
        // The dome fixture, as machined aluminium too.
        let model = ObjectModel::builtin(WorkpieceAssetId::DomeFixture);
        let pose = object_pose(&wc, 10.0, 20.0);
        let cam = camera_over(&(pose * model.center_obj_m()), 0.30);
        let e = photo_electrons(&wc, &cache, &cam, &scene_for(model, pose, true));
        let (r2, peak2, sum2) = highlight_ripple(&e, 640, 480, 120);
        println!(
            "dome fixture highlight: ripple {r2:.3}, peak {peak2:.0} e-, window sum {sum2:.4e} e-"
        );
        // Equal-area sample disks left 22 % and 23 %.
        assert!(ripple < 0.05, "housing dome ripple {ripple}");
        assert!(r2 < 0.05, "dome fixture ripple {r2}");
    }

    /// The object casts a shadow on the table beside it: the table next to the object is
    /// darker with shadows on, the table far from it is not.
    #[test]
    fn photometric_object_casts_shadow_on_table() {
        let wc = cell();
        let cache = RayCache::build(&g7_camera(), [640, 480]).unwrap();
        let model = ObjectModel::builtin(WorkpieceAssetId::TurnedHousing).clone();
        let pose = object_pose(&wc, 0.0, 0.0);
        let cam = camera_over(&(pose * model.center_obj_m()), 0.6);
        let scene = |shadows| MeshScene {
            objects: vec![MeshInstance::new(&model, pose)],
            platforms: Vec::new(),
            shadows,
            robot: RobotOccluders::default(),
        };
        let bare = photo_electrons(
            &wc,
            &cache,
            &cam,
            &MeshScene {
                objects: Vec::new(),
                ..scene(true)
            },
        );
        let lit = photo_electrons(&wc, &cache, &cam, &scene(false));
        let shadowed = photo_electrons(&wc, &cache, &cam, &scene(true));
        // Table pixels: those the object does not cover.
        let on_table = |i: usize| (lit[i] - bare[i]).abs() <= 1e-9 * bare[i].max(1.0);
        let darker_table = (0..lit.len())
            .filter(|&i| on_table(i) && shadowed[i] < 0.9 * lit[i])
            .count();
        assert!(darker_table > 500, "{darker_table} shadowed table pixels");
        let w = cache.width();
        // A table corner of the frame, far from the object, is unchanged.
        let corner = (20, 20);
        let (a, b) = (
            box_mean(&lit, w, corner, 2),
            box_mean(&shadowed, w, corner, 2),
        );
        assert!((a - b).abs() <= 0.01 * a, "{a} vs {b}");
    }

    /// No material the photometric mesh renderer builds reflects more light than it receives:
    /// diffuse plus specular directional albedo (upstream
    /// [`calib_light_physics::material::TargetMaterial::directional_albedo`], white state,
    /// 525 nm) at most 1 (plus the upstream quadrature tolerance 2e-3) for views from 0° to
    /// 85° in 5° steps, for a point source and a 0.25 rad emitter. Checked: every surface of
    /// every built-in workpiece with each object material preset and with the model's own
    /// materials, the platforms, the robot links and the held plate, and every material preset
    /// as it is (the table and the floor). The metal presets the planar renderer still uses
    /// (`planar_legacy_material`, backlog `F38`) fail the same check (negative control).
    #[test]
    fn photometric_mesh_materials_conserve_energy() {
        use crate::photometric::PhotometricMaterialPreset as M;
        use calib_light_physics::material::TargetMaterial;
        let presets = [
            M::BrushedSteel,
            M::MachinedAluminum,
            M::AnodizedDark,
            M::CeramicMatte,
            M::GlossyGlass,
        ];
        let wc = cell();
        let cache = RayCache::build(&g7_camera(), [64, 48]).unwrap();
        let view = arm_view();
        let mut materials = std::collections::BTreeMap::new();
        for object_material in std::iter::once(None).chain(presets.map(Some)) {
            let pcfg = PhotometricConfig {
                object_material,
                ..PhotometricConfig::default()
            };
            let mut add_scene = |cache: &RayCache,
                                 ctx: &CellRenderContext,
                                 cam: &Isometry3<f64>,
                                 scene: &MeshScene<'_>| {
                let r = Renderer::new(cache, &noise_free());
                let frame = r.build_frame(ctx, cam, scene);
                for s in &frame.surfaces {
                    let m = photometric::surface_material(s, &pcfg);
                    materials.insert(format!("{m:?}"), m);
                }
            };
            for id in WorkpieceAssetId::ALL {
                let model = ObjectModel::builtin(id);
                let pose = object_pose(&wc, 10.0, 20.0);
                let cam = camera_over(&(pose * model.center_obj_m()), 0.30);
                add_scene(
                    &cache,
                    wc.render_context(),
                    &cam,
                    &scene_for(model, pose, true),
                );
            }
            add_scene(
                &view.cache,
                view.wc.render_context(),
                &view.cam,
                &view.scene(true, true),
            );
        }
        for preset in presets {
            let m = preset.to_target_material();
            materials.insert(format!("{m:?}"), m);
        }
        assert!(materials.len() > 12, "{} materials", materials.len());
        let worst = |m: &TargetMaterial| {
            (0..=17)
                .flat_map(|i| [(5.0 * f64::from(i), 0.0), (5.0 * f64::from(i), 0.25)])
                .map(|(deg, half_angle)| {
                    let a = m.directional_albedo(1.0, f64::to_radians(deg), 525.0, half_angle);
                    (a.total(), deg)
                })
                .fold(
                    (f64::NEG_INFINITY, 0.0),
                    |a, b| if b.0 > a.0 { b } else { a },
                )
        };
        for m in materials.values() {
            let (a, deg) = worst(m);
            let at0 = m.directional_albedo(1.0, 0.0, 525.0, 0.0).total();
            println!(
                "{:<40} albedo at 0°: {at0:.3}; worst {a:.3} at {deg}°",
                m.name
            );
            assert!(a <= 1.0 + 2e-3, "{} at {deg}°: albedo {a:.4}", m.name);
        }
        // Negative control: the planar renderer's metals (backlog `F38`).
        for preset in [M::BrushedSteel, M::MachinedAluminum] {
            let a = preset
                .planar_legacy_material()
                .directional_albedo(1.0, 0.0, 525.0, 0.0)
                .total();
            println!("planar {preset:?}: albedo at 0°: {a:.3}");
            assert!(a > 1.04, "planar {preset:?}: {a}");
        }
    }

    /// With more panel samples than shadow lights (8 × 8 = 64 > 32: every other sample is a
    /// shadow light), every panel source still takes the shadow of its nearest shadow light:
    /// none shines through the housing's shadow on the table.
    #[test]
    fn photometric_shadows_hold_with_more_samples_than_shadow_lights() {
        let wc = cell();
        let base = wc.render_context();
        let mut appearance = wc.appearance().clone();
        appearance.light.samples = [8, 8];
        let ctx = CellRenderContext::new(
            *base.world_se3_table(),
            base.table_size_m(),
            crate::workcell::FLOOR_Z_WORLD_M,
            appearance,
        );
        let cache = RayCache::build(&g7_camera(), [640, 480]).unwrap();
        let model = ObjectModel::builtin(WorkpieceAssetId::TurnedHousing).clone();
        let pose = object_pose(&wc, 0.0, 0.0);
        let cam = camera_over(&(pose * model.center_obj_m()), 0.6);
        let cfg = photometric_cfg(false);
        // The light the housing's shadow takes from the table: the same with 64 samples as
        // with 16 (with half the samples shining through, it would halve).
        let deficit = |ctx: &CellRenderContext| {
            let render = |objects: Vec<MeshInstance<'_>>, shadows: bool| {
                let mut r = Renderer::new(&cache, &cfg);
                r.photo_exact = true;
                let scene = MeshScene {
                    objects,
                    shadows,
                    ..MeshScene::default()
                };
                let frame = r.build_frame(ctx, &cam, &scene);
                r.render_frame(&frame)
            };
            let one = || vec![MeshInstance::new(&model, pose)];
            let bare = render(Vec::new(), true);
            let (lit, shadowed) = (render(one(), false), render(one(), true));
            (0..lit.len())
                .filter(|&i| (lit[i] - bare[i]).abs() <= 1e-9 * bare[i].max(1.0))
                .map(|i| lit[i] - shadowed[i])
                .sum::<f64>()
        };
        let (d16, d64) = (deficit(base), deficit(&ctx));
        println!("table shadow deficit: 16 samples {d16:.4e} e-, 64 samples {d64:.4e} e-");
        assert!(
            (d64 / d16 - 1.0).abs() < 0.15,
            "shadow deficit: 64 samples {d64}, 16 samples {d16}"
        );
        // Every panel source has a shadow light, within one sample spacing of it.
        let lights = shadow_lights(&ctx);
        assert_eq!(lights.len(), 32);
        let table_se3_world = ctx.world_se3_table().inverse();
        let sources: Vec<_> = crate::photometric::resolve_photometric_sources(
            &ctx,
            &cam,
            cfg.photometric.as_ref().unwrap(),
        )
        .into_iter()
        .map(|mut s| {
            let p = table_se3_world * Point3::from(s.position_world_m);
            s.position_world_m = [p.x, p.y, p.z];
            s
        })
        .collect();
        assert_eq!(sources.len(), 64);
        let map = photometric::panel_source_lights(&sources, &lights);
        for (s, l) in sources.iter().zip(&map) {
            let l = l.expect("every panel source has a shadow light");
            let d = (lights[l] - Point3::from(s.position_world_m)).norm();
            assert!(d <= 0.101, "source {} is {d} m from its shadow light", s.id);
        }
    }

    /// Shot noise: the grey-level variance of a uniform patch grows with its signal as the
    /// EMVA 1288 model predicts (`s² (μ_e + σ_r²) + 1/12`).
    #[test]
    fn photometric_readout_noise_follows_shot_noise() {
        let cfg = PhotometricConfig {
            enable_dof: false,
            ..PhotometricConfig::default()
        };
        let cache = RayCache::build(&g7_camera(), [64, 64]).unwrap();
        let spec = crate::photometric::build_camera_spec(64, 64, cache.intrinsics(), &cfg);
        let info = photometric::FrameInfo {
            focus_depth_m: None,
        };
        let s = 255.0 / 4095.0 * spec.gain_dn_per_e.value;
        let mut last = 0.0;
        for mu_e in [8_000.0, 16_000.0, 28_000.0] {
            let electrons = vec![mu_e; 64 * 64];
            let mut rng = DeterministicRng::new(11);
            let img = photometric::read_out(&cache, &cfg, &electrons, &info, 1, &mut rng);
            let v: Vec<f64> = img.data().iter().map(|&g| f64::from(g)).collect();
            let m = v.iter().sum::<f64>() / v.len() as f64;
            let var = v.iter().map(|g| (g - m).powi(2)).sum::<f64>() / (v.len() - 1) as f64;
            let expected = s * s * (mu_e + spec.read_noise_e.value.powi(2)) + 1.0 / 12.0;
            assert!(
                (var - expected).abs() < 0.15 * expected,
                "μ {mu_e}: variance {var}, expected {expected}"
            );
            assert!(var > last);
            last = var;
        }
    }

    /// A photometric frame depends only on its seed: equal for equal seeds at any thread
    /// count, different for different seeds.
    #[test]
    fn photometric_frames_are_deterministic_across_threads() {
        let wc = cell();
        let cache = RayCache::build(&g7_camera(), [320, 240]).unwrap();
        let (model, pose, cam) = housing_view(&wc);
        let scene = housing_scene(&model, pose, true);
        let render = |threads, seed| {
            let cfg = MeshRenderConfig {
                threads,
                ..photometric_cfg(true)
            };
            let mut rng = DeterministicRng::new(seed);
            render_mesh_scene(&cache, wc.render_context(), &cam, &scene, &cfg, &mut rng)
        };
        let one = render(1, 5);
        for threads in [2, 3, 8] {
            assert!(render(threads, 5) == one, "threads {threads}");
        }
        assert!(render(1, 6) != one);
    }

    /// In the photometric model the arm and plate are lit surfaces that cast shadows on the
    /// workpieces and the table, and receive the workpieces' shadows.
    #[test]
    fn photometric_arm_is_lit_and_casts_shadows() {
        let view = arm_view();
        let cfg = photometric_cfg(false);
        let render = |arm: bool| {
            let mut r = Renderer::new(&view.cache, &cfg);
            r.photo_exact = true;
            let frame = r.build_frame(view.wc.render_context(), &view.cam, &view.scene(arm, true));
            let robot = frame.robot_prims.clone();
            let mut out = vec![0.0; 640 * 480];
            let mut scratch = BandScratch::default();
            r.render_band(&frame, 0, &mut out, &mut scratch);
            (out, scratch.ids, robot)
        };
        let (off, off_ids, _) = render(false);
        let (on, on_ids, robot) = render(true);
        let is_robot = |id: u32| robot.contains(&(id as usize));
        let robot_px: Vec<usize> = (0..off.len())
            .filter(|&i| all_owned(&on_ids, i, is_robot))
            .collect();
        assert!(robot_px.len() > 2_000, "{}", robot_px.len());
        let lit = robot_px.iter().filter(|&&i| on[i] > 100.0).count();
        assert!(
            lit * 2 > robot_px.len(),
            "{lit} of {} arm pixels lit",
            robot_px.len()
        );
        // Pixels that see the same surface either way but are darker with the arm: its shadow.
        let shadowed = (0..off.len())
            .filter(|&i| {
                sole_owner(&off_ids, i).is_some()
                    && sole_owner(&off_ids, i) == sole_owner(&on_ids, i)
                    && on[i] < 0.9 * off[i]
            })
            .count();
        assert!(shadowed > 1_000, "{shadowed} pixels in the arm's shadow");
        // The arm only removes light, up to the resampling of the workpieces' penumbrae on the
        // table: the shadow mask's 2 mm texel grid follows the casters' extent, which the arm
        // enlarges (at most 6 % here, at penumbra edges).
        assert!(
            (0..off.len())
                .filter(|&i| {
                    sole_owner(&off_ids, i).is_some()
                        && sole_owner(&off_ids, i) == sole_owner(&on_ids, i)
                })
                .all(|i| on[i] <= off[i] * 1.1),
            "the arm only removes light"
        );
    }
}
