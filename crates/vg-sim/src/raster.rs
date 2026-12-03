//! Fast Mode B planar image synthesis with precomputed camera rays (`RayCache`),
//! Gaussian-blurred SDF edges, optional illumination gradients, occlusion, and
//! deterministic `ChaCha8Rng` sensor noise.

use std::f64::consts::SQRT_2;

use etendue_core::calibration::CameraParams;
use nalgebra::{Isometry3, Point2, Translation3};
use serde::{Deserialize, Serialize};
use vg_core::frames::MM_PER_M;
use vg_core::{CalibrationBridge, DeterministicRng};
use vision_metrology::Image;

use crate::error::Result;
use crate::shapes::SceneShapeSpec;

fn default_texture_freq() -> f64 {
    0.15
}

fn default_motion_blur_samples() -> usize {
    1
}

/// Localized specular glare spot in object coordinates (mm), saturating toward 255 DN.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct GlareSpot {
    /// Center in object plane XY (mm).
    pub center_obj_mm: [f64; 2],
    /// Gaussian radius `sigma` on the object plane (mm).
    pub radius_mm: f64,
    /// Additive peak intensity (DN).
    pub peak_dn: f64,
    /// Optional specular reflection half-angle lobe sigma (rad). When `Some`, glare intensity
    /// attenuates physically as viewing incidence tilts away from the vertical coaxial lobe.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub specular_lobe_rad: Option<f64>,
}

/// Rendering appearance and noise parameters for Mode B grayscale synthesis.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RenderConfig {
    /// Background intensity (DN, 0..255).
    pub bg_dn: f64,
    /// Foreground workpiece intensity (DN, 0..255).
    pub fg_dn: f64,
    /// Edge blur width `sigma` in millimetres on the plane.
    pub edge_sigma_mm: f64,
    /// Smooth linear illumination tilt across the field (DN/m).
    pub grad_x_dn_per_m: f64,
    /// Seeded additive Gaussian readout noise standard deviation (DN).
    pub noise_std_dn: f64,
    /// Optional pixel-space occluder `[u_min, v_min, u_max, v_max]` painted at `bg_dn`.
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
    /// Optional specular glare hotspots in object XY (mm).
    #[serde(default)]
    pub glare_spots: Vec<GlareSpot>,
    /// Number of temporal sub-samples integrated across `exposure_s` for motion blur (`1` = none).
    #[serde(default = "default_motion_blur_samples")]
    pub motion_blur_samples: usize,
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
        }
    }
}

/// Precomputed camera-frame normalized rays (`z = 1` plane) for every pixel `(x, y)`
/// under `PixelCentre::Integer`.
#[derive(Clone, Debug)]
pub struct RayCache {
    width: usize,
    height: usize,
    /// `[dx/dz, dy/dz, 1.0]` per pixel in row-major order.
    rays_cam: Vec<[f64; 3]>,
}

impl RayCache {
    /// Precompute per-pixel unit-depth camera rays from `CameraParams` and `resolution`.
    pub fn build(params: &CameraParams, resolution: [u32; 2]) -> Result<Self> {
        let model = CalibrationBridge::to_calib_camera(params)?;
        let width = resolution[0] as usize;
        let height = resolution[1] as usize;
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
            rays_cam,
        })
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
    let mut val = cfg.bg_dn + cfg.grad_x_dn_per_m * px_m + contrast * alpha;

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
        let two_sig_sq = 2.0 * g.radius_mm.max(0.5).powi(2);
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

/// Render a deterministic `u8` grayscale frame with optional linear camera motion blur
/// over `exposure_s` (`motion_blur_samples > 1`).
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn render_planar_image_with_motion(
    cache: &RayCache,
    world_se3_camera: &Isometry3<f64>,
    world_se3_object: &Isometry3<f64>,
    scene_shape: &SceneShapeSpec,
    cfg: &RenderConfig,
    cam_vel_world_m_s: [f64; 3],
    exposure_s: f64,
    rng: &mut DeterministicRng,
) -> Image<u8> {
    let inv_sigma_sqrt2 = 1.0 / (cfg.edge_sigma_mm.max(0.02) * SQRT_2);
    let contrast = cfg.fg_dn - cfg.bg_dn;
    let n_blur = cfg.motion_blur_samples.max(1);

    let sample_poses: Vec<Isometry3<f64>> = if n_blur > 1 && exposure_s > 1e-6 {
        (0..n_blur)
            .map(|k| {
                let frac = (k as f64 / (n_blur - 1) as f64) - 0.5;
                let shift = Translation3::new(
                    cam_vel_world_m_s[0] * exposure_s * frac,
                    cam_vel_world_m_s[1] * exposure_s * frac,
                    cam_vel_world_m_s[2] * exposure_s * frac,
                );
                let cam_t = Isometry3::from_parts(
                    shift * world_se3_camera.translation,
                    world_se3_camera.rotation,
                );
                world_se3_object.inverse() * cam_t
            })
            .collect()
    } else {
        vec![world_se3_object.inverse() * world_se3_camera]
    };
    let inv_n_blur = 1.0 / sample_poses.len() as f64;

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
                accum * inv_n_blur
            };

            let noisy = base_dn + rng.normal(0.0, cfg.noise_std_dn);
            data.push(noisy.round().clamp(0.0, 255.0) as u8);
        }
    }

    Image::from_vec(cache.width, cache.height, data).expect("matching buffer size")
}

/// Render a deterministic `u8` grayscale frame of `scene_shape` at `world_se3_object`
/// as viewed by a camera at `world_se3_camera`.
#[must_use]
pub fn render_planar_image(
    cache: &RayCache,
    world_se3_camera: &Isometry3<f64>,
    world_se3_object: &Isometry3<f64>,
    scene_shape: &SceneShapeSpec,
    cfg: &RenderConfig,
    rng: &mut DeterministicRng,
) -> Image<u8> {
    render_planar_image_with_motion(
        cache,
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
    use crate::shapes::PlanarShape;
    use crate::workcell::{DEFAULT_INITIAL_Q, Workcell};

    #[test]
    fn renders_high_contrast_kidney_image_deterministically() {
        let cell = Workcell::new(&Default::default()).unwrap();
        let poses = cell.resolve_true_poses(&DEFAULT_INITIAL_Q);
        let ext = &cell.true_calibration().inner().external;
        let cache = RayCache::build(&ext.params, ext.resolution).unwrap();
        let shape = SceneShapeSpec::single(PlanarShape::default_kidney());

        let mut rng_a = DeterministicRng::new(77);
        let mut rng_b = DeterministicRng::new(77);
        let img_a = render_planar_image(
            &cache,
            &poses.world_se3_cam_ext,
            &poses.world_se3_table,
            &shape,
            &RenderConfig::default(),
            &mut rng_a,
        );
        let img_b = render_planar_image(
            &cache,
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
        let cell = Workcell::new(&Default::default()).unwrap();
        let poses = cell.resolve_true_poses(&DEFAULT_INITIAL_Q);
        let eih = &cell.true_calibration().inner().eye_in_hand;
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
}
