//! Fast Mode B planar image synthesis with precomputed camera rays (`RayCache`),
//! Gaussian-blurred SDF edges, optional illumination gradients, occlusion, and
//! deterministic `ChaCha8Rng` sensor noise.

use std::f64::consts::SQRT_2;

use etendue_core::calibration::CameraParams;
use nalgebra::{Isometry3, Point2};
use serde::{Deserialize, Serialize};
use vg_core::frames::MM_PER_M;
use vg_core::{CalibrationBridge, DeterministicRng};
use vision_metrology::Image;

use crate::error::Result;
use crate::shapes::SceneShapeSpec;

/// Rendering appearance and noise parameters for Mode B grayscale synthesis.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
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
    let obj_se3_cam = world_se3_object.inverse() * world_se3_camera;
    let rot = obj_se3_cam.rotation.to_rotation_matrix();
    let origin = obj_se3_cam.translation.vector;

    let inv_sigma_sqrt2 = 1.0 / (cfg.edge_sigma_mm.max(0.02) * SQRT_2);
    let contrast = cfg.fg_dn - cfg.bg_dn;

    let r00 = rot[(0, 0)];
    let r01 = rot[(0, 1)];
    let r02 = rot[(0, 2)];
    let r10 = rot[(1, 0)];
    let r11 = rot[(1, 1)];
    let r12 = rot[(1, 2)];
    let r20 = rot[(2, 0)];
    let r21 = rot[(2, 1)];
    let r22 = rot[(2, 2)];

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
                let dz = r20 * ray[0] + r21 * ray[1] + r22 * ray[2];
                // Ray must travel toward z = 0 from camera origin (origin.z > 0, dz < 0).
                if dz.abs() > 1e-9 && (-origin.z / dz) > 0.0 {
                    let t = -origin.z / dz;
                    let dx = r00 * ray[0] + r01 * ray[1] + r02 * ray[2];
                    let dy = r10 * ray[0] + r11 * ray[1] + r12 * ray[2];
                    let px_m = origin.x + t * dx;
                    let py_m = origin.y + t * dy;
                    let d_mm = scene_shape.combined_sdf_mm([px_m * MM_PER_M, py_m * MM_PER_M]);
                    let alpha = 0.5 * (1.0 + libm::erf(-d_mm * inv_sigma_sqrt2));
                    cfg.bg_dn + cfg.grad_x_dn_per_m * px_m + contrast * alpha
                } else {
                    cfg.bg_dn
                }
            };

            let noisy = base_dn + rng.normal(0.0, cfg.noise_std_dn);
            data.push(noisy.round().clamp(0.0, 255.0) as u8);
        }
    }

    Image::from_vec(cache.width, cache.height, data).expect("matching buffer size")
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
}
