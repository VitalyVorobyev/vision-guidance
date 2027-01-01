//! Appearance identity check after the classical pose (G7, [ADR 0017] addendum, `U4`).
//!
//! CAD-edge matching sees geometry and edge polarity, not identity: a part with the target's
//! geometry and another finish (a brighter or darker coating, a printed marking) fits the
//! model as well as the target does. Once a pose is known, the part's appearance can be
//! compared with a **teach image** of the target — one image of the part alone, taken once by
//! the operator (the same operator input a learned one-shot matcher gets).
//!
//! The signature of a pose is computed from the image, the model and the assumed calibration
//! only: the model is rasterised at the pose (z-buffer, triangle per pixel), every material's
//! region is eroded by a few pixels so no model edge or material boundary is sampled, and the
//! eroded pixels are looked up in the image through the distorted camera model. Per material
//! it keeps the mean intensity, the interquartile spread and the mean gradient magnitude. Two
//! signatures are compared material by material as natural-log ratios (gain, spread, texture);
//! the check passes when every compared material lies inside the configured bounds.
//!
//! A `brightness` mode keeps only the pooled mean intensity over the whole part: the "is it as
//! bright as the taught part" check, the weakest useful identity statistic.
//!
//! The check needs the part to be in view: a pose whose region has fewer than
//! [`AppearanceCheckConfig::min_pixels`] eroded pixels of a material the teach image shows is
//! rejected (it cannot be verified, so the robot must not follow it).
//!
//! [ADR 0017]: ../../../docs/dev/adr/0017-scene-understanding-before-metric-tracking.md

use nalgebra::{Isometry3, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::{AppearanceScores, AssumedCalibration, CameraCalibration, DepthRaster, ObjectModel};
use vision_metrology::Image;

use crate::error::Result;
use crate::object_pose::Cam;

/// What the appearance check compares.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum AppearanceMode {
    /// Per material: mean intensity, interquartile spread and mean gradient magnitude.
    #[default]
    Full,
    /// Pooled mean intensity over the whole part only.
    Brightness,
}

impl AppearanceMode {
    /// `full` or `brightness`.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Full => "full",
            Self::Brightness => "brightness",
        }
    }
}

/// Settings of the appearance check.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(default)]
pub struct AppearanceCheckConfig {
    /// What is compared.
    pub mode: AppearanceMode,
    /// Erosion of each material region (px): pixels within this distance of another
    /// material, a hole or the silhouette are not sampled.
    pub erode_px: usize,
    /// Fewest eroded pixels for a material to be compared (and for a candidate to be
    /// checkable).
    pub min_pixels: usize,
    /// Largest |ln| of the mean-intensity ratio.
    pub max_abs_log_gain: f64,
    /// Largest |ln| of the interquartile-spread ratio (full mode).
    pub max_abs_log_spread: f64,
    /// Largest |ln| of the mean-gradient ratio (full mode).
    pub max_abs_log_texture: f64,
    /// Added to intensities, spreads and gradients before taking ratios (DN): keeps ratios of
    /// dark, flat regions from being dominated by sensor noise.
    pub floor_dn: f64,
}

impl Default for AppearanceCheckConfig {
    /// Thresholds chosen on the development split of the G7 scene study (scene seeds with an
    /// even index); see `docs/research/g7-scene-identity-study.md`.
    fn default() -> Self {
        Self {
            mode: AppearanceMode::Full,
            erode_px: 3,
            min_pixels: 150,
            max_abs_log_gain: 0.25,
            max_abs_log_spread: 0.5,
            max_abs_log_texture: 0.45,
            floor_dn: 4.0,
        }
    }
}

/// Appearance statistics of one material's eroded region.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct MaterialAppearance {
    /// Material index in the model.
    pub material: u16,
    /// Eroded pixels sampled.
    pub pixels: usize,
    /// Mean intensity (DN).
    pub mean_dn: f64,
    /// Interquartile range of the intensity (DN).
    pub iqr_dn: f64,
    /// Mean gradient magnitude (DN/px, central differences).
    pub grad_dn_px: f64,
}

/// Appearance signature of a part at a pose.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct AppearanceSignature {
    /// Per material with at least one eroded pixel, by material index.
    pub materials: Vec<MaterialAppearance>,
    /// Pooled mean intensity over every eroded pixel (DN).
    pub pooled_mean_dn: f64,
    /// Eroded pixels over all materials.
    pub pixels: usize,
}

/// Result of comparing a candidate signature with the teach signature.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AppearanceVerdict {
    /// Inside every bound.
    pub pass: bool,
    /// Worst scores over the compared materials.
    pub scores: AppearanceScores,
}

fn pixel(img: &Image<u8>, x: usize, y: usize) -> f64 {
    f64::from(img.data()[y * img.width() + x])
}

/// Appearance signature of `model` at `camera_se3_object` in `img` (see the module docs).
///
/// # Errors
/// [`PerceptionError::MissingRole`](crate::PerceptionError::MissingRole) without a
/// wrist camera, and camera-model construction errors.
pub fn appearance_signature(
    img: &Image<u8>,
    assumed: &AssumedCalibration,
    model: &ObjectModel,
    camera_se3_object: &Isometry3<f64>,
    erode_px: usize,
) -> Result<AppearanceSignature> {
    appearance_signature_in(
        img,
        assumed.wrist_camera()?,
        model,
        camera_se3_object,
        erode_px,
    )
}

/// [`appearance_signature`] for an arbitrary camera: `camera` is the assumed calibration of
/// the camera that produced `img`.
///
/// # Errors
/// Camera-model construction errors.
pub fn appearance_signature_in(
    img: &Image<u8>,
    camera: &CameraCalibration,
    model: &ObjectModel,
    camera_se3_object: &Isometry3<f64>,
    erode_px: usize,
) -> Result<AppearanceSignature> {
    let cam = Cam::new(camera)?;
    let intr = cam.raster(1.0);
    let mut raster = DepthRaster::new(intr);
    raster.rasterize(
        camera_se3_object,
        &model.positions_obj_m,
        &model.triangles,
        0.02,
    );
    let (w, h) = (intr.width, intr.height);
    // Material per raster pixel (`-1` = empty).
    let n_mat = model.materials.len();
    let mut mat = vec![-1_i32; w * h];
    let (mut u0, mut u1, mut v0, mut v1) = (w, 0, h, 0);
    for v in 0..h {
        for u in 0..w {
            let t = raster.triangle_at(u, v);
            if t != vg_core::mesh_raster::NO_TRIANGLE {
                let m = model
                    .face_material
                    .get(t as usize)
                    .map_or(-1, |&m| i32::from(m));
                mat[v * w + u] = m;
                u0 = u0.min(u);
                u1 = u1.max(u);
                v0 = v0.min(v);
                v1 = v1.max(v);
            }
        }
    }
    let mut samples: Vec<Vec<(f64, f64)>> = vec![Vec::new(); n_mat];
    if u0 <= u1 {
        let e = erode_px;
        // Horizontal pass: the pixel's material spans ±e along the row.
        let mut hrun = vec![false; w * h];
        for v in v0..=v1 {
            for u in u0..=u1 {
                let m = mat[v * w + u];
                if m < 0 || u < e || u + e >= w {
                    continue;
                }
                hrun[v * w + u] = (u - e..=u + e).all(|x| mat[v * w + x] == m);
            }
        }
        let (iw, ih) = (img.width(), img.height());
        for v in v0..=v1 {
            if v < e || v + e >= h {
                continue;
            }
            for u in u0..=u1 {
                let m = mat[v * w + u];
                if m < 0 || !(v - e..=v + e).all(|y| hrun[y * w + u] && mat[y * w + u] == m) {
                    continue;
                }
                // Pinhole raster pixel → the distorted image pixel of the same ray.
                #[allow(clippy::cast_precision_loss)]
                let ray = Vector3::new(
                    (u as f64 - intr.cx) / intr.fx,
                    (v as f64 - intr.cy) / intr.fy,
                    1.0,
                );
                let Some([x, y]) = cam.project(&ray) else {
                    continue;
                };
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                let (xi, yi) = (x.round() as i64, y.round() as i64);
                #[allow(clippy::cast_possible_wrap)]
                if xi < 1 || yi < 1 || xi + 1 >= iw as i64 || yi + 1 >= ih as i64 {
                    continue;
                }
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                let (xi, yi) = (xi as usize, yi as usize);
                let gx = 0.5 * (pixel(img, xi + 1, yi) - pixel(img, xi - 1, yi));
                let gy = 0.5 * (pixel(img, xi, yi + 1) - pixel(img, xi, yi - 1));
                #[allow(clippy::cast_sign_loss)]
                samples[m as usize].push((pixel(img, xi, yi), gx.hypot(gy)));
            }
        }
    }
    let mut materials = Vec::new();
    let (mut pooled, mut total) = (0.0, 0usize);
    for (m, s) in samples.iter_mut().enumerate() {
        if s.is_empty() {
            continue;
        }
        #[allow(clippy::cast_precision_loss)]
        let n = s.len() as f64;
        let mean = s.iter().map(|p| p.0).sum::<f64>() / n;
        let grad = s.iter().map(|p| p.1).sum::<f64>() / n;
        let mut vals: Vec<f64> = s.iter().map(|p| p.0).collect();
        vals.sort_by(f64::total_cmp);
        let q = |f: f64| {
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                clippy::cast_precision_loss
            )]
            let i = ((vals.len() - 1) as f64 * f).round() as usize;
            vals[i]
        };
        pooled += mean * n;
        total += s.len();
        #[allow(clippy::cast_possible_truncation)]
        materials.push(MaterialAppearance {
            material: m as u16,
            pixels: s.len(),
            mean_dn: mean,
            iqr_dn: q(0.75) - q(0.25),
            grad_dn_px: grad,
        });
    }
    #[allow(clippy::cast_precision_loss)]
    let pooled_mean_dn = if total > 0 {
        pooled / total as f64
    } else {
        0.0
    };
    Ok(AppearanceSignature {
        materials,
        pooled_mean_dn,
        pixels: total,
    })
}

/// Compare `candidate` with `teach` (see the module docs). Materials the teach image shows
/// with at least `min_pixels` eroded pixels are compared; a candidate that shows such a
/// material with fewer pixels fails (it cannot be verified).
#[must_use]
pub fn compare_appearance(
    candidate: &AppearanceSignature,
    teach: &AppearanceSignature,
    cfg: &AppearanceCheckConfig,
) -> AppearanceVerdict {
    let f = cfg.floor_dn.max(0.0);
    let ln_ratio = |a: f64, b: f64| ((a + f).max(1e-9) / (b + f).max(1e-9)).ln();
    let worst = |acc: f64, x: f64| if x.abs() > acc.abs() { x } else { acc };
    let fail = AppearanceVerdict {
        pass: false,
        scores: AppearanceScores::default(),
    };
    match cfg.mode {
        AppearanceMode::Brightness => {
            if candidate.pixels < cfg.min_pixels || teach.pixels < cfg.min_pixels {
                return fail;
            }
            let g = ln_ratio(candidate.pooled_mean_dn, teach.pooled_mean_dn);
            AppearanceVerdict {
                pass: g.abs() <= cfg.max_abs_log_gain,
                scores: AppearanceScores {
                    log_gain: g,
                    ..AppearanceScores::default()
                },
            }
        }
        AppearanceMode::Full => {
            let mut scores = AppearanceScores::default();
            let mut compared = 0;
            for t in teach
                .materials
                .iter()
                .filter(|t| t.pixels >= cfg.min_pixels)
            {
                let Some(c) = candidate
                    .materials
                    .iter()
                    .find(|c| c.material == t.material && c.pixels >= cfg.min_pixels)
                else {
                    return fail;
                };
                compared += 1;
                scores.log_gain = worst(scores.log_gain, ln_ratio(c.mean_dn, t.mean_dn));
                scores.log_spread = worst(scores.log_spread, ln_ratio(c.iqr_dn, t.iqr_dn));
                scores.log_texture =
                    worst(scores.log_texture, ln_ratio(c.grad_dn_px, t.grad_dn_px));
            }
            AppearanceVerdict {
                pass: compared > 0
                    && scores.log_gain.abs() <= cfg.max_abs_log_gain
                    && scores.log_spread.abs() <= cfg.max_abs_log_spread
                    && scores.log_texture.abs() <= cfg.max_abs_log_texture,
                scores,
            }
        }
    }
}

/// The teach signature and settings the understand stage checks every refined pose against.
#[derive(Clone, Debug, PartialEq)]
pub struct AppearanceGate {
    /// Signature of the target in its teach image.
    pub teach: AppearanceSignature,
    /// Settings.
    pub cfg: AppearanceCheckConfig,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sig(mean: f64, iqr: f64, grad: f64) -> AppearanceSignature {
        AppearanceSignature {
            materials: vec![
                MaterialAppearance {
                    material: 0,
                    pixels: 1000,
                    mean_dn: 20.0,
                    iqr_dn: 3.0,
                    grad_dn_px: 2.0,
                },
                MaterialAppearance {
                    material: 1,
                    pixels: 1000,
                    mean_dn: mean,
                    iqr_dn: iqr,
                    grad_dn_px: grad,
                },
            ],
            pooled_mean_dn: 0.5 * (20.0 + mean),
            pixels: 2000,
        }
    }

    #[test]
    fn full_check_separates_brightness_spread_and_texture() {
        let cfg = AppearanceCheckConfig::default();
        let teach = sig(100.0, 20.0, 3.0);
        assert!(compare_appearance(&sig(104.0, 21.0, 3.1), &teach, &cfg).pass);
        let bright = compare_appearance(&sig(150.0, 30.0, 4.0), &teach, &cfg);
        assert!(!bright.pass && bright.scores.log_gain > 0.3);
        let striped = compare_appearance(&sig(100.0, 70.0, 9.0), &teach, &cfg);
        assert!(!striped.pass && striped.scores.log_spread > 0.5);
        // The striped part passes a brightness-only check: same mean.
        let b = AppearanceCheckConfig {
            mode: AppearanceMode::Brightness,
            ..cfg
        };
        assert!(compare_appearance(&sig(100.0, 70.0, 9.0), &teach, &b).pass);
        assert!(!compare_appearance(&sig(150.0, 20.0, 3.0), &teach, &b).pass);
    }

    #[test]
    fn a_candidate_without_the_taught_material_fails() {
        let cfg = AppearanceCheckConfig::default();
        let teach = sig(100.0, 20.0, 3.0);
        let mut cut = sig(100.0, 20.0, 3.0);
        cut.materials[1].pixels = 10;
        assert!(!compare_appearance(&cut, &teach, &cfg).pass);
    }
}
