//! Calibrated 3D laser-stripe extraction and Darboux surface-seam frame estimation (E5)
//! composed over `vision-metrology::laser` and `vision-metrology::metric::laser_line_to_profile`.

use std::collections::VecDeque;

use nalgebra::{Isometry3, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::{m_to_mm, mm_to_m};
use vg_core::{
    AssumedCalibration, CalibrationBridge, LocalSurfaceSeamObservation, ObservationStatus,
    OverlayPoint2D, OverlayPolyline2D, OverlaySnapshot2D,
};
use vision_metrology::Image;
use vision_metrology::laser::{LaserExtractConfig, LaserExtractor, ScanAxis};
use vision_metrology::metric::{
    LaserProfileConfig, LaserProfilePoint, LaserProfileReject, laser_line_to_profile,
};

use crate::error::Result;

/// Configuration for [`LaserSeamTracker`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LaserSeamTrackerConfig {
    /// Minimum edge-pair detection score in `LaserExtractor`.
    pub min_score: f32,
    /// Minimum laser stripe width in pixels.
    pub min_width: f32,
    /// Maximum laser stripe width in pixels.
    pub max_width: f32,
    /// Minimum accepted ray/light-sheet incidence angle in degrees (`[0, 90)`).
    pub min_incidence_deg: f32,
    /// Minimum triangulated 3D points required for a valid profile.
    pub min_valid_points: usize,
    /// Maximum allowable fraction of `GrazingRay` rejections before holding/stopping.
    pub max_grazing_fraction: f64,
    /// Pixel stripe-center noise floor (px) used for 3D covariance propagation.
    pub pixel_sigma_px: f64,
    /// EMA smoothing weight `alpha` in `(0, 1]` applied to estimated outward surface normal.
    pub normal_ema_alpha: f64,
}

impl Default for LaserSeamTrackerConfig {
    fn default() -> Self {
        Self {
            min_score: 6.0,
            min_width: 1.0,
            max_width: 12.0,
            min_incidence_deg: 5.0,
            min_valid_points: 24,
            max_grazing_fraction: 0.40,
            pixel_sigma_px: 0.15,
            normal_ema_alpha: 0.45,
        }
    }
}

/// Stateful 3D laser-stripe surface & seam tracker maintaining sign-continuous
/// surface normals and multi-frame travel tangents.
#[derive(Clone, Debug)]
pub struct LaserSeamTracker {
    cfg: LaserSeamTrackerConfig,
    extractor: LaserExtractor,
    prev_normal_world: Option<Vector3<f64>>,
    prev_tangent_world: Option<Vector3<f64>>,
    seam_history: VecDeque<Vector3<f64>>,
}

/// Output bundle returned by [`LaserSeamTracker::extract`].
#[derive(Clone, Debug)]
pub struct LaserTrackOutcome {
    /// Explicit observation validity status (`Valid` or `Lost` on grazing/insufficient stripe).
    pub status: ObservationStatus,
    /// Scalar quality score in `[0.0, 1.0]`.
    pub quality: f64,
    /// 3D surface seam observation when valid.
    pub observation: Option<LocalSurfaceSeamObservation>,
    /// Pixel-space 2D overlay (`"laser_stripe"` + seam marker).
    pub overlay: OverlaySnapshot2D,
    /// Number of scan samples rejected due to grazing incidence.
    pub grazing_rejected: usize,
}

impl LaserSeamTracker {
    /// Create a new tracker initialized with sign-consistent outward `+Z` normal continuity.
    #[must_use]
    pub fn new(cfg: LaserSeamTrackerConfig) -> Self {
        let mut extractor = LaserExtractor::new();
        extractor.set_sigma(1.2);
        Self {
            cfg,
            extractor,
            prev_normal_world: None,
            prev_tangent_world: None,
            seam_history: VecDeque::with_capacity(40),
        }
    }

    /// Extract 2D subpixel laser stripe, lift via `laser_line_to_profile`, detect V-groove seam,
    /// and estimate sign-continuous Darboux frame `(t, n, b)` using **only** `AssumedCalibration`.
    pub fn extract(
        &mut self,
        image: &Image<u8>,
        assumed: &AssumedCalibration,
        assumed_world_se3_cam_at_capture: &Isometry3<f64>,
        travel_hint_world: [f64; 3],
    ) -> Result<LaserTrackOutcome> {
        let w = image.width() as u32;
        let h = image.height();
        let eih = &assumed.inner().eye_in_hand;
        let vm_cam = CalibrationBridge::to_vm_camera(&eih.params)?;
        let vm_plane = CalibrationBridge::to_vm_laser_plane(&assumed.inner().laser_plane)?;
        let cam_se3_world_mm =
            CalibrationBridge::iso_m_to_vm_pose3_mm(&assumed_world_se3_cam_at_capture.inverse());

        let extract_cfg = LaserExtractConfig {
            axis: ScanAxis::Rows,
            min_score: self.cfg.min_score,
            min_width: self.cfg.min_width,
            max_width: self.cfg.max_width,
            ..LaserExtractConfig::default()
        };
        let line = self
            .extractor
            .extract_line(image.as_view(), 0..h, &extract_cfg, None)?;

        let prof_cfg = LaserProfileConfig {
            min_incidence_deg: self.cfg.min_incidence_deg,
        };
        let profile = laser_line_to_profile(
            &vm_cam,
            &vm_plane,
            &line,
            Some(&cam_se3_world_mm),
            &prof_cfg,
        )?;

        let mut grazing_rejected = 0usize;
        let mut valid_samples: Vec<&LaserProfilePoint> = Vec::new();
        let mut stripe_px: Vec<[f32; 2]> = Vec::new();
        for s in profile.samples() {
            match &s.outcome {
                Ok(pt) => {
                    valid_samples.push(pt);
                    stripe_px.push([pt.pixel.x, pt.pixel.y]);
                }
                Err(LaserProfileReject::GrazingRay) => {
                    grazing_rejected += 1;
                }
                Err(_) => {}
            }
        }

        let total_detected = valid_samples.len() + grazing_rejected;
        let grazing_frac = if total_detected > 0 {
            grazing_rejected as f64 / total_detected as f64
        } else if !line.points.is_empty() {
            1.0
        } else {
            0.0
        };

        let mut overlay = OverlaySnapshot2D {
            width: w,
            height: h as u32,
            polylines: if stripe_px.len() >= 2 {
                vec![OverlayPolyline2D {
                    label: "laser_stripe".to_owned(),
                    points: stripe_px,
                    closed: false,
                }]
            } else {
                Vec::new()
            },
            points: Vec::new(),
        };

        if valid_samples.len() < self.cfg.min_valid_points
            || grazing_frac > self.cfg.max_grazing_fraction
        {
            return Ok(LaserTrackOutcome {
                status: ObservationStatus::Lost,
                quality: 0.0,
                observation: None,
                overlay,
                grazing_rejected,
            });
        }

        // Convert valid 3D profile points to SI metres (f64).
        let pts_w: Vec<Vector3<f64>> = valid_samples
            .iter()
            .map(|p| {
                Vector3::new(
                    mm_to_m(f64::from(p.point.x)),
                    mm_to_m(f64::from(p.point.y)),
                    mm_to_m(f64::from(p.point.z)),
                )
            })
            .collect();

        // Fit baseline flank chord using outer left & right 20% regions away from the central groove.
        let m = pts_w.len();
        let flank_k = (m / 5).max(3);
        let p_left = pts_w[..flank_k].iter().sum::<Vector3<f64>>() / flank_k as f64;
        let p_right = pts_w[(m - flank_k)..].iter().sum::<Vector3<f64>>() / flank_k as f64;
        let cross_dir = (p_right - p_left).normalize();

        // Find maximum perpendicular deviation from the flank chord inside central [0.2*m, 0.8*m].
        let i_start = m / 5;
        let i_end = (4 * m) / 5;
        let mut best_idx = m / 2;
        let mut best_dev = -1.0_f64;
        let mut devs = vec![0.0_f64; m];
        let mut s_vals = vec![0.0_f64; m];
        for i in i_start..i_end {
            let rel = pts_w[i] - p_left;
            let s = rel.dot(&cross_dir);
            let dev = (rel - cross_dir * s).norm();
            devs[i] = dev;
            s_vals[i] = s;
            if dev > best_dev {
                best_dev = dev;
                best_idx = i;
            }
        }

        // Quadratic 3-point sub-scanline interpolation on perpendicular groove depth.
        let mut best_s = s_vals[best_idx];
        if best_idx > i_start && best_idx + 1 < i_end {
            let y0 = devs[best_idx - 1];
            let y1 = devs[best_idx];
            let y2 = devs[best_idx + 1];
            let denom = y0 - 2.0 * y1 + y2;
            if denom.abs() > 1e-12 {
                let delta = (0.5 * (y0 - y2) / denom).clamp(-0.5, 0.5);
                let ds = if delta >= 0.0 {
                    delta * (s_vals[best_idx + 1] - s_vals[best_idx])
                } else {
                    delta * (s_vals[best_idx] - s_vals[best_idx - 1])
                };
                best_s += ds;
            }
        }

        // Interpolate the nominal surface seam point right on the ungrooved flank chord!
        let seam_pt = p_left + cross_dir * best_s;
        let seam_px = valid_samples[best_idx].pixel;
        overlay.points.push(OverlayPoint2D {
            u: seam_px.x,
            v: seam_px.y,
            valid: true,
        });

        // Compute multi-frame seam travel tangent `d_along` over a >= 14 mm baseline to eliminate
        // startup cross-seam lever-arm amplification.
        self.seam_history.push_back(seam_pt);
        if self.seam_history.len() > 40 {
            self.seam_history.pop_front();
        }
        let hint_t = Vector3::new(
            travel_hint_world[0],
            travel_hint_world[1],
            travel_hint_world[2],
        )
        .normalize();
        let raw_t = self
            .seam_history
            .iter()
            .rfind(|prev| (seam_pt - *prev).norm() >= 0.014)
            .map(|prev| {
                let mut d = (seam_pt - *prev).normalize();
                if d.dot(&hint_t) < 0.0 {
                    d = -d;
                }
                d
            })
            .unwrap_or_else(|| self.prev_tangent_world.unwrap_or(hint_t));

        let tangent_world = if let Some(prev_t) = self.prev_tangent_world {
            (prev_t * (1.0 - self.cfg.normal_ema_alpha) + raw_t * self.cfg.normal_ema_alpha)
                .normalize()
        } else {
            raw_t
        };
        self.prev_tangent_world = Some(tangent_world);

        // Construct surface normal perpendicular to both `tangent_world` and `cross_dir`
        // with strict sign continuity against `prev_normal_world`.
        let mut raw_n = tangent_world.cross(&cross_dir);
        if raw_n.norm_squared() < 1e-12 {
            raw_n = self.prev_normal_world.unwrap_or_else(Vector3::z);
        } else {
            raw_n = raw_n.normalize();
        }
        let sign_ref = self.prev_normal_world.unwrap_or_else(Vector3::z);
        if raw_n.dot(&sign_ref) < 0.0 {
            raw_n = -raw_n;
        }
        // Re-orthogonalize against `tangent_world` so `(t, n, b)` is strictly orthonormal.
        let raw_n_orth = (raw_n - tangent_world * raw_n.dot(&tangent_world)).normalize();
        let normal_world = if let Some(prev_n) = self.prev_normal_world {
            let blended = (prev_n * (1.0 - self.cfg.normal_ema_alpha)
                + raw_n_orth * self.cfg.normal_ema_alpha)
                .normalize();
            (blended - tangent_world * blended.dot(&tangent_world)).normalize()
        } else {
            raw_n_orth
        };
        self.prev_normal_world = Some(normal_world);
        let binormal_world = tangent_world.cross(&normal_world).normalize();

        let mean_mm_per_px = valid_samples
            .iter()
            .map(|s| f64::from(s.mm_per_px))
            .sum::<f64>()
            / valid_samples.len() as f64;
        let sigma_meas_mm = mean_mm_per_px * self.cfg.pixel_sigma_px;
        let unc = &assumed.inner().uncertainty;
        let sigma_total_mm = sigma_meas_mm.hypot(unc.eih_pos_sigma_mm);
        let pos_sigma_mm = [sigma_total_mm, sigma_total_mm, sigma_total_mm * 1.25];

        // Downsample 3D stripe points to <= 40 vertices for compact replay logs & 3D mesh fan.
        let max_keep = 40usize;
        let step = (pts_w.len() / max_keep).max(1);
        let mut profile_points_world_m: Vec<[f64; 3]> = pts_w
            .iter()
            .step_by(step)
            .map(|p| [p.x, p.y, p.z])
            .collect();
        if let Some(last) = pts_w.last() {
            let last_arr = [last.x, last.y, last.z];
            if profile_points_world_m.last() != Some(&last_arr) {
                profile_points_world_m.push(last_arr);
            }
        }

        let quality = (valid_samples.len() as f64 / (h as f64 * 0.65)).clamp(0.0, 1.0);
        let _ = m_to_mm(0.0);

        Ok(LaserTrackOutcome {
            status: ObservationStatus::Valid,
            quality,
            observation: Some(LocalSurfaceSeamObservation {
                seam_point_world_m: [seam_pt.x, seam_pt.y, seam_pt.z],
                tangent_world: [tangent_world.x, tangent_world.y, tangent_world.z],
                normal_world: [normal_world.x, normal_world.y, normal_world.z],
                binormal_world: [binormal_world.x, binormal_world.y, binormal_world.z],
                mean_mm_per_px,
                valid_points: valid_samples.len(),
                grazing_rejected,
                pos_sigma_mm,
                profile_points_world_m,
            }),
            overlay,
            grazing_rejected,
        })
    }
}
