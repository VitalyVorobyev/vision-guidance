//! Pitch check of a stereo pair: is the right camera turned about the baseline?
//!
//! The left eye's edge is carried over the work plane into the right image and compared with the
//! right eye's edge. A pitch error shifts the right image up or down, so it is visible where the
//! edge runs along the baseline, and slides along the edge where the edge runs across it. A wrong
//! plane height shifts the edge along the baseline; it is fitted together with the pitch.
//!
//! Vergence, baseline and roll errors look like another height or are too small to see. This
//! check says nothing about them: they need a target of known size (ADR 0013).

use nalgebra::{Isometry3, Matrix2, Point2, Point3, UnitQuaternion, Vector2, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::StereoPitchVerdict;
use vision_metrology::Point2f;
use vision_metrology::curve::Curve;

use super::pair::CalibratedStereoPair;

/// Edge points below which a frame is not judged.
const MIN_STATIONS: usize = 10;
/// Gauss-Newton steps for the height and the pitch.
const ITERATIONS: usize = 5;
/// Steps of the numeric derivatives (m, rad).
const HEIGHT_STEP_M: f64 = 1e-5;
const PITCH_STEP_RAD: f64 = 1e-5;
/// Prior sigma of the plane height (m). It only keeps the height finite where the edge runs along
/// the baseline and does not show it.
const HEIGHT_PRIOR_M: f64 = 0.05;

/// Configuration of [`StereoPitchMonitor`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct StereoPitchCheckConfig {
    /// Limit of the residual, in sigmas of an edge point in one image.
    ///
    /// The residual averages over the edge points of a window, whose errors are correlated: 23 to
    /// 32 points are worth an estimated 4.3 to 5.8 independent ones (ADR 0013), so its sigma is
    /// `√2/√4.3` = 0.68 to 0.59 of that of one point, and 2.3 is 3.4 to 3.9 sigma of the residual.
    pub limit_sigmas: f64,
    /// Largest pitch error that may stay below the limit (deg). Where the edge direction hides
    /// more, the frame is not checked. 0.08° moves the tool by 1 mm at a distance of 0.35 m.
    pub max_unseen_pitch_deg: f64,
    /// Checked frames in a row above the limit that make a fault. Frames that are not checked
    /// neither count nor interrupt.
    pub fault_frames: usize,
}

impl Default for StereoPitchCheckConfig {
    fn default() -> Self {
        Self {
            limit_sigmas: 2.3,
            max_unseen_pitch_deg: 0.08,
            fault_frames: 3,
        }
    }
}

/// What one image pair says about the pitch between the two cameras.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StereoPitchReading {
    /// Pitch error of the right camera that explains the difference between the two edges (deg).
    pub pitch_deg: f64,
    /// The part of that difference a pitch error explains, rms over the edge points (px).
    pub residual_px: f64,
    /// The part neither a pitch error nor another height explains, rms (px).
    pub unexplained_px: f64,
    /// Residual that one degree of pitch error causes with this edge (px/deg).
    pub sensitivity_px_per_deg: f64,
}

/// Compare the left eye's edge points with the right eye's edge on `left_se3_plane`.
///
/// `None` if fewer than ten of the points have a counterpart in the right image.
pub(super) fn read_pitch(
    pair: &CalibratedStereoPair,
    left_points_px: &[Point2f],
    right_curve: &Curve,
    left_se3_plane: &Isometry3<f64>,
) -> Option<StereoPitchReading> {
    let plane_se3_left = left_se3_plane.inverse();
    let rays: Vec<Vector3<f64>> = left_points_px
        .iter()
        .map(|p| {
            let px = Point2::new(f64::from(p.x), f64::from(p.y));
            pair.cam_left().backproject_pixel(&px).direction
        })
        .collect();
    let right_se3_left = pair.left_se3_right().inverse();
    let origin = plane_se3_left.translation.vector;
    // Where the right camera, turned by `pitch_rad`, sees the point of `ray` at `height_m`.
    let predict = |ray: &Vector3<f64>, height_m: f64, pitch_rad: f64| {
        let d = plane_se3_left.rotation * ray;
        let range = (height_m - origin.z) / d.z;
        if !(range.is_finite() && range > 0.0) {
            return None;
        }
        let in_right = right_se3_left * Point3::from(ray * range);
        let turn = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), -pitch_rad);
        let px = pair.cam_right().project_point(&(turn * in_right))?;
        Some(Vector2::new(px.x, px.y))
    };
    let length = right_curve.length();
    // Offset across the right edge, and its change with height and pitch.
    let row = |ray: &Vector3<f64>, h: f64, p: f64| {
        let at = predict(ray, h, p)?;
        let near = right_curve
            .nearest(Point2f::new(at.x as f32, at.y as f32), 0.0)
            .ok()?;
        // The edge is not known beyond the ends of the right curve.
        if !right_curve.is_closed() && !(0.5..=length - 0.5).contains(&near.s) {
            return None;
        }
        let normal = right_curve.at(near.s)?.normal;
        let n = Vector2::new(f64::from(normal.x), f64::from(normal.y));
        let by_height = (predict(ray, h + HEIGHT_STEP_M, p)? - at) / HEIGHT_STEP_M;
        let by_pitch = (predict(ray, h, p + PITCH_STEP_RAD)? - at) / PITCH_STEP_RAD;
        Some([
            f64::from(near.signed_distance()),
            by_height.dot(&n),
            by_pitch.dot(&n),
        ])
    };

    let (mut height_m, mut pitch_rad) = (0.0, 0.0);
    for i in 0..=ITERATIONS {
        let rows: Vec<[f64; 3]> = rays
            .iter()
            .filter_map(|r| row(r, height_m, pitch_rad))
            .collect();
        if rows.len() < MIN_STATIONS {
            return None;
        }
        let sum = |a: usize, b: usize| rows.iter().map(|r| r[a] * r[b]).sum::<f64>();
        let prior = (pair.pixel_sigma_px / HEIGHT_PRIOR_M).powi(2);
        let hh = sum(1, 1) + prior;
        // Pitch signature without the part that a height explains.
        let pitch_only = sum(2, 2) - sum(1, 2).powi(2) / hh;
        let n = rows.len() as f64;
        let per_rad = (pitch_only.max(0.0) / n).sqrt();
        if i == ITERATIONS {
            return Some(StereoPitchReading {
                pitch_deg: pitch_rad.to_degrees(),
                residual_px: pitch_rad.abs() * per_rad,
                unexplained_px: (sum(0, 0) / n).sqrt(),
                sensitivity_px_per_deg: per_rad.to_radians(),
            });
        }
        let normal = Matrix2::new(hh, sum(1, 2), sum(1, 2), sum(2, 2));
        let gradient = Vector2::new(sum(0, 1) + prior * height_m, sum(0, 2));
        // No pitch is visible at all: an edge across the baseline.
        let step = normal.try_inverse()? * gradient;
        height_m -= step.x;
        pitch_rad -= step.y;
        if !(height_m.is_finite() && pitch_rad.is_finite()) {
            return None;
        }
    }
    None
}

/// Judges the readings of a run and latches a fault.
#[derive(Clone, Debug)]
pub struct StereoPitchMonitor {
    cfg: StereoPitchCheckConfig,
    limit_px: f64,
    above: usize,
    faulted: bool,
}

impl StereoPitchMonitor {
    /// A monitor for edges that are measured to `pixel_sigma_px` in each image (px).
    #[must_use]
    pub fn new(cfg: StereoPitchCheckConfig, pixel_sigma_px: f64) -> Self {
        Self {
            cfg,
            limit_px: cfg.limit_sigmas * pixel_sigma_px,
            above: 0,
            faulted: false,
        }
    }

    /// Limit of [`StereoPitchReading::residual_px`] (px).
    #[must_use]
    pub const fn limit_px(&self) -> f64 {
        self.limit_px
    }

    /// Judge one image pair; `None` is a pair without a reading.
    pub fn update(&mut self, reading: Option<StereoPitchReading>) -> StereoPitchVerdict {
        let visible = reading.filter(|r| {
            r.sensitivity_px_per_deg * self.cfg.max_unseen_pitch_deg >= self.limit_px
                && r.unexplained_px <= self.limit_px
        });
        let Some(r) = visible else {
            return StereoPitchVerdict::NotChecked;
        };
        if r.residual_px <= self.limit_px {
            self.above = 0;
            return StereoPitchVerdict::InOrder;
        }
        self.above += 1;
        self.faulted |= self.above >= self.cfg.fault_frames.max(1);
        StereoPitchVerdict::Fault
    }

    /// Whether the fault is latched.
    #[must_use]
    pub const fn is_faulted(&self) -> bool {
        self.faulted
    }
}
