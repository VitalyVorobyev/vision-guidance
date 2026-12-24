//! Place and direction of a laser seam, fitted to the profiles of several places.

use nalgebra::{Matrix3, Vector3};
use vg_core::SeamFrame;

/// One laser profile as the follower keeps it (world, m).
#[derive(Clone, Copy, Debug)]
pub(crate) struct SeamSample {
    /// Lit place on the joint. The side and the direction of the seam are fitted to these.
    pub lit: Vector3<f64>,
    /// Place on the surface beside it. Height and slope along the seam are fitted to these, since
    /// the lit bottom of a groove rises and falls with its depth.
    pub surface: Vector3<f64>,
    /// Unit direction of the lit line on the surface.
    pub across: Vector3<f64>,
    /// Unit direction from the surface to the camera.
    pub outward: Vector3<f64>,
    /// Cross-section area of the joint (mm²).
    pub groove_area_mm2: f64,
    /// Smallest noise of a point that the image allows (m, 1 sigma).
    pub noise_m: f64,
}

/// The seam at one place.
#[derive(Clone, Copy, Debug)]
pub(crate) struct SeamPlace {
    /// Point of the seam on the surface (world, m).
    pub point: Vector3<f64>,
    /// Whether the place is before the first sample, so that everything here is taken back to it.
    pub before_first: bool,
    /// Direction of the seam and outward normal.
    pub frame: SeamFrame,
    /// Cross-section area of the joint (mm²).
    pub groove_area_mm2: f64,
    /// 1-sigma error of the direction (deg), to the side or in height, whichever is larger: the
    /// scatter of the samples and the unknown curvature. It does not contain a constant error of
    /// the calibration or a motion of the part.
    pub sigma_deg: f64,
    /// The same in the middle of the samples (deg), where the curvature does not matter: the scatter
    /// alone.
    pub middle_sigma_deg: f64,
    /// Samples that agree with the fit, and outliers, which hardly count in it.
    pub samples: usize,
    pub dropped: usize,
}

/// The direction of the seam counts as known when its sigma in the middle of the samples is at most
/// this (deg). Over the 18 mm to the first sample it is an error of 0.3 mm to the side.
pub(crate) const KNOWN_DIRECTION_SIGMA_DEG: f64 = 1.0;

impl SeamPlace {
    /// Whether the samples measure the direction of the seam. Outliers do not count: four of six
    /// samples can lie on a line by chance.
    pub fn is_known(&self) -> bool {
        self.samples >= MIN_SAMPLES && self.middle_sigma_deg <= KNOWN_DIRECTION_SIGMA_DEG
    }
}

/// Samples up to this distance on both sides of the one nearest to a place count for it (m). With a
/// point error of 0.07 mm (1 sigma, clean image) the direction in the middle of 14 mm is good to
/// 0.3 degrees.
const WINDOW_M: f64 = 0.014;

/// Shortest seam that gives a direction (m), and the fewest samples: five frames at 20 Hz and
/// 32 mm/s are 6.4 mm apart, so the length decides, and at a low feed too.
const MIN_SPAN_M: f64 = 0.007;
const MIN_SAMPLES: usize = 5;

/// Expected curvature of a seam (1/m, 1 sigma). A radius of 180 mm, the smallest one that the
/// follower is made for, is a case of two sigma. It keeps the noise of a short piece of seam from
/// looking like a curve.
const CURVATURE_SIGMA_PER_M: f64 = 1.0 / 0.36;

/// A point with a residual of this many sigma counts half in the fit, and one with ten times as much
/// for 1 percent (Cauchy weights). At this value they cost 5 percent of the accuracy on normal noise.
const HALF_WEIGHT_SIGMA: f64 = 2.385;

/// Sigma of normal noise over the weighted rms of its residuals.
const WEIGHTED_RMS_SCALE: f64 = 1.12;

/// Residuals above this many sigma are counted as outliers.
const OUTLIER_SIGMA: f64 = 3.0;

/// Rounds of the fit: the first ones find the weights and the noise.
const ROUNDS: usize = 8;

/// Smallest noise (m) of a point in the fit. No laser profile is that good; it keeps the weights
/// finite in a cell that states a pixel noise of 0.
const MIN_NOISE_M: f64 = 1e-6;

/// Parabola `y = a + b x + c x²` through noisy points.
struct Parabola {
    at_zero: f64,
    slope: f64,
    slope_sigma: f64,
    /// Sigma of the slope in the middle of the points.
    middle_sigma: f64,
    used: usize,
    dropped: usize,
}

/// Whether places at `x` (m) along the seam are enough for a direction.
fn enough_for_a_direction(x: impl Iterator<Item = f64>) -> bool {
    let (n, lo, hi) = x.fold((0, f64::INFINITY, f64::NEG_INFINITY), |(n, lo, hi), x| {
        (n + 1, x.min(lo), x.max(hi))
    });
    n >= MIN_SAMPLES && hi - lo >= MIN_SPAN_M
}

/// Median of values that are not NaN, the upper one of two.
fn median(values: &mut [f64]) -> f64 {
    values.sort_by(f64::total_cmp);
    values.get(values.len() / 2).copied().unwrap_or(0.0)
}

/// Height at x = 0 and slope of the line with the median slope of all pairs of points.
fn median_line(points: &[(f64, f64)]) -> (f64, f64) {
    let mut slopes: Vec<f64> = points
        .iter()
        .enumerate()
        .flat_map(|(i, a)| {
            points[i + 1..]
                .iter()
                .map(move |b| (b.1 - a.1) / (b.0 - a.0))
        })
        .filter(|slope| slope.is_finite())
        .collect();
    let slope = median(&mut slopes);
    let mut heights: Vec<f64> = points.iter().map(|p| p.1 - slope * p.0).collect();
    (median(&mut heights), slope)
}

/// Weights of points with the residuals `off` (m), and the typical residual as the sigma of a normal
/// distribution, at least `noise_m`.
fn cauchy_weights(off: &[f64], noise_m: f64) -> (Vec<f64>, f64) {
    // The median of few residuals of a fitted line is too small (Rousseeuw's correction).
    let few = 1.0 + 5.0 / (off.len() as f64 - 2.0).max(1.0);
    let typical = (1.4826 * few * median(&mut off.to_vec())).max(noise_m);
    let weight = |r: &f64| 1.0 / (1.0 + (r / (HALF_WEIGHT_SIGMA * typical)).powi(2));
    (off.iter().map(weight).collect(), typical)
}

/// Fit `(x, y)` (m) with point noise of at least `noise_m`. A point far from the others gets a small
/// weight, but none is left out: the sigma says how well the points agree. `None` for too few points,
/// too short a seam or values that are not finite.
///
/// `slope_sigma` says that the slope is 0 with this 1-sigma error before any point is seen. One point
/// is enough then.
fn fit_parabola(points: &[(f64, f64)], noise_m: f64, slope_sigma: Option<f64>) -> Option<Parabola> {
    if points.is_empty()
        || (slope_sigma.is_none() && !enough_for_a_direction(points.iter().map(|p| p.0)))
    {
        return None;
    }
    // x in units of the window keeps the numbers of the matrix alike.
    let row = |x: f64| Vector3::new(1.0, x / WINDOW_M, (x / WINDOW_M).powi(2));
    let bend_sigma = 0.5 * CURVATURE_SIGMA_PER_M * WINDOW_M * WINDOW_M;
    // The weights of the first round come from a line that a few far points do not turn, wherever
    // along the seam they are.
    let mut weights = if points.len() >= MIN_SAMPLES {
        let (at_zero, slope) = median_line(points);
        let off: Vec<f64> = points
            .iter()
            .map(|p| (p.1 - at_zero - slope * p.0).abs())
            .collect();
        cauchy_weights(&off, noise_m).0
    } else {
        vec![1.0; points.len()]
    };
    let mut noise = noise_m;
    let mut fit = None;
    for _ in 0..ROUNDS {
        let total: f64 = weights.iter().sum();
        let weighted = || points.iter().zip(&weights);
        let mean = weighted().map(|(p, w)| w * p.0).sum::<f64>() / total;
        let spread_m = weighted()
            .map(|(p, w)| w * (p.0 - mean).powi(2))
            .sum::<f64>()
            .sqrt();
        let mut info = Matrix3::zeros();
        info[(2, 2)] = bend_sigma.powi(-2);
        if let Some(sigma) = slope_sigma {
            info[(1, 1)] = (sigma * WINDOW_M).powi(-2);
        }
        let mut rhs = Vector3::zeros();
        for (&(x, y), w) in weighted() {
            let share = w / (noise * noise);
            info += row(x) * row(x).transpose() * share;
            rhs += row(x) * (y * share);
        }
        let cov = info.try_inverse()?;
        let solution = cov * rhs;
        let residuals: Vec<f64> = points
            .iter()
            .map(|p| (p.1 - row(p.0).dot(&solution)).abs())
            .collect();
        let typical;
        (weights, typical) = cauchy_weights(&residuals, noise_m);
        let dropped = residuals
            .iter()
            .filter(|r| **r > OUTLIER_SIGMA * typical)
            .count();
        fit = Some(Parabola {
            at_zero: solution[0],
            slope: solution[1] / WINDOW_M,
            slope_sigma: cov[(1, 1)].sqrt() / WINDOW_M,
            middle_sigma: noise / spread_m,
            used: points.len() - dropped,
            dropped,
        });
        let free = (weights.iter().sum::<f64>() - 3.0).max(1.0);
        let squares: f64 = weights.iter().zip(&residuals).map(|(w, r)| w * r * r).sum();
        noise = (WEIGHTED_RMS_SCALE * (squares / free).sqrt()).max(noise_m);
    }
    fit.filter(|f| {
        [f.at_zero, f.slope, f.slope_sigma]
            .iter()
            .all(|v| v.is_finite())
    })
}

/// The seam beside `query` (world, m) from the samples around it, or from the nearest ones when it
/// is before the first or after the last. `heading` says which way along the seam is forward. `None`
/// when the samples do not give a direction there.
///
/// With `heading_sigma_deg` the direction across the lit line, which is that of `heading` as long as
/// the camera has not turned, counts as a direction with this error, and one sample is enough. The
/// result is then partly an assumption: it may aim the tool, but it is no measurement.
pub(crate) fn seam_at<'a>(
    samples: impl Iterator<Item = &'a SeamSample> + Clone,
    query: &Vector3<f64>,
    heading: &Vector3<f64>,
    heading_sigma_deg: Option<f64>,
) -> Option<SeamPlace> {
    let nearest = samples.clone().min_by(|a, b| {
        let distance = |s: &SeamSample| (s.surface - query).norm();
        distance(a).total_cmp(&distance(b))
    })?;
    // Axes at the query: `side` along the lit line, `up` away from the surface, `along` the rest.
    let axes = |across: &Vector3<f64>| {
        let side = across.try_normalize(1e-9)?;
        let up = (nearest.outward - side * nearest.outward.dot(&side)).try_normalize(1e-6)?;
        let along = side.cross(&up);
        let sign = if along.dot(heading) < 0.0 { -1.0 } else { 1.0 };
        Some((along * sign, side, up))
    };
    let (along, ..) = axes(&nearest.across)?;
    // The lit bottom of a groove is further along than the surface beside it, by 0.7 times the
    // depth, so each kind of point has its own window.
    let window = |place: fn(&SeamSample) -> &Vector3<f64>, along: &Vector3<f64>| {
        let x = |s: &SeamSample| (place(s) - query).dot(along);
        // Where the nearest sample has this kind of point, going by all samples. A single one may be
        // false and lie anywhere.
        let mut shifts: Vec<f64> = samples
            .clone()
            .map(|s| (place(s) - s.surface).dot(along))
            .collect();
        let shift = median(&mut shifts);
        let nearest = samples
            .clone()
            .map(|s| (s.surface - query).dot(along) + shift)
            .min_by(|a, b| a.abs().total_cmp(&b.abs()))
            .unwrap_or(0.0);
        let distance = |s: &SeamSample| (x(s) - nearest).abs();
        let mut near: Vec<&SeamSample> = samples.clone().collect();
        near.sort_by(|a, b| distance(a).total_cmp(&distance(b)));
        let mut n = near.partition_point(|s| distance(s) <= WINDOW_M);
        // Beyond a gap in the samples: a direction from further away is less sure, not unknown.
        while heading_sigma_deg.is_none()
            && n < near.len()
            && !enough_for_a_direction(near[..n].iter().map(|s| x(s)))
        {
            n += 1;
        }
        near.truncate(n);
        near
    };
    let across: Vector3<f64> = window(|s| &s.surface, &along)
        .iter()
        .map(|s| s.across * s.across.dot(&nearest.across).signum())
        .sum();
    let (along, side, up) = axes(&across)?;
    let fit = |place: fn(&SeamSample) -> &Vector3<f64>, axis: &Vector3<f64>| {
        let window = window(place, &along);
        let noise_m = window.iter().map(|s| s.noise_m).sum::<f64>() / window.len() as f64;
        if noise_m.is_nan() || noise_m < 0.0 {
            return None;
        }
        let points: Vec<_> = window
            .iter()
            .map(|s| place(s) - query)
            .map(|d| (d.dot(&along), d.dot(axis)))
            .collect();
        let slope_sigma = heading_sigma_deg.map(|deg| deg.to_radians().tan());
        fit_parabola(&points, noise_m.max(MIN_NOISE_M), slope_sigma)
    };
    let to_side = fit(|s| &s.lit, &side)?;
    let height = fit(|s| &s.surface, &up)?;

    let tangent = along + side * to_side.slope + up * height.slope;
    let frame = SeamFrame::from_directions(&tangent, &side, &nearest.outward)?;
    let degrees = |slope: f64| slope.atan().to_degrees();
    Some(SeamPlace {
        point: query + side * to_side.at_zero + up * height.at_zero,
        before_first: samples
            .clone()
            .all(|s| (s.surface - query).dot(&along) > 0.0),
        frame,
        groove_area_mm2: area_at_zero(samples.map(|s| ((s.surface - query).dot(&along), s))),
        sigma_deg: degrees(to_side.slope_sigma.max(height.slope_sigma)),
        middle_sigma_deg: degrees(to_side.middle_sigma.max(height.middle_sigma)),
        samples: to_side.used.min(height.used),
        dropped: to_side.dropped.max(height.dropped),
    })
}

/// Cross-section area (mm²) at x = 0, between the two samples around it, or of the nearest sample
/// when all are on one side.
fn area_at_zero<'a>(samples: impl Iterator<Item = (f64, &'a SeamSample)>) -> f64 {
    let (mut behind, mut ahead) = ((f64::NEG_INFINITY, 0.0), (f64::INFINITY, 0.0));
    for (x, s) in samples {
        if x <= 0.0 && x > behind.0 {
            behind = (x, s.groove_area_mm2);
        }
        if x >= 0.0 && x < ahead.0 {
            ahead = (x, s.groove_area_mm2);
        }
    }
    if ahead.0.is_infinite() {
        behind.1
    } else if behind.0.is_infinite() || ahead.0 - behind.0 < 1e-9 {
        ahead.1
    } else {
        let share = -behind.0 / (ahead.0 - behind.0);
        behind.1 * (1.0 - share) + ahead.1 * share
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Samples every 1.6 mm of a seam along `seam(s)`, a groove of `depth(s)` whose bottom is lit
    /// 0.7 times its depth further along the camera's x axis. The camera is turned by `turn_deg`
    /// about the vertical and the surface rises by `rise` per metre along x.
    fn groove(
        n: u32,
        turn_deg: f64,
        rise: f64,
        seam: impl Fn(f64) -> (f64, f64),
        depth: impl Fn(f64) -> f64,
    ) -> Vec<SeamSample> {
        let normal = Vector3::new(-rise, 0.0, 1.0).normalize();
        let (sin, cos) = turn_deg.to_radians().sin_cos();
        let across = (Vector3::new(-sin, cos, 0.0) - normal * -sin * normal.x).normalize();
        let forward = across.cross(&normal);
        (0..n)
            .map(|i| {
                let (x, y) = seam(0.0016 * f64::from(i));
                let on_seam = Vector3::new(x, y, rise * x);
                let d = depth(0.0016 * f64::from(i));
                SeamSample {
                    lit: on_seam - normal * d,
                    surface: on_seam - forward * (0.7 * d),
                    across,
                    outward: Vector3::z(),
                    groove_area_mm2: 1e6 * d,
                    noise_m: 0.05e-3,
                }
            })
            .collect()
    }

    fn degrees_between(a: &[f64; 3], b: Vector3<f64>) -> f64 {
        Vector3::from(*a).angle(&b).to_degrees()
    }

    #[test]
    fn a_groove_of_changing_depth_keeps_the_slope_of_the_surface() {
        // The groove gets 2 mm deeper over 27 mm of seam: 4 degrees between its bottom and the
        // surface. The surface itself rises by 5 percent and the tool is turned by 15 degrees. The
        // camera looks straight down, 2.9 degrees off the normal, so depth and side mix by
        // 3 mm * 0.05 * tan(15 degrees) = 0.04 mm. That goes away when the tool is aligned.
        let samples = groove(18, 15.0, 0.05, |s| (s, 0.0), |s| 0.002 + 0.0735 * s);
        let place = seam_at(
            samples.iter(),
            &Vector3::new(0.0135, 0.0, 0.0),
            &Vector3::x(),
            None,
        )
        .unwrap();
        let slope = Vector3::new(1.0, 0.0, 0.05);
        let normal = Vector3::new(-0.05, 0.0, 1.0);
        assert!(degrees_between(&place.frame.tangent_world, slope) < 0.1);
        assert!(degrees_between(&place.frame.normal_world, normal) < 0.1);
        assert!(place.point.y.abs() < 0.05e-3, "{:?}", place.point);
        let off_surface = place.point.dot(&normal.normalize());
        assert!(off_surface.abs() < 0.01e-3, "{off_surface}");
    }

    #[test]
    fn a_sure_stated_direction_is_not_a_measured_one() {
        // Four samples over 4.8 mm. Even with a stated direction that is good to 0.01 degrees they
        // are too few for a measurement, and the scatter that decides about it does not get smaller.
        let samples = groove(4, 0.0, 0.0, |s| (s, 0.0), |_| 0.0035);
        let at = Vector3::new(0.0024, 0.0, 0.0);
        assert!(seam_at(samples.iter(), &at, &Vector3::x(), None).is_none());
        let aim = |sigma_deg| {
            let place = seam_at(samples.iter(), &at, &Vector3::x(), Some(sigma_deg));
            place.unwrap().middle_sigma_deg
        };
        assert!((aim(0.01) - aim(10.0)).abs() < 1e-9);
    }

    #[test]
    fn one_sample_and_a_stated_direction_give_a_line() {
        let samples = groove(1, 0.0, 0.0, |s| (s, 0.002), |_| 0.0);
        let at = Vector3::new(-0.018, 0.0, 0.0);
        let place = seam_at(samples.iter(), &at, &Vector3::x(), Some(10.0)).unwrap();
        assert!((place.point - Vector3::new(-0.018, 0.002, 0.0)).norm() < 1e-9);
        assert!(degrees_between(&place.frame.tangent_world, Vector3::x()) < 1e-6);
    }

    #[test]
    fn without_a_stated_noise_the_direction_is_still_found() {
        let mut samples = groove(9, 0.0, 0.0, |s| (s, 0.0), |_| 0.0035);
        for s in &mut samples {
            s.noise_m = 0.0;
        }
        let place = seam_at(
            samples.iter(),
            &Vector3::new(0.0064, 0.0, 0.0),
            &Vector3::x(),
            None,
        )
        .unwrap();
        assert!(place.middle_sigma_deg < 0.1, "{}", place.middle_sigma_deg);
        let error = degrees_between(&place.frame.tangent_world, Vector3::x());
        assert!(error < 1e-3, "{error} degrees");
    }

    #[test]
    fn a_deep_groove_shows_its_direction_as_soon_as_a_shallow_one() {
        // 30 mm deep: the bottom is lit 21 mm further along than the surface beside it.
        for depth_m in [0.0035, 0.03] {
            let samples = groove(9, 6.0, 0.0, |s| (s, 0.0), |_| depth_m);
            let place = seam_at(
                samples.iter(),
                &Vector3::new(0.0064, 0.0, 0.0),
                &Vector3::x(),
                None,
            )
            .unwrap();
            let sigma = place.middle_sigma_deg;
            assert!(sigma < 0.3, "{depth_m} m: {sigma:.2} degrees");
            let error = degrees_between(&place.frame.tangent_world, Vector3::x());
            assert!(error < 0.05, "{depth_m} m: {error:.3} degrees");
        }
    }

    #[test]
    fn on_a_curved_seam_the_direction_does_not_lag() {
        // A radius of 180 mm turns by 2.2 degrees over half the window.
        let radius_m = 0.18;
        let on_arc = |s: f64| {
            let (sin, cos) = (s / radius_m).sin_cos();
            (radius_m * sin, radius_m * (1.0 - cos))
        };
        let samples = groove(25, 0.0, 0.0, on_arc, |_| 0.0035);
        let (x, y) = on_arc(0.02);
        let (sin, cos) = (0.02 / radius_m).sin_cos();
        let place = seam_at(
            samples.iter(),
            &Vector3::new(x, y, 0.0),
            &Vector3::x(),
            None,
        )
        .unwrap();
        let error = degrees_between(&place.frame.tangent_world, Vector3::new(cos, sin, 0.0));
        assert!(error < 0.2, "{error:.2} degrees");
    }

    #[test]
    fn a_lone_outlier_is_dropped_and_counted() {
        let mut samples = groove(12, 0.0, 0.0, |s| (s, 0.0), |_| 0.0035);
        for (i, s) in samples.iter_mut().enumerate() {
            s.lit.y += if i % 2 == 0 { 0.05e-3 } else { -0.05e-3 };
        }
        samples[7].lit.y += 1.5e-3;
        let place = seam_at(
            samples.iter(),
            &Vector3::new(0.009, 0.0, 0.0),
            &Vector3::x(),
            None,
        )
        .unwrap();
        assert_eq!((place.samples, place.dropped), (11, 1));
        let error = degrees_between(&place.frame.tangent_world, Vector3::x());
        assert!(error < 0.5, "{error:.2} degrees");
    }

    #[test]
    fn scattered_samples_give_a_wide_sigma_and_not_nothing() {
        // Five samples over 6.4 mm agree within 0.02 mm, and three behind them are 1 mm off, as in
        // spatter. Without those three the seam would be too short for a direction.
        let mut samples = groove(8, 0.0, 0.0, |s| (s, 0.0), |_| 0.0035);
        for (s, off_mm) in samples
            .iter_mut()
            .zip([0.02, -0.02, 0.02, -0.02, 0.02, 1.0, -1.0, 1.0])
        {
            s.lit.y += 1e-3 * off_mm;
        }
        let at = Vector3::new(0.0056, 0.0, 0.0);
        let place = seam_at(samples.iter(), &at, &Vector3::x(), None).expect("a place");
        let error = degrees_between(&place.frame.tangent_world, Vector3::x());
        assert!(
            error < 2.0 * place.sigma_deg,
            "{error:.2} degrees, {place:?}"
        );
        assert!(place.point.y.abs() < 0.3e-3, "{place:?}");
    }

    #[test]
    fn one_false_groove_does_not_hide_the_direction() {
        // Lit places and places on the surface (mm) of a run along a groove 23 mm deep. The fifth
        // profile shows spatter on the surface instead, 53 mm to the side and 14 mm back.
        const LIT_AND_SURFACE_MM: [[f64; 6]; 12] = [
            [547.59, 131.04, 98.36, 528.42, 133.49, 118.43],
            [547.01, 131.07, 98.27, 527.84, 133.52, 118.34],
            [545.44, 131.14, 98.02, 526.26, 133.60, 118.11],
            [543.84, 131.21, 97.81, 524.68, 133.66, 117.88],
            [525.80, 184.12, 110.77, 524.13, 184.33, 112.52],
            [540.65, 131.42, 97.35, 521.51, 133.86, 117.39],
            [539.08, 131.51, 97.09, 519.92, 133.97, 117.16],
            [537.51, 131.58, 96.84, 518.34, 134.03, 116.92],
            [535.94, 131.84, 96.58, 516.75, 134.30, 116.68],
            [534.37, 131.77, 96.36, 515.18, 134.23, 116.45],
            [533.84, 130.85, 95.09, 513.58, 133.44, 116.30],
            [531.19, 131.95, 95.90, 512.02, 134.41, 115.97],
        ];
        let point = |mm: &[f64]| Vector3::from_row_slice(mm) * 1e-3;
        let samples = LIT_AND_SURFACE_MM.map(|mm| SeamSample {
            lit: point(&mm[..3]),
            surface: point(&mm[3..]),
            across: Vector3::new(0.02, 0.99, -0.10).normalize(),
            outward: Vector3::z(),
            groove_area_mm2: 587.0,
            noise_m: 0.1e-3,
        });
        let at = (samples[0].surface + samples[11].surface) * 0.5;
        let place = seam_at(samples.iter(), &at, &-Vector3::x(), None).expect("a place");
        // The eleventh profile is off by 1 mm too.
        assert!(place.middle_sigma_deg < 1.5, "{place:?}");
        let [x, y, _] = place.frame.tangent_world;
        let along = (point(&LIT_AND_SURFACE_MM[11][..3]) - samples[0].lit).xy();
        let error = nalgebra::Vector2::new(x, y).angle(&along).to_degrees();
        assert!(error < 1.0, "{error:.2} degrees");
    }

    #[test]
    fn the_first_known_direction_is_as_good_as_its_sigma_says() {
        // Profiles every 1.6 mm with normal noise across the seam, until the sigma is 1 degree.
        // Choosing the first small sigma favours those that are too small.
        let mut wrong = String::new();
        for noise_mm in [0.05, 0.1, 0.2, 0.3] {
            let mut rng = vg_core::DeterministicRng::new(7);
            let (mut squares, mut within, mut worst, mut known) = (0.0, 0, 0.0_f64, 0);
            for _ in 0..500 {
                let mut samples = groove(14, 0.0, 0.0, |s| (s, 0.0), |_| 0.0035);
                for s in &mut samples {
                    s.lit.y += 1e-3 * rng.normal(0.0, noise_mm);
                }
                let first = (5..=samples.len()).find_map(|n| {
                    let seen = &samples[..n];
                    let middle = (seen[0].surface + seen[n - 1].surface) * 0.5;
                    seam_at(seen.iter(), &middle, &Vector3::x(), None).filter(SeamPlace::is_known)
                });
                let Some(place) = first else { continue };
                known += 1;
                let error = degrees_between(&place.frame.tangent_world, Vector3::x());
                squares += error * error;
                worst = worst.max(error);
                within += u32::from(error <= 2.0 * place.middle_sigma_deg);
            }
            let rms = (squares / f64::from(known)).sqrt();
            let share = f64::from(within) / f64::from(known);
            let line = format!(
                "noise {noise_mm} mm: {known} of 500 known, error {rms:.2} degrees rms, {worst:.1} \
                 at most, {share:.2} within two sigma\n"
            );
            print!("{line}");
            if known > 0 && (rms > 1.2 || share < 0.9) {
                wrong += &line;
            }
        }
        assert!(wrong.is_empty(), "{wrong}");
    }

    #[test]
    fn four_samples_on_a_line_are_not_a_known_direction() {
        // Four of six lie on a line at 15 degrees to the seam, by chance.
        let mut samples = groove(6, 0.0, 0.0, |s| (s, 0.0), |_| 0.0035);
        for (s, off_mm) in samples.iter_mut().zip([0.0, 3.0, 0.86, 1.29, -4.0, 2.14]) {
            s.lit.y += 1e-3 * off_mm;
            s.noise_m = 0.02e-3;
        }
        let middle = (samples[0].surface + samples[5].surface) * 0.5;
        let place = seam_at(samples.iter(), &middle, &Vector3::x(), None).unwrap();
        assert_eq!((place.samples, place.dropped), (4, 2));
        assert!(place.middle_sigma_deg <= KNOWN_DIRECTION_SIGMA_DEG);
        assert!(!place.is_known());
    }

    #[test]
    fn a_gap_in_the_samples_is_bridged() {
        // Two samples at the start, then 16 mm of seam that spatter hides.
        let mut samples = groove(22, 0.0, 0.0, |s| (s, 0.0), |_| 0.0035);
        samples.drain(2..12);
        let at = |x_m: f64| {
            let query = Vector3::new(x_m, 0.0, 0.0);
            seam_at(samples.iter(), &query, &Vector3::x(), None).expect("a place")
        };
        let (start, end) = (at(0.0), at(0.027));
        assert!(start.point.y.abs() < 1e-6, "{start:?}");
        assert!(start.sigma_deg > end.sigma_deg, "{start:?} {end:?}");
    }

    #[test]
    fn a_short_piece_of_seam_gives_no_direction() {
        // Four intervals of 1.6 mm are 6.4 mm; five are 8 mm.
        let at = |n: u32| {
            let samples = groove(n, 0.0, 0.0, |s| (s, 0.0), |_| 0.0035);
            seam_at(
                samples.iter(),
                &Vector3::new(0.003, 0.0, 0.0),
                &Vector3::x(),
                None,
            )
        };
        assert!(at(5).is_none());
        assert!(at(6).is_some());
        // Many frames of a tool at rest are one place.
        let mut rest = groove(40, 0.0, 0.0, |_| (0.0, 0.0), |_| 0.0035);
        for (i, s) in rest.iter_mut().enumerate() {
            s.lit.y += if i % 2 == 0 { 0.05e-3 } else { -0.05e-3 };
        }
        assert!(seam_at(rest.iter(), &Vector3::zeros(), &Vector3::x(), None).is_none());
    }

    #[test]
    fn the_stated_sigma_covers_the_scatter_and_an_unknown_curve() {
        let samples = groove(12, 0.0, 0.0, |s| (s, 0.0), |_| 0.0035);
        let sigma = |x_m: f64| {
            seam_at(
                samples.iter(),
                &Vector3::new(x_m, 0.0, 0.0),
                &Vector3::x(),
                None,
            )
            .unwrap()
            .sigma_deg
        };
        // 17.6 mm of seam. The end is less certain than the middle.
        assert!(sigma(0.0088) < 0.4, "{:.2}", sigma(0.0088));
        assert!(sigma(0.0176) > 2.0 * sigma(0.0088), "{:.2}", sigma(0.0176));
    }

    #[test]
    fn values_that_are_not_finite_give_no_place() {
        let mut samples = groove(12, 0.0, 0.0, |s| (s, 0.0), |_| 0.0035);
        for s in &mut samples {
            s.noise_m = f64::NAN;
        }
        assert!(seam_at(samples.iter(), &Vector3::zeros(), &Vector3::x(), None).is_none());
    }
}
