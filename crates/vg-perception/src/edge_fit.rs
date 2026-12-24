//! Direction and curvature of an edge at one of its points, from the points found in the image.

use nalgebra::{Matrix3, Vector2, Vector3};

/// Largest error of the direction that the noise may cause, at two standard deviations (rad).
const DIRECTION_LIMIT_RAD: f64 = 0.5 * std::f64::consts::PI / 180.0;
/// Longest window to one side (mm). A longer one mixes the two sides of a corner further away.
const MAX_WINDOW_MM: f64 = 8.0;
/// Least noise of a point, as a share of the distance between two points: 0.03 px at 4 px.
const LEAST_NOISE_SHARE: f64 = 0.03 / 4.0;
/// Median of `sqrt(chi² / 2)` for two degrees of freedom.
const MEDIAN_OF_RMS: f64 = 0.832_554_6;
/// A point further from the parabola than this many times the noise is taken for a false one.
const FALSE_POINT_SIGMAS: f64 = 4.0;
const MIN_POINTS: usize = 4;

/// The edge at the reported point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct EdgeFit {
    /// Unit direction, in the order of the points.
    pub(crate) tangent: Vector2<f64>,
    /// Signed curvature (1/mm), positive where the edge turns to its left.
    pub(crate) curvature_inv_mm: f64,
}

/// `y = c0 + c1 x + c2 x²` in a frame whose origin is the reported point.
#[derive(Clone, Copy)]
struct Parabola {
    axis: Vector2<f64>,
    c: Vector3<f64>,
}

impl Parabola {
    fn local(&self, p: &Vector2<f64>) -> (f64, f64) {
        (self.axis.dot(p), self.axis.perp(p))
    }

    fn residual(&self, p: &Vector2<f64>) -> f64 {
        let (x, y) = self.local(p);
        y - (self.c[0] + x * (self.c[1] + x * self.c[2]))
    }

    fn tangent(&self) -> Vector2<f64> {
        let normal = Vector2::new(-self.axis.y, self.axis.x);
        (self.axis + normal * self.c[1]).normalize()
    }

    fn curvature(&self) -> f64 {
        2.0 * self.c[2] / (1.0 + self.c[1] * self.c[1]).powf(1.5)
    }

    /// Least squares through at least three points relative to the reported point. The second pass
    /// lays the axis along the edge at that point.
    fn through(points: &[Vector2<f64>]) -> Option<Self> {
        let mut axis = (points.last()? - points.first()?).try_normalize(1e-9)?;
        let mut fit = None;
        for _ in 0..2 {
            let frame = Self {
                axis,
                c: Vector3::zeros(),
            };
            let (mut a, mut b) = (Matrix3::zeros(), Vector3::zeros());
            for p in points {
                let (x, y) = frame.local(p);
                let row = Vector3::new(1.0, x, x * x);
                a += row * row.transpose();
                b += row * y;
            }
            let c = a.cholesky()?.solve(&b);
            let found = Self { axis, c };
            axis = found.tangent();
            fit = Some(found);
        }
        fit
    }
}

fn median(mut values: Vec<f64>) -> Option<f64> {
    let middle = values.len() / 2;
    (!values.is_empty()).then(|| *values.select_nth_unstable_by(middle, f64::total_cmp).1)
}

/// Fits the edge at `at` to the `points` (mm) that were found along it, in their order.
///
/// The window follows from the points alone: from their distance, their noise and the curvature of
/// the edge. `None` if the points do not show the edge at `at`: fewer than four in the window, none
/// on one side, or a gap around `at` that is longer than the window to one side.
pub(crate) fn fit_edge_at(points: &[Vector2<f64>], at: &Vector2<f64>) -> Option<EdgeFit> {
    let relative: Vec<Vector2<f64>> = points.iter().map(|p| p - at).collect();
    let spacing = median(relative.windows(2).map(|w| (w[1] - w[0]).norm()).collect())?;
    let noise = relative
        .windows(5)
        .filter_map(|five| {
            let fit = Parabola::through(five)?;
            let sum: f64 = five.iter().map(|p| fit.residual(p).powi(2)).sum();
            Some((sum / 2.0).sqrt())
        })
        .collect();
    let noise = median(noise).map(|n| (n / MEDIAN_OF_RMS).max(LEAST_NOISE_SHARE * spacing));

    let mut near: Vec<Vector2<f64>> = relative
        .iter()
        .filter(|p| p.norm() <= MAX_WINDOW_MM)
        .copied()
        .collect();
    if let Some(noise) = noise {
        near = without_false_points(near, FALSE_POINT_SIGMAS * noise);
    }
    let within = |window: f64| -> Vec<Vector2<f64>> {
        near.iter()
            .filter(|p| p.norm() <= window)
            .copied()
            .collect()
    };
    let shortest = 2.0 * spacing;
    let first = Parabola::through(&within(shortest)).map_or(0.0, |fit| fit.curvature().abs());
    let longest = MAX_WINDOW_MM.min(0.5 / first.max(1e-9)).max(shortest);
    let window = noise.map_or(longest, |n| {
        (1.5 * spacing * (2.0 * n / DIRECTION_LIMIT_RAD).powi(2))
            .cbrt()
            .clamp(shortest, longest)
    });

    let used = within(window);
    let fit = Parabola::through(&used)?;
    (used.len() >= MIN_POINTS && gap_around_origin(&used, &fit)? <= window).then(|| EdgeFit {
        tangent: fit.tangent(),
        curvature_inv_mm: fit.curvature(),
    })
}

/// Distance along the edge between the points before and after the origin; `None` if there are none
/// on one side.
fn gap_around_origin(points: &[Vector2<f64>], fit: &Parabola) -> Option<f64> {
    let along = || points.iter().map(|p| fit.local(p).0);
    let before = along().filter(|x| *x <= 0.0).max_by(f64::total_cmp)?;
    let after = along().filter(|x| *x >= 0.0).min_by(f64::total_cmp)?;
    (along().any(|x| x < 0.0) && along().any(|x| x > 0.0)).then_some(after - before)
}

/// The `points` without those that lie further than `limit` from the parabola through most of them.
/// All of them if there is no such parabola, or if the rest would not surround the origin.
fn without_false_points(points: Vec<Vector2<f64>>, limit: f64) -> Vec<Vector2<f64>> {
    let Some(all) = Parabola::through(&points) else {
        return points;
    };
    if points.iter().all(|p| all.residual(p).abs() <= limit) {
        return points;
    }
    match largest_agreeing_group(&points, limit) {
        Some(group)
            if Parabola::through(&group)
                .and_then(|fit| gap_around_origin(&group, &fit))
                .is_some() =>
        {
            group
        }
        _ => points,
    }
}

/// The most points that lie within `limit` of a parabola through three of them, if they are at
/// least four and more than half.
fn largest_agreeing_group(points: &[Vector2<f64>], limit: f64) -> Option<Vec<Vector2<f64>>> {
    let mut best: Option<(Vec<Vector2<f64>>, f64)> = None;
    for i in 0..points.len() {
        for j in i + 1..points.len() {
            for k in j + 1..points.len() {
                let Some(fit) = Parabola::through(&[points[i], points[j], points[k]]) else {
                    continue;
                };
                let agrees = |p: &&Vector2<f64>| fit.residual(p).abs() <= limit;
                let group: Vec<_> = points.iter().filter(agrees).copied().collect();
                let sum: f64 = group.iter().map(|p| fit.residual(p).powi(2)).sum();
                let better = best.as_ref().is_none_or(|(b, s)| {
                    group.len() > b.len() || (group.len() == b.len() && sum < *s)
                });
                if better {
                    best = Some((group, sum));
                }
            }
        }
    }
    let (group, _) = best?;
    (group.len() >= MIN_POINTS && 2 * group.len() > points.len()).then_some(group)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SPACING: f64 = 2.7;

    /// Points on a circle through the origin that leaves it along `+X`; `curvature` 0 is a line.
    fn points(curvature: f64, at: impl IntoIterator<Item = i32>) -> Vec<Vector2<f64>> {
        let point = |k: i32| {
            let s = SPACING * (f64::from(k) + 0.3);
            if curvature == 0.0 {
                Vector2::new(s, 0.0)
            } else {
                let turn = s * curvature;
                Vector2::new(turn.sin() / curvature, (1.0 - turn.cos()) / curvature)
            }
        };
        at.into_iter().map(point).collect()
    }

    fn error_deg(fit: &EdgeFit) -> f64 {
        fit.tangent.y.atan2(fit.tangent.x).to_degrees()
    }

    #[test]
    fn direction_and_curvature_of_a_line_and_of_arcs() {
        for curvature in [0.0, 1.0 / 16.0, -1.0 / 29.0] {
            let fit = fit_edge_at(&points(curvature, -10..10), &Vector2::zeros()).expect("a fit");
            assert!(error_deg(&fit).abs() < 0.1, "{curvature}: {fit:?}");
            assert!(
                (fit.curvature_inv_mm - curvature).abs() < 0.003,
                "{curvature}: {fit:?}"
            );
        }
    }

    #[test]
    fn no_direction_where_the_points_do_not_show_the_edge() {
        let fit = |at: Vec<i32>| fit_edge_at(&points(0.0, at), &Vector2::zeros());
        assert!(fit((-10..10).collect()).is_some());
        assert!(fit((-10..0).collect()).is_none(), "one side is empty");
        assert!(fit((0..10).collect()).is_none(), "one side is empty");
        let gap: Vec<i32> = (-10..10).filter(|k| !(-3..2).contains(k)).collect();
        assert!(fit(gap).is_none(), "five points are missing");
        assert!(fit(vec![-1, 0, 1]).is_none(), "three points");
    }

    #[test]
    fn two_false_points_do_not_turn_the_edge() {
        let mut edge = points(0.0, -10..10);
        for (k, p) in edge.iter_mut().enumerate() {
            p.y += if k % 2 == 0 { 0.05 } else { -0.05 };
        }
        for p in &mut edge[11..13] {
            p.y += 1.5;
        }
        let fit = fit_edge_at(&edge, &Vector2::zeros()).expect("a fit");
        assert!(error_deg(&fit).abs() < 1.5, "{:.2} deg", error_deg(&fit));
    }
}
