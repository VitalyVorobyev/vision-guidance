//! Small numeric helpers shared by the perception pipelines.

use vision_metrology::Point2f;

/// Median of the finite values (mean of the two middle values for an even count); `None`
/// when no value is finite.
pub fn median_finite(values: impl Iterator<Item = f64>) -> Option<f64> {
    let mut vals: Vec<f64> = values.filter(|v| v.is_finite()).collect();
    if vals.is_empty() {
        return None;
    }
    vals.sort_by(f64::total_cmp);
    let mid = vals.len() / 2;
    Some(if vals.len().is_multiple_of(2) {
        0.5 * (vals[mid - 1] + vals[mid])
    } else {
        vals[mid]
    })
}

/// Upper median (`sorted[n / 2]`) of a non-empty slice, sorting it in place.
///
/// # Panics
/// Panics when `vals` is empty.
pub fn upper_median_in_place(vals: &mut [f64]) -> f64 {
    vals.sort_by(f64::total_cmp);
    vals[vals.len() / 2]
}

/// Even-odd (crossing-number) point-in-polygon test; `poly` is closed implicitly.
#[must_use]
pub fn point_in_polygon(p: [f32; 2], poly: &[Point2f]) -> bool {
    let mut inside = false;
    let n = poly.len();
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        if ((a.y > p[1]) != (b.y > p[1]))
            && (p[0] < (b.x - a.x) * (p[1] - a.y) / (b.y - a.y + 1e-12) + a.x)
        {
            inside = !inside;
        }
    }
    inside
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn median_finite_ignores_non_finite_values_and_averages_even_counts() {
        assert_eq!(
            median_finite([3.0, f64::NAN, 1.0, 2.0].into_iter()),
            Some(2.0)
        );
        assert_eq!(median_finite([4.0, 1.0, 3.0, 2.0].into_iter()), Some(2.5));
        assert_eq!(median_finite([f64::INFINITY].into_iter()), None);
        assert_eq!(median_finite(std::iter::empty()), None);
    }

    #[test]
    fn upper_median_picks_the_upper_middle_value() {
        assert_eq!(upper_median_in_place(&mut [5.0, 1.0, 3.0]), 3.0);
        assert_eq!(upper_median_in_place(&mut [4.0, 1.0, 3.0, 2.0]), 3.0);
    }

    #[test]
    fn point_in_polygon_handles_convex_and_concave_shapes() {
        let square = [
            Point2f::new(0.0, 0.0),
            Point2f::new(10.0, 0.0),
            Point2f::new(10.0, 10.0),
            Point2f::new(0.0, 10.0),
        ];
        assert!(point_in_polygon([5.0, 5.0], &square));
        assert!(!point_in_polygon([15.0, 5.0], &square));
        // An L shape: the notch at the top right is outside.
        let ell = [
            Point2f::new(0.0, 0.0),
            Point2f::new(10.0, 0.0),
            Point2f::new(10.0, 4.0),
            Point2f::new(4.0, 4.0),
            Point2f::new(4.0, 10.0),
            Point2f::new(0.0, 10.0),
        ];
        assert!(point_in_polygon([2.0, 8.0], &ell));
        assert!(!point_in_polygon([8.0, 8.0], &ell));
    }
}
