//! Percentiles of sorted samples.
//!
//! Two definitions are in use and both are kept so that every logged number stays
//! reproducible:
//!
//! - [`percentile_nearest_rank`] — the textbook nearest-rank definition. Use it for new code.
//!   The pose-reach Monte Carlo quantiles use it.
//! - [`percentile_rounded_index`] — the element at index `round((n − 1) · p)`. The run
//!   summaries (`cross_track_p95_mm`, `yaw_p95_deg`, `p95_latency_ms`), the photometric glare
//!   diagnostics and the L3 study use it; changing them to nearest rank would change logged
//!   values, so they keep it.
//!
//! Both take samples sorted ascending (e.g. with `sort_by(f64::total_cmp)`).

/// Nearest-rank percentile: the sample of 1-based rank `ceil(p · n)`, clamped to `[1, n]`.
///
/// # Panics
/// Panics when `sorted` is empty.
#[must_use]
pub fn percentile_nearest_rank(sorted: &[f64], p: f64) -> f64 {
    let n = sorted.len();
    sorted[(((n as f64) * p).ceil() as usize).clamp(1, n) - 1]
}

/// Rounded-index percentile: the sample at index `round((n − 1) · p)`, clamped to `n − 1`.
///
/// # Panics
/// Panics when `sorted` is empty.
#[must_use]
pub fn percentile_rounded_index(sorted: &[f64], p: f64) -> f64 {
    let n = sorted.len();
    let idx = ((n - 1) as f64 * p).round() as usize;
    sorted[idx.min(n - 1)]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nearest_rank_matches_the_textbook_definition() {
        let v: Vec<f64> = (1..=20).map(f64::from).collect();
        assert_eq!(percentile_nearest_rank(&v, 0.5), 10.0);
        assert_eq!(percentile_nearest_rank(&v, 0.95), 19.0);
        assert_eq!(percentile_nearest_rank(&v, 1.0), 20.0);
        assert_eq!(percentile_nearest_rank(&v, 0.0), 1.0);
        assert_eq!(percentile_nearest_rank(&[7.0], 0.95), 7.0);
    }

    #[test]
    fn rounded_index_rounds_the_fractional_index() {
        let v: Vec<f64> = (1..=20).map(f64::from).collect();
        // round(19 · 0.95) = round(18.05) = 18 → the 19th sample.
        assert_eq!(percentile_rounded_index(&v, 0.95), 19.0);
        // round(19 · 0.5) = round(9.5) = 10 → the 11th sample (nearest rank gives the 10th).
        assert_eq!(percentile_rounded_index(&v, 0.5), 11.0);
        assert_eq!(percentile_rounded_index(&v, 1.5), 20.0);
    }
}
