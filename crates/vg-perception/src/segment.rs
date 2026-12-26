//! Silhouette segmentation shared by the contour, part-pose, stereo, laser and prior
//! pipelines: Otsu threshold → outer boundary loops → largest unclipped loop → RDP
//! simplification to a counter-clockwise closed curve.
//!
//! The pieces are separate because the callers differ in what they do between the steps
//! (a hint-selected loop, a clipped-part error, a descriptor-ranked loop); [`largest_outer_loop`]
//! is the whole chain for callers that need nothing in between.

use vision_metrology::Connectivity;
use vision_metrology::contour::simplify_polyline_rdp;
use vision_metrology::curve::Curve;
use vision_metrology::segment::{
    BoundaryLoop, LoopKind, boundaries_of_mask, otsu_threshold, threshold_binary,
};
use vision_metrology::{Image, Point2f};

use crate::error::Result;

/// Boundary loops (8-connected) of the bright regions above `max(otsu, min_threshold_dn)`.
#[must_use]
pub fn otsu_boundary_loops(image: &Image<u8>, min_threshold_dn: u8) -> Vec<BoundaryLoop> {
    let thresh = otsu_threshold(image).max(min_threshold_dn);
    let mask = threshold_binary(image, thresh);
    boundaries_of_mask(&mask, Connectivity::C8)
}

/// An outer loop that does not touch the image border and encloses at least `min_area_px`.
#[must_use]
pub fn is_unclipped_outer(l: &BoundaryLoop, min_area_px: f64) -> bool {
    l.kind == LoopKind::Outer && !l.is_clipped() && l.signed_area().abs() >= min_area_px
}

/// The loop with the largest absolute area (the last one on ties).
pub fn largest_by_area<'a>(
    loops: impl IntoIterator<Item = &'a BoundaryLoop>,
) -> Option<&'a BoundaryLoop> {
    loops
        .into_iter()
        .max_by(|a, b| a.signed_area().abs().total_cmp(&b.signed_area().abs()))
}

/// The largest unclipped outer loop of at least `min_area_px`.
#[must_use]
pub fn largest_unclipped_outer(loops: &[BoundaryLoop], min_area_px: f64) -> Option<&BoundaryLoop> {
    largest_by_area(loops.iter().filter(|l| is_unclipped_outer(l, min_area_px)))
}

/// A closed curve through `points`, reversed if needed so that it runs counter-clockwise
/// (positive signed area).
///
/// # Errors
/// Fails when `points` cannot form a closed curve.
pub fn ccw_closed_curve(points: Vec<Point2f>) -> Result<Curve> {
    let curve = Curve::closed(points)?;
    Ok(if curve.signed_area().unwrap_or(0.0) < 0.0 {
        curve.reversed()
    } else {
        curve
    })
}

/// The vertices RDP keeps of `curve` at tolerance `eps_px`, in curve order.
///
/// # Errors
/// Fails when `eps_px` is not finite and positive.
pub fn rdp_vertices(curve: &Curve, eps_px: f32) -> Result<Vec<Point2f>> {
    let kept = simplify_polyline_rdp(curve.points(), eps_px)?;
    Ok(kept.iter().map(|&i| curve.points()[i]).collect())
}

/// Counter-clockwise staircase → RDP at `eps_px` → counter-clockwise closed curve.
///
/// # Errors
/// Fails when the loop or its simplification cannot form a closed curve.
pub fn simplified_ccw_curve(points: Vec<Point2f>, eps_px: f32) -> Result<Curve> {
    let staircase = ccw_closed_curve(points)?;
    ccw_closed_curve(rdp_vertices(&staircase, eps_px)?)
}

/// The whole chain: Otsu (floored at `min_threshold_dn`) → largest unclipped outer loop of
/// at least `min_area_px` → RDP at `rdp_eps_px` → counter-clockwise closed curve. `None`
/// when no loop qualifies or the curve degenerates.
#[must_use]
pub fn largest_outer_loop(
    image: &Image<u8>,
    min_threshold_dn: u8,
    min_area_px: f64,
    rdp_eps_px: f32,
) -> Option<Curve> {
    let loops = otsu_boundary_loops(image, min_threshold_dn);
    let best = largest_unclipped_outer(&loops, min_area_px)?;
    simplified_ccw_curve(best.points.clone(), rdp_eps_px).ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A dark image with bright axis-aligned rectangles `[x0, y0, x1, y1)`.
    fn rects(w: usize, h: usize, boxes: &[[usize; 4]]) -> Image<u8> {
        let mut data = vec![30_u8; w * h];
        for &[x0, y0, x1, y1] in boxes {
            for y in y0..y1 {
                for x in x0..x1 {
                    data[y * w + x] = 220;
                }
            }
        }
        Image::from_vec(w, h, data).unwrap()
    }

    #[test]
    fn largest_unclipped_loop_skips_border_touching_and_small_regions() {
        // A big region clipped by the left border, a medium interior one, a tiny one.
        let img = rects(
            120,
            90,
            &[[0, 10, 50, 80], [60, 20, 100, 60], [105, 70, 110, 75]],
        );
        let loops = otsu_boundary_loops(&img, 0);
        let best = largest_unclipped_outer(&loops, 50.0).expect("interior region");
        let area = best.signed_area().abs();
        assert!((area - 40.0 * 40.0).abs() < 100.0, "area {area}");
        assert!(largest_unclipped_outer(&loops, 5000.0).is_none());
    }

    #[test]
    fn simplified_curve_is_counter_clockwise_and_keeps_the_corners() {
        let img = rects(80, 60, &[[20, 15, 60, 45]]);
        let curve = largest_outer_loop(&img, 0, 50.0, 0.75).expect("rectangle");
        assert!(curve.signed_area().unwrap() > 0.0);
        assert!(curve.points().len() >= 4 && curve.points().len() <= 8);
    }

    #[test]
    fn threshold_floor_hides_regions_below_it() {
        let img = rects(80, 60, &[[20, 15, 60, 45]]);
        assert!(largest_outer_loop(&img, 230, 50.0, 0.75).is_none());
    }
}
