//! Occluding contours of a mesh-derived object model for the edge tracker and the cold-start
//! detector (`object_pose`, ADR 0016 addendum on mesh-derived models).
//!
//! The candidates are precomputed once per model ([`vg_core::ContourEdges`]: smooth
//! tracker-mesh edges, open edges if the model asks for them, without the support-contact
//! outline). Seen from a camera centre `e`
//! (object frame), a smooth edge with face normals `n₀`, `n₁` lies on the occluding contour
//! when its faces face opposite ways, `(n₀·(e − m))·(n₁·(e − m)) < 0` at its midpoint `m`.
//!
//! On a decimated smooth surface that test alone also fires on *folds*: small dents between
//! decimation facets that turn one facet away from the camera inside the outline, where the
//! rendered surface has no edge. A fold is told apart by the **smooth normal** at the edge
//! (the area-weighted normal of the facets around it, joined across smooth edges): on a true
//! contour the surface the facets approximate is seen at grazing, so the smooth normal is
//! nearly perpendicular to the viewing ray; a fold sits on a part of the surface that still
//! faces the camera. An edge is kept when `|n̂_s·(e − m)/‖e − m‖| ≤ sin(`[`CONTOUR_GRAZING_DEG`]`)`.
//! Open edges among the candidates are always kept.
//!
//! Cost per pose: one pass over the candidates with two or three dot products each.
//!
//! An occluding contour has no fixed bright side (the surface may be darker or brighter than
//! what lies behind it), so its samples carry no polarity, exactly like crease and rim edges.

use nalgebra::Vector3;
use vg_core::ContourEdges;

/// Largest angle between the smooth surface tangent plane and the viewing ray at an accepted
/// contour edge (degrees).
pub(crate) const CONTOUR_GRAZING_DEG: f64 = 10.0;

/// The occluding-contour segments of `contours` seen from the camera centre `eye_obj` (object
/// frame), in the precomputed edge order.
pub(crate) fn contour_segments<'a>(
    contours: &'a ContourEdges,
    eye_obj: &'a Vector3<f64>,
) -> impl Iterator<Item = (Vector3<f64>, Vector3<f64>)> + 'a {
    segments_within(contours, eye_obj, CONTOUR_GRAZING_DEG.to_radians().sin())
}

/// [`contour_segments`] with the grazing bound `max_facing = sin(angle)` (`1` turns it off).
fn segments_within<'a>(
    contours: &'a ContourEdges,
    eye_obj: &'a Vector3<f64>,
    max_facing: f64,
) -> impl Iterator<Item = (Vector3<f64>, Vector3<f64>)> + 'a {
    contours.edges.iter().filter_map(move |e| {
        let view = eye_obj - (e.a + e.b) * 0.5;
        let flips = e.n1.is_none_or(|n1| {
            let (s0, s1) = (e.n0.dot(&view), n1.dot(&view));
            (s0 > 0.0 && s1 < 0.0) || (s0 < 0.0 && s1 > 0.0)
        });
        let grazing =
            e.n1.is_none() || e.smooth_normal.dot(&view).abs() <= max_facing * view.norm();
        (flips && grazing).then_some((e.a, e.b))
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cylinder(r: f64, h: f64, n: u32) -> (Vec<Vector3<f64>>, Vec<[u32; 3]>) {
        let mut p = Vec::new();
        for z in [0.0, h] {
            for k in 0..n {
                let a = std::f64::consts::TAU * f64::from(k) / f64::from(n);
                p.push(Vector3::new(r * a.cos(), r * a.sin(), z));
            }
        }
        p.push(Vector3::new(0.0, 0.0, 0.0));
        p.push(Vector3::new(0.0, 0.0, h));
        let (bot, top) = (2 * n, 2 * n + 1);
        let mut t = Vec::new();
        for k in 0..n {
            let j = (k + 1) % n;
            t.push([k, j, n + j]);
            t.push([k, n + j, n + k]);
            t.push([n + k, n + j, top]);
            t.push([j, k, bot]);
        }
        (p, t)
    }

    #[test]
    fn cylinder_contour_lies_on_its_outline() {
        // Seen from the side (along −X from far away), the contour of a vertical cylinder is
        // the pair of generators at y = ±r: nothing else, and nothing from the inside.
        let (r, h, n) = (0.05, 0.03, 64);
        let (p, t) = cylinder(r, h, n);
        let c = ContourEdges::build(&p, &t, 40.0, true);
        let eye = Vector3::new(2.0, 0.0, 0.015);
        let segs: Vec<_> = contour_segments(&c, &eye).collect();
        assert!(!segs.is_empty());
        for (a, b) in &segs {
            // On the side surface, vertical, at the extreme |y| seen from +X.
            assert!(
                (a.x - b.x).abs() < 1e-12 && (a.y - b.y).abs() < 1e-12,
                "{a:?} {b:?}"
            );
            assert!(a.y.abs() > r * (std::f64::consts::PI / f64::from(n)).cos() - 1e-9);
            assert!(a.x.abs() < r * 0.1, "{a:?}");
        }
        let ys: Vec<f64> = segs.iter().map(|(a, _)| a.y.signum()).collect();
        assert!(ys.contains(&1.0) && ys.contains(&-1.0), "both sides");
    }

    #[test]
    fn a_fold_inside_the_outline_is_not_a_contour() {
        // Push one side generator of a 128-sided cylinder 1.7 mm inwards, 62° away from the
        // viewing direction: the facet before it turns about 33° away from the camera (still
        // a smooth edge), so the raw facing test fires inside the outline. The smooth normal
        // there is about 15° from grazing, so only the true outline generators (near ±90°)
        // are kept.
        let (r, h, n) = (0.05, 0.03, 128_u32);
        let (mut p, t) = cylinder(r, h, n);
        for i in [22usize, 22 + n as usize] {
            let radial = Vector3::new(p[i].x, p[i].y, 0.0).normalize();
            p[i] -= radial * 0.0017;
        }
        let c = ContourEdges::build(&p, &t, 40.0, true);
        let eye = Vector3::new(20.0, 0.0, 0.015);
        let angle = |a: &Vector3<f64>| a.y.atan2(a.x).abs().to_degrees();
        let raw: Vec<_> = segments_within(&c, &eye, 1.0).collect();
        assert!(
            raw.iter().any(|(a, _)| angle(a) < 75.0),
            "the dent makes a raw fold"
        );
        let kept: Vec<_> = contour_segments(&c, &eye).collect();
        assert!(!kept.is_empty());
        for (a, _) in &kept {
            assert!(angle(a) > 80.0, "fold accepted at {:.1}°", angle(a));
        }
    }
}
