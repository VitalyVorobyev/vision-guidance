//! Edge adjacency of a model's tracker mesh for occluding contours (G7, ADR 0016 addendum on
//! mesh-derived models).
//!
//! A mesh-derived [`crate::ObjectModel`] has no analytic silhouette generator: the outline of
//! its smooth surfaces is an *occluding contour*, the set of mesh edges whose two faces face
//! opposite ways seen from the camera. [`ContourEdges::build`] precomputes, once per model,
//! every edge that can be one:
//!
//! * **smooth** edges (dihedral angle at most `smooth_max_deg`). Sharper edges are creases,
//!   which the model's edge chains already describe, and are left out so they are not counted
//!   twice;
//! * **open** edges (one face), whose outline shows from every side, when `open_edges` is
//!   set. The importer clears it: the open edges of an imported tracker mesh are repair
//!   leftovers and the seams of removed hidden faces, and its genuine boundaries are crease
//!   chains already.
//!
//! Edges with both ends at the support contact (`z <` [`CONTACT_Z_M`]) are left out, as for
//! the crease chains (the object's own shadow corrupts that outline). Vertices are welded by
//! exact position, so a mesh with duplicated vertices still has its adjacency.
//!
//! Each candidate keeps the normals of its faces (consistently oriented) and the *smooth*
//! normal at its midpoint: the area-weighted normal of the faces around its two ends that are
//! joined across smooth edges.
//!
//! **Seen from a camera** ([`ContourEdges::segments_seen_from`]). From a camera centre `e`
//! (object frame), a smooth edge with face normals `n₀`, `n₁` lies on the occluding contour
//! when its faces face opposite ways, `(n₀·(e − m))·(n₁·(e − m)) < 0` at its midpoint `m`.
//! On a decimated smooth surface that test alone also fires on *folds*: small dents between
//! decimation facets that turn one facet away from the camera inside the outline, where the
//! rendered surface has no edge. A fold is told apart by the smooth normal: on a true contour
//! the surface the facets approximate is seen at grazing, so the smooth normal is nearly
//! perpendicular to the viewing ray; a fold sits on a part of the surface that still faces the
//! camera. An edge is kept when `|n̂_s·(e − m)/‖e − m‖| ≤ sin(`[`CONTOUR_GRAZING_DEG`]`)`.
//! Open edges among the candidates are always kept. Cost per pose: one pass over the
//! candidates with two or three dot products each. An occluding contour has no fixed bright
//! side (the surface may be darker or brighter than what lies behind it), so its samples carry
//! no polarity, exactly like crease and rim edges.

use std::collections::BTreeMap;

use nalgebra::Vector3;

/// Edges whose two ends lie below this height (object frame, metres) touch the support.
pub const CONTACT_Z_M: f64 = 0.5e-3;

/// Largest angle between the smooth surface tangent plane and the viewing ray at an accepted
/// contour edge (degrees).
pub const CONTOUR_GRAZING_DEG: f64 = 10.0;

/// One tracker-mesh edge that can be an occluding contour.
#[derive(Clone, Debug, PartialEq)]
pub struct ContourEdge {
    /// First end (object frame, metres).
    pub a: Vector3<f64>,
    /// Second end.
    pub b: Vector3<f64>,
    /// Unit outward normal of the first face.
    pub n0: Vector3<f64>,
    /// Unit outward normal of the second face (`None` on an open edge).
    pub n1: Option<Vector3<f64>>,
    /// Unit smooth normal at the midpoint.
    pub smooth_normal: Vector3<f64>,
}

/// Contour candidates of a mesh (see the module docs).
#[derive(Clone, Debug, PartialEq)]
pub struct ContourEdges {
    /// Smooth/sharp threshold the set was built with (degrees).
    pub smooth_max_deg: f64,
    /// Whether open edges are candidates.
    pub open_edges: bool,
    /// Candidate edges in a deterministic order.
    pub edges: Vec<ContourEdge>,
}

/// One face using an edge: the face and whether it runs the edge from the lower to the higher
/// welded vertex index.
#[derive(Clone, Copy)]
struct Use {
    face: usize,
    forward: bool,
}

impl ContourEdges {
    /// Precompute the contour candidates of the mesh `positions` / `triangles` (object frame,
    /// metres; counter-clockwise seen from outside).
    #[must_use]
    pub fn build(
        positions: &[Vector3<f64>],
        triangles: &[[u32; 3]],
        smooth_max_deg: f64,
        open_edges: bool,
    ) -> Self {
        // Weld by exact position (first occurrence wins).
        let mut canon: BTreeMap<[u64; 3], u32> = BTreeMap::new();
        let weld: Vec<u32> = positions
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let key = [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
                #[allow(clippy::cast_possible_truncation)]
                *canon.entry(key).or_insert(i as u32)
            })
            .collect();
        let tris: Vec<[usize; 3]> = triangles
            .iter()
            .map(|t| t.map(|i| weld[i as usize] as usize))
            .filter(|t| t[0] != t[1] && t[1] != t[2] && t[0] != t[2])
            .collect();
        let area_normal: Vec<Vector3<f64>> = tris
            .iter()
            .map(|t| {
                (positions[t[1]] - positions[t[0]]).cross(&(positions[t[2]] - positions[t[0]]))
            })
            .collect();
        let unit_normal: Vec<Vector3<f64>> = area_normal
            .iter()
            .map(|n| n.try_normalize(1e-30).unwrap_or_else(Vector3::zeros))
            .collect();

        let mut uses: BTreeMap<(usize, usize), Vec<Use>> = BTreeMap::new();
        for (face, t) in tris.iter().enumerate() {
            for k in 0..3 {
                let (u, v) = (t[k], t[(k + 1) % 3]);
                uses.entry((u.min(v), u.max(v))).or_default().push(Use {
                    face,
                    forward: u < v,
                });
            }
        }
        let cos_smooth = smooth_max_deg.to_radians().cos();
        // Normal of the second face as seen consistently with the first (a pair running the
        // edge the same way has one of them wound the other way round).
        let aligned = |a: Use, b: Use| {
            if a.forward == b.forward {
                -unit_normal[b.face]
            } else {
                unit_normal[b.face]
            }
        };
        let is_smooth = |us: &[Use]| {
            us.len() == 2 && unit_normal[us[0].face].dot(&aligned(us[0], us[1])) >= cos_smooth
        };

        // Wedges: faces around a vertex joined across smooth edges (union–find per vertex).
        let mut vertex_faces: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for (f, t) in tris.iter().enumerate() {
            for &v in t {
                vertex_faces.entry(v).or_default().push(f);
            }
        }
        let mut wedge_normal: BTreeMap<(usize, usize), Vector3<f64>> = BTreeMap::new();
        for (&v, faces) in &vertex_faces {
            let mut parent: Vec<usize> = (0..faces.len()).collect();
            fn find(parent: &mut [usize], mut i: usize) -> usize {
                while parent[i] != i {
                    parent[i] = parent[parent[i]];
                    i = parent[i];
                }
                i
            }
            for (i, &fi) in faces.iter().enumerate() {
                for &w in &tris[fi] {
                    if w == v {
                        continue;
                    }
                    let Some(us) = uses.get(&(v.min(w), v.max(w))) else {
                        continue;
                    };
                    if !is_smooth(us) {
                        continue;
                    }
                    let other = if us[0].face == fi {
                        us[1].face
                    } else {
                        us[0].face
                    };
                    if let Some(j) = faces.iter().position(|&f| f == other) {
                        let (ri, rj) = (find(&mut parent, i), find(&mut parent, j));
                        if ri != rj {
                            parent[ri.max(rj)] = ri.min(rj);
                        }
                    }
                }
            }
            let mut sums: BTreeMap<usize, Vector3<f64>> = BTreeMap::new();
            for i in 0..faces.len() {
                let r = find(&mut parent, i);
                *sums.entry(r).or_insert_with(Vector3::zeros) += area_normal[faces[i]];
            }
            for i in 0..faces.len() {
                let r = find(&mut parent, i);
                let n = sums[&r]
                    .try_normalize(1e-30)
                    .unwrap_or(unit_normal[faces[i]]);
                wedge_normal.insert((v, faces[i]), n);
            }
        }

        let mut edges = Vec::new();
        for (&(u, v), us) in &uses {
            let (a, b) = (positions[u], positions[v]);
            if a.z < CONTACT_Z_M && b.z < CONTACT_Z_M {
                continue;
            }
            let first = us[0];
            let n1 = match us.len() {
                1 if open_edges => None,
                2 if is_smooth(us) => Some(aligned(first, us[1])),
                _ => continue,
            };
            let smooth = (wedge_normal[&(u, first.face)] + wedge_normal[&(v, first.face)])
                .try_normalize(1e-30)
                .unwrap_or(unit_normal[first.face]);
            edges.push(ContourEdge {
                a,
                b,
                n0: unit_normal[first.face],
                n1,
                smooth_normal: smooth,
            });
        }
        Self {
            smooth_max_deg,
            open_edges,
            edges,
        }
    }

    /// The occluding-contour segments seen from the camera centre `eye_obj` (object frame), in
    /// the precomputed edge order (see the module docs).
    pub fn segments_seen_from<'a>(
        &'a self,
        eye_obj: &'a Vector3<f64>,
    ) -> impl Iterator<Item = (Vector3<f64>, Vector3<f64>)> + 'a {
        self.segments_within(eye_obj, CONTOUR_GRAZING_DEG.to_radians().sin())
    }

    /// [`Self::segments_seen_from`] with the grazing bound `max_facing = sin(angle)` (`1` turns
    /// it off).
    fn segments_within<'a>(
        &'a self,
        eye_obj: &'a Vector3<f64>,
        max_facing: f64,
    ) -> impl Iterator<Item = (Vector3<f64>, Vector3<f64>)> + 'a {
        self.edges.iter().filter_map(move |e| {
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
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cylinder_contour_lies_on_its_outline() {
        // Seen from the side (along −X from far away), the contour of a vertical cylinder is
        // the pair of generators at y = ±r: nothing else, and nothing from the inside.
        let (r, h, n) = (0.05, 0.03, 64);
        let (p, t) = cylinder(r, h, n);
        let c = ContourEdges::build(&p, &t, 40.0, true);
        let eye = Vector3::new(2.0, 0.0, 0.015);
        let segs: Vec<_> = c.segments_seen_from(&eye).collect();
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
        let raw: Vec<_> = c.segments_within(&eye, 1.0).collect();
        assert!(
            raw.iter().any(|(a, _)| angle(a) < 75.0),
            "the dent makes a raw fold"
        );
        let kept: Vec<_> = c.segments_seen_from(&eye).collect();
        assert!(!kept.is_empty());
        for (a, _) in &kept {
            assert!(angle(a) > 80.0, "fold accepted at {:.1}°", angle(a));
        }
    }

    #[test]
    fn the_contour_turns_with_the_eye_and_a_top_view_has_none() {
        // The outline generators are the ones perpendicular to the viewing direction: seen
        // from +Y they sit at x = ±r. From straight above, the side is never seen edge-on.
        let (r, h, n) = (0.05, 0.03, 64);
        let (p, t) = cylinder(r, h, n);
        let c = ContourEdges::build(&p, &t, 40.0, true);
        let eye = Vector3::new(0.0, 2.0, 0.015);
        let segs: Vec<_> = c.segments_seen_from(&eye).collect();
        assert!(!segs.is_empty());
        for (a, _) in &segs {
            assert!(a.y.abs() < r * 0.1 && a.x.abs() > r * 0.99, "{a:?}");
        }
        let above = Vector3::new(0.0, 0.0, 2.0);
        assert_eq!(c.segments_seen_from(&above).count(), 0);
    }

    /// Closed cylinder (radius `r`, height `h`, `n` sides) standing on `z = 0`.
    pub(crate) fn cylinder(r: f64, h: f64, n: u32) -> (Vec<Vector3<f64>>, Vec<[u32; 3]>) {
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
    fn cylinder_candidates_are_its_side_generators() {
        let (p, t) = cylinder(0.05, 0.03, 32);
        let c = ContourEdges::build(&p, &t, 40.0, true);
        // Side generators (smooth, 11.25° apart) and the diagonals of the side quads (flat)
        // are candidates; the top rim (90°) is a crease and the bottom rim touches the
        // support; the cap spokes are flat but lie partly at z = 0 (bottom) or are kept (top).
        assert!(c.edges.iter().all(|e| e.n1.is_some()), "closed mesh");
        let vertical = c
            .edges
            .iter()
            .filter(|e| (e.a.x - e.b.x).abs() < 1e-12 && (e.a.y - e.b.y).abs() < 1e-12)
            .count();
        assert_eq!(vertical, 32);
        let rim = c
            .edges
            .iter()
            .filter(|e| (e.a.z - 0.03).abs() < 1e-12 && (e.b.z - 0.03).abs() < 1e-12)
            .filter(|e| e.a.xy().norm() > 0.04 && e.b.xy().norm() > 0.04)
            .count();
        assert_eq!(rim, 0, "the top rim is a crease");
        for e in &c.edges {
            // Smooth normals on the side are radial and horizontal.
            if (e.a.x - e.b.x).abs() < 1e-12 && (e.a.y - e.b.y).abs() < 1e-12 {
                let radial = Vector3::new(e.a.x, e.a.y, 0.0).normalize();
                assert!(e.smooth_normal.dot(&radial) > 0.999, "{e:?}");
            }
        }
    }

    #[test]
    fn duplicated_vertices_are_welded_and_open_edges_kept() {
        // Two triangles of one square with their shared corners duplicated: one smooth
        // (flat) diagonal and four open edges.
        let p = vec![
            Vector3::new(0.0, 0.0, 0.01),
            Vector3::new(0.01, 0.0, 0.01),
            Vector3::new(0.01, 0.01, 0.01),
            Vector3::new(0.0, 0.0, 0.01),
            Vector3::new(0.01, 0.01, 0.01),
            Vector3::new(0.0, 0.01, 0.01),
        ];
        let t = vec![[0, 1, 2], [3, 4, 5]];
        let c = ContourEdges::build(&p, &t, 40.0, true);
        assert_eq!(c.edges.len(), 5);
        assert_eq!(c.edges.iter().filter(|e| e.n1.is_none()).count(), 4);
        let closed_only = ContourEdges::build(&p, &t, 40.0, false);
        assert_eq!(closed_only.edges.len(), 1);
    }
}
