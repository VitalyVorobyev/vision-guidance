//! Geometry-only triangle rasterisation shared by the simulator's mesh renderer and the
//! perception hidden-line test (G7).
//!
//! Everything works in *undistorted normalised camera coordinates* `(x/z, y/z)`: a straight
//! 3D edge stays straight there, so an edge-function / ray test against normalised
//! coordinates is exact even when the real image is lens-distorted. Callers that need pixels
//! map them through their own camera model.

use nalgebra::{Isometry3, Vector3};

/// Intersection of the camera ray through normalised coordinates `(xn, yn)` with a
/// camera-frame triangle.
///
/// Returns `(z_depth, w1, w2)` with barycentric weights of `b` and `c` (`w0 = 1 − w1 − w2`),
/// or `None` when the ray misses or the hit lies behind the camera. Back faces are hit too
/// (models may be open). The ray is `t·(xn, yn, 1)`, so `t` is the z-depth.
#[must_use]
#[inline]
pub fn ray_triangle_normalized(
    a: &Vector3<f64>,
    b: &Vector3<f64>,
    c: &Vector3<f64>,
    xn: f64,
    yn: f64,
) -> Option<(f64, f64, f64)> {
    let d = Vector3::new(xn, yn, 1.0);
    let e1 = b - a;
    let e2 = c - a;
    let p = d.cross(&e2);
    let det = e1.dot(&p);
    if det.abs() < 1e-18 {
        return None;
    }
    let inv = 1.0 / det;
    let s = -a;
    let w1 = s.dot(&p) * inv;
    if !(0.0..=1.0).contains(&w1) {
        return None;
    }
    let q = s.cross(&e1);
    let w2 = d.dot(&q) * inv;
    if w2 < 0.0 || w1 + w2 > 1.0 {
        return None;
    }
    let t = e2.dot(&q) * inv;
    (t > 0.0).then_some((t, w1, w2))
}

/// Pinhole intrinsics of a raster grid (pixels).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RasterIntrinsics {
    /// Grid width (pixels).
    pub width: usize,
    /// Grid height (pixels).
    pub height: usize,
    /// Focal length along x (pixels).
    pub fx: f64,
    /// Focal length along y (pixels).
    pub fy: f64,
    /// Principal point x (pixels).
    pub cx: f64,
    /// Principal point y (pixels).
    pub cy: f64,
}

impl RasterIntrinsics {
    /// The same field of view on a grid scaled by `s` (for example `0.25` for a quarter-
    /// resolution visibility buffer).
    #[must_use]
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        clippy::cast_precision_loss
    )]
    pub fn scaled(&self, s: f64) -> Self {
        Self {
            width: ((self.width as f64 * s).round() as usize).max(1),
            height: ((self.height as f64 * s).round() as usize).max(1),
            fx: self.fx * s,
            fy: self.fy * s,
            cx: (self.cx + 0.5) * s - 0.5,
            cy: (self.cy + 0.5) * s - 0.5,
        }
    }
}

/// A z-buffer over a pinhole grid holding the nearest depth and triangle id per pixel centre.
#[derive(Clone, Debug)]
pub struct DepthRaster {
    intr: RasterIntrinsics,
    depth: Vec<f64>,
    tri: Vec<u32>,
}

/// Marker for an empty pixel in [`DepthRaster::triangle_at`].
pub const NO_TRIANGLE: u32 = u32::MAX;

impl DepthRaster {
    /// An empty raster.
    #[must_use]
    pub fn new(intr: RasterIntrinsics) -> Self {
        let n = intr.width * intr.height;
        Self {
            intr,
            depth: vec![f64::INFINITY; n],
            tri: vec![NO_TRIANGLE; n],
        }
    }

    /// Grid intrinsics.
    #[must_use]
    pub const fn intrinsics(&self) -> &RasterIntrinsics {
        &self.intr
    }

    /// Clear to empty.
    pub fn clear(&mut self) {
        self.depth.fill(f64::INFINITY);
        self.tri.fill(NO_TRIANGLE);
    }

    /// Rasterise a mesh posed at `cam_se3_obj`. Triangles with a vertex closer than `near_m`
    /// are skipped (no clipping: objects stay far from the camera in every scenario).
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        clippy::cast_precision_loss,
        clippy::cast_possible_wrap
    )]
    pub fn rasterize(
        &mut self,
        cam_se3_obj: &Isometry3<f64>,
        positions_obj: &[Vector3<f64>],
        triangles: &[[u32; 3]],
        near_m: f64,
    ) {
        let RasterIntrinsics {
            width,
            height,
            fx,
            fy,
            cx,
            cy,
        } = self.intr;
        let cam: Vec<Vector3<f64>> = positions_obj
            .iter()
            .map(|p| cam_se3_obj.transform_vector(p) + cam_se3_obj.translation.vector)
            .collect();
        for (id, t) in triangles.iter().enumerate() {
            let [a, b, c] = t.map(|i| cam[i as usize]);
            if a.z < near_m || b.z < near_m || c.z < near_m {
                continue;
            }
            let us = [a, b, c].map(|p| fx * p.x / p.z + cx);
            let vs = [a, b, c].map(|p| fy * p.y / p.z + cy);
            let u0 = us
                .iter()
                .copied()
                .fold(f64::INFINITY, f64::min)
                .ceil()
                .max(0.0);
            let u1 = us
                .iter()
                .copied()
                .fold(f64::NEG_INFINITY, f64::max)
                .floor()
                .min(width as f64 - 1.0);
            let v0 = vs
                .iter()
                .copied()
                .fold(f64::INFINITY, f64::min)
                .ceil()
                .max(0.0);
            let v1 = vs
                .iter()
                .copied()
                .fold(f64::NEG_INFINITY, f64::max)
                .floor()
                .min(height as f64 - 1.0);
            if u0 > u1 || v0 > v1 {
                continue;
            }
            let x_range = [(u0 - cx) / fx, (u1 - cx) / fx];
            let y_range = [(v0 - cy) / fy, (v1 - cy) / fy];
            let Some(spans) = RowSpans::new(&a, &b, &c, x_range, y_range, fx) else {
                continue;
            };
            for v in (v0 as usize)..=(v1 as usize) {
                let yn = (v as f64 - cy) / fy;
                let Some((ua, ub)) = spans.row(yn, u0, u1, cx) else {
                    continue;
                };
                for u in ua..=ub {
                    let xn = (u as f64 - cx) / fx;
                    if let Some((z, _, _)) = ray_triangle_normalized(&a, &b, &c, xn, yn) {
                        let k = v * width + u;
                        if z < self.depth[k] {
                            self.depth[k] = z;
                            self.tri[k] = id as u32;
                        }
                    }
                }
            }
        }
    }

    /// Nearest depth at a pixel, `None` when empty or outside the grid.
    #[must_use]
    pub fn depth_at(&self, u: usize, v: usize) -> Option<f64> {
        (u < self.intr.width && v < self.intr.height)
            .then(|| self.depth[v * self.intr.width + u])
            .filter(|d| d.is_finite())
    }

    /// Nearest triangle id at a pixel ([`NO_TRIANGLE`] when empty or outside).
    #[must_use]
    pub fn triangle_at(&self, u: usize, v: usize) -> u32 {
        if u < self.intr.width && v < self.intr.height {
            self.tri[v * self.intr.width + u]
        } else {
            NO_TRIANGLE
        }
    }

    /// Whether a camera-frame point is not hidden at its own pixel: the nearest pixel is empty
    /// or its surface is no closer than `tol_m` in front of the point. Use on a full-resolution
    /// raster; points on silhouette edges land on either the object or the background, both
    /// of which count as visible.
    #[must_use]
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        clippy::cast_precision_loss
    )]
    pub fn is_unoccluded(&self, p_cam: &Vector3<f64>, tol_m: f64) -> bool {
        if p_cam.z <= 0.0 {
            return false;
        }
        let u = (self.intr.fx * p_cam.x / p_cam.z + self.intr.cx).round();
        let v = (self.intr.fy * p_cam.y / p_cam.z + self.intr.cy).round();
        if u < 0.0 || v < 0.0 {
            return true;
        }
        self.depth_at(u as usize, v as usize)
            .is_none_or(|d| p_cam.z <= d + tol_m)
    }

    /// Whether a camera-frame point is not hidden behind the rasterised surface. A point is
    /// visible when it is in front of the camera and no surface in the 3×3 pixel
    /// neighbourhood is closer by more than `tol_m` (edges lie exactly on faces, so a pure
    /// centre-pixel test would flicker).
    #[must_use]
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        clippy::cast_precision_loss
    )]
    pub fn is_visible(&self, p_cam: &Vector3<f64>, tol_m: f64) -> bool {
        if p_cam.z <= 0.0 {
            return false;
        }
        let u = self.intr.fx * p_cam.x / p_cam.z + self.intr.cx;
        let v = self.intr.fy * p_cam.y / p_cam.z + self.intr.cy;
        let (ur, vr) = (u.round(), v.round());
        if ur < 0.0 || vr < 0.0 {
            return true;
        }
        let (ui, vi) = (ur as usize, vr as usize);
        let mut farthest = 0.0_f64;
        let mut any = false;
        for dv in [-1_isize, 0, 1] {
            for du in [-1_isize, 0, 1] {
                let (Some(uu), Some(vv)) = (ui.checked_add_signed(du), vi.checked_add_signed(dv))
                else {
                    continue;
                };
                match self.depth_at(uu, vv) {
                    Some(d) => {
                        any = true;
                        farthest = farthest.max(d);
                    }
                    None => return true,
                }
            }
        }
        !any || p_cam.z <= farthest + tol_m
    }
}

/// Slack (pixels) of [`RowSpans`] bounds against rounding in the pixel ↔ ray conversion.
const SPAN_SLACK_PX: f64 = 1e-6;

/// Conservative per-row pixel spans of one triangle for [`DepthRaster::rasterize`].
///
/// [`ray_triangle_normalized`] accepts the ray `d = (x, y, 1)` only where (with `σ` the sign
/// of its depth numerator `e2·q`, which is the same for every ray) the three linear forms
/// `σ·d·g1`, `σ·d·q` and `σ·d·(m − g1 − q)` are non-negative and `σ·det > 0`, with
/// `g1 = a × e2`, `q = e1 × a`, `m = e2 × e1` (its `w1·det`, `w2·det` and `det`). Rounding
/// moves the computed forms by at most about `1e-15·S`, with
/// `S = (‖a‖₁ + ‖e1‖₁ + ‖e2‖₁)² · max ‖d‖₁` over the box. A span keeps every pixel where
/// each form is at least `−2·1e-9·S` (plus [`SPAN_SLACK_PX`]), so the pixels it leaves out
/// are pixels the exact test rejects: the raster is bit-for-bit the one of
/// testing every pixel of the bounding box, only faster for thin or diagonal triangles.
struct RowSpans {
    /// `σ·(g1, q, m − g1 − q)`.
    forms: [[f64; 3]; 3],
    margin: f64,
    fx: f64,
    /// Whether spans are computed (otherwise every row is kept whole).
    exact: bool,
}

impl RowSpans {
    /// `None` when the triangle can hit no ray (zero or undefined depth numerator).
    fn new(
        a: &Vector3<f64>,
        b: &Vector3<f64>,
        c: &Vector3<f64>,
        x_range: [f64; 2],
        y_range: [f64; 2],
        fx: f64,
    ) -> Option<Self> {
        // The same operations as `ray_triangle_normalized`, so `tn` is its exact value.
        let e1 = b - a;
        let e2 = c - a;
        let s = -a;
        let tn = e2.dot(&s.cross(&e1));
        if tn == 0.0 || tn.is_nan() {
            return None;
        }
        let sigma = tn.signum();
        let g1 = a.cross(&e2) * sigma;
        let q = e1.cross(a) * sigma;
        let third = e2.cross(&e1) * sigma - g1 - q;
        let l1 = |v: &Vector3<f64>| v.x.abs() + v.y.abs() + v.z.abs();
        let d_max =
            1.0 + x_range[0].abs().max(x_range[1].abs()) + y_range[0].abs().max(y_range[1].abs());
        let scale = (l1(a) + l1(&e1) + l1(&e2)).powi(2) * d_max;
        let forms: [[f64; 3]; 3] = [g1.into(), q.into(), third.into()];
        // Non-finite input (or a mirrored grid) keeps whole rows.
        let exact = fx > 0.0 && scale.is_finite() && forms.iter().flatten().all(|v| v.is_finite());
        Some(Self {
            forms,
            margin: 2e-9 * scale,
            fx,
            exact,
        })
    }

    /// Inclusive pixel columns of row `yn` that may hit, within `[u0, u1]`.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    fn row(&self, yn: f64, u0: f64, u1: f64, cx: f64) -> Option<(usize, usize)> {
        if !self.exact {
            return Some((u0 as usize, u1 as usize));
        }
        let (mut lo, mut hi) = (f64::NEG_INFINITY, f64::INFINITY);
        for f in &self.forms {
            let rest = f[1] * yn + f[2];
            if f[0] > 0.0 {
                lo = lo.max((-self.margin - rest) / f[0]);
            } else if f[0] < 0.0 {
                hi = hi.min((-self.margin - rest) / f[0]);
            } else if rest < -self.margin {
                return None;
            }
        }
        // `f64::max` / `min` ignore a NaN bound, which keeps the whole side of the row. The
        // 1e-6 px slack covers the rounding of `x = (u − cx) / fx` against the bounds.
        let ua = (self.fx * lo + cx - SPAN_SLACK_PX).ceil().max(u0);
        let ub = (self.fx * hi + cx + SPAN_SLACK_PX).floor().min(u1);
        (ua <= ub).then_some((ua as usize, ub as usize))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Translation3, UnitQuaternion};

    fn quad() -> (Vec<Vector3<f64>>, Vec<[u32; 3]>) {
        (
            vec![
                Vector3::new(-0.05, -0.05, 0.0),
                Vector3::new(0.05, -0.05, 0.0),
                Vector3::new(0.05, 0.05, 0.0),
                Vector3::new(-0.05, 0.05, 0.0),
            ],
            vec![[0, 1, 2], [0, 2, 3]],
        )
    }

    #[test]
    fn ray_hits_inside_and_misses_outside() {
        let a = Vector3::new(-1.0, -1.0, 2.0);
        let b = Vector3::new(1.0, -1.0, 2.0);
        let c = Vector3::new(0.0, 1.0, 2.0);
        let (z, w1, w2) = ray_triangle_normalized(&a, &b, &c, 0.0, 0.0).unwrap();
        assert!((z - 2.0).abs() < 1e-12);
        assert!(w1 > 0.0 && w2 > 0.0);
        assert!(ray_triangle_normalized(&a, &b, &c, 2.0, 0.0).is_none());
    }

    #[test]
    fn raster_covers_projected_square_and_hides_points_behind_it() {
        let intr = RasterIntrinsics {
            width: 200,
            height: 200,
            fx: 400.0,
            fy: 400.0,
            cx: 99.5,
            cy: 99.5,
        };
        let (pos, tri) = quad();
        // Square 0.4 m in front of the camera, facing it: 0.1 m → 100 px wide.
        let cam_se3_obj =
            Isometry3::from_parts(Translation3::new(0.0, 0.0, 0.4), UnitQuaternion::identity());
        let mut r = DepthRaster::new(intr);
        r.rasterize(&cam_se3_obj, &pos, &tri, 0.01);
        let covered = (0..200)
            .flat_map(|v| (0..200).map(move |u| (u, v)))
            .filter(|&(u, v)| r.depth_at(u, v).is_some())
            .count();
        assert!((covered as i64 - 10_000).abs() < 300, "covered {covered}");
        assert!(r.is_visible(&Vector3::new(0.0, 0.0, 0.399), 1e-3));
        assert!(!r.is_visible(&Vector3::new(0.0, 0.0, 0.45), 1e-3));
        // Off the square: nothing occludes it.
        assert!(r.is_visible(&Vector3::new(0.1, 0.0, 0.6), 1e-3));
        assert!(r.is_unoccluded(&Vector3::new(0.0, 0.0, 0.4005), 1e-3));
        assert!(!r.is_unoccluded(&Vector3::new(0.0, 0.0, 0.45), 1e-3));
        assert!(r.is_unoccluded(&Vector3::new(0.1, 0.0, 0.6), 1e-3));
        let q = intr.scaled(0.25);
        assert_eq!((q.width, q.height), (50, 50));
    }

    /// The plain bounding-box loop `rasterize` had before row spans: the reference.
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        clippy::cast_precision_loss
    )]
    fn rasterize_full_box(r: &mut DepthRaster, cam: &[Vector3<f64>], triangles: &[[u32; 3]]) {
        let RasterIntrinsics {
            width,
            height,
            fx,
            fy,
            cx,
            cy,
        } = r.intr;
        for (id, t) in triangles.iter().enumerate() {
            let [a, b, c] = t.map(|i| cam[i as usize]);
            if a.z < 0.01 || b.z < 0.01 || c.z < 0.01 {
                continue;
            }
            let us = [a, b, c].map(|p| fx * p.x / p.z + cx);
            let vs = [a, b, c].map(|p| fy * p.y / p.z + cy);
            let fold = |v: [f64; 3], f: fn(f64, f64) -> f64, init: f64| v.into_iter().fold(init, f);
            let u0 = fold(us, f64::min, f64::INFINITY).ceil().max(0.0);
            let u1 = fold(us, f64::max, f64::NEG_INFINITY)
                .floor()
                .min(width as f64 - 1.0);
            let v0 = fold(vs, f64::min, f64::INFINITY).ceil().max(0.0);
            let v1 = fold(vs, f64::max, f64::NEG_INFINITY)
                .floor()
                .min(height as f64 - 1.0);
            if u0 > u1 || v0 > v1 {
                continue;
            }
            for v in (v0 as usize)..=(v1 as usize) {
                let yn = (v as f64 - cy) / fy;
                for u in (u0 as usize)..=(u1 as usize) {
                    let xn = (u as f64 - cx) / fx;
                    if let Some((z, _, _)) = ray_triangle_normalized(&a, &b, &c, xn, yn) {
                        let k = v * width + u;
                        if z < r.depth[k] {
                            r.depth[k] = z;
                            r.tri[k] = id as u32;
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn row_spans_rasterise_bit_for_bit_like_the_full_box() {
        let intr = RasterIntrinsics {
            width: 160,
            height: 120,
            fx: 260.0,
            fy: 255.0,
            cx: 79.3,
            cy: 60.1,
        };
        let mut rng = crate::DeterministicRng::new(77);
        let mut pts = Vec::new();
        let mut tris = Vec::new();
        for i in 0..3000_u32 {
            let z = rng.uniform_range(0.05, 1.0);
            let mut p = || {
                Vector3::new(
                    rng.uniform_range(-0.4, 0.4) * z,
                    rng.uniform_range(-0.3, 0.3) * z,
                    z + rng.uniform_range(-0.03, 0.03),
                )
            };
            let (a, b, c0) = (p(), p(), p());
            let size = [1.0, 0.05, 0.003][(i % 3) as usize];
            let (b, c0) = (a + (b - a) * size, a + (c0 - a) * size);
            // Vertices on pixel centres, so edges pass exactly through sample rays.
            let mut on_centre = |z: f64| {
                let (u, v) = (
                    rng.uniform_range(0.0, 160.0).floor(),
                    rng.uniform_range(0.0, 120.0).floor(),
                );
                Vector3::new((u - intr.cx) / intr.fx * z, (v - intr.cy) / intr.fy * z, z)
            };
            if i % 7 == 6 {
                let base = u32::try_from(pts.len()).unwrap();
                pts.extend([on_centre(z), on_centre(z), on_centre(z * 1.1)]);
                tris.push([base, base + 1, base + 2]);
                continue;
            }
            let c = match i % 5 {
                // Edge-on: the plane of the triangle contains the camera centre.
                0 => a * rng.uniform_range(0.7, 1.4) + b * rng.uniform_range(0.0, 0.5),
                // Collinear vertices.
                1 => a + (b - a) * rng.uniform_range(-0.5, 1.5),
                // Nearly collinear sliver.
                2 => a + (b - a) * 0.4 + (c0 - a) * 1e-6,
                _ => c0,
            };
            let base = u32::try_from(pts.len()).unwrap();
            pts.extend([a, b, c]);
            tris.push([base, base + 1, base + 2]);
        }
        let mut fast = DepthRaster::new(intr);
        fast.rasterize(&Isometry3::identity(), &pts, &tris, 0.01);
        let mut reference = DepthRaster::new(intr);
        rasterize_full_box(&mut reference, &pts, &tris);
        assert!(reference.depth.iter().filter(|d| d.is_finite()).count() > 5000);
        for (k, (f, r)) in fast.depth.iter().zip(&reference.depth).enumerate() {
            assert_eq!(f.to_bits(), r.to_bits(), "depth at {k}");
        }
        assert_eq!(fast.tri, reference.tri);
        // Triangle by triangle too: later triangles must not hide a missed pixel.
        for (id, t) in tris.iter().enumerate() {
            let mut one = DepthRaster::new(intr);
            one.rasterize(&Isometry3::identity(), &pts, &[*t], 0.01);
            let mut one_ref = DepthRaster::new(intr);
            rasterize_full_box(&mut one_ref, &pts, &[*t]);
            assert!(
                one.depth
                    .iter()
                    .zip(&one_ref.depth)
                    .all(|(f, r)| f.to_bits() == r.to_bits()),
                "triangle {id}"
            );
        }
    }
}
