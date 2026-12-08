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
            for v in (v0 as usize)..=(v1 as usize) {
                let yn = (v as f64 - cy) / fy;
                for u in (u0 as usize)..=(u1 as usize) {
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
}
