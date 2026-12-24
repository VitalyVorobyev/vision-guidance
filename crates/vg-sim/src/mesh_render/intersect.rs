//! Ray–primitive kernels of the geometry pass: the hoisted Möller–Trumbore triangle test and
//! its tile classification, the plane barycentrics a shaded ray lands on, and the sphere cap.

use nalgebra::Vector3;

/// How a pixel tile's sub-sample rays relate to a triangle.
pub(super) enum TileCover {
    Outside,
    Inside,
    Partial,
}

/// [`vg_core::ray_triangle_normalized`] with the per-triangle work hoisted out.
///
/// With the ray origin at the camera centre, every quantity of the Möller–Trumbore test is
/// linear in the ray `d = (x, y, 1)`: `det = d·m`, `w1·det = d·g1`, `w2·det = d·q` with
/// `m = e2 × e1`, `g1 = a × e2`, `q = e1 × a`, and the depth `t = (e2·q) / det`. The sign is
/// normalised so that a hit has `det > 0`; the triangle is then hit exactly where the three
/// edge functions `d·g1`, `d·q` and `d·(m − g1 − q)` are non-negative — the same inclusive
/// test as `ray_triangle_normalized`, so silhouettes are exact under distortion and shared
/// edges leave no cracks.
#[derive(Clone, Copy, Debug)]
pub(super) struct FastTri {
    m: [f64; 3],
    g1: [f64; 3],
    q: [f64; 3],
    pub(super) tn: f64,
}

impl FastTri {
    /// A triangle that is never hit.
    pub(super) const EMPTY: Self = Self {
        m: [0.0; 3],
        g1: [0.0; 3],
        q: [0.0; 3],
        tn: 0.0,
    };

    /// `None` for a degenerate triangle or one whose plane contains the camera centre.
    #[inline]
    pub(super) fn new(a: &Vector3<f64>, b: &Vector3<f64>, c: &Vector3<f64>) -> Option<Self> {
        let (e1, e2) = (b - a, c - a);
        let m = e2.cross(&e1);
        let g1 = a.cross(&e2);
        let q = e1.cross(a);
        let tn = e2.dot(&q);
        if tn.abs() <= 1e-30 || tn.is_nan() || m.norm_squared() < 1e-36 {
            return None;
        }
        let s = tn.signum();
        Some(Self {
            m: (m * s).into(),
            g1: (g1 * s).into(),
            q: (q * s).into(),
            tn: tn * s,
        })
    }

    #[inline]
    pub(super) fn det(&self, x: f64, y: f64) -> f64 {
        self.m[0] * x + self.m[1] * y + self.m[2]
    }

    /// Whether the ray `(x, y)` with determinant `det` hits the triangle.
    #[inline]
    pub(super) fn inside(&self, x: f64, y: f64, det: f64) -> bool {
        let n1 = self.g1[0] * x + self.g1[1] * y + self.g1[2];
        let n2 = self.q[0] * x + self.q[1] * y + self.q[2];
        n1 >= 0.0 && n2 >= 0.0 && n1 + n2 <= det && det > 0.0
    }

    /// Depth of the hit of the ray `(x, y)`, if it hits.
    #[cfg(test)]
    fn hit(&self, x: f64, y: f64) -> Option<f64> {
        let det = self.det(x, y);
        self.inside(x, y, det).then_some(self.tn / det)
    }

    /// Classify a box `[x0, x1, y0, y1]` of normalised rays from the extremes of the three
    /// (linear) edge functions over it.
    #[inline]
    pub(super) fn classify(&self, b: &[f64; 4]) -> TileCover {
        let third = [
            self.m[0] - self.g1[0] - self.q[0],
            self.m[1] - self.g1[1] - self.q[1],
            self.m[2] - self.g1[2] - self.q[2],
        ];
        let mut inside = true;
        for f in [&self.g1, &self.q, &third] {
            let (lo_x, hi_x) = if f[0] >= 0.0 {
                (f[0] * b[0], f[0] * b[1])
            } else {
                (f[0] * b[1], f[0] * b[0])
            };
            let (lo_y, hi_y) = if f[1] >= 0.0 {
                (f[1] * b[2], f[1] * b[3])
            } else {
                (f[1] * b[3], f[1] * b[2])
            };
            let (lo, hi) = (lo_x + lo_y + f[2], hi_x + hi_y + f[2]);
            // Margins keep rounding at the box corners from deciding a sub-sample.
            let tol = 1e-12 * (f[0].abs() + f[1].abs() + f[2].abs());
            if hi < -tol {
                return TileCover::Outside;
            }
            inside &= lo > tol;
        }
        if inside {
            TileCover::Inside
        } else {
            TileCover::Partial
        }
    }
}

/// Möller–Trumbore without the inside tests: `(t, w1, w2)` of the ray `t·d` on the plane of
/// the triangle (used to shade a pixel at the mean ray of the sub-samples that hit it).
#[inline]
pub(super) fn ray_plane_barycentric(
    a: &Vector3<f64>,
    b: &Vector3<f64>,
    c: &Vector3<f64>,
    d: &Vector3<f64>,
) -> (f64, f64, f64) {
    let e1 = b - a;
    let e2 = c - a;
    let p = d.cross(&e2);
    let det = e1.dot(&p);
    if det.abs() < 1e-18 {
        return (a.z, 0.0, 0.0);
    }
    let inv = 1.0 / det;
    let s = -a;
    let w1 = s.dot(&p) * inv;
    let q = s.cross(&e1);
    let w2 = d.dot(&q) * inv;
    (e2.dot(&q) * inv, w1, w2)
}

/// Nearest hit depth of the normalised ray `(xn, yn)` with the sphere cap.
#[inline]
pub(super) fn ray_cap(
    centre: &Vector3<f64>,
    radius: f64,
    up: &Vector3<f64>,
    origin: &Vector3<f64>,
    z_min: f64,
    xn: f64,
    yn: f64,
) -> Option<f64> {
    let d = Vector3::new(xn, yn, 1.0);
    let a = d.norm_squared();
    let b = d.dot(centre);
    let disc = b * b - a * (centre.norm_squared() - radius * radius);
    if disc < 0.0 {
        return None;
    }
    let t = (b - disc.sqrt()) / a;
    (t > 0.0 && up.dot(&(d * t - origin)) >= z_min).then_some(t)
}

#[cfg(test)]
mod tests {
    use super::*;
    use vg_core::DeterministicRng;

    #[test]
    fn fast_triangle_test_agrees_with_the_core_kernel() {
        let mut rng = DeterministicRng::new(9);
        let mut v = |z: f64| {
            Vector3::new(
                rng.uniform_range(-0.2, 0.2),
                rng.uniform_range(-0.2, 0.2),
                z + rng.uniform_range(-0.05, 0.05),
            )
        };
        let mut checked = 0;
        for _ in 0..200 {
            let (a, b, c) = (v(0.3), v(0.3), v(0.3));
            let Some(fast) = FastTri::new(&a, &b, &c) else {
                continue;
            };
            for i in 0..400 {
                let (x, y) = (
                    -0.8 + 1.6 * f64::from(i % 20) / 19.0,
                    -0.8 + 1.6 * f64::from(i / 20) / 19.0,
                );
                let core = vg_core::ray_triangle_normalized(&a, &b, &c, x, y);
                match (fast.hit(x, y), core) {
                    (Some(t), Some((tc, _, _))) => assert!((t - tc).abs() < 1e-12),
                    (None, None) => {}
                    (f, c) => panic!("disagreement at ({x}, {y}): {f:?} vs {c:?}"),
                }
                checked += 1;
            }
            // Tile classification never contradicts the per-ray test.
            let tile = [-0.05, 0.02, 0.01, 0.06];
            let cover = fast.classify(&tile);
            for i in 0..100 {
                let x = tile[0] + (tile[1] - tile[0]) * f64::from(i % 10) / 9.0;
                let y = tile[2] + (tile[3] - tile[2]) * f64::from(i / 10) / 9.0;
                match cover {
                    TileCover::Outside => assert!(fast.hit(x, y).is_none()),
                    TileCover::Inside => assert!(fast.hit(x, y).is_some()),
                    TileCover::Partial => {}
                }
            }
        }
        assert!(checked > 50_000);
    }
}
