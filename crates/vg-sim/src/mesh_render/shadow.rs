//! Cast shadows of the panel light (pass 4 of the [module docs](super)): the shadow casters
//! of a frame, the per-receiver shadow masks rasterised from every panel sample, and the
//! worker split that builds them.

use std::ops::Range;

use nalgebra::{Isometry3, Matrix3, Point3};

use crate::disturbance::PlatformSpec;
use crate::lighting::CellRenderContext;

/// Shadow mask texel (metres).
const SHADOW_TEXEL_M: f64 = 2e-3;

/// Largest shadow mask side (texels).
const SHADOW_MAX_TEXELS: usize = 2048;

/// What a shadow-casting triangle belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Caster {
    Object,
    Platform,
}

/// A convex shadow caster in the table frame: its vertices and its triangles (wound
/// outwards; used for a panel sample the hull projection does not apply to).
pub(super) struct ConvexCaster {
    pub(super) pts: Vec<Point3<f64>>,
    pub(super) tris: Vec<[u32; 3]>,
}

/// A shadow-casting triangle in the table frame, wound outwards, and what it belongs to.
pub(super) type Occluder = ([Point3<f64>; 3], Caster);

/// Bounds `[lo, hi]` of a platform's top face in its object frame, grown by two shadow
/// texels (the bilinear lookup's reach).
pub(super) fn platform_top_bounds(spec: &PlatformSpec) -> [[f64; 2]; 2] {
    let c = spec.corners_obj_m();
    let m = 2.0 * SHADOW_TEXEL_M;
    let (x, y) = (c[2].x.abs() + m, c[2].y.abs() + m);
    [[-x, -y], [x, y]]
}

/// Panel samples used for shadows: the cell's stratified samples, every `⌈n / 32⌉`-th when
/// there are more than 32 (the photometric model maps each sample to its nearest one).
pub(super) fn shadow_lights(cell: &CellRenderContext) -> Vec<Point3<f64>> {
    let all = cell.light_samples();
    let step = all.len().div_ceil(32).max(1);
    all.iter().step_by(step).copied().collect()
}

/// Lit fraction of the panel over a receiving plane, from the shadows of occluding triangles
/// projected from each panel sample.
#[derive(Clone, Debug)]
pub(super) struct ShadowMask {
    /// Receiver frame from the table frame; the plane is `z = const` in it.
    recv_se3_table: Isometry3<f64>,
    /// Rotation of `recv_se3_table` as a matrix.
    rot: Matrix3<f64>,
    origin: [f64; 2],
    nx: usize,
    ny: usize,
    texel: f64,
    /// Lit fraction per texel (row-major, `y` rows).
    lit: Vec<f32>,
    /// Shadowed lights per texel (bit `i` = light `i`), for the photometric model's
    /// per-source visibility.
    bits: Vec<u32>,
}

/// A shadow receiver: `recv_se3_table`, the plane `z = z0` in that frame, the occluding
/// triangles (table frame, wound outwards), the convex casters, and the bounds
/// `[lo, hi]` (receiver frame) outside which the convex casters' shadows are not needed.
pub(super) type Receiver<'a> = (
    Isometry3<f64>,
    f64,
    &'a [[Point3<f64>; 3]],
    &'a [ConvexCaster],
    Option<[[f64; 2]; 2]>,
);

/// Shadow triangles cast from a range of lights: `(light index, projected triangle)` and
/// the bounds `[lo, hi]` of their vertices.
type CastShadows = (Vec<(usize, [[f64; 2]; 3])>, [[f64; 2]; 2]);

/// Convex shadow polygons (counter-clockwise) cast from a range of lights, by light index.
type CastPolygons = Vec<(usize, Vec<[f64; 2]>)>;

impl ShadowMask {
    /// One mask per receiver `(recv_se3_table, z0, occluders)`: project the occluders (table
    /// frame, wound outwards) from every light onto the plane `z = z0` of the frame
    /// `recv_se3_table` and rasterise their shadows. The lights are split over `threads`
    /// workers, which project and then rasterise their lights' shadows for every receiver
    /// (two parallel rounds in all); the masks do not depend on the split.
    pub(super) fn build_all(
        receivers: &[Receiver<'_>],
        lights_tab: &[Point3<f64>],
        threads: usize,
    ) -> Vec<Self> {
        let n_lights = lights_tab.len().max(1);
        let workers = threads.clamp(1, n_lights);
        let per = n_lights.div_ceil(workers);
        let chunk = |i: usize| i * per..((i + 1) * per).min(n_lights);
        let lights: Vec<Vec<Point3<f64>>> = receivers
            .iter()
            .map(|(recv, ..)| lights_tab.iter().map(|s| recv * s).collect())
            .collect();
        // Round 1: shadow triangles and their bounds, per worker and receiver.
        let cast: Vec<Vec<(CastShadows, CastPolygons)>> = run_workers(workers, |w| {
            receivers
                .iter()
                .zip(&lights)
                .map(|((recv, z0, occ, hulls, clip), lights)| {
                    let mut cast = cast_shadows(recv, *z0, lights, chunk(w), occ);
                    let polygons = cast_convex_shadows(
                        recv,
                        *z0,
                        lights,
                        chunk(w),
                        (hulls, clip.as_ref()),
                        &mut cast,
                    );
                    (cast, polygons)
                })
                .collect()
        });
        // The texel grid of each receiver covers the shadows of all lights.
        let layouts: Vec<Option<MaskLayout>> = (0..receivers.len())
            .map(|r| {
                MaskLayout::covering(cast.iter().map(|c| {
                    let ((tris, bounds), polygons) = &c[r];
                    (!tris.is_empty() || !polygons.is_empty(), bounds)
                }))
            })
            .collect();
        // Round 2: every worker rasterises its lights' shadows into its own bit planes.
        let bits: Vec<Vec<Vec<u32>>> = run_workers(workers, |w| {
            layouts
                .iter()
                .zip(&cast[w])
                .map(|(layout, ((shadows, _), polygons))| {
                    layout.as_ref().map_or_else(Vec::new, |l| {
                        let mut bits = vec![0u32; l.nx * l.ny];
                        for (li, q) in shadows {
                            raster_triangle_2d(
                                &mut bits,
                                l.nx,
                                l.ny,
                                l.origin,
                                l.texel,
                                q,
                                1 << li,
                            );
                        }
                        for (li, poly) in polygons {
                            raster_convex_2d(&mut bits, l, poly, 1 << li);
                        }
                        bits
                    })
                })
                .collect()
        });
        let inv = 1.0 / n_lights as f32;
        receivers
            .iter()
            .zip(layouts)
            .enumerate()
            .map(|(r, ((recv_se3_table, ..), layout))| {
                let Some(l) = layout else {
                    return Self {
                        recv_se3_table: *recv_se3_table,
                        rot: Matrix3::identity(),
                        origin: [0.0; 2],
                        nx: 0,
                        ny: 0,
                        texel: SHADOW_TEXEL_M,
                        lit: Vec::new(),
                        bits: Vec::new(),
                    };
                };
                let mut all = vec![0u32; l.nx * l.ny];
                for worker_bits in &bits {
                    all.iter_mut()
                        .zip(&worker_bits[r])
                        .for_each(|(x, y)| *x |= y);
                }
                Self {
                    recv_se3_table: *recv_se3_table,
                    rot: recv_se3_table.rotation.to_rotation_matrix().into_inner(),
                    origin: l.origin,
                    nx: l.nx,
                    ny: l.ny,
                    texel: l.texel,
                    lit: all
                        .iter()
                        .map(|b| 1.0 - b.count_ones() as f32 * inv)
                        .collect(),
                    bits: all,
                }
            })
            .collect()
    }

    /// Bilinear lit fraction at a table-frame point on (or projected onto) the plane.
    pub(super) fn visibility(&self, p_tab: &Point3<f64>) -> f64 {
        if self.lit.is_empty() {
            return 1.0;
        }
        let q = self.rot * p_tab.coords + self.recv_se3_table.translation.vector;
        let fx = (q.x - self.origin[0]) / self.texel - 0.5;
        let fy = (q.y - self.origin[1]) / self.texel - 0.5;
        if !(fx >= 0.0 && fy >= 0.0) {
            return 1.0;
        }
        let (i0, j0) = (fx as usize, fy as usize);
        if i0 + 1 >= self.nx || j0 + 1 >= self.ny {
            return 1.0;
        }
        let (tx, ty) = (fx - i0 as f64, fy - j0 as f64);
        let at = |i: usize, j: usize| f64::from(self.lit[j * self.nx + i]);
        let top = at(i0, j0) * (1.0 - tx) + at(i0 + 1, j0) * tx;
        let bottom = at(i0, j0 + 1) * (1.0 - tx) + at(i0 + 1, j0 + 1) * tx;
        top * (1.0 - ty) + bottom * ty
    }

    /// Bilinear lit fraction of each light at a table-frame point on the plane:
    /// `out[i]` for light `i` (left at `1` where the mask has no shadow).
    pub(super) fn light_visibility(&self, p_tab: &Point3<f64>, out: &mut [f64]) {
        if self.bits.is_empty() {
            return;
        }
        let q = self.rot * p_tab.coords + self.recv_se3_table.translation.vector;
        let fx = (q.x - self.origin[0]) / self.texel - 0.5;
        let fy = (q.y - self.origin[1]) / self.texel - 0.5;
        if !(fx >= 0.0 && fy >= 0.0) {
            return;
        }
        let (i0, j0) = (fx as usize, fy as usize);
        if i0 + 1 >= self.nx || j0 + 1 >= self.ny {
            return;
        }
        let (tx, ty) = (fx - i0 as f64, fy - j0 as f64);
        let corners = [
            (self.bits[j0 * self.nx + i0], (1.0 - tx) * (1.0 - ty)),
            (self.bits[j0 * self.nx + i0 + 1], tx * (1.0 - ty)),
            (self.bits[(j0 + 1) * self.nx + i0], (1.0 - tx) * ty),
            (self.bits[(j0 + 1) * self.nx + i0 + 1], tx * ty),
        ];
        if corners.iter().all(|(b, _)| *b == 0) {
            return;
        }
        for (li, v) in out.iter_mut().enumerate().take(32) {
            let shadowed: f64 = corners
                .iter()
                .filter(|(b, _)| b & (1 << li) != 0)
                .map(|(_, w)| w)
                .sum();
            *v *= 1.0 - shadowed;
        }
    }
}

/// Texel grid of a shadow mask.
struct MaskLayout {
    origin: [f64; 2],
    nx: usize,
    ny: usize,
    texel: f64,
}

impl MaskLayout {
    /// The grid covering the shadows `cast` (whether there is any, and their bounds; 2 mm
    /// texels, at most [`SHADOW_MAX_TEXELS`] a side, two texels of margin), or `None` when
    /// there is no shadow.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    fn covering<'a>(cast: impl Iterator<Item = (bool, &'a [[f64; 2]; 2])>) -> Option<Self> {
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        let mut any = false;
        for (non_empty, [l, h]) in cast {
            any |= non_empty;
            lo = [lo[0].min(l[0]), lo[1].min(l[1])];
            hi = [hi[0].max(h[0]), hi[1].max(h[1])];
        }
        if !any {
            return None;
        }
        let extent = (hi[0] - lo[0]).max(hi[1] - lo[1]) + 4.0 * SHADOW_TEXEL_M;
        let texel = SHADOW_TEXEL_M.max(extent / SHADOW_MAX_TEXELS as f64);
        let origin = [lo[0] - 2.0 * texel, lo[1] - 2.0 * texel];
        let nx = ((hi[0] - origin[0]) / texel).ceil() as usize + 2;
        let ny = ((hi[1] - origin[1]) / texel).ceil() as usize + 2;
        Some(Self {
            origin,
            nx,
            ny,
            texel,
        })
    }
}

/// Shadows of `occluders` (table frame) on the plane `z = z0` of `recv_se3_table` cast from
/// the lights `lights_recv[light_range]` (receiver frame).
fn cast_shadows(
    recv_se3_table: &Isometry3<f64>,
    z0: f64,
    lights_recv: &[Point3<f64>],
    light_range: Range<usize>,
    occluders: &[[Point3<f64>; 3]],
) -> CastShadows {
    let mut shadows = Vec::new();
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    let lights = lights_recv.get(light_range.clone()).unwrap_or_default();
    for tri in occluders {
        let v = tri.map(|p| recv_se3_table * p);
        let heights = v.map(|p| p.z - z0);
        let h_max = heights.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let h_min = heights.iter().copied().fold(f64::INFINITY, f64::min);
        if h_max <= 1e-9 || h_min < -1e-6 {
            continue;
        }
        let n = (v[1] - v[0]).cross(&(v[2] - v[0]));
        let centroid = Point3::from((v[0].coords + v[1].coords + v[2].coords) / 3.0);
        for (li, s) in (light_range.start..).zip(lights) {
            let hs = s.z - z0;
            if hs <= h_max + 1e-9 || n.dot(&(s - centroid)) <= 0.0 {
                continue;
            }
            let q = v.map(|p| {
                let lambda = hs / (s.z - p.z);
                [s.x + lambda * (p.x - s.x), s.y + lambda * (p.y - s.y)]
            });
            for p in &q {
                lo = [lo[0].min(p[0]), lo[1].min(p[1])];
                hi = [hi[0].max(p[0]), hi[1].max(p[1])];
            }
            shadows.push((li, q));
        }
    }
    (shadows, [lo, hi])
}

/// The shadows of the convex casters `hulls` (table frame) on the plane `z = z0` of
/// `recv_se3_table` from the lights `lights_recv[light_range]` (receiver frame). When every
/// vertex of a caster lies between the plane and the light, its shadow is the convex hull of
/// its projected vertices (returned); otherwise its triangles are added to `cast` one by one
/// with the rules of [`cast_shadows`]. Shadows that miss `clip` are dropped. The bounds of
/// `cast` grow to cover the rest (within `clip`).
fn cast_convex_shadows(
    recv_se3_table: &Isometry3<f64>,
    z0: f64,
    lights_recv: &[Point3<f64>],
    light_range: Range<usize>,
    (hulls, clip): (&[ConvexCaster], Option<&[[f64; 2]; 2]>),
    (shadows, [lo, hi]): &mut CastShadows,
) -> CastPolygons {
    let lights = lights_recv.get(light_range.clone()).unwrap_or_default();
    // Grow the bounds by the shadow `q` (clipped); `false` if it misses `clip`.
    let mut grow = |q: &[[f64; 2]]| {
        let (mut l, mut h) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for p in q {
            l = [l[0].min(p[0]), l[1].min(p[1])];
            h = [h[0].max(p[0]), h[1].max(p[1])];
        }
        if let Some([cl, ch]) = clip {
            l = [l[0].max(cl[0]), l[1].max(cl[1])];
            h = [h[0].min(ch[0]), h[1].min(ch[1])];
            if l[0] > h[0] || l[1] > h[1] {
                return false;
            }
        }
        *lo = [lo[0].min(l[0]), lo[1].min(l[1])];
        *hi = [hi[0].max(h[0]), hi[1].max(h[1])];
        true
    };
    let mut polygons = Vec::new();
    let mut projected: Vec<[f64; 2]> = Vec::new();
    for hull in hulls {
        let v: Vec<Point3<f64>> = hull.pts.iter().map(|p| recv_se3_table * p).collect();
        let h_min = v.iter().map(|p| p.z - z0).fold(f64::INFINITY, f64::min);
        let h_max = v.iter().map(|p| p.z - z0).fold(f64::NEG_INFINITY, f64::max);
        if h_max <= 1e-9 {
            continue;
        }
        for (li, s) in (light_range.start..).zip(lights) {
            let hs = s.z - z0;
            if h_min >= -1e-6 && hs > h_max + 1e-9 {
                projected.clear();
                projected.extend(v.iter().map(|p| {
                    let lambda = hs / (s.z - p.z);
                    [s.x + lambda * (p.x - s.x), s.y + lambda * (p.y - s.y)]
                }));
                let outline = convex_hull_2d(&mut projected);
                if outline.len() >= 3 && grow(&outline) {
                    polygons.push((li, outline));
                }
                continue;
            }
            for tri in &hull.tris {
                let t = tri.map(|i| v[i as usize]);
                let heights = t.map(|p| p.z - z0);
                let t_max = heights.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                let t_min = heights.iter().copied().fold(f64::INFINITY, f64::min);
                if t_max <= 1e-9 || t_min < -1e-6 || hs <= t_max + 1e-9 {
                    continue;
                }
                let n = (t[1] - t[0]).cross(&(t[2] - t[0]));
                let centroid = Point3::from((t[0].coords + t[1].coords + t[2].coords) / 3.0);
                if n.dot(&(s - centroid)) <= 0.0 {
                    continue;
                }
                let q = t.map(|p| {
                    let lambda = hs / (s.z - p.z);
                    [s.x + lambda * (p.x - s.x), s.y + lambda * (p.y - s.y)]
                });
                if grow(&q) {
                    shadows.push((li, q));
                }
            }
        }
    }
    polygons
}

/// Convex hull of 2D points, counter-clockwise without collinear points (Andrew's monotone
/// chain; sorts `pts`).
fn convex_hull_2d(pts: &mut [[f64; 2]]) -> Vec<[f64; 2]> {
    pts.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };
    let mut hull: Vec<[f64; 2]> = Vec::with_capacity(pts.len() + 1);
    for pass in 0..2 {
        let start = hull.len();
        let iter: Box<dyn Iterator<Item = &[f64; 2]>> = if pass == 0 {
            Box::new(pts.iter())
        } else {
            Box::new(pts.iter().rev())
        };
        for &p in iter {
            while hull.len() >= start + 2
                && cross(hull[hull.len() - 2], hull[hull.len() - 1], p) <= 0.0
            {
                hull.pop();
            }
            hull.push(p);
        }
        hull.pop();
    }
    hull
}

/// `job(0..workers)` on `workers` scoped threads (on this thread when `workers == 1`), in
/// order.
pub(super) fn run_workers<T: Send>(workers: usize, job: impl Fn(usize) -> T + Sync) -> Vec<T> {
    if workers <= 1 {
        return vec![job(0)];
    }
    std::thread::scope(|scope| {
        let job = &job;
        let handles: Vec<_> = (0..workers).map(|w| scope.spawn(move || job(w))).collect();
        handles
            .into_iter()
            .map(|h| h.join().expect("shadow worker"))
            .collect()
    })
}

/// Set `bit` in every texel of the grid `l` whose centre lies in the convex polygon `poly`
/// (counter-clockwise, edges inclusive), row by row: in each row the centres inside are the
/// interval where every edge function is non-negative.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
fn raster_convex_2d(bits: &mut [u32], l: &MaskLayout, poly: &[[f64; 2]], bit: u32) {
    let (y_min, y_max) = poly
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| {
            (a.min(p[1]), b.max(p[1]))
        });
    let j0 = ((y_min - l.origin[1]) / l.texel - 0.5).ceil().max(0.0);
    let j1 = ((y_max - l.origin[1]) / l.texel - 0.5)
        .floor()
        .min(l.ny as f64 - 1.0);
    if j1 < j0 {
        return;
    }
    for j in j0 as usize..=j1 as usize {
        let y = l.origin[1] + (j as f64 + 0.5) * l.texel;
        // Edge `a → b` keeps `(b − a) × (p − a) ≥ 0`, linear in `x`: `c0 + c1·x ≥ 0`.
        let (mut x_lo, mut x_hi) = (f64::NEG_INFINITY, f64::INFINITY);
        for (k, a) in poly.iter().enumerate() {
            let b = poly[(k + 1) % poly.len()];
            let c1 = -(b[1] - a[1]);
            let c0 = (b[0] - a[0]) * (y - a[1]) + (b[1] - a[1]) * a[0];
            if c1 > 0.0 {
                x_lo = x_lo.max(-c0 / c1);
            } else if c1 < 0.0 {
                x_hi = x_hi.min(-c0 / c1);
            } else if c0 < 0.0 {
                x_hi = f64::NEG_INFINITY;
            }
        }
        let i0 = ((x_lo - l.origin[0]) / l.texel - 0.5).ceil().max(0.0);
        let i1 = ((x_hi - l.origin[0]) / l.texel - 0.5)
            .floor()
            .min(l.nx as f64 - 1.0);
        if i1 < i0 {
            continue;
        }
        for cell in &mut bits[j * l.nx + i0 as usize..=j * l.nx + i1 as usize] {
            *cell |= bit;
        }
    }
}

/// Set `bit` in every texel whose centre lies in the 2D triangle `q` (either winding).
fn raster_triangle_2d(
    bits: &mut [u32],
    nx: usize,
    ny: usize,
    origin: [f64; 2],
    texel: f64,
    q: &[[f64; 2]; 3],
    bit: u32,
) {
    let edge = |a: [f64; 2], b: [f64; 2], x: f64, y: f64| {
        (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])
    };
    let area = edge(q[0], q[1], q[2][0], q[2][1]);
    if area.abs() < 1e-18 {
        return;
    }
    let sign = area.signum();
    let xs = [q[0][0], q[1][0], q[2][0]];
    let ys = [q[0][1], q[1][1], q[2][1]];
    let to_i = |x: f64| (x - origin[0]) / texel - 0.5;
    let to_j = |y: f64| (y - origin[1]) / texel - 0.5;
    let i0 = to_i(xs.iter().copied().fold(f64::INFINITY, f64::min))
        .ceil()
        .max(0.0) as usize;
    let i1 = to_i(xs.iter().copied().fold(f64::NEG_INFINITY, f64::max))
        .floor()
        .min(nx as f64 - 1.0);
    let j0 = to_j(ys.iter().copied().fold(f64::INFINITY, f64::min))
        .ceil()
        .max(0.0) as usize;
    let j1 = to_j(ys.iter().copied().fold(f64::NEG_INFINITY, f64::max))
        .floor()
        .min(ny as f64 - 1.0);
    if i1 < 0.0 || j1 < 0.0 {
        return;
    }
    let (i1, j1) = (i1 as usize, j1 as usize);
    for j in j0..=j1 {
        let y = origin[1] + (j as f64 + 0.5) * texel;
        for i in i0..=i1 {
            let x = origin[0] + (i as f64 + 0.5) * texel;
            if sign * edge(q[0], q[1], x, y) >= 0.0
                && sign * edge(q[1], q[2], x, y) >= 0.0
                && sign * edge(q[2], q[0], x, y) >= 0.0
            {
                bits[j * nx + i] |= bit;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh_occluders::capsule_mesh;
    use crate::mesh_render::tests::{
        camera_over, cell, g7_camera, linear, noise_free, object_pose, scene_for,
    };
    use crate::photometric::ArmCapsule;
    use crate::raster::RayCache;
    use vg_core::{ObjectModel, WorkpieceAssetId};

    #[test]
    fn objects_shadow_the_table_and_their_platform() {
        let wc = cell();
        let params = g7_camera();
        let cache = RayCache::build(&params, [640, 480]).unwrap();
        let model = ObjectModel::builtin(WorkpieceAssetId::DomeFixture);
        let pose = object_pose(&wc, 0.0, 0.0);
        let cam = camera_over(&(pose * model.center_obj_m()), 0.45);
        let lit = linear(
            &cache,
            &wc,
            &cam,
            &scene_for(model, pose, false),
            &noise_free(),
        );
        let shadowed = linear(
            &cache,
            &wc,
            &cam,
            &scene_for(model, pose, true),
            &noise_free(),
        );
        let darker = lit
            .iter()
            .zip(&shadowed)
            .filter(|(l, s)| *s < &(*l - 2.0))
            .count();
        let brighter = lit.iter().zip(&shadowed).filter(|(l, s)| *s > l).count();
        assert_eq!(brighter, 0, "shadows only darken");
        assert!(darker > 5_000, "{darker} pixels in shadow");
    }

    /// A convex caster's shadow, filled as the hull of its projected vertices, is the union
    /// of its light-facing triangles' shadows, up to texel centres on the outline.
    #[test]
    fn convex_shadow_matches_the_triangle_shadows() {
        let wc = cell();
        let lights = shadow_lights(wc.render_context());
        let cap = ArmCapsule {
            name: "test".into(),
            a_world: Point3::new(-0.10, 0.05, 0.25),
            b_world: Point3::new(0.15, -0.02, 0.40),
            radius_m: 0.038,
        };
        // Built in the table frame directly.
        let mesh = capsule_mesh(&cap);
        let tris: Vec<[Point3<f64>; 3]> = mesh
            .triangles
            .iter()
            .map(|t| t.map(|i| Point3::from(mesh.positions_obj_m[i as usize])))
            .collect();
        let hull = [ConvexCaster {
            pts: mesh
                .positions_obj_m
                .iter()
                .map(|p| Point3::from(*p))
                .collect(),
            tris: mesh.triangles.clone(),
        }];
        let id = Isometry3::identity();
        let by_tris = ShadowMask::build_all(&[(id, 0.0, &tris[..], &[], None)], &lights, 1);
        let by_hull = ShadowMask::build_all(&[(id, 0.0, &[], &hull[..], None)], &lights, 3);
        let (a, b) = (&by_tris[0], &by_hull[0]);
        assert_eq!((a.nx, a.ny, a.origin), (b.nx, b.ny, b.origin));
        let shadowed = a.lit.iter().filter(|&&l| l < 1.0).count();
        let differ = a.lit.iter().zip(&b.lit).filter(|(x, y)| x != y).count();
        println!("{differ} of {shadowed} shadowed texels differ");
        assert!(shadowed > 10_000);
        assert!(differ * 1000 < shadowed, "{differ} of {shadowed}");
    }

    #[test]
    fn convex_hull_2d_drops_interior_and_collinear_points() {
        let mut pts = vec![
            [0.0, 0.0],
            [2.0, 0.0],
            [1.0, 0.0],
            [2.0, 2.0],
            [0.0, 2.0],
            [1.0, 1.0],
            [0.5, 1.5],
            [2.0, 2.0],
        ];
        let hull = convex_hull_2d(&mut pts);
        assert_eq!(hull, vec![[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]]);
        // Fill: the 4 x 4 texel centres of a 10 x 10 grid inside the square, as two triangles.
        let l = MaskLayout {
            origin: [-0.5, -0.5],
            nx: 10,
            ny: 10,
            texel: 0.5,
        };
        let mut bits = vec![0u32; 100];
        raster_convex_2d(&mut bits, &l, &hull, 1);
        let mut tri_bits = vec![0u32; 100];
        for t in [[hull[0], hull[1], hull[2]], [hull[0], hull[2], hull[3]]] {
            raster_triangle_2d(&mut tri_bits, 10, 10, l.origin, l.texel, &t, 1);
        }
        assert_eq!(bits, tri_bits);
        assert_eq!(bits.iter().filter(|&&b| b == 1).count(), 16);
    }
}
