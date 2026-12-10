//! Predicted occluders in the image (G8, ADR 0018): their outlines for display, and where
//! they begin along each pixel ray for the masked cold-start search.

use nalgebra::{Point3, Vector3};
use vg_core::{CameraCalibration, LINE_OF_SIGHT_END_CLEARANCE_M};

use super::{Cam, OcclusionMask};
use crate::error::Result;

/// Image outlines of predicted occluders (camera frame) for display: one closed polygon per
/// capsule (its projected axis widened by the projected radius, with rounded ends) and the
/// convex hull of each box's projected corners. Parts behind the camera are skipped.
///
/// # Errors
/// The camera calibration cannot be converted.
pub fn occluder_outlines_px(
    camera: &CameraCalibration,
    occluders: &vg_core::Occluders,
) -> Result<Vec<Vec<[f32; 2]>>> {
    let cam = Cam::new(camera)?;
    let mut out = Vec::new();
    for c in &occluders.capsules {
        let (Some(a), Some(b)) = (cam.project(&c.a.coords), cam.project(&c.b.coords)) else {
            continue;
        };
        let ra = cam.focal_px() * c.radius_m / c.a.z;
        let rb = cam.focal_px() * c.radius_m / c.b.z;
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let len = dx.hypot(dy);
        let base = if len > 1e-9 { dy.atan2(dx) } else { 0.0 };
        let mut poly = Vec::with_capacity(18);
        // Cap around b from -90° to +90° of the axis direction, then around a.
        for (p, r, off) in [(b, rb, -0.5), (a, ra, 0.5)] {
            for i in 0..=8 {
                let t = base + std::f64::consts::PI * (off + f64::from(i) / 8.0);
                poly.push([(p[0] + r * t.cos()) as f32, (p[1] + r * t.sin()) as f32]);
            }
        }
        out.push(poly);
    }
    for b in &occluders.boxes {
        let h = b.half_extents_m;
        let mut pts: Vec<[f64; 2]> = Vec::with_capacity(8);
        for sx in [-1.0, 1.0] {
            for sy in [-1.0, 1.0] {
                for sz in [-1.0, 1.0] {
                    let p = b.frame_se3_box * Point3::new(sx * h[0], sy * h[1], sz * h[2]);
                    if let Some(px) = cam.project(&p.coords) {
                        pts.push(px);
                    }
                }
            }
        }
        if pts.len() >= 3 {
            out.push(
                convex_hull(pts)
                    .into_iter()
                    .map(|p| [p[0] as f32, p[1] as f32])
                    .collect(),
            );
        }
    }
    Ok(out)
}

/// Convex hull (Andrew's monotone chain), counter-clockwise.
fn convex_hull(mut p: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    p.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };
    let mut h: Vec<[f64; 2]> = Vec::with_capacity(p.len() * 2);
    for pass in 0..2 {
        let start = h.len();
        let iter: Box<dyn Iterator<Item = &[f64; 2]>> = if pass == 0 {
            Box::new(p.iter())
        } else {
            Box::new(p.iter().rev())
        };
        for &q in iter {
            while h.len() >= start + 2 && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
                h.pop();
            }
            h.push(q);
        }
        h.pop();
    }
    h
}

/// Where predicted occluders begin along each pixel ray, on a coarse pinhole grid, for the
/// cold-start search (G8, ADR 0018). A chamfer sample at depth `z` projecting into a cell is
/// hidden when an occluder (grown by the mask's margins) starts in front of it along that
/// cell's ray. The search projects with the pinhole model, so the grid does too. Built once per
/// masked search: about 6 ms for a 1920 × 1200 image (480 × 300 cells, release, 12-core M4 Pro,
/// 2026-12-10, machine shared with other builds), about 1 % of the cold start; it is part of
/// the detect stage's wall time.
pub(super) struct OccluderDepthMap {
    cell_px: f64,
    w: usize,
    h: usize,
    /// Camera-frame depth at which the cell's ray enters an occluder (`INFINITY`: never).
    entry_z: Vec<f64>,
}

impl OccluderDepthMap {
    /// Cell size (px) of the grid.
    const CELL_PX: f64 = 4.0;
    /// Far end of the tested ray segment (m of depth).
    const FAR_Z_M: f64 = 4.0;

    pub(super) fn build(cam: &Cam, mask: &OcclusionMask) -> Self {
        let rad = mask.margin_px / cam.focal_px();
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let (w, h) = (
            (cam.width / Self::CELL_PX).ceil() as usize,
            (cam.height / Self::CELL_PX).ceil() as usize,
        );
        let eye = Point3::origin();
        let blocked = |p: &Point3<f64>| {
            mask.occluders
                .blocks_line_of_sight(&eye, p, mask.margin_m, rad, 0.0)
        };
        let mut entry_z = vec![f64::INFINITY; w * h];
        for j in 0..h {
            for i in 0..w {
                #[allow(clippy::cast_precision_loss)]
                let (u, v) = (
                    (i as f64 + 0.5) * Self::CELL_PX,
                    (j as f64 + 0.5) * Self::CELL_PX,
                );
                let dir = Vector3::new((u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy, 1.0);
                if !blocked(&Point3::from(dir * Self::FAR_Z_M)) {
                    continue;
                }
                // The segment from the eye is blocked from some depth on: bisect for it.
                let (mut lo, mut hi) = (0.0, Self::FAR_Z_M);
                for _ in 0..14 {
                    let mid = 0.5 * (lo + hi);
                    if blocked(&Point3::from(dir * mid)) {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                entry_z[j * w + i] = hi;
            }
        }
        Self {
            cell_px: Self::CELL_PX,
            w,
            h,
            entry_z,
        }
    }

    /// A point at depth `z` projecting to pinhole pixel `u` is behind an occluder.
    pub(super) fn hides(&self, u: [f64; 2], z: f64) -> bool {
        if !(u[0] >= 0.0 && u[1] >= 0.0) {
            return false;
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let (i, j) = (
            (u[0] / self.cell_px) as usize,
            (u[1] / self.cell_px) as usize,
        );
        i < self.w && j < self.h && z - LINE_OF_SIGHT_END_CLEARANCE_M > self.entry_z[j * self.w + i]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Isometry3, Translation3, UnitQuaternion};
    use vg_core::Occluders;

    /// The cold search's occluder depth map agrees with the exact line-of-sight test the
    /// tracker uses, on seeded random pixels and depths, except where the 4 px cell straddles
    /// an occluder's outline or the depth is within the bisection and end-clearance tolerance
    /// of where the ray enters the occluder.
    #[test]
    fn occluder_depth_map_agrees_with_the_line_of_sight_test() {
        use etendue_core::calibration::{
            CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
        };
        let cam = Cam::new(&CameraCalibration {
            params: CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                FxFyCxCy {
                    fx: 2730.0,
                    fy: 2730.0,
                    cx: 959.5,
                    cy: 599.5,
                },
            ),
            resolution: [1920, 1200],
            parent_se3_camera: Isometry3::identity(),
        })
        .unwrap();
        let mask = OcclusionMask {
            occluders: Occluders {
                capsules: vec![vg_core::OccluderCapsule {
                    a: Point3::new(-0.15, -0.10, 0.55),
                    b: Point3::new(0.05, 0.12, 0.70),
                    radius_m: 0.04,
                }],
                boxes: vec![vg_core::OccluderBox {
                    frame_se3_box: Isometry3::from_parts(
                        Translation3::new(0.06, 0.02, 0.45),
                        UnitQuaternion::from_euler_angles(0.3, -0.2, 0.5),
                    ),
                    half_extents_m: [0.10, 0.08, 0.003],
                }],
            },
            margin_m: 0.005,
            margin_px: 24.0,
            min_visible_fraction: 0.4,
        };
        let rad = mask.margin_px / cam.focal_px();
        let map = OccluderDepthMap::build(&cam, &mask);
        let eye = Point3::origin();
        let ray =
            |u: [f64; 2]| Vector3::new((u[0] - cam.cx) / cam.fx, (u[1] - cam.cy) / cam.fy, 1.0);
        let exact = |u: [f64; 2], z: f64| {
            mask.occluders.blocks_line_of_sight(
                &eye,
                &Point3::from(ray(u) * z),
                mask.margin_m,
                rad,
                LINE_OF_SIGHT_END_CLEARANCE_M,
            )
        };
        let mut rng = vg_core::DeterministicRng::new(20_261_210);
        let (mut hidden, mut boundary, mut near_entry) = (0, 0, 0);
        let n = 20_000;
        for _ in 0..n {
            let u = [
                rng.uniform_range(0.0, 1919.999),
                rng.uniform_range(0.0, 1199.999),
            ];
            let z = rng.uniform_range(0.2, 1.2);
            let truth = exact(u, z);
            hidden += usize::from(truth);
            if map.hides(u, z) == truth {
                continue;
            }
            // Where they disagree, the cell must straddle an outline at this depth, or the
            // depth must be at the ray's entry into the occluder.
            let c = OccluderDepthMap::CELL_PX;
            let (i, j) = ((u[0] / c).floor(), (u[1] / c).floor());
            let corners = [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0], [0.5, 0.5]]
                .map(|[a, b]| exact([(i + a) * c, (j + b) * c], z));
            if corners.iter().any(|&b| b != truth) {
                boundary += 1;
                continue;
            }
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let entry = map.entry_z[j as usize * map.w + i as usize];
            assert!(
                (z - LINE_OF_SIGHT_END_CLEARANCE_M - entry).abs() < 1.5e-3,
                "u {u:?} z {z}: map {} exact {truth}, entry {entry}",
                map.hides(u, z)
            );
            near_entry += 1;
        }
        // The occluders cover a good share of the rays, and the tolerances are rare (measured:
        // 10401 of 20000 hidden, 28 disagreements, all in outline cells, none at an entry).
        assert!(hidden > n / 4, "{hidden} of {n} hidden");
        assert!(
            boundary + near_entry < n / 200,
            "{boundary} + {near_entry} of {n}"
        );
        // No occluder: nothing is hidden.
        let none = OccluderDepthMap::build(
            &cam,
            &OcclusionMask {
                occluders: Occluders::default(),
                ..mask
            },
        );
        assert!(none.entry_z.iter().all(|z| z.is_infinite()));
    }
}
