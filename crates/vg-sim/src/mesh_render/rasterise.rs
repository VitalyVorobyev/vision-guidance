//! The geometry pass (pass 1 of the [module docs](super)): every primitive's sub-sample rays
//! within its pixel box, nearest hit wins, triangles tile by tile.

use std::ops::Range;

use super::Renderer;
use super::frame::{Frame, Geom, Prim};
use super::intersect::{FastTri, TileCover, ray_cap};
use crate::raster::SUBPIXEL_TILE_PX;

impl Renderer<'_> {
    /// Rasterise every primitive into the image rows `rows`, whose sub-samples `depth` and
    /// `ids` hold.
    pub(super) fn rasterise_band(
        &self,
        frame: &Frame<'_>,
        rows: Range<usize>,
        depth: &mut [f64],
        ids: &mut [u32],
    ) {
        let offset = rows.start * self.cache.width() * self.ss2;
        for (pid, prim) in frame.prims.iter().enumerate() {
            let Some(mut pbox) = prim.pbox else {
                continue;
            };
            pbox[2] = pbox[2].max(rows.start);
            pbox[3] = pbox[3].min(rows.end - 1);
            if pbox[2] > pbox[3] {
                continue;
            }
            let target = (&mut depth[..], &mut ids[..]);
            match &prim.geom {
                Geom::Tri { fast, .. } => {
                    self.raster_tri(fast, prim.bias, pbox, pid, offset, target);
                }
                Geom::Cap {
                    centre_cam,
                    radius,
                    up_cam,
                    origin_cam,
                    z_min,
                    ..
                } => self.raster_prim(prim, pbox, pid, offset, target, |xn, yn| {
                    ray_cap(centre_cam, *radius, up_cam, origin_cam, *z_min, xn, yn)
                }),
            }
        }
    }

    /// Rasterise one triangle tile by tile: tiles whose sub-sample rays all lie outside an
    /// edge are skipped, tiles entirely inside need only the depth. `offset` is the index of
    /// the first sub-sample held by `depth` and `ids`.
    fn raster_tri(
        &self,
        tri: &FastTri,
        bias: f64,
        pbox: [usize; 4],
        pid: usize,
        offset: usize,
        (depth, ids): (&mut [f64], &mut [u32]),
    ) {
        let w = self.cache.width();
        let tiles_x = w.div_ceil(SUBPIXEL_TILE_PX);
        for ty in pbox[2] / SUBPIXEL_TILE_PX..=pbox[3] / SUBPIXEL_TILE_PX {
            let v0 = (ty * SUBPIXEL_TILE_PX).max(pbox[2]);
            let v1 = (ty * SUBPIXEL_TILE_PX + SUBPIXEL_TILE_PX - 1).min(pbox[3]);
            for tx in pbox[0] / SUBPIXEL_TILE_PX..=pbox[1] / SUBPIXEL_TILE_PX {
                let full = match tri.classify(&self.tiles[ty * tiles_x + tx]) {
                    TileCover::Outside => continue,
                    TileCover::Inside => true,
                    TileCover::Partial => false,
                };
                let u0 = (tx * SUBPIXEL_TILE_PX).max(pbox[0]);
                let u1 = (tx * SUBPIXEL_TILE_PX + SUBPIXEL_TILE_PX - 1).min(pbox[1]);
                for v in v0..=v1 {
                    let start = (v * w + u0) * self.ss2;
                    let end = (v * w + u1 + 1) * self.ss2;
                    for (i, &[xn, yn]) in self.sub_rays[start..end].iter().enumerate() {
                        let det = tri.det(xn, yn);
                        if !full && !tri.inside(xn, yn, det) {
                            continue;
                        }
                        // `tn/det + bias < depth` without the division (`det > 0`).
                        let j = start + i - offset;
                        if tri.tn + bias * det < depth[j] * det {
                            depth[j] = tri.tn / det + bias;
                            ids[j] = pid as u32;
                        }
                    }
                }
            }
        }
    }

    /// Test the sub-samples in `pbox` against one primitive and keep the nearest hits.
    fn raster_prim(
        &self,
        prim: &Prim,
        pbox: [usize; 4],
        pid: usize,
        offset: usize,
        (depth, ids): (&mut [f64], &mut [u32]),
        hit: impl Fn(f64, f64) -> Option<f64>,
    ) {
        let w = self.cache.width();
        let [x0, x1, y0, y1] = prim.nbox;
        for v in pbox[2]..=pbox[3] {
            for u in pbox[0]..=pbox[1] {
                let base = (v * w + u) * self.ss2;
                for (i, &[xn, yn]) in self.sub_rays[base..base + self.ss2].iter().enumerate() {
                    if xn < x0 || xn > x1 || yn < y0 || yn > y1 {
                        continue;
                    }
                    if let Some(t) = hit(xn, yn) {
                        let t = t + prim.bias;
                        let j = base + i - offset;
                        if t < depth[j] {
                            depth[j] = t;
                            ids[j] = pid as u32;
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use etendue_core::calibration::{BrownConrady5, CameraParams, DistortionParams};
    use nalgebra::{Point3, Translation3, Vector3};
    use vg_core::{
        CalibrationBridge, ObjectMaterial, ObjectModel, ObjectSymmetry, WorkpieceAssetId,
    };

    use crate::disturbance::PlatformSpec;
    use crate::mesh_occluders::RobotOccluders;
    use crate::mesh_render::tests::{cell, g7_camera, linear, noise_free};
    use crate::mesh_render::{MeshInstance, MeshRenderConfig, MeshScene, look_at};
    use crate::raster::RayCache;

    /// Mean and max |error| (px) of the rendered silhouette edge of a large triangle against
    /// the analytic projection of its 3D edge, over the image rows it crosses.
    fn silhouette_error(params: &CameraParams, supersample: u8) -> (f64, f64, usize) {
        let wc = cell();
        let cache = RayCache::build(params, [640, 480]).unwrap();
        let camera = CalibrationBridge::to_calib_camera(params).unwrap();
        let table = *wc.render_context().world_se3_table();
        let world_se3_object = table * Translation3::new(0.0, 0.0, 0.05);
        let cam = look_at(
            &(world_se3_object * Point3::new(0.0, 0.0, 0.30)),
            &(world_se3_object * Point3::origin()),
            &Vector3::x(),
        );
        // A bright triangle 2 mm above a matte platform; its edge `a → b` runs nearly
        // vertically through the right half of the image, where distortion bends it.
        let a = Vector3::new(0.072, -0.10, 0.002);
        let b = Vector3::new(0.082, 0.10, 0.002);
        let model = ObjectModel {
            id: WorkpieceAssetId::DomeFixture.into(),
            materials: vec![ObjectMaterial {
                name: "white".into(),
                albedo: 0.7,
                roughness: 0.9,
                specular: 0.0,
            }],
            positions_obj_m: vec![a, b, Vector3::new(-0.10, 0.0, 0.002)],
            triangles: vec![[0, 1, 2]],
            face_material: vec![0],
            edges: Vec::new(),
            primitives: Vec::new(),
            landmarks: BTreeMap::new(),
            symmetry: ObjectSymmetry::None { near_cyclic: None },
            occluding_contours: None,
            render_mesh: None,
            tolerance_m: None,
            yaw_edge_fraction: None,
        };
        let scene = MeshScene {
            objects: vec![MeshInstance::new(&model, world_se3_object)],
            platforms: vec![(
                PlatformSpec {
                    half_x_mm: 200.0,
                    half_y_mm: 200.0,
                    thickness_mm: 10.0,
                    albedo: 0.2,
                },
                world_se3_object,
            )],
            shadows: false,
            robot: RobotOccluders::default(),
        };
        let cfg = MeshRenderConfig {
            supersample,
            ..noise_free()
        };
        let img = linear(&cache, &wc, &cam, &scene, &cfg);
        let project = |p: &Vector3<f64>| {
            camera
                .project_point(&(cam.inverse() * (world_se3_object * Point3::from(*p))))
                .unwrap()
        };
        let (pa, pb) = (project(&a), project(&b));
        let (mut sum, mut max, mut n) = (0.0, 0.0_f64, 0usize);
        let v_lo = pa.y.min(pb.y).ceil() as usize + 3;
        let v_hi = pa.y.max(pb.y).floor() as usize - 3;
        for v in v_lo.max(2)..=v_hi.min(477) {
            // Analytic crossing of the projected edge with the row centre (bisection on s).
            let (mut s0, mut s1) = (0.0, 1.0);
            let row = v as f64;
            let below = |s: f64| project(&(a + (b - a) * s)).y < row;
            let increasing = project(&a).y < project(&b).y;
            for _ in 0..60 {
                let m = 0.5 * (s0 + s1);
                if below(m) == increasing {
                    s0 = m;
                } else {
                    s1 = m;
                }
            }
            let u_true = project(&(a + (b - a) * (0.5 * (s0 + s1)))).x;
            // Coverage integral over a window across the edge: the bright side is on the left.
            let uc = u_true.round() as usize;
            let at = |u: usize| img[v * 640 + u];
            let i_in = (5..8).map(|k| at(uc - k)).sum::<f64>() / 3.0;
            let i_out = (5..8).map(|k| at(uc + k)).sum::<f64>() / 3.0;
            let (start, end) = (uc - 4, uc + 4);
            let cov: f64 = (start..=end)
                .map(|u| (at(u) - i_out) / (i_in - i_out))
                .sum();
            let u_meas = start as f64 - 0.5 + cov;
            let err = (u_meas - u_true).abs();
            sum += err;
            max = max.max(err);
            n += 1;
        }
        (sum / n as f64, max, n)
    }

    #[test]
    fn silhouette_matches_the_analytic_projection_under_distortion() {
        let mut strong = g7_camera();
        strong.distortion = DistortionParams::BrownConrady5 {
            params: BrownConrady5 {
                k1: -0.25,
                k2: 0.06,
                k3: 0.0,
                p1: 0.002,
                p2: -0.001,
                iters: 20,
            },
        };
        for (name, params) in [("g7", g7_camera()), ("strong", strong)] {
            for ss in [2u8, 4] {
                let (mean, max, rows) = silhouette_error(&params, ss);
                println!(
                    "silhouette {name} ss={ss}: mean {mean:.4} px, max {max:.4} px over {rows} rows"
                );
                assert!(rows > 300, "{rows} rows measured");
                // The coverage of an `n × n` sheared grid is quantised in steps of `1/n²`
                // of a pixel: the row error is about `1/(2n²)` at most, `1/(4n²)` on average.
                let (mean_gate, max_gate) = if ss == 2 { (0.09, 0.2) } else { (0.03, 0.08) };
                assert!(mean < mean_gate, "{name} ss={ss}: mean error {mean} px");
                assert!(max < max_gate, "{name} ss={ss}: max error {max} px");
            }
        }
    }
}
