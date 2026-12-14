//! The lit shading model (passes 2 and 3 of the [module docs](super)): box-averaged grey
//! levels from the sub-sample owners, Lambertian and specular shading of the primitives,
//! and the lit planar renderer's tabletop and floor behind them.

use std::ops::Range;

use nalgebra::{Point3, Vector3};

use super::frame::{Frame, Geom, HitWeights, octa_lookup, surface_hit};
use super::{NO_HIT, Renderer};
use crate::raster::MAX_SUPERSAMPLE;

impl Renderer<'_> {
    /// Box-averaged grey levels of the image rows `rows` into `out`, from their sub-sample
    /// owners `ids` and the vertex irradiance of the triangles they hit.
    pub(super) fn shade_rows(
        &self,
        frame: &Frame<'_>,
        ids: &[u32],
        vertex_e: &[Option<[f64; 3]>],
        rows: Range<usize>,
        out: &mut [f64],
    ) {
        let w = self.cache.width();
        let rays = &self.cache.rays_cam()[rows.start * w..rows.end * w];
        let inv_ss2 = 1.0 / self.ss2 as f64;
        let mut done = [false; MAX_SUPERSAMPLE * MAX_SUPERSAMPLE];
        let shade = |id: u32, xn: f64, yn: f64| {
            if id == NO_HIT {
                self.background(frame, xn, yn)
            } else {
                let e = vertex_e[id as usize].unwrap_or([0.0; 3]);
                shade_prim(frame, id as usize, &e, xn, yn)
            }
        };
        for ((i, ray), px) in rays.iter().enumerate().zip(out.iter_mut()) {
            let local = i * self.ss2;
            let base = rows.start * w * self.ss2 + local;
            let owners = &ids[local..local + self.ss2];
            let first = owners[0];
            if owners.iter().all(|&id| id == first) {
                // One owner: shade once along the pixel-centre ray (the sub-sample pattern
                // is centred on it).
                *px = shade(first, ray[0], ray[1]);
                continue;
            }
            done[..self.ss2].fill(false);
            let mut acc = 0.0;
            for k in 0..self.ss2 {
                if done[k] {
                    continue;
                }
                let id = owners[k];
                let (mut sx, mut sy, mut count) = (0.0, 0.0, 0usize);
                for k2 in k..self.ss2 {
                    if owners[k2] == id {
                        done[k2] = true;
                        let [xn, yn] = self.sub_rays[base + k2];
                        sx += xn;
                        sy += yn;
                        count += 1;
                    }
                }
                let (xn, yn) = (sx / count as f64, sy / count as f64);
                acc += shade(id, xn, yn) * count as f64;
            }
            *px = acc * inv_ss2;
        }
    }

    /// The lit planar renderer's tabletop / floor along the normalised ray `(xn, yn)`.
    fn background(&self, frame: &Frame<'_>, xn: f64, yn: f64) -> f64 {
        let o = frame.eye_tab;
        let d = frame.table_se3_cam.rotation * Vector3::new(xn, yn, 1.0);
        if d.z >= -1e-9 || o.z <= 0.0 {
            return self.bg_dn;
        }
        frame.cell.table_or_floor_dn(&o, &d, self.bg_dn, |p_tab| {
            let visibility = frame
                .table_mask
                .map_or(1.0, |m| frame.masks[m].visibility(p_tab));
            (visibility, 1.0)
        })
    }
}

/// Direct irradiance at the three vertices of primitive `pid` (zeros for a sphere cap).
#[inline]
pub(super) fn vertex_irradiance(frame: &Frame<'_>, pid: usize) -> [f64; 3] {
    match &frame.prims[pid].geom {
        Geom::Tri {
            a,
            b,
            c,
            n_tab,
            vn_tab: None,
            ..
        } => [a, b, c].map(|v| {
            let p = frame.table_se3_cam * Point3::from(*v);
            frame.cell.irradiance_oriented(&p, n_tab)
        }),
        Geom::Tri {
            a,
            b,
            c,
            vn_tab: Some(vn),
            ..
        } => [(a, &vn[0]), (b, &vn[1]), (c, &vn[2])].map(|(v, n)| {
            let p = frame.table_se3_cam * Point3::from(*v);
            frame.cell.irradiance_oriented(&p, n)
        }),
        Geom::Cap { .. } => [0.0; 3],
    }
}

/// Grey level of the primitive `pid` along the normalised ray `(xn, yn)`; `vertex_e` is its
/// [`vertex_irradiance`].
#[inline]
fn shade_prim(frame: &Frame<'_>, pid: usize, vertex_e: &[f64; 3], xn: f64, yn: f64) -> f64 {
    let prim = &frame.prims[pid];
    let surface = &frame.surfaces[prim.surface];
    let d = Vector3::new(xn, yn, 1.0);
    let (p_cam, n_tab, weights) = surface_hit(frame, prim, &d);
    let e_direct = match (weights, &prim.geom) {
        (HitWeights::Tri([w0, w1, w2]), _) => {
            let e = vertex_e;
            w0 * e[0] + w1 * e[1] + w2 * e[2]
        }
        (HitWeights::Cap, Geom::Cap { lut, .. }) => octa_lookup(lut, &n_tab),
        (HitWeights::Cap, Geom::Tri { .. }) => unreachable!("a cap hit is on a cap"),
    };
    let p_tab = Point3::from(frame.tab_rot_cam * p_cam + frame.eye_tab.coords);
    let mut visibility = surface
        .receiver
        .map_or(1.0, |m| frame.masks[m].visibility(&p_tab));
    if let (Some(which), Some(casters)) = (surface.robot_shadow, &frame.robot_casters) {
        visibility *= casters.visibility(&p_tab, which);
    }
    let albedo_dn = match &surface.marking {
        None => surface.albedo_dn,
        Some((k, obj_se3_cam)) => {
            surface.albedo_dn * k.factor(&(obj_se3_cam * Point3::from(p_cam)).coords)
        }
    };
    let mut dn = albedo_dn * frame.cell.shade_from_direct(e_direct, &n_tab, visibility);
    if surface.f0 > 0.0 {
        dn += frame.exposure_dn
            * surface.f0
            * visibility
            * frame
                .cell
                .specular_shade_n(&p_tab, &frame.eye_tab, &n_tab, surface.alpha);
    }
    dn
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh_render::tests::{
        camera_over, cell, g7_camera, linear, noise_free, object_pose, pixel_of, scene_for,
    };
    use crate::mesh_render::{MeshRenderConfig, StripeMarking};
    use crate::raster::RayCache;
    use vg_core::{CalibrationBridge, ObjectModel, WorkpieceAssetId};

    #[test]
    fn dome_cap_is_brighter_than_the_plate_and_holes_show_the_platform() {
        let wc = cell();
        let params = g7_camera();
        let camera = CalibrationBridge::to_calib_camera(&params).unwrap();
        let cache = RayCache::build(&params, [640, 480]).unwrap();
        let model = ObjectModel::builtin(WorkpieceAssetId::DomeFixture);
        let pose = object_pose(&wc, 10.0, 20.0);
        let cam = camera_over(&(pose * model.center_obj_m()), 0.30);
        let img = linear(
            &cache,
            &wc,
            &cam,
            &scene_for(model, pose, true),
            &noise_free(),
        );
        let sample = |p: Vector3<f64>| {
            let (u, v) = pixel_of(&camera, &cam, &pose, &p).expect("in view");
            img[v * 640 + u]
        };
        let cap: f64 = [[0.0, 0.0], [12.0, 5.0], [-10.0, -12.0], [-15.0, 14.0]]
            .iter()
            .map(|[x, y]| {
                let r = 0.039_584_f64;
                let (x, y) = (x * 1e-3, y * 1e-3);
                sample(Vector3::new(
                    x,
                    y,
                    0.004_416 + (r * r - x * x - y * y).sqrt(),
                ))
            })
            .sum::<f64>()
            / 4.0;
        let plate: f64 = [[45.0, 0.0], [0.0, -45.0], [-55.0, 10.0], [10.0, 55.0]]
            .iter()
            .map(|[x, y]| {
                let z = if f64::abs(*x).max(f64::abs(*y)) > 51.0 {
                    0.0035
                } else {
                    0.007
                };
                sample(Vector3::new(x * 1e-3, y * 1e-3, z))
            })
            .sum::<f64>()
            / 4.0;
        // Through-holes: the matte platform top shows at the bottom of each hole.
        let hole: f64 = [[50.0, 50.0], [-50.0, 50.0], [50.0, -50.0], [-50.0, -50.0]]
            .iter()
            .map(|[x, y]| sample(Vector3::new(x * 1e-3, y * 1e-3, 0.0)))
            .sum::<f64>()
            / 4.0;
        println!("dome: cap {cap:.1} DN, plate {plate:.1} DN, hole bottom {hole:.1} DN");
        assert!(cap > 3.0 * plate, "cap {cap} vs plate {plate}");
        assert!(cap > 60.0 && plate < 40.0, "cap {cap}, plate {plate}");
        assert!(hole > 2.0 * plate, "hole {hole} vs plate {plate}");
    }

    /// A mesh-derived model is drawn from its finer render mesh with interpolated normals: its
    /// curved surfaces shade smoothly where the tracker mesh's facets would show as steps,
    /// and the frames stay independent of the thread count.
    #[test]
    fn render_mesh_shades_smoothly_and_replaces_the_tracker_facets() {
        let wc = cell();
        let params = g7_camera();
        let camera = CalibrationBridge::to_calib_camera(&params).unwrap();
        let cache = RayCache::build(&params, [640, 480]).unwrap();
        let smooth = ObjectModel::builtin(WorkpieceAssetId::TurnedHousing);
        assert!(smooth.render_mesh.is_some());
        let faceted = ObjectModel {
            render_mesh: None,
            tolerance_m: None,
            yaw_edge_fraction: None,
            ..smooth.clone()
        };
        let pose = object_pose(&wc, 0.0, 30.0);
        let cam = camera_over(&(pose * smooth.center_obj_m()), 0.45);
        let render = |m: &ObjectModel, threads: usize| {
            let cfg = MeshRenderConfig {
                threads,
                ..noise_free()
            };
            linear(&cache, &wc, &cam, &scene_for(m, pose, true), &cfg)
        };
        let img_smooth = render(smooth, 0);
        assert_eq!(
            img_smooth,
            render(smooth, 1),
            "thread count changes the frame"
        );
        let img_faceted = render(&faceted, 0);
        assert_ne!(img_smooth, img_faceted);
        // Roughness of the shading along a line over the spherical cap (r ≤ 24 mm of 30).
        let roughness = |img: &[f64]| {
            let (r, z_top, z_apex) = (0.030_f64, 0.058_f64, 0.070_f64);
            let h = z_apex - z_top;
            let rs = (r * r + h * h) / (2.0 * h);
            let line: Vec<f64> = (0..=96)
                .filter_map(|k| {
                    let x = -0.024 + 0.048 * f64::from(k) / 96.0;
                    let z = z_apex - rs + (rs * rs - x * x).sqrt();
                    pixel_of(&camera, &cam, &pose, &Vector3::new(x, 0.0, z))
                        .map(|(u, v)| img[v * 640 + u])
                })
                .collect();
            assert_eq!(line.len(), 97, "cap in view");
            line.windows(3)
                .map(|w| (w[0] - 2.0 * w[1] + w[2]).abs())
                .sum::<f64>()
        };
        let (rs, rf) = (roughness(&img_smooth), roughness(&img_faceted));
        println!("cap shading roughness: render mesh {rs:.1}, tracker facets {rf:.1}");
        assert!(rs < 0.5 * rf, "render mesh {rs} vs facets {rf}");
    }

    /// A stripe marking is a property of the material, so it is printed on a render mesh as on
    /// the tracker facets: the frame changes, an unmarked instance renders as before.
    #[test]
    fn stripe_marking_is_printed_on_a_render_mesh() {
        let wc = cell();
        let cache = RayCache::build(&g7_camera(), [640, 480]).unwrap();
        let model = ObjectModel::builtin(WorkpieceAssetId::TurnedHousing);
        assert!(model.render_mesh.is_some());
        let pose = object_pose(&wc, 0.0, 30.0);
        let cam = camera_over(&(pose * model.center_obj_m()), 0.45);
        let plain = scene_for(model, pose, false);
        let mut marked = scene_for(model, pose, false);
        marked.objects[0].marking = Some(StripeMarking {
            material: 0,
            period_m: 0.012,
            amplitude: 0.4,
        });
        let a = linear(&cache, &wc, &cam, &plain, &noise_free());
        let b = linear(&cache, &wc, &cam, &marked, &noise_free());
        let changed = a
            .iter()
            .zip(&b)
            .filter(|(x, y)| (*x - *y).abs() > 1.0)
            .count();
        assert!(changed > 1000, "{changed} pixels changed");
        let again = linear(&cache, &wc, &cam, &plain, &noise_free());
        assert_eq!(a, again);
    }

    #[test]
    fn snowflake_white_beads_are_brighter_than_blue_and_apertures_darkest() {
        let wc = cell();
        let params = g7_camera();
        let camera = CalibrationBridge::to_calib_camera(&params).unwrap();
        let cache = RayCache::build(&params, [640, 480]).unwrap();
        let model = ObjectModel::builtin(WorkpieceAssetId::BeadSnowflake);
        let pose = object_pose(&wc, 6.0, -15.0);
        let cam = camera_over(&(pose * model.center_obj_m()), 0.30);
        let img = linear(
            &cache,
            &wc,
            &cam,
            &scene_for(model, pose, true),
            &noise_free(),
        );
        let mut sums = [0.0; 3];
        let mut counts = [0usize; 3];
        for (tri, &mat) in model.triangles.iter().zip(&model.face_material) {
            let [a, b, c] = tri.map(|i| model.positions_obj_m[i as usize]);
            if a.z < 0.004 || b.z < 0.004 || c.z < 0.004 {
                continue; // top faces only
            }
            let centroid = (a + b + c) / 3.0;
            if let Some((u, v)) = pixel_of(&camera, &cam, &pose, &centroid) {
                sums[usize::from(mat)] += img[v * 640 + u];
                counts[usize::from(mat)] += 1;
            }
        }
        let [blue, white, aperture] = [0, 1, 2].map(|m| sums[m] / counts[m] as f64);
        println!("snowflake: white {white:.1} DN, blue {blue:.1} DN, aperture {aperture:.1} DN");
        assert!(counts.iter().all(|&c| c > 50), "{counts:?}");
        assert!(white > 4.0 * blue, "white {white} vs blue {blue}");
        assert!(aperture < blue, "aperture {aperture} vs blue {blue}");
    }
}
