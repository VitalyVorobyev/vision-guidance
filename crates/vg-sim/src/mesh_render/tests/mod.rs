//! Whole-frame tests of the mesh renderer and the fixtures its submodules' tests share:
//! the lit model end to end here, the robot occluders in [`robot`], the photometric model
//! in [`photometric`].

mod photometric;
mod robot;

use super::frame::SurfaceKind;
use super::shadow::shadow_lights;
use super::*;
use crate::mesh_occluders::{HeldPlateSpec, OccluderSurface, robot_occluders};
use crate::raster::render_planar_image;
use crate::shapes::{PlanarShape, SceneShapeSpec};
use crate::workcell::{Workcell, default_camera_params};
use etendue_core::calibration::CameraParams;
use nalgebra::Translation3;
use robot::arm_view;

#[test]
fn stripe_marking_keeps_the_mean_over_a_symmetric_region() {
    let k = StripeMarking {
        material: 1,
        period_m: 0.012,
        amplitude: 0.4,
    };
    // Sample x uniformly over a region symmetric about 0 (not on a stripe boundary).
    let n = 2000;
    let mean = (0..n)
        .map(|i| {
            k.factor(&Vector3::new(
                -0.03 + 0.06 * (i as f64 + 0.5) / n as f64,
                0.0,
                0.0,
            ))
        })
        .sum::<f64>()
        / f64::from(n);
    assert!((mean - 1.0).abs() < 1e-9, "{mean}");
    assert!((k.factor(&Vector3::new(0.003, 0.0, 0.0)) - 1.4).abs() < 1e-12);
    assert!((k.factor(&Vector3::new(-0.003, 0.0, 0.0)) - 0.6).abs() < 1e-12);
}
use vg_core::WorkpieceAssetId;

/// The G7 wrist camera: the workcell's eye-in-hand lens at 640 × 480.
pub(super) fn g7_camera() -> CameraParams {
    default_camera_params(1040.0, [640, 480])
}

pub(super) fn cell() -> Workcell {
    Workcell::nominal(crate::Cell::built_in()).unwrap()
}

/// `table_se3_object` of an object resting on a platform 40 mm above the work plane,
/// tilted by `tilt_deg` about object X and yawed by `yaw_deg`.
pub(super) fn object_pose(wc: &Workcell, tilt_deg: f64, yaw_deg: f64) -> Isometry3<f64> {
    let table = *wc.render_context().world_se3_table();
    table
        * Isometry3::from_parts(
            Translation3::new(0.01, -0.02, 0.040),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw_deg.to_radians())
                * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), tilt_deg.to_radians()),
        )
}

/// A camera `dist_m` from `target` (world), looking down with a small oblique tilt.
pub(super) fn camera_over(target: &Point3<f64>, dist_m: f64) -> Isometry3<f64> {
    let dir = Vector3::new(0.08, -0.12, 1.0).normalize();
    look_at(&(target + dir * dist_m), target, &Vector3::x())
}

pub(super) fn scene_for<'a>(
    model: &'a ObjectModel,
    world_se3_object: Isometry3<f64>,
    shadows: bool,
) -> MeshScene<'a> {
    MeshScene {
        objects: vec![MeshInstance::new(model, world_se3_object)],
        platforms: vec![(PlatformSpec::default(), world_se3_object)],
        shadows,
        robot: RobotOccluders::default(),
    }
}

pub(super) fn noise_free() -> MeshRenderConfig {
    MeshRenderConfig {
        noise_std_dn: 0.0,
        ..MeshRenderConfig::default()
    }
}

pub(super) fn linear(
    cache: &RayCache,
    wc: &Workcell,
    cam: &Isometry3<f64>,
    scene: &MeshScene<'_>,
    cfg: &MeshRenderConfig,
) -> Vec<f64> {
    Renderer::new(cache, cfg).render_linear(wc.render_context(), cam, scene)
}

/// Pixel (rounded) of an object-frame point, if inside the image.
pub(super) fn pixel_of(
    camera: &CameraModel,
    cam: &Isometry3<f64>,
    world_se3_object: &Isometry3<f64>,
    p_obj: &Vector3<f64>,
) -> Option<(usize, usize)> {
    let p_cam = cam.inverse() * (world_se3_object * Point3::from(*p_obj));
    let px = camera.project_point(&p_cam)?;
    let (u, v) = (px.x.round(), px.y.round());
    (u >= 0.0 && v >= 0.0 && u < 640.0 && v < 480.0).then_some((u as usize, v as usize))
}

#[test]
fn empty_scene_matches_the_lit_planar_background_bit_for_bit() {
    let wc = cell();
    let params = g7_camera();
    let cache = RayCache::build(&params, [640, 480]).unwrap();
    let table = *wc.render_context().world_se3_table();
    // Oblique enough that the floor is in view as well as the table.
    let cam = look_at(
        &(table * Point3::new(0.05, -0.55, 0.45)),
        &(table * Point3::new(0.1, -0.1, 0.0)),
        &Vector3::x(),
    );
    // The planar part is placed 1000 km away: its coverage, shadow and contact
    // occlusion are exactly 0, 1 and 1.
    let far_part = table * Translation3::new(1.0e6, 0.0, 0.0);
    let planar_cfg = RenderConfig {
        grad_x_dn_per_m: 0.0,
        ..RenderConfig::default()
    };
    let mut rng_a = DeterministicRng::new(42);
    let planar = render_planar_image(
        &cache,
        wc.render_context(),
        &cam,
        &far_part,
        &SceneShapeSpec::single(PlanarShape::default_kidney()),
        &planar_cfg,
        &mut rng_a,
    );
    for shadows in [false, true] {
        let cfg = MeshRenderConfig::from_render_config(&planar_cfg, 0.0).unwrap();
        let mut rng_b = DeterministicRng::new(42);
        let scene = MeshScene {
            shadows,
            ..MeshScene::default()
        };
        let mesh = render_mesh_scene(&cache, wc.render_context(), &cam, &scene, &cfg, &mut rng_b);
        assert_eq!(planar.data(), mesh.data(), "shadows = {shadows}");
    }
    let table_se3_cam = table.inverse() * cam;
    let floor_px = cache
        .rays_cam()
        .iter()
        .filter(|r| {
            let o = table_se3_cam.translation.vector;
            let d = table_se3_cam.rotation * Vector3::new(r[0], r[1], r[2]);
            let p = o + d * ((-wc.render_context().thickness_m() - o.z) / d.z);
            d.z < 0.0 && !wc.render_context().on_table(&Point3::from(p))
        })
        .count();
    assert!(floor_px > 1000, "the floor is in view ({floor_px} px)");
}

#[test]
fn flat_shading_is_rejected_and_photometric_carries_its_config() {
    let flat = RenderConfig {
        shading: Shading::Flat,
        ..RenderConfig::default()
    };
    assert!(MeshRenderConfig::from_render_config(&flat, 0.0).is_err());
    let lit = MeshRenderConfig::from_render_config(&RenderConfig::default(), 0.0).unwrap();
    assert_eq!(lit.photometric, None);
    let photometric = RenderConfig {
        shading: Shading::Photometric,
        ..RenderConfig::default()
    };
    let cfg = MeshRenderConfig::from_render_config(&photometric, 0.0).unwrap();
    assert_eq!(cfg.photometric, Some(photometric.photometric));
}

#[test]
fn same_seed_is_identical_and_seeds_differ_only_by_noise() {
    let wc = cell();
    let params = g7_camera();
    let cache = RayCache::build(&params, [640, 480]).unwrap();
    let model = ObjectModel::builtin(WorkpieceAssetId::DomeFixture);
    let pose = object_pose(&wc, 10.0, 20.0);
    let cam = camera_over(&(pose * model.center_obj_m()), 0.30);
    let scene = scene_for(model, pose, true);
    let cfg = MeshRenderConfig::default();
    let render = |seed: u64| {
        let mut rng = DeterministicRng::new(seed);
        render_mesh_scene(&cache, wc.render_context(), &cam, &scene, &cfg, &mut rng)
    };
    let (a, a2, b) = (render(7), render(7), render(8));
    assert_eq!(a.data(), a2.data());
    assert_ne!(a.data(), b.data());
    let mut rng_seq = DeterministicRng::new(7);
    let _ = render_mesh_scene(
        &cache,
        wc.render_context(),
        &cam,
        &scene,
        &cfg,
        &mut rng_seq,
    );
    let after = rng_seq.uniform_range(0.0, 1.0);
    for threads in [3, 0] {
        let mut rng = DeterministicRng::new(7);
        let threaded = render_mesh_scene(
            &cache,
            wc.render_context(),
            &cam,
            &scene,
            &MeshRenderConfig {
                threads,
                ..cfg.clone()
            },
            &mut rng,
        );
        assert_eq!(a.data(), threaded.data(), "threads = {threads}");
        // The generator ends in the same state: later draws do not depend on threads.
        assert_eq!(rng.uniform_range(0.0, 1.0).to_bits(), after.to_bits());
    }
    let clean = linear(&cache, &wc, &cam, &scene, &noise_free());
    // Away from saturation, both frames scatter around the same noise-free image.
    let (mut d_mean, mut d_sq, mut n) = (0.0, 0.0, 0.0);
    for ((&va, &vb), &c) in a.data().iter().zip(b.data()).zip(&clean) {
        if c > 10.0 && c < 245.0 {
            let d = f64::from(va) - f64::from(vb);
            d_mean += d;
            d_sq += d * d;
            n += 1.0;
        }
    }
    let (d_mean, d_std) = (d_mean / n, (d_sq / n).sqrt());
    assert!(d_mean.abs() < 0.05, "mean difference {d_mean}");
    // Two independent N(0, 2²) draws (plus rounding): std ≈ 2·√2.
    assert!((d_std - 2.0 * 2.0_f64.sqrt()).abs() < 0.15, "std {d_std}");
}

#[test]
fn motion_blur_averages_sub_exposure_poses() {
    let wc = cell();
    let params = g7_camera();
    let cache = RayCache::build(&params, [640, 480]).unwrap();
    let model = ObjectModel::builtin(WorkpieceAssetId::DomeFixture);
    let pose = object_pose(&wc, 5.0, 0.0);
    let cam = camera_over(&(pose * model.center_obj_m()), 0.30);
    let cfg = MeshRenderConfig {
        exposure_s: 0.02,
        blur_samples: 5,
        ..noise_free()
    };
    let moving = |dt: f64| {
        let p =
            Isometry3::from_parts(Translation3::new(0.5 * dt, 0.0, 0.0), Default::default()) * pose;
        (cam, scene_for(model, p, false))
    };
    let mut rng = DeterministicRng::new(1);
    let blurred = render_mesh_scene_blurred(&cache, wc.render_context(), &cfg, &mut rng, moving);
    let mut rng = DeterministicRng::new(1);
    let sharp = render_mesh_scene(
        &cache,
        wc.render_context(),
        &cam,
        &scene_for(model, pose, false),
        &cfg,
        &mut rng,
    );
    let mut rng = DeterministicRng::new(1);
    let still = render_mesh_scene_blurred(&cache, wc.render_context(), &cfg, &mut rng, |_| {
        (cam, scene_for(model, pose, false))
    });
    assert_eq!(sharp.data(), still.data(), "a static scene does not blur");
    // 10 mm of travel at ~1040 px / 0.3 m smears edges over ~35 px: intermediate grey
    // levels appear where the sharp frame has a step.
    let changed = sharp
        .data()
        .iter()
        .zip(blurred.data())
        .filter(|(a, b)| a.abs_diff(**b) > 5)
        .count();
    assert!(changed > 5_000, "{changed} pixels changed by blur");
}

#[test]
#[ignore = "timing, run with --release --nocapture"]
fn photometric_timing() {
    let wc = cell();
    let cache = RayCache::build(&g7_camera(), [640, 480]).unwrap();
    let (model, pose, cam) = housing_view(&wc);
    let scene = housing_scene(&model, pose, true);
    let best_of = |f: &mut dyn FnMut()| {
        (0..5)
            .map(|_| {
                let t = std::time::Instant::now();
                f();
                t.elapsed().as_secs_f64() * 1e3
            })
            .fold(f64::INFINITY, f64::min)
    };
    for threads in [1, 0] {
        for (name, base) in [
            ("lit", MeshRenderConfig::default()),
            ("photometric", photometric_cfg(true)),
        ] {
            let cfg = MeshRenderConfig { threads, ..base };
            let mut rng = DeterministicRng::new(3);
            let ms = best_of(&mut || {
                std::hint::black_box(render_mesh_scene(
                    &cache,
                    wc.render_context(),
                    &cam,
                    &scene,
                    &cfg,
                    &mut rng,
                ));
            });
            println!("housing {name}, threads {threads}: {ms:.1} ms");
        }
        let cfg = MeshRenderConfig {
            threads,
            ..photometric_cfg(true)
        };
        let r = Renderer::new(&cache, &cfg);
        let mut exact_r = Renderer::new(&cache, &cfg);
        exact_r.photo_exact = true;
        let frame = r.build_frame(wc.render_context(), &cam, &scene);
        let build = best_of(&mut || {
            std::hint::black_box(r.build_frame(wc.render_context(), &cam, &scene));
        });
        let shade = best_of(&mut || {
            std::hint::black_box(r.render_frame(&frame));
        });
        let exact = best_of(&mut || {
            std::hint::black_box(exact_r.render_frame(&frame));
        });
        println!("  build {build:.1} ms, shade {shade:.1} ms (exact {exact:.1} ms)");
    }
}

/// Timing in release:
/// `cargo test --release -p vg-sim mesh_render::tests::timing -- --ignored --nocapture`.
#[test]
#[ignore = "timing; run in release"]
fn timing() {
    let wc = cell();
    let params = g7_camera();
    let cache = RayCache::build(&params, [640, 480]).unwrap();
    let _ = cache.subpixel_rays(2);
    for id in WorkpieceAssetId::ALL {
        let model = ObjectModel::builtin(id);
        let pose = object_pose(&wc, 10.0, 20.0);
        let cam = camera_over(&(pose * model.center_obj_m()), 0.30);
        for shadows in [false, true] {
            let scene = scene_for(model, pose, shadows);
            for threads in [1, 4, 0] {
                let cfg = MeshRenderConfig {
                    threads,
                    ..MeshRenderConfig::default()
                };
                let mut rng = DeterministicRng::new(3);
                let n = 30;
                let t0 = std::time::Instant::now();
                for _ in 0..n {
                    let img = render_mesh_scene(
                        &cache,
                        wc.render_context(),
                        &cam,
                        &scene,
                        &cfg,
                        &mut rng,
                    );
                    std::hint::black_box(img);
                }
                let ms = t0.elapsed().as_secs_f64() * 1e3 / f64::from(n);
                println!(
                    "{id:?} ({} triangles), 640x480, 2x2 supersampling, shadows {shadows}, threads {threads}: {ms:.2} ms/frame",
                    model.triangles.len()
                );
            }
            let cfg = MeshRenderConfig::default();
            let r = Renderer::new(&cache, &cfg);
            let t = std::time::Instant::now();
            let frame = r.build_frame(wc.render_context(), &cam, &scene);
            let t_build = t.elapsed();
            // The whole image as one band, on this thread.
            let t = std::time::Instant::now();
            let mut out = vec![0.0; cache.width() * cache.height()];
            let mut scratch = BandScratch::default();
            r.render_band(&frame, 0, &mut out, &mut scratch);
            let t_band = t.elapsed();
            let ids = &scratch.ids;
            let hit = ids.iter().filter(|&&i| i != NO_HIT).count();
            println!(
                "  build {t_build:?}, raster + vertex irradiance + shade {t_band:?}; {:.0} % sub-samples on geometry",
                100.0 * hit as f64 / ids.len() as f64
            );
        }
    }
    let mut rng = DeterministicRng::new(3);
    let t0 = std::time::Instant::now();
    let n = 20;
    for _ in 0..n {
        let img = render_planar_image(
            &cache,
            wc.render_context(),
            &camera_over(
                &(wc.render_context().world_se3_table() * Point3::origin()),
                0.3,
            ),
            wc.render_context().world_se3_table(),
            &SceneShapeSpec::single(PlanarShape::default_kidney()),
            &RenderConfig::default(),
            &mut rng,
        );
        std::hint::black_box(img);
    }
    println!(
        "reference: lit planar renderer, same camera: {:.2} ms/frame",
        t0.elapsed().as_secs_f64() * 1e3 / f64::from(n)
    );
}

/// Example frames: `VG_MESH_PNG_DIR=<dir> cargo test --release -p vg-sim
/// mesh_render::tests::write_example_pngs -- --ignored --nocapture`.
#[test]
#[ignore = "writes PNG files"]
fn write_example_pngs() {
    let dir = std::env::var("VG_MESH_PNG_DIR")
        .map_or_else(|_| std::env::temp_dir(), std::path::PathBuf::from);
    let write = |name: &str, img: &Image<u8>| {
        let path = dir.join(name);
        let file = std::fs::File::create(&path).unwrap();
        let mut enc = png::Encoder::new(std::io::BufWriter::new(file), 640, 480);
        enc.set_color(png::ColorType::Grayscale);
        enc.set_depth(png::BitDepth::Eight);
        enc.write_header()
            .unwrap()
            .write_image_data(img.data())
            .unwrap();
        println!("wrote {}", path.display());
    };
    // The external overhead camera with and without the arm holding a plate.
    let view = arm_view();
    for (arm, name) in [
        (false, "mesh_render_overhead.png"),
        (true, "mesh_render_overhead_arm.png"),
    ] {
        let mut rng = DeterministicRng::new(1);
        let img = render_mesh_scene(
            &view.cache,
            view.wc.render_context(),
            &view.cam,
            &view.scene(arm, true),
            &MeshRenderConfig::default(),
            &mut rng,
        );
        write(name, &img);
    }
    let wc = cell();
    let params = g7_camera();
    let cache = RayCache::build(&params, [640, 480]).unwrap();
    for (id, tilt) in [
        (WorkpieceAssetId::DomeFixture, 10.0),
        (WorkpieceAssetId::BeadSnowflake, 6.0),
    ] {
        let model = ObjectModel::builtin(id);
        let pose = object_pose(&wc, tilt, 20.0);
        let cam = camera_over(&(pose * model.center_obj_m()), 0.30);
        let mut rng = DeterministicRng::new(1);
        let img = render_mesh_scene(
            &cache,
            wc.render_context(),
            &cam,
            &scene_for(model, pose, true),
            &MeshRenderConfig::default(),
            &mut rng,
        );
        write(&format!("mesh_render_{}.png", id.slug()), &img);
    }
    // The turned housing, lit and photometric (machined aluminium).
    let (scene_model, pose, cam) = housing_view(&wc);
    let scene = housing_scene(&scene_model, pose, true);
    for (cfg, name) in [
        (MeshRenderConfig::default(), "mesh_render_housing_lit.png"),
        (photometric_cfg(true), "mesh_render_housing_photometric.png"),
    ] {
        let mut rng = DeterministicRng::new(1);
        let img = render_mesh_scene(&cache, wc.render_context(), &cam, &scene, &cfg, &mut rng);
        write(name, &img);
    }
}

/// The turned housing on its 240 mm dark platform, tilted 5°, from 0.45 m.
pub(super) fn housing_view(wc: &Workcell) -> (ObjectModel, Isometry3<f64>, Isometry3<f64>) {
    let model = ObjectModel::builtin(WorkpieceAssetId::TurnedHousing).clone();
    let pose = object_pose(wc, 5.0, 20.0);
    let cam = camera_over(&(pose * model.center_obj_m()), 0.45);
    (model, pose, cam)
}

pub(super) fn housing_scene(
    model: &ObjectModel,
    pose: Isometry3<f64>,
    shadows: bool,
) -> MeshScene<'_> {
    MeshScene {
        objects: vec![MeshInstance::new(model, pose)],
        platforms: vec![(
            PlatformSpec {
                half_x_mm: 120.0,
                half_y_mm: 120.0,
                thickness_mm: 12.0,
                albedo: 0.15,
            },
            pose,
        )],
        shadows,
        robot: RobotOccluders::default(),
    }
}

/// Photometric settings of the housing showcase: machined aluminium under the overhead
/// panel, focused at the stand-off.
pub(super) fn photometric_cfg(noise: bool) -> MeshRenderConfig {
    MeshRenderConfig {
        photometric: Some(PhotometricConfig {
            object_material: Some(crate::photometric::PhotometricMaterialPreset::MachinedAluminum),
            focus_distance_m: 0.45,
            enable_emva1288_noise: noise,
            ..PhotometricConfig::default()
        }),
        ..MeshRenderConfig::default()
    }
}
