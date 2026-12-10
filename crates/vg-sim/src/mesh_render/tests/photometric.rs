//! Whole-frame tests of the photometric model: shading lattice against exact shading,
//! shadows, energy conservation, readout noise, determinism, the lit model's lens PSF.

use super::robot::{all_owned, arm_view, sole_owner};
use super::*;
use crate::mesh_render::photometric;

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

/// The lit model with the photometric lens PSF (`lit_lens_psf`, an isolation arm of the
/// `g7-photometric` study): the same mean grey level, softer edges.
#[test]
fn lit_lens_psf_blurs_the_lit_frame() {
    let wc = cell();
    let cache = RayCache::build(&g7_camera(), [640, 480]).unwrap();
    let (model, pose, cam) = housing_view(&wc);
    let scene = housing_scene(&model, pose, true);
    let render = |lens: Option<PhotometricConfig>| {
        let cfg = MeshRenderConfig {
            noise_std_dn: 0.0,
            lit_lens_psf: lens,
            ..MeshRenderConfig::default()
        };
        let mut rng = DeterministicRng::new(5);
        render_mesh_scene(&cache, wc.render_context(), &cam, &scene, &cfg, &mut rng)
    };
    let sharp = render(None);
    let soft = render(photometric_cfg(false).photometric);
    let (w, h) = (sharp.width(), sharp.height());
    let mean =
        |img: &Image<u8>| img.data().iter().map(|&v| f64::from(v)).sum::<f64>() / (w * h) as f64;
    let max_step = |img: &Image<u8>| {
        let d = img.data();
        (0..h)
            .flat_map(|y| (1..w).map(move |x| (y, x)))
            .map(|(y, x)| (i32::from(d[y * w + x]) - i32::from(d[y * w + x - 1])).abs())
            .max()
            .unwrap()
    };
    println!(
        "lit {:.3} DN, largest step {}; with the lens PSF {:.3} DN, largest step {}",
        mean(&sharp),
        max_step(&sharp),
        mean(&soft),
        max_step(&soft)
    );
    assert_ne!(sharp.data(), soft.data());
    assert!((mean(&sharp) - mean(&soft)).abs() < 0.5);
    assert!(max_step(&soft) < max_step(&sharp));
}

/// The shading lattice against shading every pixel exactly, compared after the lens PSF
/// and without clipping at full well, in 8-bit grey levels of the default sensor: on the
/// housing showcase view (workpiece, platform and table) at the default 2 ms and at the
/// preset's 0.4 ms exposure, under the coaxial ring (3 mm emitters: the narrowest
/// specular lobes, `α_eff ≈ α`), and on the overhead view of the dome and the snowflake,
/// where the matte background on the coarse 4-pixel lattice (tabletop, floor, platforms)
/// fills most of the frame. Separately bounded: pixels near image edges (within 2 px of an
/// exact-image gradient of at least 6 grey levels per pixel, the tracker's
/// `min_gradient`), where the tracker samples.
#[test]
fn photometric_lattice_matches_exact_shading() {
    struct Case<'a> {
        name: &'a str,
        exposure_ms: f64,
        rig: crate::photometric::PhotometricLightRig,
        /// Bounds: mean and max error over the frame, pixels off by more than a level,
        /// max error near edges (grey levels), largest relative error where the exact
        /// image is brighter than 10 levels.
        mean: f64,
        max: f64,
        over: usize,
        edge_max: f64,
        rel: f64,
    }
    let check = |case: &Case<'_>,
                 cache: &RayCache,
                 ctx: &CellRenderContext,
                 cam: &Isometry3<f64>,
                 scene: &MeshScene<'_>|
     -> f64 {
        let mut cfg = photometric_cfg(false);
        let p_cfg = cfg.photometric.as_mut().unwrap();
        p_cfg.exposure_ms = case.exposure_ms;
        p_cfg.light_rig = case.rig;
        let p_cfg = p_cfg.clone();
        let (w, h) = (cache.width(), cache.height());
        let r = Renderer::new(cache, &cfg);
        let mut exact_r = Renderer::new(cache, &cfg);
        exact_r.photo_exact = true;
        let frame = r.build_frame(ctx, cam, scene);
        let info = photometric::FrameInfo::of(scene, cam);
        let lattice =
            photometric::blur(cache, &p_cfg, &r.render_frame(&frame), &info, 0).into_owned();
        let exact =
            photometric::blur(cache, &p_cfg, &exact_r.render_frame(&frame), &info, 0).into_owned();
        // Share of pixels whose first sub-sample sees the matte background.
        let mut out = vec![0.0; w * h];
        let mut scratch = BandScratch::default();
        r.render_band(&frame, 0, &mut out, &mut scratch);
        let n_sub = scratch.ids.len() / (w * h);
        let background = (0..w * h)
            .filter(|&i| {
                let id = scratch.ids[i * n_sub];
                id == NO_HIT
                    || frame.surfaces[frame.prims[id as usize].surface].kind
                        == SurfaceKind::Platform
            })
            .count() as f64
            / (w * h) as f64;
        // Photo-electrons per 8-bit grey level of the default sensor.
        let spec = crate::photometric::build_camera_spec(w, h, cache.intrinsics(), &p_cfg);
        let per_level = 4095.0 / 255.0 / spec.gain_dn_per_e.value;
        let full = spec.full_well_e.value;
        let levels: Vec<f64> = lattice
            .iter()
            .zip(&exact)
            .map(|(a, b)| (a - b).abs() / per_level)
            .collect();
        // Edge pixels: the exact image as the sensor clips it, central differences.
        let grey = |i: usize| exact[i].min(full) / per_level;
        let mut strong = vec![false; w * h];
        for y in 1..h - 1 {
            for x in 1..w - 1 {
                let i = y * w + x;
                let gx = 0.5 * (grey(i + 1) - grey(i - 1));
                let gy = 0.5 * (grey(i + w) - grey(i - w));
                strong[i] = gx.hypot(gy) >= 6.0;
            }
        }
        let near_edge = |i: usize| {
            let (x, y) = (i % w, i / w);
            (y.saturating_sub(2)..(y + 3).min(h))
                .any(|yy| (x.saturating_sub(2)..(x + 3).min(w)).any(|xx| strong[yy * w + xx]))
        };
        let edge: Vec<f64> = (0..w * h)
            .filter(|&i| near_edge(i))
            .map(|i| levels[i])
            .collect();
        let mean = levels.iter().sum::<f64>() / levels.len() as f64;
        let max = levels.iter().copied().fold(0.0, f64::max);
        let over = levels.iter().filter(|&&l| l > 1.0).count();
        let edge_max = edge.iter().copied().fold(0.0, f64::max);
        let edge_mean = edge.iter().sum::<f64>() / edge.len().max(1) as f64;
        let peak = exact.iter().copied().fold(0.0, f64::max) / per_level;
        // Relative error where the exact image is brighter than 10 grey levels.
        let rel = levels
            .iter()
            .zip(&exact)
            .filter(|&(_, &e)| e >= 10.0 * per_level)
            .map(|(l, &e)| l * per_level / e)
            .fold(0.0, f64::max);
        println!(
            "{}: background {:.1} % of pixels; lattice vs exact after the PSF, unclipped: \
             mean {mean:.4} levels, max {max:.2}, {over} pixels off by more than a level; \
             {} edge pixels: mean {edge_mean:.4}, max {edge_max:.2}; brightest pixel \
             {peak:.0} levels; largest relative error above 10 levels {:.2} %",
            case.name,
            100.0 * background,
            edge.len(),
            100.0 * rel,
        );
        assert!(mean < case.mean, "{}: mean {mean}", case.name);
        assert!(max < case.max, "{}: max {max}", case.name);
        assert!(
            over <= case.over,
            "{}: {over} pixels off by more than a level",
            case.name
        );
        assert!(!edge.is_empty(), "{}: no edge pixels", case.name);
        assert!(
            edge_max < case.edge_max,
            "{}: edge max {edge_max}",
            case.name
        );
        assert!(rel < case.rel, "{}: relative {rel}", case.name);
        background
    };
    use crate::photometric::PhotometricLightRig::{CoaxialRing, OverheadPanel};
    let wc = cell();
    let cache = RayCache::build(&g7_camera(), [640, 480]).unwrap();
    let (model, pose, cam) = housing_view(&wc);
    let scene = housing_scene(&model, pose, true);
    // Bounds about 1.5 times the errors measured on 2026-12-10 (in brackets).
    for case in [
        Case {
            name: "housing, panel, 2 ms",
            exposure_ms: 2.0,
            rig: OverheadPanel,
            mean: 0.01,    // 0.0061
            max: 2.5,      // 1.57
            over: 120,     // 72
            edge_max: 2.0, // 1.26
            rel: 0.045,    // 3.0 %
        },
        Case {
            name: "housing, panel, 0.4 ms",
            exposure_ms: 0.4,
            rig: OverheadPanel,
            mean: 0.004,   // 0.0021
            max: 1.0,      // 0.63
            over: 5,       // 0
            edge_max: 0.8, // 0.47
            rel: 0.04,     // 2.5 %
        },
        // The coaxial highlights reach about 40,000 levels (160 times full well), so the
        // absolute errors are large where the sensor clips; the relative bound is the test.
        Case {
            name: "housing, coaxial ring, 0.4 ms",
            exposure_ms: 0.4,
            rig: CoaxialRing,
            mean: 0.06,     // 0.0362
            max: 1000.0,    // 647
            over: 1200,     // 801
            edge_max: 40.0, // 24.7
            rel: 0.04,      // 2.7 %
        },
    ] {
        check(&case, &cache, wc.render_context(), &cam, &scene);
    }
    let view = arm_view();
    let background = check(
        &Case {
            name: "overhead, panel, 2 ms",
            exposure_ms: 2.0,
            rig: OverheadPanel,
            mean: 0.004,   // 0.0020
            max: 1.5,      // 0.98
            over: 5,       // 0
            edge_max: 1.5, // 0.98
            rel: 0.03,     // 1.8 %
        },
        &view.cache,
        view.wc.render_context(),
        &view.cam,
        &view.scene(false, true),
    );
    assert!(background > 0.8, "background share {background}");
}

/// Mean photo-electrons over a pixel box of an exactly shaded photometric frame.
fn box_mean(img: &[f64], w: usize, (x, y): (usize, usize), r: usize) -> f64 {
    let mut sum = 0.0;
    for yy in y - r..=y + r {
        for xx in x - r..=x + r {
            sum += img[yy * w + xx];
        }
    }
    sum / ((2 * r + 1) * (2 * r + 1)) as f64
}

/// Photo-electrons of an exactly shaded photometric frame, without readout.
fn photo_electrons(
    wc: &Workcell,
    cache: &RayCache,
    cam: &Isometry3<f64>,
    scene: &MeshScene<'_>,
) -> Vec<f64> {
    let cfg = photometric_cfg(false);
    let mut r = Renderer::new(cache, &cfg);
    r.photo_exact = true;
    let frame = r.build_frame(wc.render_context(), cam, scene);
    r.render_frame(&frame)
}

/// The housing's body and bosses shadow its own flange: object pixels there are darker
/// with shadows on than off, while the top of the cap, open to the whole panel, is not.
#[test]
fn photometric_self_shadow_darkens_occluded_geometry() {
    let wc = cell();
    let cache = RayCache::build(&g7_camera(), [640, 480]).unwrap();
    let (model, pose, cam) = housing_view(&wc);
    // Without the platform and table in the comparison: object pixels only.
    let scene = |shadows| MeshScene {
        objects: vec![MeshInstance::new(&model, pose)],
        platforms: Vec::new(),
        shadows,
        robot: RobotOccluders::default(),
    };
    let bare = photo_electrons(
        &wc,
        &cache,
        &cam,
        &MeshScene {
            objects: Vec::new(),
            ..scene(true)
        },
    );
    let lit = photo_electrons(&wc, &cache, &cam, &scene(false));
    let shadowed = photo_electrons(&wc, &cache, &cam, &scene(true));
    let on_object = |i: usize| (lit[i] - bare[i]).abs() > 1e-9 * bare[i].max(1.0);
    let darker = (0..lit.len())
        .filter(|&i| on_object(i) && shadowed[i] < 0.9 * lit[i])
        .count();
    assert!(
        darker > 200,
        "only {darker} object pixels darkened by self-shadowing"
    );
    assert!(
        shadowed
            .iter()
            .zip(&lit)
            .all(|(s, l)| *s <= *l + 1e-6 * l.max(1.0))
    );
    // The top of the cap, at the image centre, is lit by the whole panel either way.
    let w = cache.width();
    let c = (w / 2, cache.height() / 2);
    let (a, b) = (box_mean(&lit, w, c, 2), box_mean(&shadowed, w, c, 2));
    assert!((a - b).abs() <= 0.02 * a, "{a} vs {b}");
}

/// Peak-to-valley ripple of the brightest highlight within `radius` pixels of the image
/// centre: along the row and the column through its peak, over the run of pixels above a
/// quarter of the peak, `1 − mean(valleys) / mean(peaks)` of the profile's local extrema
/// (0 for a single smooth peak). Also returns the peak and the summed electrons of the
/// highlight's 121 × 121 window.
fn highlight_ripple(img: &[f64], w: usize, h: usize, radius: usize) -> (f64, f64, f64) {
    let (cx, cy) = (w / 2, h / 2);
    let mut best = (0, 0, f64::NEG_INFINITY);
    for y in cy - radius..cy + radius {
        for x in cx - radius..cx + radius {
            if img[y * w + x] > best.2 {
                best = (x, y, img[y * w + x]);
            }
        }
    }
    let (px, py, peak) = best;
    let ripple_of = |profile: &[f64], at: usize| -> (Vec<f64>, Vec<f64>) {
        let floor = 0.25 * peak;
        let (mut lo, mut hi) = (at, at);
        while lo > 0 && profile[lo - 1] > floor {
            lo -= 1;
        }
        while hi + 1 < profile.len() && profile[hi + 1] > floor {
            hi += 1;
        }
        let (mut peaks, mut valleys) = (Vec::new(), Vec::new());
        for i in lo + 1..hi {
            let (a, b, c) = (profile[i - 1], profile[i], profile[i + 1]);
            if b > a && b >= c {
                peaks.push(b);
            } else if b < a && b <= c {
                valleys.push(b);
            }
        }
        (peaks, valleys)
    };
    let row: Vec<f64> = (0..w).map(|x| img[py * w + x]).collect();
    let col: Vec<f64> = (0..h).map(|y| img[y * w + px]).collect();
    let (mut peaks, mut valleys) = ripple_of(&row, px);
    let (p2, v2) = ripple_of(&col, py);
    peaks.extend(p2);
    valleys.extend(v2);
    let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
    let ripple = if valleys.is_empty() {
        0.0
    } else {
        1.0 - mean(&valleys) / mean(&peaks)
    };
    let mut sum = 0.0;
    for y in py.saturating_sub(60)..(py + 61).min(h) {
        for x in px.saturating_sub(60)..(px + 61).min(w) {
            sum += img[y * w + x];
        }
    }
    (ripple, peak, sum)
}

/// The highlight of the panel on the housing's dome, and on the dome fixture, is one
/// smooth spot, not the grid of the panel's 4 × 4 samples.
#[test]
fn photometric_dome_highlight_has_no_sample_grid() {
    let wc = cell();
    let cache = RayCache::build(&g7_camera(), [640, 480]).unwrap();
    let (model, pose, cam) = housing_view(&wc);
    let e = photo_electrons(&wc, &cache, &cam, &housing_scene(&model, pose, true));
    let (ripple, peak, sum) = highlight_ripple(&e, 640, 480, 80);
    println!(
        "housing dome highlight: ripple {ripple:.3}, peak {peak:.0} e-, window sum {sum:.4e} e-"
    );
    // The dome fixture, as machined aluminium too.
    let model = ObjectModel::builtin(WorkpieceAssetId::DomeFixture);
    let pose = object_pose(&wc, 10.0, 20.0);
    let cam = camera_over(&(pose * model.center_obj_m()), 0.30);
    let e = photo_electrons(&wc, &cache, &cam, &scene_for(model, pose, true));
    let (r2, peak2, sum2) = highlight_ripple(&e, 640, 480, 120);
    println!(
        "dome fixture highlight: ripple {r2:.3}, peak {peak2:.0} e-, window sum {sum2:.4e} e-"
    );
    // Equal-area sample disks left 22 % and 23 %.
    assert!(ripple < 0.05, "housing dome ripple {ripple}");
    assert!(r2 < 0.05, "dome fixture ripple {r2}");
}

/// The object casts a shadow on the table beside it: the table next to the object is
/// darker with shadows on, the table far from it is not.
#[test]
fn photometric_object_casts_shadow_on_table() {
    let wc = cell();
    let cache = RayCache::build(&g7_camera(), [640, 480]).unwrap();
    let model = ObjectModel::builtin(WorkpieceAssetId::TurnedHousing).clone();
    let pose = object_pose(&wc, 0.0, 0.0);
    let cam = camera_over(&(pose * model.center_obj_m()), 0.6);
    let scene = |shadows| MeshScene {
        objects: vec![MeshInstance::new(&model, pose)],
        platforms: Vec::new(),
        shadows,
        robot: RobotOccluders::default(),
    };
    let bare = photo_electrons(
        &wc,
        &cache,
        &cam,
        &MeshScene {
            objects: Vec::new(),
            ..scene(true)
        },
    );
    let lit = photo_electrons(&wc, &cache, &cam, &scene(false));
    let shadowed = photo_electrons(&wc, &cache, &cam, &scene(true));
    // Table pixels: those the object does not cover.
    let on_table = |i: usize| (lit[i] - bare[i]).abs() <= 1e-9 * bare[i].max(1.0);
    let darker_table = (0..lit.len())
        .filter(|&i| on_table(i) && shadowed[i] < 0.9 * lit[i])
        .count();
    assert!(darker_table > 500, "{darker_table} shadowed table pixels");
    let w = cache.width();
    // A table corner of the frame, far from the object, is unchanged.
    let corner = (20, 20);
    let (a, b) = (
        box_mean(&lit, w, corner, 2),
        box_mean(&shadowed, w, corner, 2),
    );
    assert!((a - b).abs() <= 0.01 * a, "{a} vs {b}");
}

/// No material the photometric mesh renderer builds reflects more light than it receives:
/// diffuse plus specular directional albedo (upstream
/// [`calib_light_physics::material::TargetMaterial::directional_albedo`], white state,
/// 525 nm) at most 1 (plus the upstream quadrature tolerance 2e-3) for views from 0° to
/// 85° in 5° steps, for a point source and a 0.25 rad emitter. Checked: every surface of
/// every built-in workpiece with each object material preset and with the model's own
/// materials, the platforms, the robot links and the held plate, and every material preset
/// as it is (the table and the floor). The metal presets the planar renderer still uses
/// (`planar_legacy_material`, backlog `F38`) fail the same check (negative control).
#[test]
fn photometric_mesh_materials_conserve_energy() {
    use crate::photometric::PhotometricMaterialPreset as M;
    use calib_light_physics::material::TargetMaterial;
    let presets = [
        M::BrushedSteel,
        M::MachinedAluminum,
        M::AnodizedDark,
        M::CeramicMatte,
        M::GlossyGlass,
    ];
    let wc = cell();
    let cache = RayCache::build(&g7_camera(), [64, 48]).unwrap();
    let view = arm_view();
    let mut materials = std::collections::BTreeMap::new();
    for object_material in std::iter::once(None).chain(presets.map(Some)) {
        let pcfg = PhotometricConfig {
            object_material,
            ..PhotometricConfig::default()
        };
        let mut add_scene = |cache: &RayCache,
                             ctx: &CellRenderContext,
                             cam: &Isometry3<f64>,
                             scene: &MeshScene<'_>| {
            let r = Renderer::new(cache, &noise_free());
            let frame = r.build_frame(ctx, cam, scene);
            for s in &frame.surfaces {
                let m = photometric::surface_material(s, &pcfg);
                materials.insert(format!("{m:?}"), m);
            }
        };
        for id in WorkpieceAssetId::ALL {
            let model = ObjectModel::builtin(id);
            let pose = object_pose(&wc, 10.0, 20.0);
            let cam = camera_over(&(pose * model.center_obj_m()), 0.30);
            add_scene(
                &cache,
                wc.render_context(),
                &cam,
                &scene_for(model, pose, true),
            );
        }
        add_scene(
            &view.cache,
            view.wc.render_context(),
            &view.cam,
            &view.scene(true, true),
        );
    }
    for preset in presets {
        let m = preset.to_target_material();
        materials.insert(format!("{m:?}"), m);
    }
    assert!(materials.len() > 12, "{} materials", materials.len());
    let worst = |m: &TargetMaterial| {
        (0..=17)
            .flat_map(|i| [(5.0 * f64::from(i), 0.0), (5.0 * f64::from(i), 0.25)])
            .map(|(deg, half_angle)| {
                let a = m.directional_albedo(1.0, f64::to_radians(deg), 525.0, half_angle);
                (a.total(), deg)
            })
            .fold(
                (f64::NEG_INFINITY, 0.0),
                |a, b| if b.0 > a.0 { b } else { a },
            )
    };
    for m in materials.values() {
        let (a, deg) = worst(m);
        let at0 = m.directional_albedo(1.0, 0.0, 525.0, 0.0).total();
        println!(
            "{:<40} albedo at 0°: {at0:.3}; worst {a:.3} at {deg}°",
            m.name
        );
        assert!(a <= 1.0 + 2e-3, "{} at {deg}°: albedo {a:.4}", m.name);
    }
    // Negative control: the planar renderer's metals (backlog `F38`).
    for preset in [M::BrushedSteel, M::MachinedAluminum] {
        let a = preset
            .planar_legacy_material()
            .directional_albedo(1.0, 0.0, 525.0, 0.0)
            .total();
        println!("planar {preset:?}: albedo at 0°: {a:.3}");
        assert!(a > 1.04, "planar {preset:?}: {a}");
    }
}

/// With more panel samples than shadow lights (8 × 8 = 64 > 32: every other sample is a
/// shadow light), every panel source still takes the shadow of its nearest shadow light:
/// none shines through the housing's shadow on the table.
#[test]
fn photometric_shadows_hold_with_more_samples_than_shadow_lights() {
    let wc = cell();
    let base = wc.render_context();
    let mut appearance = wc.appearance().clone();
    appearance.light.samples = [8, 8];
    let ctx = CellRenderContext::new(
        *base.world_se3_table(),
        base.table_size_m(),
        crate::workcell::FLOOR_Z_WORLD_M,
        appearance,
    );
    let cache = RayCache::build(&g7_camera(), [640, 480]).unwrap();
    let model = ObjectModel::builtin(WorkpieceAssetId::TurnedHousing).clone();
    let pose = object_pose(&wc, 0.0, 0.0);
    let cam = camera_over(&(pose * model.center_obj_m()), 0.6);
    let cfg = photometric_cfg(false);
    // The light the housing's shadow takes from the table: the same with 64 samples as
    // with 16 (with half the samples shining through, it would halve).
    let deficit = |ctx: &CellRenderContext| {
        let render = |objects: Vec<MeshInstance<'_>>, shadows: bool| {
            let mut r = Renderer::new(&cache, &cfg);
            r.photo_exact = true;
            let scene = MeshScene {
                objects,
                shadows,
                ..MeshScene::default()
            };
            let frame = r.build_frame(ctx, &cam, &scene);
            r.render_frame(&frame)
        };
        let one = || vec![MeshInstance::new(&model, pose)];
        let bare = render(Vec::new(), true);
        let (lit, shadowed) = (render(one(), false), render(one(), true));
        (0..lit.len())
            .filter(|&i| (lit[i] - bare[i]).abs() <= 1e-9 * bare[i].max(1.0))
            .map(|i| lit[i] - shadowed[i])
            .sum::<f64>()
    };
    let (d16, d64) = (deficit(base), deficit(&ctx));
    println!("table shadow deficit: 16 samples {d16:.4e} e-, 64 samples {d64:.4e} e-");
    assert!(
        (d64 / d16 - 1.0).abs() < 0.15,
        "shadow deficit: 64 samples {d64}, 16 samples {d16}"
    );
    // Every panel source has a shadow light, within one sample spacing of it.
    let lights = shadow_lights(&ctx);
    assert_eq!(lights.len(), 32);
    let table_se3_world = ctx.world_se3_table().inverse();
    let sources: Vec<_> = crate::photometric::resolve_photometric_sources(
        &ctx,
        &cam,
        cfg.photometric.as_ref().unwrap(),
    )
    .into_iter()
    .map(|mut s| {
        let p = table_se3_world * Point3::from(s.position_world_m);
        s.position_world_m = [p.x, p.y, p.z];
        s
    })
    .collect();
    assert_eq!(sources.len(), 64);
    let map = photometric::panel_source_lights(&sources, &lights);
    for (s, l) in sources.iter().zip(&map) {
        let l = l.expect("every panel source has a shadow light");
        let d = (lights[l] - Point3::from(s.position_world_m)).norm();
        assert!(d <= 0.101, "source {} is {d} m from its shadow light", s.id);
    }
}

/// Shot noise: the grey-level variance of a uniform patch grows with its signal as the
/// EMVA 1288 model predicts (`s² (μ_e + σ_r²) + 1/12`).
#[test]
fn photometric_readout_noise_follows_shot_noise() {
    let cfg = PhotometricConfig {
        enable_dof: false,
        ..PhotometricConfig::default()
    };
    let cache = RayCache::build(&g7_camera(), [64, 64]).unwrap();
    let spec = crate::photometric::build_camera_spec(64, 64, cache.intrinsics(), &cfg);
    let info = photometric::FrameInfo {
        focus_depth_m: None,
    };
    let s = 255.0 / 4095.0 * spec.gain_dn_per_e.value;
    let mut last = 0.0;
    for mu_e in [8_000.0, 16_000.0, 28_000.0] {
        let electrons = vec![mu_e; 64 * 64];
        let mut rng = DeterministicRng::new(11);
        let img = photometric::read_out(&cache, &cfg, &electrons, &info, 1, &mut rng);
        let v: Vec<f64> = img.data().iter().map(|&g| f64::from(g)).collect();
        let m = v.iter().sum::<f64>() / v.len() as f64;
        let var = v.iter().map(|g| (g - m).powi(2)).sum::<f64>() / (v.len() - 1) as f64;
        let expected = s * s * (mu_e + spec.read_noise_e.value.powi(2)) + 1.0 / 12.0;
        assert!(
            (var - expected).abs() < 0.15 * expected,
            "μ {mu_e}: variance {var}, expected {expected}"
        );
        assert!(var > last);
        last = var;
    }
}

/// A photometric frame depends only on its seed: equal for equal seeds at any thread
/// count, different for different seeds.
#[test]
fn photometric_frames_are_deterministic_across_threads() {
    let wc = cell();
    let cache = RayCache::build(&g7_camera(), [320, 240]).unwrap();
    let (model, pose, cam) = housing_view(&wc);
    let scene = housing_scene(&model, pose, true);
    let render = |threads, seed| {
        let cfg = MeshRenderConfig {
            threads,
            ..photometric_cfg(true)
        };
        let mut rng = DeterministicRng::new(seed);
        render_mesh_scene(&cache, wc.render_context(), &cam, &scene, &cfg, &mut rng)
    };
    let one = render(1, 5);
    for threads in [2, 3, 8] {
        assert!(render(threads, 5) == one, "threads {threads}");
    }
    assert!(render(1, 6) != one);
}

/// In the photometric model the arm and plate are lit surfaces that cast shadows on the
/// workpieces and the table, and receive the workpieces' shadows.
#[test]
fn photometric_arm_is_lit_and_casts_shadows() {
    let view = arm_view();
    let cfg = photometric_cfg(false);
    let render = |arm: bool| {
        let mut r = Renderer::new(&view.cache, &cfg);
        r.photo_exact = true;
        let frame = r.build_frame(view.wc.render_context(), &view.cam, &view.scene(arm, true));
        let robot = frame.robot_prims.clone();
        let mut out = vec![0.0; 640 * 480];
        let mut scratch = BandScratch::default();
        r.render_band(&frame, 0, &mut out, &mut scratch);
        (out, scratch.ids, robot)
    };
    let (off, off_ids, _) = render(false);
    let (on, on_ids, robot) = render(true);
    let is_robot = |id: u32| robot.contains(&(id as usize));
    let robot_px: Vec<usize> = (0..off.len())
        .filter(|&i| all_owned(&on_ids, i, is_robot))
        .collect();
    assert!(robot_px.len() > 2_000, "{}", robot_px.len());
    let lit = robot_px.iter().filter(|&&i| on[i] > 100.0).count();
    assert!(
        lit * 2 > robot_px.len(),
        "{lit} of {} arm pixels lit",
        robot_px.len()
    );
    // Pixels that see the same surface either way but are darker with the arm: its shadow.
    let shadowed = (0..off.len())
        .filter(|&i| {
            sole_owner(&off_ids, i).is_some()
                && sole_owner(&off_ids, i) == sole_owner(&on_ids, i)
                && on[i] < 0.9 * off[i]
        })
        .count();
    assert!(shadowed > 1_000, "{shadowed} pixels in the arm's shadow");
    // The arm only removes light, up to the resampling of the workpieces' penumbrae on the
    // table: the shadow mask's 2 mm texel grid follows the casters' extent, which the arm
    // enlarges (at most 6 % here, at penumbra edges).
    assert!(
        (0..off.len())
            .filter(|&i| {
                sole_owner(&off_ids, i).is_some()
                    && sole_owner(&off_ids, i) == sole_owner(&on_ids, i)
            })
            .all(|i| on[i] <= off[i] * 1.1),
        "the arm only removes light"
    );
}
