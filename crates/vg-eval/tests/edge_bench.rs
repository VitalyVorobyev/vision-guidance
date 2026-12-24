//! Development bench of the measured edge: writes one line per image to `$EDGE_BENCH_OUT`.

use std::fmt::Write as _;
use std::ops::RangeInclusive;

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use vg_core::{CalibrationBridge, DeterministicRng, wrap_angle_rad};
use vg_eval::{ScenarioConfig, ScenarioId, scenario_workcell};
use vg_perception::{LocalTrackerConfig, track_local_edge};
use vg_sim::{Cell, PlanarShape, RayCache, SceneShapeSpec, Workcell, render_planar_image};
use vision_metrology::metric::{Plane3, pixel_to_plane};
use vision_metrology::{Image, Point2f, curve::Curve};

const HEIGHT_M: f64 = 0.35;

#[derive(Clone, Copy, Debug)]
enum Case {
    Clean,
    /// No edge to be seen along this stretch (mm from the reported point).
    Hidden(f64, f64),
    /// The edge is moved outwards by the third value along the stretch.
    False(f64, f64, f64),
    /// The reported point is 2 mm from the border of the image.
    Border,
}

struct Bench {
    cfg: ScenarioConfig,
    cell: Workcell,
    rays: RayCache,
    scene: SceneShapeSpec,
    world_se3_part: Isometry3<f64>,
    /// Outline in the direction that the runner scores, every 0.05 mm or so, with arc length.
    outline: Vec<[f64; 2]>,
    s: Vec<f64>,
}

impl Bench {
    fn new(shape: PlanarShape) -> Self {
        let cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
        let cell = scenario_workcell(Cell::built_in(), &cfg).expect("a cell");
        let set = cell.assumed_calibration().inner();
        let rays = RayCache::build(&set.eye_in_hand.params, set.eye_in_hand.resolution);
        let world_se3_part = set.world_se3_table * cfg.initial_object_pose.to_isometry();
        let mut outline = shape.sample_true_boundary_mm(8000);
        let (_, _, t) = shape.nearest_boundary_and_tangent_mm(outline[10]);
        let d = [
            outline[20][0] - outline[0][0],
            outline[20][1] - outline[0][1],
        ];
        if d[0] * t[0] + d[1] * t[1] < 0.0 {
            outline.reverse();
        }
        let mut s = vec![0.0];
        for w in outline.windows(2) {
            let l = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
            s.push(s[s.len() - 1] + l);
        }
        Self {
            rays: rays.expect("rays"),
            scene: SceneShapeSpec::single(shape),
            world_se3_part,
            outline,
            s,
            cell,
            cfg,
        }
    }

    fn length(&self) -> f64 {
        self.s[self.s.len() - 1]
    }

    fn point(&self, s: f64) -> [f64; 2] {
        let s = s.rem_euclid(self.length());
        self.outline[self.s.partition_point(|x| *x < s).min(self.s.len() - 1)]
    }

    fn on_table(&self, p: [f64; 2]) -> Point2f {
        let p =
            self.cfg.initial_object_pose.to_isometry() * Point3::new(p[0] / 1e3, p[1] / 1e3, 0.0);
        Point2f::new((p.x * 1e3) as f32, (p.y * 1e3) as f32)
    }

    /// The outline every 3 mm. The rough one is moved sideways by up to 1 mm, and by 4 mm at one
    /// point within 8 mm of `at`.
    fn prior(&self, at: f64, rough: Option<u64>) -> Curve {
        let mut rng = DeterministicRng::new(rough.unwrap_or(0));
        let n = (self.length() / 3.0).round();
        let far = ((at + rng.uniform_range(-8.0, 8.0)).rem_euclid(self.length()) / self.length()
            * n)
            .round()
            % n;
        let points = (0..n as usize).map(|k| {
            let mut p = self.point(k as f64 / n * self.length());
            if rough.is_some() {
                let mut by = rng.uniform_range(-1.0, 1.0);
                if k == far as usize {
                    by = 4.0_f64.copysign(by);
                }
                let (_, _, t) = self.scene.primary.nearest_boundary_and_tangent_mm(p);
                p = [p[0] - by * t[1], p[1] + by * t[0]];
            }
            self.on_table(p)
        });
        if rough.is_none() {
            return Curve::closed(
                self.outline
                    .iter()
                    .step_by(10)
                    .map(|p| self.on_table(*p))
                    .collect::<Vec<_>>(),
            )
            .expect("an outline");
        }
        Curve::closed(points.collect::<Vec<_>>()).expect("an outline")
    }

    fn camera(&self, at: f64, turn_deg: f64, seed: u64, case: Case) -> Isometry3<f64> {
        let (edge, _, t) = self
            .scene
            .primary
            .nearest_boundary_and_tangent_mm(self.point(at));
        let t = self.world_se3_part * Vector3::new(t[0], t[1], 0.0);
        // The edge lies anywhere within a pixel (0.67 mm), not always at the middle of one.
        let mut rng = DeterministicRng::new(7000 + seed + 100 * (at * 10.0) as u64);
        let mut within_a_pixel = || rng.uniform_range(-0.34e-3, 0.34e-3);
        let (dx, dy) = (within_a_pixel(), within_a_pixel());
        let along = if matches!(case, Case::Border) {
            -0.1055
        } else {
            0.0
        };
        Isometry3::from_parts(
            Translation3::from(
                (self.world_se3_part * Point3::new(edge[0] / 1e3, edge[1] / 1e3, 0.0)).coords,
            ),
            UnitQuaternion::from_axis_angle(
                &Vector3::z_axis(),
                t.y.atan2(t.x) + turn_deg.to_radians(),
            ) * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        ) * Translation3::new(along + dx, dy, -HEIGHT_M)
    }

    fn image(&self, at: f64, camera: &Isometry3<f64>, seed: u64, case: Case) -> Image<u8> {
        let mut image = render_planar_image(
            &self.rays,
            self.cell.render_context(),
            camera,
            &self.world_se3_part,
            &self.scene,
            &self.cfg.render,
            &mut DeterministicRng::new(5000 + seed),
        );
        let (Case::Hidden(from, to) | Case::False(from, to, _)) = case else {
            return image;
        };
        let part = &self.scene.primary;
        let set = self.cell.assumed_calibration().inner();
        let cam = CalibrationBridge::to_vm_camera(&set.eye_in_hand.params).expect("a camera");
        let pose = CalibrationBridge::world_poses_to_vm_pose3(camera, &self.world_se3_part);
        let (edge, _, t) = part.nearest_boundary_and_tangent_mm(self.point(at));
        let (w, h) = (image.width(), image.height());
        let mut place = Vec::with_capacity(w * h);
        let (mut inside, mut outside) = ((0.0, 0.0), (0.0, 0.0));
        for v in 0..h {
            for u in 0..w {
                let p =
                    pixel_to_plane(&cam, &pose, &Plane3::xy(), Point2f::new(u as f32, v as f32))
                        .expect("on the plane");
                let (b, d, _) =
                    part.nearest_boundary_and_tangent_mm([f64::from(p.x), f64::from(p.y)]);
                let value = f64::from(image.data()[v * w + u]);
                let sum = if (-6.0..-3.0).contains(&d) {
                    &mut inside
                } else {
                    &mut outside
                };
                if (3.0..6.0).contains(&d.abs()) {
                    *sum = (sum.0 + value, sum.1 + 1.0);
                }
                place.push(((b[0] - edge[0]) * t[0] + (b[1] - edge[1]) * t[1], d));
            }
        }
        let (inside, outside) = (inside.0 / inside.1, outside.0 / outside.1);
        let mut rng = DeterministicRng::new(9000 + seed);
        for (px, (along, d)) in image.data_mut().iter_mut().zip(place) {
            if along < from || along > to {
                continue;
            }
            let value = match case {
                Case::Hidden(..) if d.abs() < 16.0 => {
                    inside + (outside - inside) * (d + 16.0) / 32.0
                }
                Case::False(.., by) if d > -2.0 && d < by + 2.0 => {
                    let covered = ((by - d) / 0.673 + 0.5).clamp(0.0, 1.0);
                    covered * inside + (1.0 - covered) * outside
                }
                _ => continue,
            };
            *px = (value + rng.uniform_range(-3.4, 3.4)).round() as u8;
        }
        image
    }

    /// The points found in the image and the point nearest to `near` on the tracked curve, on the
    /// part (mm), with the true direction there.
    fn dump(
        &self,
        camera: &Isometry3<f64>,
        overlay: &vg_core::OverlaySnapshot2D,
        near: [f64; 2],
        key: &str,
        out: &mut String,
    ) {
        let Some(curve) = overlay.polylines.iter().find(|l| l.label == "tracked_edge") else {
            return;
        };
        let set = self.cell.assumed_calibration().inner();
        let cam = CalibrationBridge::to_vm_camera(&set.eye_in_hand.params).expect("a camera");
        let pose = CalibrationBridge::world_poses_to_vm_pose3(camera, &self.world_se3_part);
        let on_part = |u: f32, v: f32| {
            let p = pixel_to_plane(&cam, &pose, &Plane3::xy(), Point2f::new(u, v))
                .expect("on the plane");
            nalgebra::Vector2::new(f64::from(p.x), f64::from(p.y))
        };
        let curve: Vec<_> = curve.points.iter().map(|p| on_part(p[0], p[1])).collect();
        let near = nalgebra::Vector2::new(near[0], near[1]);
        let at = curve
            .windows(2)
            .map(|w| {
                let d = w[1] - w[0];
                w[0] + d * ((near - w[0]).dot(&d) / d.norm_squared()).clamp(0.0, 1.0)
            })
            .min_by(|a, b| (a - near).norm().total_cmp(&(b - near).norm()))
            .expect("a curve");
        let t = self
            .scene
            .primary
            .nearest_boundary_and_tangent_mm([at.x, at.y])
            .2;
        write!(
            out,
            "{key};{:.5};{:.5};{:.5};{:.5};{:.7}",
            near.x,
            near.y,
            at.x,
            at.y,
            t[1].atan2(t[0])
        )
        .expect("text");
        for p in overlay.points.iter().filter(|p| p.valid) {
            let q = on_part(p.u, p.v);
            write!(out, ";{:.5},{:.5}", q.x, q.y).expect("text");
        }
        writeln!(out).expect("text");
    }

    /// The image without noise, as brightness values: `fine` x `fine` samples per pixel, spread
    /// over its area; one sample is the centre of the pixel, as in the runs.
    fn brightness(
        &self,
        camera: &Isometry3<f64>,
        rays: &RayCache,
        fine: usize,
        blur_mm: f64,
    ) -> Vec<f64> {
        let mut cfg = self.cfg.render.clone();
        cfg.noise_std_dn = 0.0;
        cfg.edge_sigma_mm = blur_mm;
        let image = render_planar_image(
            rays,
            self.cell.render_context(),
            camera,
            &self.world_se3_part,
            &self.scene,
            &cfg,
            &mut DeterministicRng::new(1),
        );
        let (w, h) = (image.width() / fine, image.height() / fine);
        let mut sum = vec![0.0; w * h];
        for (k, value) in image.data().iter().enumerate() {
            let (u, v) = (k % image.width() / fine, k / image.width() / fine);
            sum[v * w + u] += f64::from(*value) / (fine * fine) as f64;
        }
        sum
    }

    fn row(
        &self,
        at: f64,
        turn: f64,
        seed: u64,
        case: Case,
        out: &mut String,
        points: &mut String,
        name: &str,
    ) {
        let camera = self.camera(at, turn, seed, case);
        let image = self.image(at, &camera, seed, case);
        self.measure(&image, &camera, at, turn, seed, case, out, points, name);
    }

    #[allow(clippy::too_many_arguments)]
    fn measure(
        &self,
        image: &Image<u8>,
        camera: &Isometry3<f64>,
        at: f64,
        turn: f64,
        seed: u64,
        case: Case,
        out: &mut String,
        points: &mut String,
        name: &str,
    ) {
        let part = &self.scene.primary;
        let edge = part.nearest_boundary_and_tangent_mm(self.point(at)).0;
        let near = self.world_se3_part * Point3::new(edge[0] / 1e3, edge[1] / 1e3, 0.0);
        for rough in [None, Some(seed + 100 * (at * 10.0) as u64)] {
            let prior = self.prior(at, rough);
            let start = f64::from(prior.nearest(self.on_table(edge), 3.0).expect("near").s);
            let found = track_local_edge(
                image,
                self.cell.assumed_calibration(),
                camera,
                &prior,
                start + 0.37 * seed as f64,
                Some(&near),
                &LocalTrackerConfig::default(),
            )
            .expect("an answer");
            write!(
                out,
                "{name},{at:.2},{turn},{seed},{},{case:?},",
                u8::from(rough.is_some())
            )
            .expect("text");
            self.dump(
                camera,
                &found.overlay,
                edge,
                &format!(
                    "{name};{at:.2};{turn};{seed};{};{case:?}",
                    u8::from(rough.is_some())
                ),
                points,
            );
            if let Some(o) = found.observation {
                let p = self.world_se3_part.inverse() * Point3::from(o.edge_point_world_m);
                let p = [p.x * 1e3, p.y * 1e3];
                let (_, off, t) = part.nearest_boundary_and_tangent_mm(p);
                let t = self.world_se3_part * Vector3::new(t[0], t[1], 0.0);
                let [x, y] = o.tangent_world;
                let e = wrap_angle_rad(y.atan2(x) - t.y.atan2(t.x)).to_degrees();
                let c = o.covariance.expect("a covariance");
                writeln!(
                    out,
                    "{e:.4},{:.4},{off:.4},{:.4},{:.5}",
                    c.var_yaw_deg2.sqrt(),
                    c.var_lat_mm2.sqrt(),
                    o.curvature_inv_mm
                )
                .expect("text");
            } else {
                writeln!(out, "nan,nan,nan,nan,nan").expect("text");
            }
        }
    }
}

fn steps(range: RangeInclusive<usize>) -> Vec<u64> {
    range.map(|k| k as u64).collect()
}

#[test]
#[ignore = "development bench"]
fn bench() {
    let dir = std::env::var("EDGE_BENCH_OUT").expect("EDGE_BENCH_OUT");
    let plate = PlanarShape::Plate {
        width_mm: 112.0,
        height_mm: 72.0,
        corner_radius_mm: 28.0,
    };
    let parts = [
        ("kidney", PlanarShape::default_kidney()),
        ("plate", plate),
        ("bracket", PlanarShape::default_bracket()),
    ];
    let mut cases = vec![
        Case::Border,
        Case::Hidden(0.0, 11.0),
        Case::Hidden(-11.0, 0.0),
    ];
    cases.extend([2.7, 5.4, 8.1, 13.5].map(|l| Case::Hidden(-l / 2.0, l / 2.0)));
    for by in [1.0, 1.5, 2.0] {
        for l in [5.4, 8.1] {
            cases.push(Case::False(1.35, 1.35 + l, by));
            cases.push(Case::False(-1.35 - l, -1.35, by));
            cases.push(Case::False(-l / 2.0, l / 2.0, by));
        }
    }
    for (name, shape) in parts {
        let bench = Bench::new(shape.clone());
        let line: String =
            bench
                .outline
                .iter()
                .zip(&bench.s)
                .step_by(5)
                .fold(String::new(), |mut o, (p, s)| {
                    let t = shape.nearest_boundary_and_tangent_mm(*p).2;
                    writeln!(o, "{s:.4},{:.4},{:.4},{:.6}", p[0], p[1], t[1].atan2(t[0]))
                        .expect("text");
                    o
                });
        std::fs::write(format!("{dir}/{name}-outline.csv"), line).expect("a file");
        let mut jobs = Vec::new();
        for k in 0..bench.length() as usize {
            for turn in [0.0, 2.0, -2.0, 5.0, -5.0] {
                jobs.extend(
                    steps(0..=5)
                        .into_iter()
                        .map(|seed| (k as f64, turn, seed, Case::Clean)),
                );
            }
            if k % 5 == 0 {
                for case in &cases {
                    jobs.extend(
                        [(0.0, 0), (2.0, 1), (-5.0, 2)]
                            .map(|(turn, seed)| (k as f64, turn, seed, *case)),
                    );
                }
            }
        }
        let rows: Vec<(String, String)> = std::thread::scope(|scope| {
            let handles: Vec<_> = (0..5)
                .map(|n| {
                    let (jobs, bench) = (&jobs, &bench);
                    scope.spawn(move || {
                        let (mut out, mut points) = (String::new(), String::new());
                        for (at, turn, seed, case) in jobs.iter().skip(n).step_by(5) {
                            bench.row(*at, *turn, *seed, *case, &mut out, &mut points, name);
                        }
                        (out, points)
                    })
                })
                .collect();
            handles
                .into_iter()
                .map(|h| h.join().expect("a thread"))
                .collect()
        });
        let (rows, points): (Vec<_>, Vec<_>) = rows.into_iter().unzip();
        std::fs::write(format!("{dir}/{name}.csv"), rows.concat()).expect("a file");
        std::fs::write(format!("{dir}/{name}-points.txt"), points.concat()).expect("a file");
        println!("{name}: {} images", jobs.len());
    }
}

/// The same bench with other images, everything else the same: samples at the pixel centres as in
/// the runs, the area of the pixel, more blur, and no noise.
#[test]
#[ignore = "development bench"]
fn ideal_images() {
    const FINE: usize = 4;
    let dir = std::env::var("EDGE_BENCH_OUT").expect("EDGE_BENCH_OUT");
    let plate = PlanarShape::Plate {
        width_mm: 112.0,
        height_mm: 72.0,
        corner_radius_mm: 28.0,
    };
    let variants = [
        ("centre", 1, 0.24, 2.0),
        ("area", FINE, 0.24, 2.0),
        ("area-quiet", FINE, 0.24, 0.0),
        ("area-blur", FINE, 0.673, 2.0),
    ];
    for (name, shape) in [
        ("kidney", PlanarShape::default_kidney()),
        ("plate", plate),
        ("bracket", PlanarShape::default_bracket()),
    ] {
        let bench = Bench::new(shape);
        let eye = &bench.cell.assumed_calibration().inner().eye_in_hand;
        let mut params = eye.params.clone();
        let f = FINE as f64;
        params.intrinsics.fx *= f;
        params.intrinsics.fy *= f;
        params.intrinsics.cx = (params.intrinsics.cx + 0.5) * f - 0.5;
        params.intrinsics.cy = (params.intrinsics.cy + 0.5) * f - 0.5;
        let [w, h] = eye.resolution;
        let fine = RayCache::build(&params, [w * FINE as u32, h * FINE as u32]).expect("rays");
        let jobs: Vec<(f64, f64, u64)> = (0..bench.length() as usize / 4)
            .flat_map(|k| [0.0, 2.0, -2.0, 5.0, -5.0].map(|turn| (4.0 * k as f64, turn)))
            .flat_map(|(at, turn)| [0, 1].map(|seed| (at, turn, seed)))
            .collect();
        let rows: Vec<Vec<(String, String)>> = std::thread::scope(|scope| {
            let handles: Vec<_> = (0..5)
                .map(|n| {
                    let (jobs, bench, fine) = (&jobs, &bench, &fine);
                    scope.spawn(move || {
                        let mut out = vec![(String::new(), String::new()); variants.len()];
                        for &(at, turn, seed) in jobs.iter().skip(n).step_by(5) {
                            let camera = bench.camera(at, turn, seed, Case::Clean);
                            for ((_, samples, blur, noise), (rows, points)) in
                                variants.iter().zip(&mut out)
                            {
                                let rays = if *samples == 1 { &bench.rays } else { fine };
                                let mut rng = DeterministicRng::new(5000 + seed + 10 * at as u64);
                                let data = bench.brightness(&camera, rays, *samples, *blur);
                                let data = data.iter().map(|v| {
                                    (v + noise * rng.normal(0.0, 1.0)).round().clamp(0.0, 255.0)
                                        as u8
                                });
                                let image = Image::from_vec(w as usize, h as usize, data.collect())
                                    .expect("an image");
                                bench.measure(
                                    &image,
                                    &camera,
                                    at,
                                    turn,
                                    seed,
                                    Case::Clean,
                                    rows,
                                    points,
                                    name,
                                );
                            }
                        }
                        out
                    })
                })
                .collect();
            handles
                .into_iter()
                .map(|h| h.join().expect("a thread"))
                .collect()
        });
        for (k, (variant, ..)) in variants.iter().enumerate() {
            let dir = format!("{dir}/{variant}");
            std::fs::create_dir_all(&dir).expect("a folder");
            let csv: String = rows.iter().map(|r| r[k].0.as_str()).collect();
            let points: String = rows.iter().map(|r| r[k].1.as_str()).collect();
            std::fs::write(format!("{dir}/{name}.csv"), csv).expect("a file");
            std::fs::write(format!("{dir}/{name}-points.txt"), points).expect("a file");
        }
        println!("{name}: {} images of each kind", jobs.len());
    }
}
