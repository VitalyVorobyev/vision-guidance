//! Criterion benches of the G7 per-frame hot paths: one Tier B mesh render of each workpiece at
//! the G7 wrist-camera resolution (640 × 480, 2 × 2 supersampling, cast shadows), one
//! frame-to-frame edge-tracker solve, and one cold-start detection. One more render case
//! measures the robot occluders: the external overhead camera (640 × 480) over the dome, with
//! and without the robot arm and a held plate in the home pose. The photometric cases
//! (`photometric_*`) render the housing as in `g7_housing_turntable_photometric` (machined
//! aluminium, 0.4 ms, focus 0.45 m, EMVA 1288 noise) and the overhead dome scene with and
//! without the arm under the photometric model.
//!
//! Inputs are built like `tests/g7_object_tracking.rs`: the default workcell, a 640 × 480
//! eye-in-hand camera, the workpiece on its default platform 40 mm above the table.
//!
//! ```bash
//! cargo bench -p vg-eval --bench g7_hot_paths
//! ```

use criterion::{Criterion, criterion_group, criterion_main};
use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use std::hint::black_box;
use vg_core::{
    AssumedCalibration, CameraCalibration, DeterministicRng, ObjectModel, WorkpieceAssetId,
};
use vg_perception::{ObjectTrackerConfig, SupportPlaneHint, detect_object_pose, track_object_pose};
use vg_sim::{
    HeldPlateSpec, MeshInstance, MeshRenderConfig, MeshScene, OccluderSurface, PhotometricConfig,
    PhotometricMaterialPreset, PlatformSpec, RayCache, RobotOccluders, Workcell,
    default_camera_params, look_at, render_mesh_scene, robot_occluders,
};
use vision_metrology::Image;

const W: u32 = 640;
const H: u32 = 480;

struct Rig {
    wc: Workcell,
    cache: RayCache,
    calib: AssumedCalibration,
}

fn rig() -> Rig {
    let params = default_camera_params(1040.0, [W, H]);
    let wc = Workcell::nominal(vg_sim::Cell::built_in()).expect("default workcell");
    let mut assumed = wc.assumed_calibration().inner().clone();
    assumed.wrist_camera = Some(CameraCalibration {
        params: params.clone(),
        resolution: [W, H],
        parent_se3_camera: Isometry3::identity(),
    });
    Rig {
        wc,
        cache: RayCache::build(&params, [W, H]).expect("ray cache"),
        calib: AssumedCalibration::new(assumed),
    }
}

fn world_se3_object(
    rig: &Rig,
    x_mm: f64,
    y_mm: f64,
    yaw_deg: f64,
    tilt_deg: f64,
) -> Isometry3<f64> {
    *rig.wc.render_context().world_se3_table()
        * Isometry3::from_parts(
            Translation3::new(0.4 + x_mm * 1e-3, y_mm * 1e-3, 0.040),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw_deg.to_radians())
                * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), tilt_deg.to_radians()),
        )
}

fn camera_over(
    rig: &Rig,
    model: &ObjectModel,
    obj: &Isometry3<f64>,
    dist_m: f64,
) -> Isometry3<f64> {
    let target = obj * model.center_obj_m();
    let up = rig.wc.render_context().world_se3_table().rotation * Vector3::z();
    let dir = (up + Vector3::new(0.06, -0.09, 0.0)).normalize();
    look_at(&(target + dir * dist_m), &target, &Vector3::x())
}

fn scene(model: &ObjectModel, obj: Isometry3<f64>) -> MeshScene<'_> {
    MeshScene {
        objects: vec![MeshInstance::new(model, obj)],
        platforms: vec![(PlatformSpec::default(), obj)],
        shadows: true,
        robot: RobotOccluders::default(),
    }
}

fn render(rig: &Rig, model: &ObjectModel, obj: &Isometry3<f64>, cam: &Isometry3<f64>) -> Image<u8> {
    let mut rng = DeterministicRng::new(7);
    render_mesh_scene(
        &rig.cache,
        rig.wc.render_context(),
        cam,
        &scene(model, *obj),
        &MeshRenderConfig::default(),
        &mut rng,
    )
}

/// Workpiece, label and tracking stand-off (m): the housing is twice the dome's size and
/// mesh-derived (occluding contours, 24k-triangle render mesh), viewed from 0.45 m as in its
/// preset.
const ASSETS: [(WorkpieceAssetId, &str, f64); 3] = [
    (WorkpieceAssetId::DomeFixture, "dome", 0.30),
    (WorkpieceAssetId::BeadSnowflake, "snowflake", 0.30),
    (WorkpieceAssetId::TurnedHousing, "housing", 0.45),
];

fn bench_render(c: &mut Criterion) {
    let rig = rig();
    let mut group = c.benchmark_group("mesh_render_640x480");
    group.sample_size(20);
    for (id, name, standoff) in ASSETS {
        let model = ObjectModel::builtin(id);
        let obj = world_se3_object(&rig, 5.0, -8.0, 23.0, 6.0);
        let cam = camera_over(&rig, model, &obj, standoff);
        let sc = scene(model, obj);
        // `threads: 1` measures the work; `threads: 0` (all cores) is what the G7 presets use.
        for (threads, label) in [(1, "t1"), (0, "all_cores")] {
            let cfg = MeshRenderConfig {
                threads,
                ..MeshRenderConfig::default()
            };
            group.bench_function(format!("{name}_{label}"), |b| {
                b.iter(|| {
                    let mut rng = DeterministicRng::new(7);
                    black_box(render_mesh_scene(
                        &rig.cache,
                        rig.wc.render_context(),
                        &cam,
                        &sc,
                        &cfg,
                        &mut rng,
                    ))
                });
            });
        }
    }
    group.finish();
}

/// The external overhead camera with the arm in its default posture (wrist down, 0.39 m over
/// the table centre) holding a 120 × 90 × 6 mm plate over the dome, with and without the arm.
fn bench_render_arm(c: &mut Criterion) {
    let wc = Workcell::nominal(vg_sim::Cell::built_in()).expect("default workcell");
    let ext = wc.true_calibration().inner().external_camera().unwrap();
    let cache = RayCache::build(&ext.params, ext.resolution).expect("ray cache");
    let cam = wc.resolve_true_poses(wc.home_q()).world_se3_cam_ext;
    let model = ObjectModel::builtin(WorkpieceAssetId::DomeFixture);
    let obj = *wc.render_context().world_se3_table()
        * Isometry3::from_parts(
            Translation3::new(0.02, -0.03, 0.040),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 0.3),
        );
    let plate = HeldPlateSpec {
        half_extents_m: [0.06, 0.045, 0.003],
        tool0_se3_plate: Isometry3::translation(0.0, 0.0, 0.003),
        surface: OccluderSurface::TARGET_PLATE,
    };
    let mut group = c.benchmark_group("mesh_render_640x480");
    group.sample_size(20);
    for (arm, name) in [(false, "overhead_dome"), (true, "overhead_dome_arm")] {
        let sc = MeshScene {
            robot: if arm {
                robot_occluders(&wc, wc.home_q(), Some(&plate))
            } else {
                RobotOccluders::default()
            },
            ..scene(model, obj)
        };
        for (threads, label) in [(1, "t1"), (0, "all_cores")] {
            let cfg = MeshRenderConfig {
                threads,
                ..MeshRenderConfig::default()
            };
            group.bench_function(format!("{name}_{label}"), |b| {
                b.iter(|| {
                    let mut rng = DeterministicRng::new(7);
                    black_box(render_mesh_scene(
                        &cache,
                        wc.render_context(),
                        &cam,
                        &sc,
                        &cfg,
                        &mut rng,
                    ))
                });
            });
        }
    }
    group.finish();
}

/// Photometric settings of `g7_housing_turntable_photometric`.
fn photometric(threads: usize) -> MeshRenderConfig {
    MeshRenderConfig {
        threads,
        photometric: Some(PhotometricConfig {
            object_material: Some(PhotometricMaterialPreset::MachinedAluminum),
            exposure_ms: 0.4,
            focus_distance_m: 0.45,
            ..PhotometricConfig::default()
        }),
        ..MeshRenderConfig::default()
    }
}

/// The photometric model: the housing on the wrist camera (its preset's platform and
/// stand-off), and the overhead dome scene with and without the arm.
fn bench_render_photometric(c: &mut Criterion) {
    let rig = rig();
    let mut group = c.benchmark_group("mesh_render_640x480");
    group.sample_size(20);
    let model = ObjectModel::builtin(WorkpieceAssetId::TurnedHousing);
    let obj = world_se3_object(&rig, 5.0, -8.0, 23.0, 6.0);
    let cam = camera_over(&rig, model, &obj, 0.45);
    let platform = PlatformSpec {
        half_x_mm: 120.0,
        half_y_mm: 120.0,
        thickness_mm: 12.0,
        albedo: 0.15,
    };
    let sc = MeshScene {
        platforms: vec![(platform, obj)],
        ..scene(model, obj)
    };
    for (threads, label) in [(1, "t1"), (0, "all_cores")] {
        let cfg = photometric(threads);
        group.bench_function(format!("photometric_housing_{label}"), |b| {
            b.iter(|| {
                let mut rng = DeterministicRng::new(7);
                black_box(render_mesh_scene(
                    &rig.cache,
                    rig.wc.render_context(),
                    &cam,
                    &sc,
                    &cfg,
                    &mut rng,
                ))
            });
        });
    }
    let wc = &rig.wc;
    let ext = wc.true_calibration().inner().external_camera().unwrap();
    let cache = RayCache::build(&ext.params, ext.resolution).expect("ray cache");
    let cam = wc.resolve_true_poses(wc.home_q()).world_se3_cam_ext;
    let model = ObjectModel::builtin(WorkpieceAssetId::DomeFixture);
    let obj = *wc.render_context().world_se3_table()
        * Isometry3::from_parts(
            Translation3::new(0.02, -0.03, 0.040),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 0.3),
        );
    let plate = HeldPlateSpec {
        half_extents_m: [0.06, 0.045, 0.003],
        tool0_se3_plate: Isometry3::translation(0.0, 0.0, 0.003),
        surface: OccluderSurface::TARGET_PLATE,
    };
    for (arm, name) in [(false, "overhead_dome"), (true, "overhead_dome_arm")] {
        let sc = MeshScene {
            robot: if arm {
                robot_occluders(wc, wc.home_q(), Some(&plate))
            } else {
                RobotOccluders::default()
            },
            ..scene(model, obj)
        };
        for (threads, label) in [(1, "t1"), (0, "all_cores")] {
            let cfg = MeshRenderConfig {
                threads,
                photometric: Some(PhotometricConfig::default()),
                ..MeshRenderConfig::default()
            };
            group.bench_function(format!("photometric_{name}_{label}"), |b| {
                b.iter(|| {
                    let mut rng = DeterministicRng::new(7);
                    black_box(render_mesh_scene(
                        &cache,
                        wc.render_context(),
                        &cam,
                        &sc,
                        &cfg,
                        &mut rng,
                    ))
                });
            });
        }
    }
    group.finish();
}

fn bench_track(c: &mut Criterion) {
    let rig = rig();
    let cfg = ObjectTrackerConfig::default();
    let mut group = c.benchmark_group("track_object_pose_640x480");
    for (id, name, standoff) in ASSETS {
        let model = ObjectModel::builtin(id);
        let obj = world_se3_object(&rig, 5.0, -8.0, 23.0, 6.0);
        let cam = camera_over(&rig, model, &obj, standoff);
        let img = render(&rig, model, &obj, &cam);
        let truth = cam.inverse() * obj;
        // A frame-to-frame prior: 1–2 mm and about a degree off.
        let prior = Isometry3::from_parts(
            Translation3::from(truth.translation.vector + Vector3::new(1.5, -1.0, 1.0) * 1e-3),
            truth.rotation
                * UnitQuaternion::from_scaled_axis(
                    Vector3::new(0.8, -0.6, 1.2).map(f64::to_radians),
                ),
        );
        group.bench_function(name, |b| {
            b.iter(|| {
                black_box(track_object_pose(&img, &rig.calib, model, &prior, &cfg).expect("track"))
            });
        });
    }
    group.finish();
}

fn bench_detect(c: &mut Criterion) {
    let rig = rig();
    let cfg = ObjectTrackerConfig::default();
    let mut group = c.benchmark_group("detect_object_pose_640x480");
    group.sample_size(10);
    for ((id, name, standoff), yaw) in ASSETS.into_iter().zip([31.0, 137.0, 250.0]) {
        let model = ObjectModel::builtin(id);
        let obj = world_se3_object(&rig, 12.0, 9.0, yaw, 0.0);
        let station = world_se3_object(&rig, 0.0, 0.0, 0.0, 0.0);
        let cam = camera_over(&rig, model, &station, standoff + 0.04);
        let img = render(&rig, model, &obj, &cam);
        let centre = station.translation.vector;
        let hint = SupportPlaneHint {
            world_z_m: obj.translation.vector.z,
            search_center_m: [centre.x, centre.y],
            search_half_extent_m: [0.03, 0.03],
            axes_yaw_rad: 0.0,
        };
        group.bench_function(format!("{name}_cold"), |b| {
            b.iter(|| {
                black_box(
                    detect_object_pose(&img, &rig.calib, model, &cam, &hint, &cfg).expect("detect"),
                )
            });
        });
    }
    group.finish();
}

criterion_group!(
    benches,
    bench_render,
    bench_render_arm,
    bench_render_photometric,
    bench_track,
    bench_detect
);
criterion_main!(benches);
