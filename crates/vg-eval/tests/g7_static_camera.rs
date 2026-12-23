//! G7: the camera-explicit (`_in`) object perception entry points on a camera that is NOT the
//! wrist camera (an oblique, longer-range, higher-resolution static view, as a ceiling or
//! eye-to-hand camera would give).
//!
//! The render pose is known to the test only; perception receives the assumed camera
//! calibration, the assumed camera pose and the support-plane hint. Tier B (mesh render of the
//! nominal model).

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use vg_core::{
    CameraCalibration, DeterministicRng, ObjectModel, ObjectTrackState, WorkpieceAssetId,
};
use vg_perception::{
    ObjectTrackerConfig, SupportPlaneHint, detect_object_pose_in, track_object_pose_in,
};
use vg_sim::{
    MeshInstance, MeshRenderConfig, MeshScene, PlatformSpec, RayCache, Workcell,
    default_camera_params, look_at,
};
use vision_metrology::Image;

const RES: [u32; 2] = [1280, 960];
const FOCAL_PX: f64 = 2200.0;
/// Viewing elevation above the table plane and range to the object. Measured with default
/// thresholds (see `docs/dev/status.md`): the tracker holds down to about 60 degrees, cold
/// detection is exact at 65-75 and degrades below; 45 degrees fails both.
const ELEVATION_DEG: f64 = 65.0;
const RANGE_M: f64 = 0.35;

struct Setup {
    wc: Workcell,
    cache: RayCache,
    camera: CameraCalibration,
}

fn setup() -> Setup {
    let params = default_camera_params(FOCAL_PX, RES);
    Setup {
        wc: Workcell::nominal(vg_sim::Cell::built_in()).unwrap(),
        cache: RayCache::build(&params, RES).unwrap(),
        // The *assumed* static camera calibration; its `parent_se3_camera` is unused by the
        // perception entry points (the camera pose is passed separately).
        camera: CameraCalibration {
            params,
            resolution: RES,
            parent_se3_camera: Isometry3::identity(),
        },
    }
}

fn object_pose(s: &Setup, x_mm: f64, y_mm: f64, yaw_deg: f64) -> Isometry3<f64> {
    *s.wc.render_context().world_se3_table()
        * Isometry3::from_parts(
            Translation3::new(0.4 + x_mm * 1e-3, y_mm * 1e-3, 0.040),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw_deg.to_radians()),
        )
}

/// A static camera 0.65 m away at 50 degrees elevation, looking at the station.
fn static_camera_pose(s: &Setup, model: &ObjectModel, obj: &Isometry3<f64>) -> Isometry3<f64> {
    let table = s.wc.render_context().world_se3_table();
    let up = table.rotation * Vector3::z();
    let side = table.rotation * Vector3::x();
    let target = obj * model.center_obj_m();
    let el = ELEVATION_DEG.to_radians();
    let dir = (up * el.sin() + side * el.cos()).normalize();
    look_at(&(target + dir * RANGE_M), &target, &up)
}

fn render(
    s: &Setup,
    model: &ObjectModel,
    obj: &Isometry3<f64>,
    cam: &Isometry3<f64>,
    seed: u64,
) -> Image<u8> {
    let scene = MeshScene {
        objects: vec![MeshInstance::new(model, *obj)],
        platforms: vec![(PlatformSpec::default(), *obj)],
        shadows: true,
        robot: vg_sim::RobotOccluders::default(),
    };
    let mut rng = DeterministicRng::new(seed);
    vg_sim::render_mesh_scene(
        &s.cache,
        s.wc.render_context(),
        cam,
        &scene,
        &MeshRenderConfig::default(),
        &mut rng,
    )
}

fn pose_error(model: &ObjectModel, est: &Isometry3<f64>, truth: &Isometry3<f64>) -> (f64, f64) {
    model
        .symmetry_transforms()
        .iter()
        .map(|sym| {
            let d = (truth * sym).inverse() * est;
            (
                d.translation.vector.norm() * 1e3,
                d.rotation.angle().to_degrees(),
            )
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap()
}

#[test]
fn tracker_in_converges_on_an_oblique_static_camera() {
    let s = setup();
    let cfg = ObjectTrackerConfig::default();
    for id in [
        WorkpieceAssetId::DomeFixture,
        WorkpieceAssetId::TurnedHousing,
    ] {
        let model = ObjectModel::builtin(id);
        let obj = object_pose(&s, 6.0, -5.0, 23.0);
        let cam = static_camera_pose(&s, model, &obj);
        let img = render(&s, model, &obj, &cam, 7);
        let truth = cam.inverse() * obj;
        let rot =
            UnitQuaternion::from_scaled_axis(Vector3::new(1.0, -1.5, 2.0).map(f64::to_radians));
        let prior = Isometry3::from_parts(
            Translation3::from(truth.translation.vector + Vector3::new(3.0, -2.0, 4.0) * 1e-3),
            truth.rotation * rot,
        );
        let out = track_object_pose_in(&img, &s.camera, model, &prior, &cfg).unwrap();
        let (ep, er) = pose_error(model, &out.camera_se3_object, &truth);
        eprintln!(
            "{id:?}: err {ep:.3} mm / {er:.3} deg, inliers {:.2}, residual {:.2} px -> {:?}",
            out.inlier_ratio, out.residual_px, out.state
        );
        assert_eq!(out.state, ObjectTrackState::Tracked, "{id:?}");
        assert!(ep <= 0.5 && er <= 0.5, "{id:?}: {ep:.3} mm / {er:.3} deg");
    }
}

#[test]
fn detector_in_cold_start_on_an_oblique_static_camera() {
    let s = setup();
    let cfg = ObjectTrackerConfig::default();
    for id in [
        WorkpieceAssetId::DomeFixture,
        WorkpieceAssetId::TurnedHousing,
    ] {
        let model = ObjectModel::builtin(id);
        let station = object_pose(&s, 0.0, 0.0, 0.0);
        let obj = object_pose(&s, 12.0, 9.0, 31.0);
        let cam = static_camera_pose(&s, model, &station);
        let img = render(&s, model, &obj, &cam, 11);
        let centre = station.translation.vector;
        let hint = SupportPlaneHint {
            world_z_m: obj.translation.vector.z,
            search_center_m: [centre.x, centre.y],
            search_half_extent_m: [0.03, 0.03],
            axes_yaw_rad: 0.0,
        };
        let det = detect_object_pose_in(&img, &s.camera, model, &cam, &hint, &cfg).unwrap();
        let Some(best) = det.best.as_ref() else {
            panic!(
                "{id:?}: cold detection found nothing ({} searched)",
                det.hypotheses
            );
        };
        let (ep, er) = pose_error(model, &best.camera_se3_object, &(cam.inverse() * obj));
        eprintln!(
            "{id:?}: {} hyp, err {ep:.3} mm / {er:.3} deg, ambiguous {}",
            det.hypotheses,
            det.ambiguous()
        );
        assert!(ep <= 0.5 && er <= 0.5, "{id:?}: {ep:.3} mm / {er:.3} deg");
    }
}
