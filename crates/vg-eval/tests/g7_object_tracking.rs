//! G7: model-based 3D object pose tracking and detection on Tier B mesh renders.
//!
//! The image is rendered from the simplified CAD model (`vg_sim::mesh_render`) and perceived
//! with the same nominal model, so these numbers are Tier B and optimistic (ADR 0016).

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use vg_core::{
    CameraCalibration, DeterministicRng, ObjectModel, ObjectTrackState, WorkpieceAssetId,
};
use vg_perception::{ObjectTrackerConfig, SupportPlaneHint, detect_object_pose, track_object_pose};
use vg_sim::{
    MeshInstance, MeshRenderConfig, MeshScene, PlatformSpec, RayCache, Workcell,
    default_camera_params, look_at,
};
use vision_metrology::Image;

struct Rig {
    wc: Workcell,
    cache: RayCache,
    calib: CameraCalibration,
}

fn rig() -> Rig {
    let params = default_camera_params(1040.0, [640, 480]);
    Rig {
        wc: Workcell::new(&Default::default()).unwrap(),
        cache: RayCache::build(&params, [640, 480]).unwrap(),
        calib: CameraCalibration {
            params,
            resolution: [640, 480],
            parent_se3_camera: Isometry3::identity(),
        },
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

fn render(
    rig: &Rig,
    model: &ObjectModel,
    obj: &Isometry3<f64>,
    cam: &Isometry3<f64>,
    seed: u64,
) -> Image<u8> {
    let scene = MeshScene {
        objects: vec![MeshInstance::new(model, *obj)],
        platforms: vec![(PlatformSpec::default(), *obj)],
        shadows: std::env::var_os("VG_NO_SHADOW").is_none(),
    };
    let mut rng = DeterministicRng::new(seed);
    vg_sim::render_mesh_scene(
        &rig.cache,
        rig.wc.render_context(),
        cam,
        &scene,
        &MeshRenderConfig::default(),
        &mut rng,
    )
}

fn perturb(t: &Isometry3<f64>, dp_mm: [f64; 3], dth_deg: [f64; 3]) -> Isometry3<f64> {
    // Rotate about the object origin, then shift in the camera frame.
    let rot = UnitQuaternion::from_scaled_axis(Vector3::from(dth_deg).map(f64::to_radians));
    Isometry3::from_parts(
        Translation3::from(t.translation.vector + Vector3::from(dp_mm) * 1e-3),
        t.rotation * rot,
    )
}

/// `(position error mm, rotation error deg)` of `est` against `truth`, modulo the model's
/// symmetry.
fn pose_error(model: &ObjectModel, est: &Isometry3<f64>, truth: &Isometry3<f64>) -> (f64, f64) {
    model
        .symmetry_transforms()
        .iter()
        .map(|s| {
            let d = (truth * s).inverse() * est;
            (
                d.translation.vector.norm() * 1e3,
                d.rotation.angle().to_degrees(),
            )
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap()
}

#[test]
fn tracker_converges_from_a_perturbed_prior_on_both_workpieces() {
    let rig = rig();
    let cfg = ObjectTrackerConfig::default();
    for (id, tilt) in [
        (WorkpieceAssetId::DomeFixture, 8.0),
        (WorkpieceAssetId::BeadSnowflake, 6.0),
    ] {
        let model = ObjectModel::builtin(id);
        let obj = world_se3_object(&rig, 5.0, -8.0, 23.0, tilt);
        let cam = camera_over(&rig, model, &obj, 0.30);
        let img = render(&rig, model, &obj, &cam, 7);
        let truth = cam.inverse() * obj;
        let prior = perturb(&truth, [3.0, -2.0, 2.0], [1.5, -2.0, 3.0]);
        let out = track_object_pose(&img, &rig.calib, model, &prior, &cfg).unwrap();
        let (ep, er) = pose_error(model, &out.camera_se3_object, &truth);
        eprintln!(
            "{id:?}: err {ep:.3} mm / {er:.3} deg, inliers {:.2}, residual {:.2} px, n {} -> {:?}",
            out.inlier_ratio, out.residual_px, out.n_samples, out.state
        );
        assert_eq!(out.state, ObjectTrackState::Tracked, "{id:?}");
        assert!(ep < 0.5 && er < 0.3, "{id:?}: {ep:.3} mm / {er:.3} deg");
    }
}

#[test]
fn detector_finds_both_workpieces_from_a_cold_start() {
    let rig = rig();
    let cfg = ObjectTrackerConfig::default();
    for (id, yaw) in [
        (WorkpieceAssetId::DomeFixture, 31.0),
        (WorkpieceAssetId::BeadSnowflake, 137.0),
    ] {
        let model = ObjectModel::builtin(id);
        let obj = world_se3_object(&rig, 12.0, 9.0, yaw, 0.0);
        // Camera looks at the nominal station centre, not at the object.
        let station = world_se3_object(&rig, 0.0, 0.0, 0.0, 0.0);
        let cam = camera_over(&rig, model, &station, 0.34);
        let img = render(&rig, model, &obj, &cam, 11);
        let support = Point3::from(obj.translation.vector);
        let centre = station.translation.vector;
        let hint = SupportPlaneHint {
            world_z_m: support.z,
            search_center_m: [centre.x, centre.y],
            search_half_extent_m: [0.03, 0.03],
        };
        let det = detect_object_pose(&img, &rig.calib, model, &cam, &hint, &cfg).unwrap();
        let best = det.best.expect("a hypothesis");
        let (ep, er) = pose_error(model, &best.camera_se3_object, &(cam.inverse() * obj));
        eprintln!(
            "{id:?}: {} hypotheses, err {ep:.3} mm / {er:.3} deg, misses {} vs {:?}, ambiguous {}",
            det.hypotheses, det.best_misses, det.runner_up_misses, det.ambiguous
        );
        assert!(ep < 1.0 && er < 0.5, "{id:?}: {ep:.3} mm / {er:.3} deg");
        assert!(!det.ambiguous, "{id:?}");
    }
}

/// Covariance calibration: NEES over image-noise seeds with the prior near the truth.
#[test]
fn tracker_covariance_is_calibrated_over_noise_seeds() {
    let rig = rig();
    let cfg = ObjectTrackerConfig::default();
    for id in [
        WorkpieceAssetId::DomeFixture,
        WorkpieceAssetId::BeadSnowflake,
    ] {
        let model = ObjectModel::builtin(id);
        let obj = world_se3_object(&rig, 0.0, 0.0, 17.0, 5.0);
        let cam = camera_over(&rig, model, &obj, 0.30);
        let truth = cam.inverse() * obj;
        let mut nees = Vec::new();
        let mut errs = Vec::new();
        for seed in 0..24_u64 {
            let img = render(&rig, model, &obj, &cam, 1000 + seed);
            let prior = perturb(&truth, [0.5, -0.4, 0.6], [0.2, 0.1, -0.3]);
            let out = track_object_pose(&img, &rig.calib, model, &prior, &cfg).unwrap();
            let d = out.camera_se3_object;
            let mut e = nalgebra::Vector6::zeros();
            e.fixed_rows_mut::<3>(0)
                .copy_from(&(truth.translation.vector - d.translation.vector));
            e.fixed_rows_mut::<3>(3)
                .copy_from(&(truth.rotation * d.rotation.inverse()).scaled_axis());
            let c = nalgebra::Matrix6::from_fn(|i, j| out.covariance[i][j]);
            nees.push((e.transpose() * c.try_inverse().unwrap() * e)[(0, 0)]);
            errs.push((
                e.fixed_rows::<3>(0).norm() * 1e3,
                e.fixed_rows::<3>(3).norm().to_degrees(),
            ));
        }
        #[allow(clippy::cast_precision_loss)]
        let mean = nees.iter().sum::<f64>() / nees.len() as f64;
        let worst = errs
            .iter()
            .fold((0.0_f64, 0.0_f64), |a, b| (a.0.max(b.0), a.1.max(b.1)));
        eprintln!(
            "{id:?}: mean NEES {mean:.2} (6 = calibrated), worst err {:.3} mm / {:.3} deg",
            worst.0, worst.1
        );
        assert!((2.0..=15.0).contains(&mean), "{id:?}: mean NEES {mean:.2}");
    }
}

#[test]
#[ignore = "debug probe"]
fn probe_track_from_truth() {
    let rig = rig();
    for id in [
        WorkpieceAssetId::DomeFixture,
        WorkpieceAssetId::BeadSnowflake,
    ] {
        let model = ObjectModel::builtin(id);
        let obj = world_se3_object(&rig, 0.0, 0.0, 17.0, 5.0);
        let cam = camera_over(&rig, model, &obj, 0.30);
        let truth = cam.inverse() * obj;
        let img = render(&rig, model, &obj, &cam, 5);
        for iters in [0usize, 1, 6] {
            let cfg = ObjectTrackerConfig {
                iterations: iters,
                ..ObjectTrackerConfig::default()
            };
            let out = track_object_pose(&img, &rig.calib, model, &truth, &cfg).unwrap();
            let (ep, er) = pose_error(model, &out.camera_se3_object, &truth);
            let d = out.camera_se3_object.translation.vector - truth.translation.vector;
            let sig: Vec<String> = (0..6)
                .map(|i| {
                    format!(
                        "{:.3}",
                        out.covariance[i][i].sqrt() * if i < 3 { 1e3 } else { 57.2958 }
                    )
                })
                .collect();
            eprintln!(
                "   dp cam [mm] {:.3} {:.3} {:.3}; sigma [mm,deg] {}",
                d.x * 1e3,
                d.y * 1e3,
                d.z * 1e3,
                sig.join(" ")
            );
            eprintln!(
                "{id:?} iters {iters}: err {ep:.3} mm / {er:.3} deg, inl {:.2} res {:.2} n {} in-view {:.2}",
                out.inlier_ratio, out.residual_px, out.n_samples, out.in_view_ratio
            );
        }
    }
}

/// Cold-start detection over seeded random placements: the snowflake's yaw must come out right
/// (the two-bead short tip breaks the near-60° symmetry) or be reported ambiguous, never wrong
/// and confident.
#[test]
fn cold_start_detection_is_right_or_honestly_ambiguous() {
    let rig = rig();
    let cfg = ObjectTrackerConfig::default();
    let mut rng = DeterministicRng::new(20_261_208);
    for (id, trials) in [
        (WorkpieceAssetId::BeadSnowflake, 16),
        (WorkpieceAssetId::DomeFixture, 8),
    ] {
        let model = ObjectModel::builtin(id);
        let station = world_se3_object(&rig, 0.0, 0.0, 0.0, 0.0);
        let cam = camera_over(&rig, model, &station, 0.34);
        let (mut right, mut ambiguous, mut wrong) = (0, 0, 0);
        for trial in 0..trials {
            let obj = world_se3_object(
                &rig,
                rng.uniform_range(-25.0, 25.0),
                rng.uniform_range(-25.0, 25.0),
                rng.uniform_range(0.0, 360.0),
                0.0,
            );
            let img = render(&rig, model, &obj, &cam, 300 + trial);
            let hint = SupportPlaneHint {
                world_z_m: obj.translation.vector.z,
                search_center_m: [station.translation.vector.x, station.translation.vector.y],
                search_half_extent_m: [0.03, 0.03],
            };
            let det = detect_object_pose(&img, &rig.calib, model, &cam, &hint, &cfg).unwrap();
            let best = det.best.expect("a hypothesis");
            let (ep, er) = pose_error(model, &best.camera_se3_object, &(cam.inverse() * obj));
            let ok = ep < 1.5 && er < 1.0;
            match (ok, det.ambiguous) {
                (true, false) => right += 1,
                (_, true) => ambiguous += 1,
                (false, false) => {
                    wrong += 1;
                    eprintln!("  wrong: trial {trial} err {ep:.2} mm / {er:.2} deg");
                }
            }
        }
        eprintln!(
            "{id:?}: {right} right, {ambiguous} ambiguous, {wrong} confidently wrong of {trials}"
        );
        assert_eq!(wrong, 0, "{id:?}");
        assert!(right * 4 >= trials * 3, "{id:?}: {right}/{trials}");
    }
}
