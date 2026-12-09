//! G8: a static (eye-to-hand) camera measures the turned housing and guides the robot's tool
//! to it while the robot hides it (ADR 0018).
//!
//! The fast tests check the masked tracker on a static-camera render and a short measure
//! run; the ignored (release) tests run the full presets.

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use vg_core::{
    DeterministicRng, ObjectModel, ObjectTrackState, OccluderBox, Occluders, WorkpieceAssetId,
};
use vg_eval::{
    ObjectFollowReport, ScenarioConfig, ScenarioId, StaticCameraSpec, StaticGuideReport,
    object_follow_workcell, predicted_occluders, run_object_follow,
};
use vg_perception::{OcclusionMask, track_object_pose_in, track_object_pose_masked_in};
use vg_sim::{MeshInstance, MeshRenderConfig, MeshScene, PlatformSpec, RayCache};

fn static_report(r: &ObjectFollowReport) -> &StaticGuideReport {
    r.static_guide
        .as_ref()
        .expect("a G8 run reports static_guide")
}

/// The masked tracker on the G8 static camera: a box in front of half the part masks the
/// samples behind it (they are neither matched nor missed); a box over the whole part makes
/// the measurement `Lost` with `occluded` set.
#[test]
fn masked_tracker_drops_samples_behind_an_occluder_and_reports_blindness() {
    let cfg = ScenarioConfig::preset(ScenarioId::G8StaticMeasure);
    let spec: StaticCameraSpec = cfg
        .object_follow
        .as_ref()
        .and_then(|s| s.static_camera.clone())
        .unwrap();
    let cell = object_follow_workcell(&cfg).unwrap();
    let cal = cell.true_calibration().inner().external.clone();
    let world_se3_cam = cal.parent_se3_camera;
    let cache = RayCache::build(&cal.params, cal.resolution).unwrap();
    let model = ObjectModel::builtin(WorkpieceAssetId::TurnedHousing);
    let table = *cell.render_context().world_se3_table();
    let obj = table
        * Isometry3::from_parts(
            Translation3::new(0.006, -0.004, 0.014),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 0.6),
        );
    let scene = MeshScene {
        objects: vec![MeshInstance::new(model, obj)],
        platforms: vec![(PlatformSpec::default(), obj)],
        shadows: true,
        robot: vg_sim::RobotOccluders::default(),
    };
    let img = vg_sim::render_mesh_scene(
        &cache,
        cell.render_context(),
        &world_se3_cam,
        &scene,
        &MeshRenderConfig::default(),
        &mut DeterministicRng::new(3),
    );
    let mut tracker = spec_tracker(&cfg, &spec);
    tracker.detect_hidden_lines = true;
    let cam_se3_obj = world_se3_cam.inverse() * obj;
    let prior = cam_se3_obj
        * Isometry3::from_parts(
            Translation3::new(0.001, -0.001, 0.0),
            UnitQuaternion::identity(),
        );
    let free = track_object_pose_in(&img, &cal, model, &prior, &tracker).unwrap();
    assert_eq!(free.state, ObjectTrackState::Tracked);
    assert_eq!(free.n_masked, 0);

    // A thin box halfway between the camera and the part, covering the part's +x half in the
    // camera's view.
    let centre_c = cam_se3_obj * model.center_obj_m();
    let mid = centre_c.coords * 0.5;
    let half_box = |cover_all: bool| OcclusionMask {
        occluders: Occluders {
            capsules: Vec::new(),
            boxes: vec![OccluderBox {
                frame_se3_box: Isometry3::translation(
                    if cover_all { mid.x } else { mid.x + 0.05 },
                    mid.y,
                    mid.z,
                ),
                half_extents_m: [if cover_all { 0.2 } else { 0.05 }, 0.2, 0.005],
            }],
        },
        margin_m: 0.0,
        margin_px: 0.0,
        min_visible_fraction: 0.4,
    };
    let half =
        track_object_pose_masked_in(&img, &cal, model, &prior, &tracker, &half_box(false)).unwrap();
    assert!(half.n_masked > 0, "{}", half.n_masked);
    assert!(
        half.visible_fraction > 0.2 && half.visible_fraction < 0.9,
        "{}",
        half.visible_fraction
    );
    assert!(!half.occluded);
    assert!(half.state.is_usable());
    let d = cam_se3_obj.inverse() * half.camera_se3_object;
    assert!(d.translation.vector.norm() < 1.0e-3, "{d:?}");

    let all =
        track_object_pose_masked_in(&img, &cal, model, &prior, &tracker, &half_box(true)).unwrap();
    assert!(all.occluded);
    assert_eq!(all.state, ObjectTrackState::Lost);
    assert!(all.visible_fraction < 0.4);
}

fn spec_tracker(
    cfg: &ScenarioConfig,
    spec: &StaticCameraSpec,
) -> vg_perception::ObjectTrackerConfig {
    cfg.object_follow
        .as_ref()
        .unwrap()
        .tracker
        .for_image_scale(spec.px_per_mm())
}

/// The predicted robot comes from the measured joints and the assumed camera pose: at the
/// parked joints it is out of the part's way; the same joints give the same prediction.
#[test]
fn predicted_occluders_follow_the_measured_joints() {
    let cfg = ScenarioConfig::preset(ScenarioId::G8StaticGuideOccluded);
    let spec = cfg
        .object_follow
        .as_ref()
        .and_then(|s| s.static_camera.clone())
        .unwrap();
    let cell = object_follow_workcell(&cfg).unwrap();
    let cam = cell
        .assumed_calibration()
        .inner()
        .external
        .parent_se3_camera;
    let q = spec.start_joints();
    let occ = predicted_occluders(&cell, &q, spec.plate().as_ref(), &cam);
    assert!(occ.capsules.len() >= 4, "{}", occ.capsules.len());
    assert_eq!(occ.boxes.len(), 1, "the held plate");
    let again = predicted_occluders(&cell, &q, spec.plate().as_ref(), &cam);
    assert_eq!(occ.capsules.len(), again.capsules.len());
    // The parked arm does not hide the aim point.
    let aim = cell.assumed_calibration().inner().world_se3_table
        * nalgebra::Point3::from(spec.aim_mm.map(|v| v * 1e-3));
    let aim_c = cam.inverse() * aim;
    assert!(!occ.blocks_line_of_sight(&nalgebra::Point3::origin(), &aim_c, 0.005, 0.0, 0.002));
}

/// A short measure run: cold detection from the static camera, then tracking; the robot
/// does not move.
#[test]
fn short_measure_run_locks_on_and_measures() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G8StaticMeasure);
    cfg.duration_s = 0.5;
    let out = run_object_follow(&cfg).unwrap();
    let sg = static_report(&out.report);
    assert_eq!(out.report.lock_time_s, Some(0.0));
    let m = sg.measured.expect("measured");
    assert!(m.pos_mm < 0.5 && m.rot_deg < 0.2, "{m:?}");
    assert_eq!(sg.blind_fraction, 0.0);
    let q0 = &out.log.steps[0].q;
    let q1 = &out.log.steps.last().unwrap().q;
    let moved = q0
        .iter()
        .zip(q1)
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f64::max);
    assert!(moved < 1e-3, "the robot stays parked: {moved}");
    // Every step carries a static-view record; captures carry the visible fraction.
    let steps = &out.log.steps;
    assert!(steps.iter().all(|s| {
        s.object_pose
            .as_ref()
            .is_some_and(|p| p.static_view.is_some())
    }));
}

#[test]
#[ignore = "release: full G8 presets"]
fn presets_pass_their_gates() {
    for id in [
        ScenarioId::G8StaticMeasure,
        ScenarioId::G8StaticGuide,
        ScenarioId::G8StaticGuideOccluded,
        ScenarioId::G8StaticGuideCalibError,
    ] {
        let out = run_object_follow(&ScenarioConfig::preset(id)).unwrap();
        let sg = static_report(&out.report);
        eprintln!(
            "{}: final tool {:.3} mm / {:.3}°, blind {:.2}, measured {:?}",
            id.slug(),
            sg.final_tool_mm,
            sg.final_tool_deg,
            sg.blind_fraction,
            sg.measured.map(|m| (m.pos_mm, m.rot_deg))
        );
        assert!(
            out.report.failure_reasons.is_empty(),
            "{}: {:?}",
            id.slug(),
            out.report.failure_reasons
        );
        assert!(out.log.summary.success, "{}", id.slug());
    }
}

/// The plate hides the part as it arrives: the tracker says so instead of matching the
/// plate, the filter coasts, and the tool lands on the estimate made while it was visible.
#[test]
#[ignore = "release: full G8 run"]
fn the_plate_hides_the_part_and_the_tool_lands_blind() {
    let out =
        run_object_follow(&ScenarioConfig::preset(ScenarioId::G8StaticGuideOccluded)).unwrap();
    let sg = static_report(&out.report);
    assert!(sg.hidden_at_end);
    assert!(sg.blind_fraction > 0.3, "{}", sg.blind_fraction);
    assert!(sg.final_tool_mm < 1.5, "{}", sg.final_tool_mm);
    let last_visible = sg.last_visible_s.unwrap();
    assert!(last_visible < out.log.steps.last().unwrap().sim_time_s - 2.0);
    // Blind captures carry the reason; no blind capture is fused.
    for s in &out.log.steps {
        let op = s.object_pose.as_ref().unwrap();
        let v = op.static_view.as_ref().unwrap();
        if v.blind {
            assert_eq!(v.blind_reason.as_deref(), Some("occluded by robot"));
            assert!(v.n_masked.unwrap() > 0);
            assert!(s.sim_time_s > last_visible);
        }
    }
    // The calibration error lands in the tool pose; the same run without it does better.
    let err =
        run_object_follow(&ScenarioConfig::preset(ScenarioId::G8StaticGuideCalibError)).unwrap();
    assert!(static_report(&err.report).final_tool_mm > sg.final_tool_mm);
}
