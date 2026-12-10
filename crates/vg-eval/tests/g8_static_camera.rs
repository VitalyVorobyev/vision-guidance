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
    object_follow_workcell, predicted_occluders, run_object_follow, true_occluders,
};
use vg_perception::{
    OcclusionMask, SupportPlaneHint, detect_object_pose_in, detect_object_pose_masked_in,
    track_object_pose_in, track_object_pose_masked_in,
};
use vg_sim::{
    HeldBox, MeshInstance, MeshRenderConfig, MeshScene, OccluderSurface, PlatformSpec, RayCache,
    RobotOccluders,
};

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

/// The predicted robot comes from the measured joints and the assumed camera pose, never the
/// true ones: with the encoder reading `q` and the arm truly at `q + bias`, the predicted plate
/// sits where forward kinematics at `q` puts it, millimetres away from the drawn plate; fed the
/// true joints instead, the prediction is the drawn robot exactly (the camera is calibrated
/// here), so the joints are the only difference. At the parked joints the arm is clear of the
/// aim point.
#[test]
fn predicted_occluders_follow_the_measured_joints() {
    let cfg = ScenarioConfig::preset(ScenarioId::G8StaticGuideJointError);
    let spec = cfg
        .object_follow
        .as_ref()
        .and_then(|s| s.static_camera.clone())
        .unwrap();
    let plate = spec.plate();
    let cell = object_follow_workcell(&cfg).unwrap();
    let cam = cell
        .assumed_calibration()
        .inner()
        .external
        .parent_se3_camera;
    let true_cam = cell.true_calibration().inner().external.parent_se3_camera;
    let q = spec.start_joints();
    let q_true: Vec<f64> = q
        .iter()
        .zip(&cfg.actuator.joint_bias_rad)
        .map(|(a, b)| a + b)
        .collect();
    assert!(q_true.iter().zip(&q).any(|(a, b)| (a - b).abs() > 1e-3));

    let pred = predicted_occluders(&cell, &q, plate.as_ref(), &cam);
    let drawn = true_occluders(&cell, &q_true, plate.as_ref(), &true_cam);
    assert!(pred.capsules.len() >= 4, "{}", pred.capsules.len());
    assert_eq!(pred.capsules.len(), drawn.capsules.len());
    assert_eq!(pred.boxes.len(), 1, "the held plate");

    // The predicted plate is forward kinematics at the *measured* joints, in the assumed camera.
    let tool0_at = |q: &[f64]| {
        cell.link_poses_world(q)
            .into_iter()
            .find(|l| l.name == "tool0")
            .unwrap()
            .world_se3_link
    };
    let plate_in_cam = |q: &[f64]| {
        (cam.inverse() * tool0_at(q) * plate.unwrap().tool0_se3_plate)
            .translation
            .vector
    };
    let pred_c = pred.boxes[0].frame_se3_box.translation.vector;
    assert!((pred_c - plate_in_cam(&q)).norm() < 1e-12);
    // ... and is not where the plate is drawn: the bias moves it by millimetres.
    let drawn_c = drawn.boxes[0].frame_se3_box.translation.vector;
    let plate_off_mm = (pred_c - drawn_c).norm() * 1e3;
    assert!(plate_off_mm > 1.0, "{plate_off_mm} mm");
    let capsule_off_mm = pred
        .capsules
        .iter()
        .zip(&drawn.capsules)
        .map(|(a, b)| (a.b - b.b).norm() * 1e3)
        .fold(0.0, f64::max);
    assert!(capsule_off_mm > 1.0, "{capsule_off_mm} mm");
    // Same joints, calibrated camera: the prediction is the drawn robot.
    assert_eq!(cam, true_cam);
    assert_eq!(
        predicted_occluders(&cell, &q_true, plate.as_ref(), &cam),
        drawn
    );

    // The parked arm does not hide the aim point.
    let aim = cell.assumed_calibration().inner().world_se3_table
        * nalgebra::Point3::from(spec.aim_mm.map(|v| v * 1e-3));
    let aim_c = cam.inverse() * aim;
    assert!(!pred.blocks_line_of_sight(&nalgebra::Point3::origin(), &aim_c, 0.005, 0.0, 0.002));
}

/// A cold (re-)search with the predicted plate masked (ADR 0018 amendment): a plate held over
/// half of the part puts strong straight edges across it; the masked detector neither scores
/// nor verifies samples behind the plate and finds the part. (The unmasked detector also finds
/// it in this frame: the test pins that masking keeps detection right with the part partly
/// hidden, not that the unmasked one fails.) With no occluder the masked detector is the
/// unmasked one. A predicted plate over the whole search area makes every refinement blind
/// (reported, not a plain miss); a plate predicted 25 mm off the drawn one still yields the
/// part, not a confident wrong pose.
#[test]
fn masked_detection_ignores_a_plate_over_the_part() {
    let cfg = ScenarioConfig::preset(ScenarioId::G8StaticGuideOccluded);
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
            Translation3::new(0.012, 0.008, 0.014),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 1.1),
        );
    // The held plate 100 mm above the support, its edge across the middle of the part.
    let plate_pose = table * Isometry3::translation(0.105, 0.0, 0.114);
    let half_extents_m = [0.1, 0.08, 0.003];
    let scene = MeshScene {
        objects: vec![MeshInstance::new(model, obj)],
        platforms: vec![(PlatformSpec::default(), obj)],
        shadows: true,
        robot: RobotOccluders {
            capsules: Vec::new(),
            arm_surface: OccluderSurface::UR5E_ARM,
            held_box: Some(HeldBox {
                half_extents_m,
                world_se3_box: plate_pose,
                surface: OccluderSurface::TARGET_PLATE,
            }),
        },
    };
    let img = vg_sim::render_mesh_scene(
        &cache,
        cell.render_context(),
        &world_se3_cam,
        &scene,
        &MeshRenderConfig::default(),
        &mut DeterministicRng::new(5),
    );
    let mut tracker = spec_tracker(&cfg, &spec);
    tracker.detect_hidden_lines = true;
    let mask = OcclusionMask {
        occluders: Occluders {
            capsules: Vec::new(),
            boxes: vec![OccluderBox {
                frame_se3_box: world_se3_cam.inverse() * plate_pose,
                half_extents_m,
            }],
        },
        margin_m: spec.mask.margin_mm * 1e-3,
        margin_px: spec.mask.margin_px,
        min_visible_fraction: spec.mask.min_visible_fraction,
    };
    // The plate covers part of the object, not all of it.
    let cam_se3_obj = world_se3_cam.inverse() * obj;
    let tracked =
        track_object_pose_masked_in(&img, &cal, model, &cam_se3_obj, &tracker, &mask).unwrap();
    assert!(
        tracked.visible_fraction > 0.4 && tracked.visible_fraction < 0.9,
        "{}",
        tracked.visible_fraction
    );

    let aim = table * nalgebra::Point3::from(spec.aim_mm.map(|v| v * 1e-3));
    let hint = SupportPlaneHint {
        world_z_m: (table * nalgebra::Point3::new(0.0, 0.0, 0.014)).z,
        search_center_m: [aim.x, aim.y],
        search_half_extent_m: [0.07, 0.07],
    };
    let masked =
        detect_object_pose_masked_in(&img, &cal, model, &world_se3_cam, &hint, &tracker, &mask)
            .unwrap();
    let best = masked.best.as_ref().expect("a detection");
    assert!(!masked.ambiguous, "{masked:?}");
    assert!(best.n_masked > 0);
    let sym = model.symmetry_transforms();
    let err = |o: &vg_perception::ObjectTrackOutcome| {
        sym.iter()
            .map(|s| {
                let d = (cam_se3_obj * s).inverse() * o.camera_se3_object;
                (
                    d.translation.vector.norm() * 1e3,
                    d.rotation.angle().to_degrees(),
                )
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap()
    };
    let (mm, deg) = err(best);
    assert!(mm < 1.5 && deg < 1.0, "{mm} mm, {deg}°");
    let unmasked =
        detect_object_pose_in(&img, &cal, model, &world_se3_cam, &hint, &tracker).unwrap();
    eprintln!(
        "unmasked: ambiguous {} best {:?}; masked: {mm:.3} mm {deg:.3}°",
        unmasked.ambiguous,
        unmasked.best.as_ref().map(err)
    );
    let empty = OcclusionMask {
        occluders: Occluders::default(),
        ..mask
    };
    let same =
        detect_object_pose_masked_in(&img, &cal, model, &world_se3_cam, &hint, &tracker, &empty)
            .unwrap();
    assert_eq!(same, unmasked);
    assert_eq!(same.occluded_refinements, 0);

    // Some refinements of the partly hidden part may be blind, not all of them.
    assert!(!masked.all_refinements_occluded());
    eprintln!(
        "plate mask: {} of {} refinements occluded",
        masked.occluded_refinements, masked.refined
    );

    // A predicted plate over the whole search area: every refinement is blind and dropped,
    // and the outcome says so (the part is hidden, not absent).
    let cover = OcclusionMask {
        occluders: Occluders {
            capsules: Vec::new(),
            boxes: vec![OccluderBox {
                frame_se3_box: world_se3_cam.inverse() * plate_pose,
                half_extents_m: [0.4, 0.4, 0.003],
            }],
        },
        ..mask.clone()
    };
    let blind =
        detect_object_pose_masked_in(&img, &cal, model, &world_se3_cam, &hint, &tracker, &cover)
            .unwrap();
    assert!(blind.best.is_none(), "{blind:?}");
    assert!(blind.refined > 0);
    assert!(blind.all_refinements_occluded(), "{blind:?}");

    // A mispredicted plate: the mask 25 mm off the drawn plate along x (more than the
    // 5 mm + 24 px margin, about 12 mm here), so the plate's real edge across the part is
    // unmasked and part of the visible part is masked. The detector must not return a
    // confident wrong pose: either it finds the part or it says it cannot.
    let off = OcclusionMask {
        occluders: Occluders {
            capsules: Vec::new(),
            boxes: vec![OccluderBox {
                frame_se3_box: world_se3_cam.inverse()
                    * plate_pose
                    * Isometry3::translation(0.025, 0.0, 0.0),
                half_extents_m,
            }],
        },
        ..mask.clone()
    };
    let wrong_mask =
        detect_object_pose_masked_in(&img, &cal, model, &world_se3_cam, &hint, &tracker, &off)
            .unwrap();
    eprintln!(
        "mispredicted mask: ambiguous {} best {:?} misses {} runner-up {:?} occluded {}/{}",
        wrong_mask.ambiguous,
        wrong_mask.best.as_ref().map(err),
        wrong_mask.best_misses,
        wrong_mask.runner_up_misses,
        wrong_mask.occluded_refinements,
        wrong_mask.refined
    );
    // Measured (2026-12-10): found, not ambiguous, 0.02 mm / 0.06° (the same pose the unmasked
    // detector finds), 375 misses against 569 for the runner-up. The verification's misses
    // carry it: the plate's edges explain no model edge.
    let found = wrong_mask.best.as_ref().expect("a detection");
    assert!(!wrong_mask.ambiguous);
    let (mm, deg) = err(found);
    assert!(mm < 1.5 && deg < 1.0, "{mm} mm, {deg}°");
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
        ScenarioId::G8StaticGuideJointError,
    ] {
        let out = run_object_follow(&ScenarioConfig::preset(id)).unwrap();
        let sg = static_report(&out.report);
        eprintln!(
            "{}: final tool {:.3} mm / {:.3}°, blind {:.2} (truth {:.2}), hidden end {} (truth {}), measured {:?}, mask recall {:?} false {:?}",
            id.slug(),
            sg.final_tool_mm,
            sg.final_tool_deg,
            sg.blind_fraction,
            sg.true_blind_fraction,
            sg.hidden_at_end,
            sg.true_hidden_at_end,
            sg.measured
                .map(|m| (m.pos_mm, m.rot_deg, m.nees_pos, m.nees_pos_filter)),
            sg.mask_score.recall(),
            sg.mask_score.false_mask_fraction()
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

/// Ablation: the occluded run with the occluder prediction off (`mask.predict = false`). The
/// truth is the same run (the plate hides the part on 0.64 of the captures after lock-on). With
/// the mask the tracker says it is blind ("occluded by robot") and the filter coasts; without
/// it the tracker sees the arm and the plate as unexplained edges, the covered frames come out
/// `Lost` on a low inlier ratio, and every few lost frames start a new cold search (release,
/// 2026-12-10: 1 cold search with the mask, 72 without; asserted > 20).
///
/// What this test does *not* assert is that the result is worse without the mask. On this seed
/// it is (release, 2026-12-10: measured object 0.120 mm with the mask, 0.195 mm without; final
/// tool 0.323 mm with, 0.483 mm without), but the paired N = 50 study arm of the ADR 0018
/// amendment shows that gap is this seed's luck: final tool error without the mask minus with
/// it, mean −0.011 mm (95 % CI −0.029 to +0.007 mm, 26 worse / 24 better, sign test p = 0.89;
/// the measured object position differs by +0.004 mm, CI −0.001 to +0.008 mm, sign test
/// p = 0.033, 0.066 after Bonferroni over the two outcomes). The robust weights
/// and the lost-frame verdict already keep the plate's edges out of the fused estimate; the
/// mask's measurable effect is that the tracker knows it is blind and does not search again.
#[test]
#[ignore = "release: two full G8 runs"]
fn without_the_predicted_mask_the_tracker_does_not_know_it_is_blind() {
    let on_cfg = ScenarioConfig::preset(ScenarioId::G8StaticGuideOccluded);
    let mut off_cfg = on_cfg.clone();
    off_cfg
        .object_follow
        .as_mut()
        .and_then(|s| s.static_camera.as_mut())
        .unwrap()
        .mask
        .predict = false;
    let on = run_object_follow(&on_cfg).unwrap();
    let off = run_object_follow(&off_cfg).unwrap();
    for (name, o) in [("mask on", &on), ("mask off", &off)] {
        let sg = static_report(&o.report);
        eprintln!(
            "{name}: final tool {:.3} mm / {:.3}°, measured {:?}, blind {:.2} (truth {:.2}), hidden end {} (truth {}), lost frames {}, detections {}, failures {:?}",
            sg.final_tool_mm,
            sg.final_tool_deg,
            sg.measured.map(|m| (m.pos_mm, m.rot_deg)),
            sg.blind_fraction,
            sg.true_blind_fraction,
            sg.hidden_at_end,
            sg.true_hidden_at_end,
            o.report.frames.lost,
            o.report.frames.detections,
            o.report.failure_reasons
        );
    }
    let (a, b) = (static_report(&on.report), static_report(&off.report));
    // The truth is the same run: the plate hides the part for most captures after lock-on.
    assert!(a.true_hidden_at_end && b.true_hidden_at_end);
    assert!(
        a.true_blind_fraction > 0.5 && b.true_blind_fraction > 0.5,
        "{} {}",
        a.true_blind_fraction,
        b.true_blind_fraction
    );
    // With the mask the tracker says so and never searches again; without it, it never does
    // and keeps searching.
    assert!(a.hidden_at_end && a.blind_fraction > 0.5);
    assert!(!b.hidden_at_end && b.blind_fraction == 0.0);
    assert_eq!(on.report.frames.detections, 1);
    assert!(
        off.report.frames.detections > 20,
        "{}",
        off.report.frames.detections
    );
    // Both still pass the run's gates (the accuracy difference is not asserted, see above).
    assert!(
        on.report.failure_reasons.is_empty(),
        "{:?}",
        on.report.failure_reasons
    );
    assert!(
        off.report.failure_reasons.is_empty(),
        "{:?}",
        off.report.failure_reasons
    );
}
