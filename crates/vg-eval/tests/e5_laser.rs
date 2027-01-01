use vg_core::{CalibrationBridge, ControllerStatus, RecoveryEventKind, StereoRigMode};
use vg_eval::{
    AcceptanceGate, CapturedEihFrame, E5RunDiagnostics, LaserSensorMode, RunOptions,
    ScenarioConfig, ScenarioId, run_laser_scenario, run_laser_scenario_with, run_scenario,
    surface_for_scenario, with_editable_fields,
};
use vg_sim::{Surface3D, Workcell};

#[test]
fn e5_tilted_plane_and_curved_seam_achieve_submillimetre_tracking_with_zero_normal_flips() {
    let tilted = run_laser_scenario(&ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser))
        .expect("e5 tilted");
    let st = &tilted.log.summary;
    println!(
        "E5 tilted: 3d_rms={:.3}mm ct_rms={:.3}mm standoff_rms={:.3}mm norm_err={:.2}deg flips={}",
        tilted.surface_pos_3d_rms_mm,
        st.cross_track_rms_mm.unwrap(),
        st.standoff_rms_mm.unwrap(),
        st.laser.normal_rms_deg.unwrap(),
        tilted.normal_flip_count
    );
    assert!(
        st.success,
        "E5 tilted plane failed: reasons={:?}",
        st.failure_reasons
    );
    assert!(
        tilted.surface_pos_3d_rms_mm <= 0.60,
        "expected <= 0.60 mm 3D RMS, got {:.3}",
        tilted.surface_pos_3d_rms_mm
    );
    assert_eq!(tilted.normal_flip_count, 0, "unexpected normal flip");
    assert!(
        st.nees_mean.is_some() && st.uncertainty_coverage_95_pct.is_some(),
        "expected per-frame NEES and coverage on E5 tilted plane (H25)"
    );
    assert!(
        tilted
            .log
            .steps
            .iter()
            .any(|s| !s.laser.profile_3d_world_m.is_empty()
                && s.laser.estimated_normal_world.is_some()),
        "expected 3D laser profile telemetry in StepRecord"
    );

    let curved = run_laser_scenario(&ScenarioConfig::preset(ScenarioId::E5CurvedSurfaceSeam))
        .expect("e5 curved");
    let sc = &curved.log.summary;
    println!(
        "E5 curved: 3d_rms={:.3}mm ct_rms={:.3}mm standoff_rms={:.3}mm norm_err={:.2}deg flips={}",
        curved.surface_pos_3d_rms_mm,
        sc.cross_track_rms_mm.unwrap(),
        sc.standoff_rms_mm.unwrap(),
        sc.laser.normal_rms_deg.unwrap(),
        curved.normal_flip_count
    );
    // The tool lags behind the turning normal (`KNOWN_DEFECTS` in `regression_baseline.rs`).
    assert_eq!(sc.failure_reasons.len(), 1, "{:?}", sc.failure_reasons);
    assert!(sc.failure_reasons[0].starts_with("normal_rms_deg"));
    assert!(
        curved.surface_pos_3d_rms_mm <= 1.0,
        "expected <= 1.0 mm 3D RMS on curved seam, got {:.3}",
        curved.surface_pos_3d_rms_mm
    );
    assert_eq!(curved.normal_flip_count, 0, "expected zero normal flips");

    // Deterministic replay check on curved seam.
    let curved_b = run_scenario(&ScenarioConfig::preset(ScenarioId::E5CurvedSurfaceSeam))
        .expect("e5 curved replay");
    assert_eq!(
        curved.log.summary.cross_track_rms_mm.unwrap().to_bits(),
        curved_b.summary.cross_track_rms_mm.unwrap().to_bits()
    );
}

/// Where the panel really lies is what the run has to find out: only the overhead-guided mode
/// is told more than the drawing, through its images.
#[test]
fn e5_start_pose_does_not_depend_on_the_true_panel_pose() {
    for mode in [
        LaserSensorMode::WristOnly,
        LaserSensorMode::OverheadWatchdog,
        LaserSensorMode::OverheadGuided,
    ] {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser);
        cfg.seam_mut().unwrap().laser.sensor_mode = mode;
        cfg.duration_s = 0.2;
        let nominal = run_laser_scenario(&cfg).unwrap().log;
        cfg.seam_mut().unwrap().laser.panel_pose_offset_mm_deg = [2.0, 3.0, 0.0];
        let moved = run_laser_scenario(&cfg).unwrap().log;
        assert_eq!(
            nominal.steps[0].q, moved.steps[0].q,
            "{mode:?}: the start pose follows the hidden panel offset"
        );
        let shift = moved.steps[0].error.cross_track_mm.unwrap()
            - nominal.steps[0].error.cross_track_mm.unwrap();
        assert!(
            (shift.abs() - 3.0).abs() < 0.2,
            "{mode:?}: a 3 mm lateral offset must show as a start error, got {shift:.3} mm"
        );
    }
}

/// Standard deviation of the grey values of `image`.
fn grey_std(image: &vision_metrology::Image<u8>) -> f64 {
    let v: Vec<f64> = image.data().iter().map(|&p| f64::from(p)).collect();
    let mean = v.iter().sum::<f64>() / v.len() as f64;
    (v.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / v.len() as f64).sqrt()
}

#[test]
fn e5_renders_the_requested_image_noise() {
    // A covered lens is a flat image, so its spread is the sensor noise.
    let mut cfg = ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser);
    cfg.duration_s = 0.2;
    cfg.render_occlusion_window = Some((0.0, 1.0));
    cfg.render.noise_std_dn = 6.0;
    let mut frames: Vec<CapturedEihFrame> = Vec::new();
    run_laser_scenario_with(
        vg_sim::Cell::built_in(),
        &cfg,
        RunOptions::with_frame_sink(&mut frames),
    )
    .unwrap();
    let std = grey_std(&frames[0].image);
    assert!((std - 6.0).abs() < 0.2, "asked for 6 DN, rendered {std:.2}");

    // The overhead views have no sink. Noise near the panel contrast (about 110 DN) moves the
    // outline that the seam is localised from.
    for rig in [StereoRigMode::Mono, StereoRigMode::CeilingStereo] {
        let localised = |noise_std_dn: f64| {
            let mut cfg = ScenarioConfig::preset(ScenarioId::E5OverheadGuidedLaserLock);
            cfg.duration_s = 0.2;
            cfg.stereo_rig = rig;
            cfg.render.noise_std_dn = noise_std_dn;
            run_laser_scenario(&cfg).unwrap().log.planned_path_world_m
        };
        assert_ne!(
            localised(2.0),
            localised(30.0),
            "{rig:?}: the overhead image noise is capped"
        );
    }
}

/// The combined 3D error covers the same steps as the cross-track and stand-off errors it is
/// made of. A search that finds nothing is the extreme case: it must not report a 3D error of 0.
#[test]
fn e5_3d_error_covers_the_steps_it_is_divided_by() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E5BlindSearchAndLock);
    cfg.duration_s = 1.0;
    cfg.seam_mut().unwrap().laser.control.search_timeout_s = 0.3;
    let run = run_laser_scenario(&cfg).unwrap();
    let s = &run.log.summary;
    assert!(s.laser.lock_time_s.is_none(), "the search must not lock");
    assert!(
        s.cross_track_rms_mm.unwrap() > 50.0,
        "{}",
        s.cross_track_rms_mm.unwrap()
    );
    let expected = s
        .cross_track_rms_mm
        .unwrap()
        .hypot(s.standoff_rms_mm.unwrap());
    assert!(
        (run.surface_pos_3d_rms_mm - expected).abs() < 1e-9,
        "3D RMS {:.4} mm, but cross-track and stand-off combine to {expected:.4} mm",
        run.surface_pos_3d_rms_mm
    );
}

/// The start pose of the blind search is turned about the surface normal by a known angle and
/// not tilted, so the two orientation errors can be told apart.
#[test]
fn e5_tells_yaw_about_the_normal_from_the_normal_error_and_gates_both() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E5BlindSearchAndLock);
    cfg.duration_s = 0.2;
    let offset_deg = cfg.seam().unwrap().laser.initial_search_offset_mm_deg[3];
    let first = run_laser_scenario(&cfg).unwrap().log.steps[0].clone();
    let normal_deg = first
        .laser
        .normal_err_deg
        .expect("laser steps score the normal");
    let e = &first.error;
    assert!(
        (e.yaw_deg.unwrap().abs() - offset_deg).abs() < 0.05,
        "{e:?}"
    );
    assert!(normal_deg < 0.05, "normal error {normal_deg}");
    assert!((e.pose_rot_deg.unwrap() - offset_deg).abs() < 0.05, "{e:?}");

    // Each limit fails the run on its own quantity.
    let failures = |yaw: Option<f64>, normal: Option<f64>| {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser);
        cfg.gate.max_yaw_rms_deg = yaw;
        cfg.gate.max_normal_rms_deg = normal;
        run_laser_scenario(&cfg)
            .unwrap()
            .log
            .summary
            .failure_reasons
            .join("; ")
    };
    assert_eq!(failures(None, None), "");
    assert!(failures(Some(1e-3), None).starts_with("yaw_rms_deg"));
    assert!(failures(None, Some(1e-3)).starts_with("normal_rms_deg"));
}

#[test]
fn e5_calib_mismatch_degrades_observable_accuracy_and_grazing_ray_latches_stop() {
    let nominal = run_laser_scenario(&ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser))
        .expect("e5 nominal");
    let mismatched = run_laser_scenario(&ScenarioConfig::preset(ScenarioId::E5LaserCalibMismatch))
        .expect("e5 mismatch");

    println!(
        "E5 mismatch: 3d_rms={:.3}mm (vs nominal {:.3}mm) standoff_rms={:.3}mm",
        mismatched.surface_pos_3d_rms_mm,
        nominal.surface_pos_3d_rms_mm,
        mismatched.log.summary.standoff_rms_mm.unwrap()
    );
    assert!(
        mismatched.surface_pos_3d_rms_mm > nominal.surface_pos_3d_rms_mm + 0.5,
        "expected calibration mismatch to visibly degrade 3D error: nom={:.3}, mm={:.3}",
        nominal.surface_pos_3d_rms_mm,
        mismatched.surface_pos_3d_rms_mm
    );
    assert!(
        !mismatched.log.summary.success,
        "expected standoff gate to reject 14.8 mm mismatch error"
    );
    assert!(
        mismatched
            .log
            .summary
            .failure_reasons
            .iter()
            .any(|r| r.contains("standoff_rms_mm")),
        "expected standoff_rms_mm failure reason, got {:?}",
        mismatched.log.summary.failure_reasons
    );
    assert!(
        mismatched.log.summary.nees_mean.unwrap_or(0.0) > 10.0,
        "expected mismatched laser calib to spike NEES, got {:?}",
        mismatched.log.summary.nees_mean
    );

    let grazing = run_laser_scenario(&ScenarioConfig::preset(ScenarioId::E5GrazingRayGuard))
        .expect("e5 grazing");
    println!(
        "E5 grazing: rejected={} final_status={:?} success={}",
        grazing.total_grazing_rejected,
        grazing.log.steps.last().map(|s| s.command.status),
        grazing.log.summary.success
    );
    assert!(
        grazing.total_grazing_rejected > 0,
        "expected GrazingRay rejections"
    );
    assert!(
        grazing.log.summary.success,
        "expected clean Hold -> Stopped latch on grazing rays: {:?}",
        grazing.log.summary.failure_reasons
    );
    assert_eq!(
        grazing.log.steps.last().map(|s| s.command.status),
        Some(ControllerStatus::Stopped)
    );
}

#[test]
fn e5_honors_occlusion_window_and_workpiece_step_shift() {
    use vg_sim::ObjectMotion;

    let mut occ_cfg = ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser);
    occ_cfg.render_occlusion_window = Some((0.8, 1.45));
    let occ = run_laser_scenario(&occ_cfg).expect("e5 occlusion");
    assert_eq!(
        occ.log.steps.last().map(|s| s.command.status),
        Some(ControllerStatus::Stopped),
        "expected prolonged occlusion to latch Stopped"
    );

    let mut shift_cfg = ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser);
    shift_cfg.object_motion = ObjectMotion::StepShift {
        at_s: 1.2,
        delta_x_mm: 0.0,
        delta_y_mm: 4.0,
        delta_yaw_deg: 0.0,
    };
    let shifted = run_laser_scenario(&shift_cfg).expect("e5 shift");
    let max_ct = shifted.log.summary.cross_track_max_mm.unwrap();
    let final_ct = shifted
        .log
        .steps
        .last()
        .map_or(f64::INFINITY, |s| s.error.cross_track_mm.unwrap().abs());
    assert!(
        max_ct > 1.0,
        "expected visible transient cross-track jump after 4 mm step shift, got {max_ct:.3}"
    );
    assert!(
        final_ct < 1.0,
        "expected 6-DOF controller to recover cross-track error below 1.0 mm after 4 mm shift, got {final_ct:.3}"
    );
}

/// The seam heading of the follower lags in this run (`KNOWN_DEFECTS` in
/// `regression_baseline.rs`): the position, the stand-off and the normal keep their limits, only
/// the rotation about the normal does not.
fn assert_only_the_rotation_exceeds_its_limit(id: ScenarioId, diag: &E5RunDiagnostics) {
    let s = &diag.log.summary;
    let gate = ScenarioConfig::preset(id).gate;
    let slug = id.slug();
    let max = |limit: Option<f64>| limit.unwrap_or_else(|| panic!("{slug} has the limit"));
    let (max_ct, max_so) = (
        max(gate.max_cross_track_rms_mm),
        max(gate.max_standoff_rms_mm),
    );
    assert!(s.cross_track_rms_mm.unwrap() <= max_ct, "{slug}: {s:?}");
    assert!(s.standoff_rms_mm.unwrap() <= max_so, "{slug}: {s:?}");
    assert!(
        diag.surface_pos_3d_rms_mm <= max_ct.hypot(max_so),
        "{slug}: 3D RMS {:.3} mm",
        diag.surface_pos_3d_rms_mm
    );
    assert!(
        s.laser.normal_rms_deg.unwrap() <= max(gate.max_normal_rms_deg),
        "{slug}: {s:?}"
    );
    assert!(
        s.yaw_rms_deg.unwrap() > max(gate.max_yaw_rms_deg),
        "{slug}: {s:?}"
    );
    assert_eq!(s.failure_reasons.len(), 1, "{:?}", s.failure_reasons);
}

#[test]
fn e5_lap_fillet_and_variable_gap_adaptive_speed_track_with_lookahead() {
    for id in [
        ScenarioId::E5LapJointLaser,
        ScenarioId::E5FilletCornerLaser,
        ScenarioId::E5VariableGapAdaptiveSpeed,
    ] {
        let diag = run_laser_scenario(&ScenarioConfig::preset(id)).unwrap();
        let s = &diag.log.summary;
        println!(
            "{}: ok={} 3d_rms={:.3}mm ct_rms={:.3}mm so_rms={:.3}mm norm_err={:.2}deg flips={}",
            id.slug(),
            s.success,
            diag.surface_pos_3d_rms_mm,
            s.cross_track_rms_mm.unwrap(),
            s.standoff_rms_mm.unwrap(),
            s.laser.normal_rms_deg.unwrap(),
            diag.normal_flip_count
        );
        if id == ScenarioId::E5VariableGapAdaptiveSpeed {
            assert_only_the_rotation_exceeds_its_limit(id, &diag);
        } else {
            assert!(
                s.success,
                "{} failed: reasons={:?}",
                id.slug(),
                s.failure_reasons
            );
        }
        assert_eq!(diag.normal_flip_count, 0, "{} flipped normal", id.slug());
    }

    // Verify adaptive speed modulates inversely with groove cross-sectional area.
    let var_gap = run_laser_scenario(&ScenarioConfig::preset(
        ScenarioId::E5VariableGapAdaptiveSpeed,
    ))
    .unwrap();
    let mut min_feed = f64::INFINITY;
    let mut max_feed = 0.0_f64;
    let mut early_narrow_feeds = Vec::new();
    let mut mid_wide_feeds = Vec::new();
    for st in &var_gap.log.steps {
        if let Some(feed) = st.laser.commanded_feed_mm_s
            && feed > 1.0
        {
            min_feed = min_feed.min(feed);
            max_feed = max_feed.max(feed);
            if (0.5..=1.1).contains(&st.sim_time_s) {
                early_narrow_feeds.push(feed);
            } else if (2.3..=3.2).contains(&st.sim_time_s) {
                mid_wide_feeds.push(feed);
            }
        }
    }
    assert!(
        max_feed - min_feed > 7.0,
        "expected adaptive feed modulation > 7 mm/s, got min={min_feed:.1} max={max_feed:.1}"
    );
    assert!(!early_narrow_feeds.is_empty() && !mid_wide_feeds.is_empty());
    let wide_mean = mid_wide_feeds.iter().sum::<f64>() / mid_wide_feeds.len() as f64;
    let narrow_mean = early_narrow_feeds.iter().sum::<f64>() / early_narrow_feeds.len() as f64;
    assert!(
        narrow_mean > wide_mean + 6.0,
        "expected faster torch feed over narrow start ({narrow_mean:.1} mm/s) vs wide center ({wide_mean:.1} mm/s)"
    );
}

#[test]
fn e5_blind_search_and_overhead_guided_lock_on_and_spatter_regression() {
    let blind =
        run_laser_scenario(&ScenarioConfig::preset(ScenarioId::E5BlindSearchAndLock)).unwrap();
    let sb = &blind.log.summary;
    println!(
        "E5 blind_search: ok={} lock_s={:?} ct_rms={:.3}mm so_rms={:.3}mm norm={:.2}deg",
        sb.success,
        sb.laser.lock_time_s,
        sb.cross_track_rms_mm.unwrap(),
        sb.standoff_rms_mm.unwrap(),
        sb.laser.normal_rms_deg.unwrap()
    );
    assert!(
        sb.success,
        "E5 blind search failed: {:?}",
        sb.failure_reasons
    );
    let blind_lock = sb.laser.lock_time_s.expect("blind lock time");
    assert!(
        blind_lock > 0.15,
        "expected non-trivial blind search duration, got {blind_lock:.3} s"
    );
    assert!(blind.log.steps.iter().any(|s| {
        s.recovery_event
            .as_ref()
            .is_some_and(|e| e.kind == RecoveryEventKind::SeamLocked)
    }));

    let ov = run_laser_scenario(&ScenarioConfig::preset(
        ScenarioId::E5OverheadGuidedLaserLock,
    ))
    .unwrap();
    let so = &ov.log.summary;
    println!(
        "E5 overhead_guided: ok={} lock_s={:?} ct_rms={:.3}mm so_rms={:.3}mm norm={:.2}deg",
        so.success,
        so.laser.lock_time_s,
        so.cross_track_rms_mm.unwrap(),
        so.standoff_rms_mm.unwrap(),
        so.laser.normal_rms_deg.unwrap()
    );
    assert!(
        so.success,
        "E5 overhead guided failed: {:?}",
        so.failure_reasons
    );
    let ov_lock = so.laser.lock_time_s.expect("overhead lock time");
    assert!(
        ov_lock < 2.2,
        "expected overhead guided lock within 2.2 s, got {ov_lock:.3} s"
    );
    assert!(ov.log.steps.iter().any(|s| {
        s.recovery_event
            .as_ref()
            .is_some_and(|e| e.kind == RecoveryEventKind::OverheadCoarseLocalized)
    }));
    assert!(!ov.log.planned_path_world_m.is_empty());

    let spatter =
        run_laser_scenario(&ScenarioConfig::preset(ScenarioId::E5SpatterAndMovingSeam)).unwrap();
    let ss = &spatter.log.summary;
    println!(
        "E5 spatter_moving: ok={} spatter_rej={} ct_rms={:.3}mm so_rms={:.3}mm",
        ss.success,
        spatter.total_spatter_rejected,
        ss.cross_track_rms_mm.unwrap(),
        ss.standoff_rms_mm.unwrap()
    );
    // The heading is biased by the motion of the seam. The tool is also tilted, by 1.2 degrees
    // RMS, which moves its process point 350 mm from the camera by several millimetres.
    let s = &spatter.log.summary;
    assert_eq!(s.failure_reasons.len(), 2, "{:?}", s.failure_reasons);
    assert!(s.failure_reasons[0].starts_with("cross_track_rms_mm"));
    assert!(s.failure_reasons[1].starts_with("yaw_rms_deg"));
}

#[test]
fn e5_cross_sensor_watchdog_catches_mismatch_and_ignores_nominal_cell() {
    let fault = run_laser_scenario(&ScenarioConfig::preset(
        ScenarioId::E5CrossSensorCalibWatchdog,
    ))
    .unwrap();
    println!(
        "E5 watchdog fault: ok={} res_px={:?} final_status={:?}",
        fault.log.summary.success,
        fault.log.summary.laser.cross_sensor_residual_px,
        fault.log.steps.last().map(|s| s.command.status)
    );
    assert!(
        fault.log.summary.success,
        "expected watchdog to pass expect_stopped gate: {:?}",
        fault.log.summary.failure_reasons
    );
    assert_eq!(
        fault.log.steps.last().map(|s| s.command.status),
        Some(ControllerStatus::Stopped)
    );
    assert!(fault.log.steps.iter().any(|s| {
        s.recovery_event
            .as_ref()
            .is_some_and(|e| e.kind == RecoveryEventKind::CrossSensorCalibrationFault)
    }));
    let fault_res = fault
        .log
        .summary
        .laser
        .cross_sensor_residual_px
        .expect("fault residual");
    assert!(
        fault_res > 3.0,
        "expected watchdog residual > 3.0 px on mismatch, got {fault_res:.2}"
    );
    assert_eq!(
        fault.log.summary.laser.cross_sensor_evaluated_frac,
        Some(1.0)
    );

    // The same run with the right calibration: lost frames stop the robot, the watchdog does not.
    let mut lost = ScenarioConfig::preset(ScenarioId::E5CrossSensorCalibWatchdog);
    lost.seam_mut().unwrap().laser_mismatch = Default::default();
    lost.timing.dropout_windows = vec![(1.0, 2.8)];
    let summary = run_laser_scenario(&lost).unwrap().log.summary;
    assert!(!summary.success);
    let [stop, watchdog] = &summary.failure_reasons[..] else {
        panic!("{:?}", summary.failure_reasons)
    };
    assert!(stop.contains("because of lost observations"), "{stop}");
    assert!(stop.ends_with("expected a stop because of a calibration fault"));
    assert_eq!(watchdog, "no watchdog reported a calibration fault");

    // A limit below the noise of the image reports a fault that does not exist. That stop is a
    // false alarm, with or without a gate that waits for a fault. The same holds for an error of
    // the calibration that is too small to cause a disagreement above the limit.
    let preset = ScenarioConfig::preset(ScenarioId::E5CrossSensorCalibWatchdog);
    for (share_of_error, limit_px, expect_calibration_fault, reason) in [
        (0.0, 0.3, true, "disagreement of 0.00 px, limit 0.30 px"),
        (0.0, 0.3, false, "disagreement of 0.00 px, limit 0.30 px"),
        (0.05, 0.4, true, "px, limit 0.40 px"),
    ] {
        let mut cfg = preset.clone();
        cfg.seam_mut().unwrap().laser_mismatch.normal_tilt_deg *= share_of_error;
        cfg.seam_mut().unwrap().laser_mismatch.offset_mm *= share_of_error;
        cfg.seam_mut()
            .unwrap()
            .laser
            .control
            .watchdog_max_residual_px = limit_px;
        cfg.gate.expect_calibration_fault = expect_calibration_fault;
        let summary = run_laser_scenario(&cfg).unwrap().log.summary;
        println!("E5 false alarm: {:?}", summary.failure_reasons);
        assert!(!summary.success);
        assert_eq!(summary.failure_reasons.len(), 1);
        assert!(summary.failure_reasons[0].starts_with("false alarm: "));
        assert!(summary.failure_reasons[0].ends_with(reason));
    }

    // Negative control: nominal tilted plane with OverheadWatchdog enabled must NOT false-trip.
    let mut nom_cfg = ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser);
    nom_cfg.seam_mut().unwrap().laser.sensor_mode = LaserSensorMode::OverheadWatchdog;
    let nom = run_laser_scenario(&nom_cfg).unwrap();
    let nom_res = nom
        .log
        .summary
        .laser
        .cross_sensor_residual_px
        .expect("nominal residual");
    println!(
        "E5 watchdog nominal control: ok={} res_px={:.2}",
        nom.log.summary.success, nom_res
    );
    assert!(
        nom.log.summary.success,
        "nominal watchdog false-failed: {:?}",
        nom.log.summary.failure_reasons
    );
    assert!(
        nom_res < 1.5,
        "expected nominal cross-sensor residual < 1.5 px, got {nom_res:.2}"
    );
}

/// Steps and summary of a run as JSON, without the host's wall-clock times.
fn simulated_result(cfg: &ScenarioConfig) -> serde_json::Value {
    fn drop_wall_times(v: &mut serde_json::Value) {
        match v {
            serde_json::Value::Object(map) => {
                map.retain(|key, _| !key.contains("wall"));
                map.values_mut().for_each(drop_wall_times);
            }
            serde_json::Value::Array(items) => items.iter_mut().for_each(drop_wall_times),
            _ => {}
        }
    }
    let log = run_scenario(cfg).unwrap();
    let mut result = serde_json::json!({ "steps": log.steps, "summary": log.summary });
    drop_wall_times(&mut result);
    result
}

/// The Editor gets a laser scenario with its surface written out, so that must not change the run.
#[test]
fn e5_run_is_the_same_with_its_surface_written_out() {
    let mut preset = ScenarioConfig::preset(ScenarioId::E5LapJointLaser);
    preset.duration_s = 0.4;
    assert!(preset.seam().unwrap().surface_3d.is_none());
    let mut written_out = with_editable_fields(vg_sim::Cell::built_in(), preset.clone()).unwrap();
    assert!(written_out.seam().unwrap().surface_3d.is_some());

    let expected = simulated_result(&preset);
    assert!(!expected["steps"].as_array().unwrap().is_empty());
    assert!(
        simulated_result(&written_out) == expected,
        "writing the surface out changed the run"
    );

    // The comparison notices another surface.
    let Some(Surface3D::LapJointSeam { tilt_x_deg, .. }) =
        &mut written_out.seam_mut().unwrap().surface_3d
    else {
        panic!("a lap joint scenario has a lap joint surface");
    };
    *tilt_x_deg += 1.0;
    assert!(simulated_result(&written_out) != expected);
}

/// The preset demands that the watchdog judges every reading. That holds only if the overhead
/// camera sees the whole panel, so that the stripe cannot leave the image.
#[test]
fn the_overhead_camera_of_the_watchdog_preset_sees_the_whole_panel() {
    let cfg = ScenarioConfig::preset(ScenarioId::E5CrossSensorCalibWatchdog);
    assert_eq!(cfg.gate.min_watchdog_evaluated_frac, Some(1.0));
    let cell = Workcell::nominal(vg_sim::Cell::built_in()).unwrap();
    let ext = cell.true_calibration().inner().external_camera().unwrap();
    let camera = CalibrationBridge::to_calib_camera(&ext.params).unwrap();
    let surface =
        surface_for_scenario(cfg.seam().unwrap(), cell.nominal_world_se3_table()).unwrap();
    let origin = surface.origin_world_m();
    let mesh = surface.sample_mesh(8, 9, surface.panel_half_width_m());
    let mut margin_px = f64::INFINITY;
    for p in &mesh.positions_local_m {
        let world = nalgebra::Point3::new(
            origin[0] + f64::from(p[0]),
            origin[1] + f64::from(p[1]),
            origin[2] + f64::from(p[2]),
        );
        let px = camera
            .project_point(&ext.parent_se3_camera.inverse_transform_point(&world))
            .expect("the panel is in front of the camera");
        let [w, h] = ext.resolution.map(f64::from);
        margin_px = margin_px.min(px.x).min(px.y).min(w - px.x).min(h - px.y);
    }
    println!("panel margin in the overhead image: {margin_px:.1} px");
    assert!(
        margin_px > 0.0,
        "panel leaves the image by {:.1} px",
        -margin_px
    );
}

/// A watchdog that never sees the stripe does not stop the robot, but the log and the gate say so.
#[test]
fn a_watchdog_that_never_sees_the_stripe_is_reported() {
    let table = Workcell::nominal(vg_sim::Cell::built_in())
        .unwrap()
        .table_centre_world_m();
    let mut cfg = ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser);
    cfg.seam_mut().unwrap().laser.sensor_mode = LaserSensorMode::OverheadWatchdog;
    cfg.duration_s = 1.0;
    cfg.gate = AcceptanceGate {
        min_watchdog_evaluated_frac: Some(1.0),
        ..AcceptanceGate::NONE
    };
    // Beside the overhead camera's view, within the robot's reach.
    cfg.seam_mut().unwrap().surface_3d = Some(Surface3D::TiltedPlaneSeam {
        origin_world_m: [table[0], table[1] - 0.24, table[2] + 0.015],
        yaw_deg: 0.0,
        tilt_x_deg: 0.0,
        tilt_y_deg: 0.0,
        seam_half_length_m: 0.10,
        groove_depth_m: 0.0035,
        groove_half_width_m: 0.0055,
    });
    let log = run_laser_scenario(&cfg).unwrap().log;
    assert!(log.steps.iter().any(|s| s.laser.cross_sensor_unevaluated));
    let s = log.summary;
    assert_eq!(s.laser.cross_sensor_evaluated_frac, Some(0.0));
    assert_eq!(s.failure_reasons.len(), 1, "{:?}", s.failure_reasons);
    assert!(s.failure_reasons[0].starts_with("watchdog judged 0 of "));
}

/// Progress is what the tool travelled along the seam. Standing beside a point of the seam, ahead
/// of its start or behind it, is none.
#[test]
fn a_tool_that_stands_still_on_the_seam_has_no_progress() {
    for (id, along_mm) in [
        (ScenarioId::E5TiltedPlaneLaser, 0.0),
        (ScenarioId::E5TiltedPlaneLaser, 60.0),
        (ScenarioId::E5TiltedPlaneLaser, -30.0),
        (ScenarioId::E5CurvedSurfaceSeam, 60.0),
    ] {
        let mut cfg = ScenarioConfig::preset(id);
        cfg.duration_s = 1.0;
        cfg.seam_mut().unwrap().laser.control.nominal_speed_m_s = 0.0;
        cfg.seam_mut().unwrap().laser.initial_search_offset_mm_deg = [along_mm, 0.0, 0.0, 0.0];
        let summary = run_laser_scenario(&cfg).unwrap().log.summary;
        let progress = summary.final_progress_frac.unwrap();
        assert!(
            progress < 0.02,
            "{id:?}: standing {along_mm} mm along the seam gives {progress}"
        );
        assert!(!summary.success);
    }
}

/// The score is that of the tool. A camera that sits 1 mm beside its declared place guides itself
/// onto the seam and the tool 1 mm beside it. A small shift and a small tilt add up or cancel at
/// the process point, 350 mm from the camera.
#[test]
fn e5_a_hand_eye_error_shows_in_the_score() {
    let run = |id: ScenarioId, dy_mm: f64, tilt_deg: f64| {
        let mut cfg = ScenarioConfig::preset(id);
        cfg.calibration_mismatch.eih_dy_mm = dy_mm;
        cfg.calibration_mismatch.eih_dtilt_deg = [tilt_deg, 0.0];
        run_scenario(&cfg).expect("seam run").summary
    };
    for (id, dy_mm, tilt_deg, expected_mm) in [
        (ScenarioId::E5TiltedPlaneLaser, 1.0, 0.0, 0.94),
        (ScenarioId::E5LapJointLaser, 1.0, 0.0, 0.99),
        (ScenarioId::E5TiltedPlaneLaser, 0.15, 0.05, 0.14),
        (ScenarioId::E5TiltedPlaneLaser, -0.15, 0.05, 0.46),
    ] {
        let s = run(id, dy_mm, tilt_deg);
        let ct = s.cross_track_rms_mm.unwrap();
        println!(
            "{id:?} {dy_mm} mm {tilt_deg} deg: {ct:.3} {:?}",
            s.failure_reasons
        );
        assert!((ct - expected_mm).abs() < 0.05, "{id:?}: {ct} mm");
    }
    let lap = run(ScenarioId::E5LapJointLaser, 1.0, 0.0);
    assert!(
        lap.failure_reasons
            .iter()
            .any(|r| r.starts_with("cross_track_rms_mm")),
        "{:?}",
        lap.failure_reasons
    );
}

/// The clock of the camera is 0.2 s ahead, and the angles of the robot are known for 0.15 s ahead at
/// most. Every image is left out for it, and the run says so once.
#[test]
fn images_without_a_pose_are_reported() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser);
    cfg.duration_s = 1.0;
    cfg.timing.clock_offset_s = 0.2;
    let log = run_laser_scenario(&cfg).unwrap().log;
    let events: Vec<_> = log
        .steps
        .iter()
        .filter_map(|s| s.recovery_event.as_ref())
        .collect();
    assert_eq!(events.len(), 1, "{events:?}");
    assert_eq!(
        serde_json::to_value(events[0].kind).unwrap(),
        "image_without_pose"
    );
    assert!(events[0].detail.contains("limit 150.0 ms"), "{events:?}");
}
