use vg_core::ControllerStatus;
use vg_eval::{ScenarioConfig, ScenarioId, run_laser_scenario_with_diagnostics, run_scenario};

#[test]
fn e5_tilted_plane_and_curved_seam_achieve_submillimetre_tracking_with_zero_normal_flips() {
    let tilted = run_laser_scenario_with_diagnostics(&ScenarioConfig::preset(
        ScenarioId::E5TiltedPlaneLaser,
    ))
    .expect("e5 tilted");
    let st = &tilted.log.summary;
    println!(
        "E5 tilted: 3d_rms={:.3}mm ct_rms={:.3}mm standoff_rms={:.3}mm norm_err={:.2}deg flips={}",
        tilted.surface_pos_3d_rms_mm,
        st.cross_track_rms_mm,
        st.standoff_rms_mm,
        st.yaw_rms_deg,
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
        tilted
            .log
            .steps
            .iter()
            .any(|s| !s.profile_3d_world_m.is_empty() && s.estimated_normal_world.is_some()),
        "expected 3D laser profile telemetry in StepRecord"
    );

    let curved = run_laser_scenario_with_diagnostics(&ScenarioConfig::preset(
        ScenarioId::E5CurvedSurfaceSeam,
    ))
    .expect("e5 curved");
    let sc = &curved.log.summary;
    println!(
        "E5 curved: 3d_rms={:.3}mm ct_rms={:.3}mm standoff_rms={:.3}mm norm_err={:.2}deg flips={}",
        curved.surface_pos_3d_rms_mm,
        sc.cross_track_rms_mm,
        sc.standoff_rms_mm,
        sc.yaw_rms_deg,
        curved.normal_flip_count
    );
    assert!(
        sc.success,
        "E5 curved surface failed: reasons={:?}",
        sc.failure_reasons
    );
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
        curved.log.summary.cross_track_rms_mm.to_bits(),
        curved_b.summary.cross_track_rms_mm.to_bits()
    );
}

#[test]
fn e5_calib_mismatch_degrades_observable_accuracy_and_grazing_ray_latches_stop() {
    let nominal = run_laser_scenario_with_diagnostics(&ScenarioConfig::preset(
        ScenarioId::E5TiltedPlaneLaser,
    ))
    .expect("e5 nominal");
    let mismatched = run_laser_scenario_with_diagnostics(&ScenarioConfig::preset(
        ScenarioId::E5LaserCalibMismatch,
    ))
    .expect("e5 mismatch");

    println!(
        "E5 mismatch: 3d_rms={:.3}mm (vs nominal {:.3}mm) standoff_rms={:.3}mm",
        mismatched.surface_pos_3d_rms_mm,
        nominal.surface_pos_3d_rms_mm,
        mismatched.log.summary.standoff_rms_mm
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

    let grazing =
        run_laser_scenario_with_diagnostics(&ScenarioConfig::preset(ScenarioId::E5GrazingRayGuard))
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
    let occ = run_laser_scenario_with_diagnostics(&occ_cfg).expect("e5 occlusion");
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
    let shifted = run_laser_scenario_with_diagnostics(&shift_cfg).expect("e5 shift");
    let max_ct = shifted.log.summary.cross_track_max_mm;
    let final_ct = shifted
        .log
        .steps
        .last()
        .map_or(f64::INFINITY, |s| s.error.cross_track_mm.abs());
    assert!(
        max_ct > 1.0,
        "expected visible transient cross-track jump after 4 mm step shift, got {max_ct:.3}"
    );
    assert!(
        final_ct < 1.0,
        "expected 6-DOF controller to recover cross-track error below 1.0 mm after 4 mm shift, got {final_ct:.3}"
    );
}
