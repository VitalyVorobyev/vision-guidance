//! Tier B end-to-end stereo guidance integration tests across G1, G2, and G3 (`F21`).

use vg_control::GuidanceLawKind;
use vg_core::{
    ControllerStatus, ExperimentLog, FidelityTier, RecoveryEventKind, StereoPitchVerdict,
    StereoRigMode,
};
use vg_eval::{ScenarioConfig, ScenarioId, run_pose_reach, run_scenario};
use vg_sim::{CalibrationMismatch, StereoCalibrationMismatch, Surface3D, Workcell};

#[test]
fn g1_stereo_converges_on_elevated_tilted_part_where_mono_fails() {
    let mut base = ScenarioConfig::preset(ScenarioId::G1PoseReachNominal);
    base.seed = 702;
    if let Some(pr) = base.pose_reach_mut() {
        pr.fidelity = FidelityTier::SyntheticImage;
        pr.part_elevation_mm = 60.0;
        pr.part_tilt_deg = [6.0, -4.0];
        pr.law = GuidanceLawKind::Pbvs;
    }

    let mut mono = base.clone();
    mono.stereo_rig = StereoRigMode::Mono;
    let mono_out = run_pose_reach(&mono).expect("mono pose reach");
    assert!(
        !mono_out.report.metrics.success && mono_out.report.metrics.final_pos_err_mm > 15.0,
        "mono should suffer large standoff/parallax error on +60 mm elevated tilted part, got success={} err={:.2} mm",
        mono_out.report.metrics.success,
        mono_out.report.metrics.final_pos_err_mm
    );

    let mut wrist = base.clone();
    wrist.stereo_rig = StereoRigMode::WristStereo;
    let wrist_out = run_pose_reach(&wrist).expect("wrist stereo pose reach");
    assert!(
        wrist_out.report.metrics.success
            && wrist_out.report.metrics.final_pos_err_mm < 5.0
            && wrist_out.report.metrics.final_rot_err_deg < 2.0,
        "wrist stereo should converge on elevated tilted part: success={} pos={:.2}mm rot={:.2}deg",
        wrist_out.report.metrics.success,
        wrist_out.report.metrics.final_pos_err_mm,
        wrist_out.report.metrics.final_rot_err_deg
    );

    // No pitch check exists for the part pose, and the report says so.
    assert_eq!(
        wrist_out.log.summary.stereo.stereo_pitch_check,
        Some(StereoPitchVerdict::NotChecked)
    );

    let mut ceil = base;
    ceil.stereo_rig = StereoRigMode::CeilingStereo;
    let ceil_out = run_pose_reach(&ceil).expect("ceiling stereo pose reach");
    assert!(
        ceil_out.report.metrics.final_pos_err_mm < 4.0
            && ceil_out.report.metrics.final_rot_err_deg < 1.0
            && ceil_out.report.metrics.final_pos_err_mm
                < mono_out.report.metrics.final_pos_err_mm * 0.25,
        "ceiling stereo should accurately reach elevated tilted part relative to mono: pos={:.2}mm rot={:.2}deg (mono={:.2}mm)",
        ceil_out.report.metrics.final_pos_err_mm,
        ceil_out.report.metrics.final_rot_err_deg,
        mono_out.report.metrics.final_pos_err_mm
    );
}

#[test]
fn g2_dual_stereo_tracks_elevated_contour_without_table_assumption() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    cfg.seed = 404;
    cfg.stereo_rig = StereoRigMode::DualStereo;
    *cfg.part_plane_mut().unwrap().0 = 50.0;

    let log = run_scenario(&cfg).expect("dual stereo elevated contour follow");
    assert!(
        log.summary.success
            && log.summary.cross_track_rms_mm.unwrap() < 2.0
            && log.summary.standoff_rms_mm.unwrap() < 4.0,
        "dual stereo should track +50 mm elevated contour without table assumption: success={} ct={:.2}mm standoff={:.2}mm failures={:?}",
        log.summary.success,
        log.summary.cross_track_rms_mm.unwrap(),
        log.summary.standoff_rms_mm.unwrap(),
        log.summary.failure_reasons
    );
    // All the way around the part.
    assert_eq!(
        log.summary.stereo.stereo_pitch_check,
        Some(StereoPitchVerdict::InOrder)
    );
}

/// Seeds of the pitch check tests. An odd seed turns the camera the other way.
const PITCH_SEEDS: std::ops::Range<u64> = 9000..9020;

/// The first `duration_s` of a contour run whose right wrist camera is turned by `pitch_deg`.
fn pitched_run(pitch_deg: f64, seed: u64, duration_s: f64) -> ExperimentLog {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    cfg.seed = seed;
    cfg.duration_s = duration_s;
    cfg.stereo_rig = StereoRigMode::WristStereo;
    let sign = if seed.is_multiple_of(2) { 1.0 } else { -1.0 };
    cfg.stereo_mismatch = StereoCalibrationMismatch {
        eih_pitch_deg: sign * pitch_deg,
        ..StereoCalibrationMismatch::default()
    };
    run_scenario(&cfg).expect("wrist stereo contour follow")
}

/// Time and text of the first pitch fault.
fn pitch_fault(log: &ExperimentLog) -> Option<(f64, String)> {
    log.steps.iter().find_map(|s| {
        let e = s.recovery_event.as_ref()?;
        (e.kind == RecoveryEventKind::StereoPitchFault).then(|| (s.sim_time_s, e.detail.clone()))
    })
}

/// At 0.35 m a pitch error of 0.1 degrees moves the tool by more than 1 mm. The pair reports it
/// on the third image, 0.1 s after the first, and the robot stops.
#[test]
fn g2_a_pitch_error_of_the_wrist_pair_stops_the_robot() {
    for pitch_deg in [0.1, 0.5, 1.0] {
        for seed in PITCH_SEEDS {
            let log = pitched_run(pitch_deg, seed, 0.2);
            let (time_s, detail) = pitch_fault(&log)
                .unwrap_or_else(|| panic!("no fault at {pitch_deg} deg, seed {seed}"));
            assert!(time_s < 0.101, "{pitch_deg} deg, seed {seed}: {time_s} s");
            assert!(detail.contains("pitch"), "{detail}");
            assert_eq!(
                log.steps.last().unwrap().command.status,
                ControllerStatus::Stopped
            );
            assert_eq!(
                log.summary.stereo.stereo_pitch_check,
                Some(StereoPitchVerdict::Fault)
            );
            assert!(!log.summary.success);
        }
    }
}

/// With a large rig error only one eye sees the edge. The robot stops for want of a height after
/// 0.5 s. Nothing has measured the rig error, and the report does not claim it.
#[test]
fn g2_a_large_rig_error_stops_the_robot_for_want_of_a_height() {
    let rig = |eih_vergence_deg: f64, eih_pitch_deg: f64| StereoCalibrationMismatch {
        eih_vergence_deg,
        eih_pitch_deg,
        ..StereoCalibrationMismatch::default()
    };
    for mismatch in [rig(0.0, 2.5), rig(0.0, 15.0), rig(5.0, 0.0)] {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
        cfg.seed = 405;
        cfg.duration_s = 1.0;
        cfg.stereo_rig = StereoRigMode::WristStereo;
        cfg.stereo_mismatch = mismatch;
        let log = run_scenario(&cfg).expect("wrist stereo with a wrong rig");
        let stop = log
            .steps
            .iter()
            .find(|s| s.command.status == ControllerStatus::Stopped)
            .unwrap_or_else(|| panic!("no stop for {mismatch:?}"));
        assert!((stop.sim_time_s - 0.5).abs() < 0.02, "{}", stop.sim_time_s);
        assert!(!log.summary.success);
        assert!(
            log.summary
                .failure_reasons
                .iter()
                .any(|r| r.contains("only one eye sees the edge")),
            "{:?}",
            log.summary.failure_reasons
        );
        assert_eq!(pitch_fault(&log), None, "{mismatch:?}");
        assert_eq!(
            log.summary.stereo.stereo_pitch_check,
            Some(StereoPitchVerdict::NotChecked)
        );
    }
}

/// An error between the two eyes that the watchdog does not see moves the measured height, and
/// the robot follows it. The run must not pass on its small cross-track error.
#[test]
fn g2_a_stereo_contour_run_fails_at_the_wrong_height() {
    let none = StereoCalibrationMismatch::default();
    let run = |stereo_rig: StereoRigMode, stereo_mismatch: StereoCalibrationMismatch| {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
        cfg.stereo_rig = stereo_rig;
        cfg.stereo_mismatch = stereo_mismatch;
        run_scenario(&cfg).expect("stereo contour run")
    };
    for rig in [StereoRigMode::WristStereo, StereoRigMode::DualStereo] {
        let log = run(rig, none);
        assert!(log.summary.success, "{:?}", log.summary.failure_reasons);
        for key in ["max_standoff_rms_mm", "max_final_standoff_mm"] {
            assert_eq!(log.config["gate"][key], 1.0, "{key}");
        }
    }
    for mismatch in [
        StereoCalibrationMismatch {
            eih_vergence_deg: 1.0,
            ..none
        },
        StereoCalibrationMismatch {
            eih_baseline_mm: 10.0,
            ..none
        },
        StereoCalibrationMismatch {
            eih_roll_deg: 2.5,
            ..none
        },
    ] {
        let s = run(StereoRigMode::WristStereo, mismatch).summary;
        assert!(
            !s.success
                && s.failure_reasons
                    .iter()
                    .any(|r| r.starts_with("standoff_rms_mm")),
            "{mismatch:?}: rms {:?} final {:?} {:?}",
            s.standoff_rms_mm,
            s.final_standoff_mm,
            s.failure_reasons
        );
    }
}

/// A stereo rig that is right brings the tool to the height of a raised part. The way there is not
/// an error of the process, and the run reports how long it was. The ceiling pair measures the
/// height only before the start: the tool begins at the right height and sinks to that of the
/// assumed table, so that run fails.
#[test]
fn g2_a_raised_part_passes_once_the_tool_is_at_height() {
    let run = |rig: StereoRigMode, elevation_mm: f64| {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
        cfg.stereo_rig = rig;
        *cfg.part_plane_mut().unwrap().0 = elevation_mm;
        run_scenario(&cfg).expect("raised part").summary
    };
    for elevation_mm in [5.0, 10.0, 40.0] {
        let s = run(StereoRigMode::WristStereo, elevation_mm);
        assert!(s.success, "{elevation_mm} mm: {:?}", s.failure_reasons);
        assert!(s.height_approach_mm.unwrap() > 0.0);
        assert!(s.height_approach_s.unwrap() > 0.0);
    }
    let s = run(StereoRigMode::CeilingStereo, 10.0);
    assert!((s.final_standoff_mm.unwrap() + 10.0).abs() < 0.5, "{s:?}");
    assert_eq!(s.height_approach_s, Some(0.0));
    assert!(!s.success);
}

/// The view is blocked before the tool can be at the height of a raised part. The task of this run
/// is to stop, and it does.
#[test]
fn g2_a_run_that_has_to_stop_needs_no_height_it_cannot_reach() {
    for (elevation_mm, at_height) in [(0.0, true), (10.0, false)] {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E4OcclusionHoldStop);
        cfg.stereo_rig = StereoRigMode::WristStereo;
        *cfg.part_plane_mut().unwrap().0 = elevation_mm;
        let s = run_scenario(&cfg).expect("blocked view").summary;
        assert!(s.success, "{elevation_mm} mm: {:?}", s.failure_reasons);
        assert_eq!(
            s.height_approach_s.is_some(),
            at_height,
            "{elevation_mm} mm"
        );
        // The same run with another task: the stop is a failure.
        cfg.gate.expect_stopped = None;
        let s = run_scenario(&cfg).expect("blocked view").summary;
        assert!(!s.success, "{elevation_mm} mm");
    }
}

/// Without a limit of the cross-track error the height still has one.
#[test]
fn g2_a_gate_without_a_cross_track_limit_keeps_the_height_limit() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    cfg.stereo_rig = StereoRigMode::WristStereo;
    cfg.gate.max_cross_track_rms_mm = None;
    let gate = cfg.with_stereo_height_limit().gate;
    assert_eq!(gate.max_standoff_rms_mm, Some(1.0));
    assert_eq!(gate.max_final_standoff_mm, Some(1.0));
}

/// Known defect: near the end the pair loses the height while both eyes agree on the edge. The RMS
/// over the run is within its limit; the height at the end is not.
///
/// About 1 run in 30 ends more than 3 mm off, and which seeds do depends on small changes of the
/// matching. The seed follows from a rule: the first one, counted up from that of the preset (601),
/// whose run ends more than 3 mm off and has no other failure. If it no longer does, look for the
/// next one by the same rule; remove the test only when the defect is repaired.
#[test]
fn g2_a_late_height_error_fails_the_run() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E6PriorGuidedAcquisitionMoved);
    cfg.stereo_rig = StereoRigMode::WristStereo;
    cfg.seed = 741;
    let s = run_scenario(&cfg).expect("moved part").summary;
    assert!(s.standoff_rms_mm.unwrap() < 0.55);
    assert!(s.final_standoff_mm.unwrap() < -3.0, "{s:?}");
    assert_eq!(s.failure_reasons.len(), 1, "{:?}", s.failure_reasons);
    assert!(s.failure_reasons[0].starts_with("final standoff_mm"));
}

/// The height is that of the tool. With the camera 5 mm lower on the flange than calibrated, a
/// stereo rig brings the camera to the right height and the tool 5 mm too high. Without stereo
/// the robot goes to the assumed table: the tool is right and the camera is not.
#[test]
fn g2_the_height_error_is_that_of_the_tool() {
    for (rig, expected_mm) in [
        (StereoRigMode::Mono, 0.0),
        (StereoRigMode::WristStereo, 5.0),
    ] {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
        cfg.stereo_rig = rig;
        cfg.calibration_mismatch.eih_dz_mm = 5.0;
        let s = run_scenario(&cfg).expect("contour run").summary;
        let last = s.final_standoff_mm.unwrap();
        assert!((last - expected_mm).abs() < 0.2, "{rig:?}: {last} mm");
        assert_eq!(s.success, rig == StereoRigMode::Mono, "{rig:?}");
    }
}

#[test]
fn g2_a_calibrated_wrist_pair_is_in_order() {
    for seed in PITCH_SEEDS {
        let log = pitched_run(0.0, seed, 0.5);
        assert!(pitch_fault(&log).is_none(), "seed {seed}");
        let stereo = log.summary.stereo;
        assert_eq!(
            stereo.stereo_pitch_check,
            Some(StereoPitchVerdict::InOrder),
            "seed {seed}: {stereo:?}"
        );
    }
}

/// The pitch check needs the edge in both eyes without glare. A run that has too little of that
/// is not reported as a run with a good rig, although nothing was found.
#[test]
fn g2_a_run_under_glare_does_not_count_as_checked() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E4HarshPhotometric);
    cfg.stereo_rig = StereoRigMode::WristStereo;
    let log = run_scenario(&cfg).expect("wrist stereo under glare");
    let stereo = log.summary.stereo;
    assert_eq!(
        stereo.stereo_pitch_check,
        Some(StereoPitchVerdict::NotChecked)
    );
    assert!(
        stereo.stereo_pitch_checked_frac.unwrap() < 0.5,
        "{stereo:?}"
    );
    assert!(stereo.stereo_pitch_unchecked_s.unwrap() > 0.5, "{stereo:?}");
}

#[test]
fn g3_ceiling_stereo_guides_overhead_laser_lock_on_elevated_panel() {
    let table = Workcell::nominal(vg_sim::Cell::built_in())
        .expect("nominal workcell")
        .table_centre_world_m();
    let mut cfg = ScenarioConfig::preset(ScenarioId::E5OverheadGuidedLaserLock);
    cfg.stereo_rig = StereoRigMode::CeilingStereo;
    cfg.seam_mut().unwrap().surface_3d = Some(Surface3D::TiltedPlaneSeam {
        origin_world_m: [table[0], table[1], table[2] + 0.080],
        yaw_deg: 0.0,
        tilt_x_deg: 9.0,
        tilt_y_deg: -10.0,
        seam_half_length_m: 0.14,
        groove_depth_m: 0.0035,
        groove_half_width_m: 0.0055,
    });

    let log = run_scenario(&cfg).expect("ceiling stereo overhead guided E5");
    let has_overhead = log.steps.iter().any(|s| {
        s.recovery_event
            .as_ref()
            .is_some_and(|e| e.kind == RecoveryEventKind::OverheadCoarseLocalized)
    });
    let has_lock = log.steps.iter().any(|s| {
        s.recovery_event
            .as_ref()
            .is_some_and(|e| e.kind == RecoveryEventKind::SeamLocked)
    });
    assert!(
        has_overhead
            && has_lock
            && log.summary.success
            && log.summary.cross_track_rms_mm.unwrap() < 1.0,
        "ceiling stereo should localize +80 mm elevated panel and lock laser seam: overhead={has_overhead} lock={has_lock} success={} ct={:.3}mm",
        log.summary.success,
        log.summary.cross_track_rms_mm.unwrap()
    );
    assert_eq!(
        log.summary.stereo.stereo_pitch_check,
        Some(StereoPitchVerdict::NotChecked)
    );
}

/// The wrist pair starts with one eye on each side of the closed contour's start point. The run
/// used to jump to the opposite side of the part on its first frames and stop at 0.57 s, with a
/// cross-track error of 0.005 mm over the one frame it had seen.
#[test]
fn g2_wrist_stereo_keeps_its_place_across_the_start_of_the_contour() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E4SpecularGlare);
    cfg.stereo_rig = StereoRigMode::WristStereo;
    let log = run_scenario(&cfg).expect("wrist stereo under glare");
    let s = &log.summary;
    println!(
        "ct={:.4} mm yaw={:.3} deg progress={:.3} coverage={:.1} % reasons={:?}",
        s.cross_track_rms_mm.unwrap(),
        s.yaw_rms_deg.unwrap(),
        s.final_progress_frac.unwrap(),
        s.tracking_coverage_pct.unwrap(),
        s.failure_reasons
    );
    assert!(
        s.tracking_coverage_pct.unwrap() > 90.0,
        "{:?}",
        s.failure_reasons
    );
    assert!((0.15..0.35).contains(&s.final_progress_frac.unwrap()));

    // Known defect: glare moves the height that the pair measures by up to 6.4 mm while both eyes
    // agree on the edge, and the tool follows it. Without the glare spots the RMS is 0.12 mm.
    assert_eq!(s.failure_reasons.len(), 1, "{:?}", s.failure_reasons);
    assert!(s.failure_reasons[0].starts_with("standoff_rms_mm"));
}

/// A stereo rig measures all six degrees of freedom of the part, so a camera that stands 5 mm
/// higher than believed, or tilted, shows in the detection error.
#[test]
fn the_detection_error_counts_height_and_tilt() {
    let last_detection = |mismatch: CalibrationMismatch| {
        let mut cfg = ScenarioConfig::preset(ScenarioId::G1PoseReachNominal);
        cfg.stereo_rig = StereoRigMode::WristStereo;
        cfg.duration_s = 0.3;
        cfg.calibration_mismatch = mismatch;
        run_pose_reach(&cfg).unwrap().report.detection.unwrap().last
    };
    let nominal = last_detection(CalibrationMismatch::default());
    assert!(nominal.pos_err_mm < 1.0, "{nominal:?}");

    let high = last_detection(CalibrationMismatch {
        eih_dz_mm: 5.0,
        ..CalibrationMismatch::default()
    });
    assert!((high.pos_err_mm - 5.0).abs() < 1.0, "{high:?}");
    assert!(high.tilt_err_deg < 0.5, "{high:?}");

    let tilted = last_detection(CalibrationMismatch {
        eih_dtilt_deg: [2.0, 0.0],
        ..CalibrationMismatch::default()
    });
    assert!((tilted.tilt_err_deg - 2.0).abs() < 0.5, "{tilted:?}");
}
