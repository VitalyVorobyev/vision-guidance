//! The simulator's truth must not reach what a run is told, and an unmodelled clock error must
//! act on every runner (`H35`, `H37`).

use vg_core::{ControllerStatus, ObservationStatus, Pose2D, WorkpieceLibrary};
use vg_eval::object_follow::{object_follow_start_q, run_object_follow};
use vg_eval::pose_reach::run_pose_reach;
use vg_eval::{ScenarioConfig, ScenarioId, run_scenario, scenario_workcell};

fn displaced_dome() -> (ScenarioConfig, ScenarioConfig) {
    let mut on_station = ScenarioConfig::preset(ScenarioId::G7DomeConveyorWobble);
    let spec = on_station.object_follow_mut().unwrap();
    let station = spec.initial_object_pose;
    spec.station = Some(station);
    let mut displaced = on_station.clone();
    displaced.object_follow_mut().unwrap().initial_object_pose = Pose2D {
        x_m: station.x_m + 0.018,
        y_m: station.y_m - 0.018,
        yaw_rad: station.yaw_rad + 25.0_f64.to_radians(),
    };
    (on_station, displaced)
}

#[test]
fn moving_only_the_true_part_does_not_change_what_the_run_is_told() {
    let (on_station, displaced) = displaced_dome();
    let q = |c: &ScenarioConfig| {
        object_follow_start_q(
            c,
            &scenario_workcell(vg_sim::Cell::built_in(), c).unwrap(),
            &WorkpieceLibrary::default(),
        )
        .unwrap()
    };
    assert_eq!(q(&on_station), q(&displaced), "start joints follow truth");
    let hint =
        |c: &ScenarioConfig| vg_eval::object_follow::nominal_station(c.object_follow().unwrap());
    assert_eq!(hint(&on_station), hint(&displaced));

    // Without a declared station the old meaning holds: the part is on its station.
    let mut implicit = displaced.clone();
    implicit.object_follow_mut().unwrap().station = None;
    let start = implicit.object_follow().unwrap().initial_object_pose;
    assert_eq!(hint(&implicit), start);
}

#[test]
#[ignore = "renders a G7 run; slow in debug"]
fn a_part_off_its_station_is_still_found() {
    let (_, displaced) = displaced_dome();
    let r = run_object_follow(&displaced).unwrap().report;
    println!(
        "lock {:?} s, follow {:?}, estimate {:?}",
        r.lock_time_s, r.follow, r.estimate
    );
    assert!(r.lock_time_s.is_some(), "{:?}", r.failure_reasons);
}

/// A camera clock 30 ms ahead of the robot clock makes every runner look up the wrong robot
/// pose for its images. Before `H37` only the contour image runner did; the others accepted
/// the setting and ignored it. The offset need not make a run worse (it can cancel part of a
/// lag), so this checks that it acts.
#[test]
#[ignore = "renders image runs; slow in debug"]
fn a_clock_offset_acts_on_every_runner() {
    let with = |id: ScenarioId, off: f64| {
        let mut c = ScenarioConfig::preset(id);
        c.timing.clock_offset_s = off;
        c
    };
    for id in [
        ScenarioId::E0LineFollowDisturbance,
        ScenarioId::E4EyeInHandContourFollow,
        ScenarioId::E5TiltedPlaneLaser,
    ] {
        let rms = |off| {
            run_scenario(&with(id, off))
                .unwrap()
                .summary
                .cross_track_rms_mm
                .unwrap()
        };
        let (sync, late) = (rms(0.0), rms(0.030));
        println!("{id:?}: {sync:.4} -> {late:.4} mm");
        assert_ne!(sync, late, "{id:?} ignores the clock offset");
    }
    let path = |off| {
        let m = run_pose_reach(&with(ScenarioId::G1PoseReachNominal, off))
            .unwrap()
            .report
            .metrics;
        (m.path_length_mm, m.final_pos_err_mm)
    };
    println!("G1: {:?} -> {:?}", path(0.0), path(0.030));
    assert_ne!(path(0.0), path(0.030));
    let follow = |off| {
        run_object_follow(&with(ScenarioId::G7DomeFastMotion, off))
            .unwrap()
            .report
            .follow
            .unwrap()
            .rms_mm
    };
    let (sync, late) = (follow(0.0), follow(0.030));
    println!("G7: {sync:.3} -> {late:.3} mm");
    assert_ne!(sync, late);
}

/// Run `id` without latency and with a camera clock `offset_s` ahead, further than the
/// controllers accept. The robot must not move, must end in the latched stop, and the log must
/// not call any frame usable.
fn assert_stops_without_moving(id: ScenarioId, offset_s: f64) {
    let mut c = ScenarioConfig::preset(id);
    c.timing.clock_offset_s = offset_s;
    c.timing.delay_s = 0.0;
    c.timing.jitter_s = 0.0;
    let log = run_scenario(&c).unwrap();
    for s in &log.steps {
        let what = format!("{id:?}, offset {offset_s}, t = {}", s.sim_time_s);
        assert!(
            matches!(
                s.command.status,
                ControllerStatus::Hold | ControllerStatus::Stopped
            ),
            "{what}: {:?}",
            s.command
        );
        assert_eq!(s.observation.status, ObservationStatus::Stale, "{what}");
    }
    let last = &log.steps.last().unwrap().command;
    assert_eq!(last.status, ControllerStatus::Stopped, "{id:?}");
    assert!(last.reason.as_ref().unwrap().contains("ahead"), "{last:?}");
}

#[test]
fn a_clock_offset_beyond_the_tolerance_stops_the_run() {
    for offset_s in [0.05, 0.06, 0.08, 0.10] {
        assert_stops_without_moving(ScenarioId::E0PbvsConverge, offset_s);
        assert_stops_without_moving(ScenarioId::E0LineFollowDisturbance, offset_s);
    }
}

#[test]
#[ignore = "renders image runs; slow in debug"]
fn a_clock_offset_beyond_the_tolerance_stops_an_image_run() {
    for offset_s in [0.05, 0.06, 0.08, 0.10] {
        assert_stops_without_moving(ScenarioId::E4EyeInHandContourFollow, offset_s);
        assert_stops_without_moving(ScenarioId::E5TiltedPlaneLaser, offset_s);
    }
}
