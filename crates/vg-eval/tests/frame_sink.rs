//! The eye-in-hand frame sink must be a passive observer of the runners.
use vg_eval::{
    CapturedEihFrame, RunOptions, ScenarioConfig, ScenarioId, run_scenario, run_scenario_with,
};

fn assert_sink_is_passive(id: ScenarioId, duration_s: f64) -> Vec<CapturedEihFrame> {
    let mut cfg = ScenarioConfig::preset(id);
    cfg.duration_s = duration_s;

    let plain = run_scenario(&cfg).unwrap();
    let mut frames: Vec<CapturedEihFrame> = Vec::new();
    let observed = run_scenario_with(
        vg_sim::Cell::built_in(),
        &cfg,
        RunOptions::with_frame_sink(&mut frames),
    )
    .unwrap();

    assert_eq!(plain.steps.len(), observed.steps.len());
    for (a, b) in plain.steps.iter().zip(&observed.steps) {
        assert_eq!(a.q, b.q, "joint trajectory changed at step {}", a.step);
        assert_eq!(
            a.error.cross_track_mm.unwrap(),
            b.error.cross_track_mm.unwrap()
        );
        assert_eq!(a.command.joint_vel_rad_s, b.command.joint_vel_rad_s);
    }
    assert_eq!(
        plain.summary.cross_track_rms_mm.unwrap(),
        observed.summary.cross_track_rms_mm.unwrap()
    );
    frames
}

#[test]
fn image_runner_sink_is_passive_and_sees_every_capture() {
    let frames = assert_sink_is_passive(ScenarioId::E4EyeInHandContourFollow, 1.0);
    // 20 Hz camera for 1.0 s on a 100 Hz loop: captures at steps 0, 5, ..., 95.
    assert_eq!(frames.len(), 20);
    assert!(
        frames
            .iter()
            .enumerate()
            .all(|(i, f)| f.step_index == 5 * i)
    );
    assert_eq!(frames[0].image.width(), 320);
    assert_eq!(frames[0].image.height(), 240);
}

#[test]
fn laser_runner_sink_is_passive_and_sees_every_capture() {
    let frames = assert_sink_is_passive(ScenarioId::E5TiltedPlaneLaser, 1.0);
    assert_eq!(frames.len(), 20);
    assert!(frames.windows(2).all(|w| w[1].step_index > w[0].step_index));
}

#[test]
fn analytical_and_open_loop_runs_never_call_the_sink() {
    for id in [
        ScenarioId::E0LineFollowDisturbance,
        ScenarioId::E4OpenLoopBaseline,
    ] {
        let mut cfg = ScenarioConfig::preset(id);
        cfg.duration_s = 0.5;
        let mut frames: Vec<CapturedEihFrame> = Vec::new();
        run_scenario_with(
            vg_sim::Cell::built_in(),
            &cfg,
            RunOptions::with_frame_sink(&mut frames),
        )
        .unwrap();
        assert!(frames.is_empty(), "{id:?} unexpectedly captured frames");
    }
}
