//! The per-step sink observes a run without changing it, and can cancel it.

use std::ops::ControlFlow;
use std::time::Duration;

use serde_json::Value;
use vg_core::{ControllerStatus, RecoveryEventKind, StepRecord, StereoRigMode};
use vg_eval::{
    CancelFlag, CapturedEihFrame, LawVariant, RunCancelled, RunOptions, ScenarioConfig, ScenarioId,
    StepSink, run_pose_reach_monte_carlo_with, run_scenario_with, run_sweep_with,
};
use vision_metrology::Image;

#[derive(Default)]
struct Counter {
    steps: Vec<usize>,
    images: usize,
    cancel_at: Option<usize>,
}

impl StepSink for Counter {
    fn on_step(&mut self, step: &StepRecord, image: Option<&Image<u8>>) -> ControlFlow<()> {
        self.steps.push(step.step);
        self.images += usize::from(image.is_some());
        if self.cancel_at == Some(step.step) {
            ControlFlow::Break(())
        } else {
            ControlFlow::Continue(())
        }
    }
}

fn scrub(v: &mut Value) {
    match v {
        Value::Object(map) => {
            map.retain(|k, _| !k.starts_with("stage_wall"));
            for (k, child) in map.iter_mut() {
                if matches!(
                    k.as_str(),
                    "wall_step_ms" | "total_wall_time_ms" | "wall_time_ms"
                ) {
                    *child = Value::from(0.0);
                } else {
                    scrub(child);
                }
            }
        }
        Value::Array(items) => items.iter_mut().for_each(scrub),
        _ => {}
    }
}

fn canonical(log: &vg_core::ExperimentLog) -> String {
    let mut v = serde_json::to_value(log).unwrap();
    scrub(&mut v);
    v.to_string()
}

fn short(id: ScenarioId, duration_s: f64) -> ScenarioConfig {
    let mut cfg = ScenarioConfig::preset(id);
    cfg.duration_s = duration_s;
    cfg
}

#[test]
fn a_step_sink_sees_every_step_and_leaves_the_log_unchanged() {
    for (id, images) in [
        (ScenarioId::G7DomeConveyorWobble, true),
        (ScenarioId::E4EyeInHandContourFollow, true),
        (ScenarioId::E0PbvsConverge, false),
    ] {
        let cfg = short(id, 0.4);
        let plain =
            run_scenario_with(vg_sim::Cell::built_in(), &cfg, RunOptions::default()).unwrap();
        let mut sink = Counter::default();
        let live = run_scenario_with(
            vg_sim::Cell::built_in(),
            &cfg,
            RunOptions::with_step_sink(&mut sink),
        )
        .unwrap();
        assert_eq!(canonical(&plain), canonical(&live), "{id:?}");
        assert_eq!(sink.steps, (0..live.steps.len()).collect::<Vec<_>>());
        assert_eq!(sink.images > 0, images, "{id:?}: images {}", sink.images);
    }
}

/// Every runner family, every stereo rig of the families that read one, and the stages that act
/// late or once: the log is the same without a sink, with a frame sink and with a step sink.
#[test]
fn watching_a_run_never_changes_it() {
    let mut cases = vec![
        short(ScenarioId::E0PbvsConverge, 0.2),
        short(ScenarioId::E0LineFollowDisturbance, 0.2),
        short(ScenarioId::E4OpenLoopBaseline, 0.2),
        short(ScenarioId::E5TiltedPlaneLaser, 0.2),
        short(ScenarioId::E5OverheadGuidedLaserLock, 0.2),
        short(ScenarioId::G1PoseReachReference, 0.2),
        short(ScenarioId::G7DomeConveyorWobble, 0.2),
        short(ScenarioId::G8StaticGuide, 0.2),
    ];
    // Runs long enough for their stage to act, and what the log shows of it.
    type Reached = fn(&StepRecord) -> bool;
    let late: [(ScenarioConfig, Reached); 3] = [
        (
            // The global relocaliser captures from 0.25 s on and answers at 1.09 s.
            short(ScenarioId::E3MultirateOcclusionRecovery, 1.2),
            |s| {
                s.recovery_event
                    .as_ref()
                    .is_some_and(|e| e.kind == RecoveryEventKind::Tier3GlobalProposalRejected)
            },
        ),
        (short(ScenarioId::E5CrossSensorCalibWatchdog, 0.2), |s| {
            s.command.status == ControllerStatus::Stopped
        }),
        (short(ScenarioId::G7ClutterProposals, 0.6), |s| {
            s.object_pose.as_ref().is_some_and(|o| o.scene.is_some())
        }),
    ];
    for (cfg, reached) in &late {
        let log = run_scenario_with(vg_sim::Cell::built_in(), cfg, RunOptions::default()).unwrap();
        assert!(log.steps.iter().any(reached), "{:?} too short", cfg.id);
        cases.push(cfg.clone());
    }
    for id in [
        ScenarioId::E4EyeInHandContourFollow,
        ScenarioId::G1PoseReachNominal,
    ] {
        for rig in [
            StereoRigMode::Mono,
            StereoRigMode::WristStereo,
            StereoRigMode::CeilingStereo,
            StereoRigMode::DualStereo,
        ] {
            let mut cfg = short(id, 0.2);
            cfg.stereo_rig = rig;
            cases.push(cfg);
        }
    }
    let mut changed = Vec::new();
    for cfg in &cases {
        let plain = canonical(
            &run_scenario_with(vg_sim::Cell::built_in(), cfg, RunOptions::default()).unwrap(),
        );
        let mut frames: Vec<CapturedEihFrame> = Vec::new();
        let mut steps = Counter::default();
        let runs = [
            (
                "frame sink",
                run_scenario_with(
                    vg_sim::Cell::built_in(),
                    cfg,
                    RunOptions::with_frame_sink(&mut frames),
                ),
            ),
            (
                "step sink",
                run_scenario_with(
                    vg_sim::Cell::built_in(),
                    cfg,
                    RunOptions::with_step_sink(&mut steps),
                ),
            ),
        ];
        for (sink, log) in runs {
            if canonical(&log.unwrap()) != plain {
                changed.push(format!("{:?} {:?}: {sink}", cfg.id, cfg.stereo_rig));
            }
        }
    }
    assert!(changed.is_empty(), "a sink changed the run: {changed:#?}");
}

#[test]
fn breaking_from_the_sink_cancels_the_run() {
    for id in [ScenarioId::G7DomeConveyorWobble, ScenarioId::E0PbvsConverge] {
        let cfg = short(id, 0.4);
        let mut sink = Counter {
            cancel_at: Some(3),
            ..Counter::default()
        };
        let err = run_scenario_with(
            vg_sim::Cell::built_in(),
            &cfg,
            RunOptions::with_step_sink(&mut sink),
        )
        .unwrap_err();
        assert!(err.downcast_ref::<RunCancelled>().is_some(), "{err}");
        assert_eq!(sink.steps, vec![0, 1, 2, 3], "no step after the break");
    }
}

/// Runs `job` and sets its flag from another thread while it works.
fn cancelled<T: std::fmt::Debug>(job: impl FnOnce(&CancelFlag) -> anyhow::Result<T>) {
    let flag = CancelFlag::default();
    let from_outside = flag.clone();
    let error = std::thread::scope(|s| {
        s.spawn(move || {
            std::thread::sleep(Duration::from_millis(200));
            from_outside.cancel();
        });
        job(&flag).expect_err("it is far from done after 200 ms")
    });
    assert!(error.downcast_ref::<RunCancelled>().is_some(), "{error}");
}

/// Each of these would take minutes.
#[test]
fn a_cancel_flag_ends_a_run_a_sweep_and_a_monte_carlo_study() {
    let mut contour = short(ScenarioId::E4EyeInHandContourFollow, 30.0);
    contour.dt_s = 0.001;
    contour.timing.camera_fps = 200.0;
    cancelled(|flag| {
        let mut flag = flag.clone();
        let opts = RunOptions::with_step_sink(&mut flag);
        run_scenario_with(vg_sim::Cell::built_in(), &contour, opts)
    });
    cancelled(|flag| run_sweep_with(&contour, &[0.0, 20.0], flag));

    let reach = ScenarioConfig::preset(ScenarioId::G1PoseReachNominal);
    cancelled(|flag| {
        run_pose_reach_monte_carlo_with(&reach, &LawVariant::all(), 100_000, 1000, flag)
    });
}
