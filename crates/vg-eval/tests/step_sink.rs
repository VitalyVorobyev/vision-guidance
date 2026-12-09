//! The per-step sink observes a run without changing it, and can cancel it.

use std::ops::ControlFlow;

use serde_json::Value;
use vg_core::StepRecord;
use vg_eval::{RunCancelled, RunOptions, ScenarioConfig, ScenarioId, StepSink, run_scenario_with};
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
        let plain = run_scenario_with(&cfg, RunOptions::default()).unwrap();
        let mut sink = Counter::default();
        let live = run_scenario_with(&cfg, RunOptions::with_step_sink(&mut sink)).unwrap();
        assert_eq!(canonical(&plain), canonical(&live), "{id:?}");
        assert_eq!(sink.steps, (0..live.steps.len()).collect::<Vec<_>>());
        assert_eq!(sink.images > 0, images, "{id:?}: images {}", sink.images);
    }
}

#[test]
fn breaking_from_the_sink_cancels_the_run() {
    for id in [ScenarioId::G7DomeConveyorWobble, ScenarioId::E0PbvsConverge] {
        let cfg = short(id, 0.4);
        let mut sink = Counter {
            cancel_at: Some(3),
            ..Counter::default()
        };
        let err = run_scenario_with(&cfg, RunOptions::with_step_sink(&mut sink)).unwrap_err();
        assert!(err.downcast_ref::<RunCancelled>().is_some(), "{err}");
        assert_eq!(sink.steps, vec![0, 1, 2, 3], "no step after the break");
    }
}
