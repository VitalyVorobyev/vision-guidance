//! A recording is the list of calls: fresh objects that get the same calls must answer the same, to
//! the last bit.

use std::cell::RefCell;
use std::fmt::Debug;

use nalgebra::Isometry3;
use vg_control::LaserGuidancePhase;
use vg_runtime::{RobotState, SeamFrame, SeamGuide, SeamPerceiver, SeamStart, SeamUpdate, Stripe};
use vision_metrology::Image;

use crate::scenarios::{ScenarioConfig, ScenarioId};

/// One call with its arguments.
#[derive(Clone)]
pub(super) enum Call {
    Approach(SeamStart),
    State(RobotState),
    Perceive(Box<Taken>),
    /// The update as it was before, and the overhead image with its time stamp.
    Overhead(Box<(SeamUpdate, f64, Image<u8>)>),
    Update(f64, Box<SeamUpdate>),
    Command(f64),
    Restart,
}

/// The arguments of a [`SeamFrame`] with an image.
#[derive(Clone)]
pub(super) struct Taken {
    capture_time_s: f64,
    world_se3_camera: Isometry3<f64>,
    image: Image<u8>,
}

impl Call {
    pub(super) fn perceive(frame: &SeamFrame<'_>) -> Self {
        let Stripe::Image(image) = frame.stripe else {
            unreachable!("the simulator renders images")
        };
        Self::Perceive(Box::new(Taken {
            capture_time_s: frame.capture_time_s,
            world_se3_camera: frame.world_se3_camera,
            image: image.clone(),
        }))
    }

    pub(super) fn overhead(update: &SeamUpdate, capture_time_s: f64, image: &Image<u8>) -> Self {
        Self::Overhead(Box::new((update.clone(), capture_time_s, image.clone())))
    }
}

/// The objects before their first call, and all calls with the text of each answer, which has every
/// digit of its numbers.
struct Tape {
    guide: SeamGuide,
    perceiver: SeamPerceiver,
    calls: Vec<(Call, String)>,
}

thread_local! {
    /// The recording of the run on this thread; `None` inside if the run has not started.
    static TAPE: RefCell<Option<Option<Tape>>> = const { RefCell::new(None) };
}

pub(super) fn start(guide: &SeamGuide, perceiver: &SeamPerceiver) {
    TAPE.with_borrow_mut(|tape| {
        if let Some(tape) = tape {
            *tape = Some(Tape {
                guide: guide.clone(),
                perceiver: perceiver.clone(),
                calls: Vec::new(),
            });
        }
    });
}

/// The call for [`record`], if this run is recorded.
pub(super) fn prepare(call: impl FnOnce() -> Call) -> Option<Call> {
    TAPE.with_borrow(|tape| matches!(tape, Some(Some(_))).then(call))
}

pub(super) fn record(call: Option<Call>, answer: &impl Debug) {
    TAPE.with_borrow_mut(|tape| {
        if let (Some(Some(tape)), Some(call)) = (tape, call) {
            tape.calls.push((call, format!("{answer:?}")));
        }
    });
}

/// The first `seconds` of the preset `id`, with what else is said in `change`.
fn recorded(id: ScenarioId, seconds: f64, change: impl FnOnce(&mut ScenarioConfig)) -> Tape {
    let mut cfg = ScenarioConfig::preset(id);
    cfg.duration_s = seconds;
    change(&mut cfg);
    TAPE.set(Some(None));
    let run = crate::run_laser_scenario(&cfg);
    let tape = TAPE.take().flatten().expect("a seam run");
    run.unwrap();
    tape
}

/// The answers of a run, and the phase of the guide after each command.
struct Played {
    answers: Vec<String>,
    phases: Vec<LaserGuidancePhase>,
}

impl Tape {
    /// What fresh objects answer to `calls`.
    fn play<'a>(&self, calls: impl IntoIterator<Item = &'a Call>) -> Played {
        let mut guide = self.guide.clone();
        let mut perceiver = self.perceiver.clone();
        let mut phases = Vec::new();
        let mut answer = |call: &Call| match call {
            Call::Approach(start) => format!("{:?}", guide.approach(start)),
            Call::State(state) => format!("{:?}", guide.push_robot_state(state.clone())),
            Call::Perceive(taken) => {
                let pose = guide.camera_pose_at(taken.capture_time_s).unwrap().value;
                assert_eq!(pose, taken.world_se3_camera);
                let frame = SeamFrame {
                    capture_time_s: taken.capture_time_s,
                    world_se3_camera: pose,
                    stripe: Stripe::Image(&taken.image),
                };
                format!("{:?}", perceiver.perceive(&frame))
            }
            Call::Overhead(call) => {
                let (mut update, t_s, image) = (**call).clone();
                let answer = perceiver.check_overhead(&mut update, t_s, &image);
                format!("{:?}", (&answer, &update))
            }
            Call::Update(t_s, update) => {
                format!("{:?}", guide.push_update(*t_s, (**update).clone()))
            }
            Call::Command(t_s) => {
                let answer = format!("{:?}", guide.command(*t_s));
                phases.push(guide.phase());
                answer
            }
            Call::Restart => {
                perceiver.restart();
                format!("{:?}", guide.restart())
            }
        };
        let answers = calls.into_iter().map(&mut answer).collect();
        Played { answers, phases }
    }

    /// Fresh objects must answer as those of the recorded run. Returns the phases in their order.
    fn check(&self) -> Vec<LaserGuidancePhase> {
        let again = self.play(self.calls.iter().map(|(call, _)| call));
        assert_eq!(again.answers.len(), self.calls.len());
        for (i, ((_, answer), again)) in self.calls.iter().zip(&again.answers).enumerate() {
            assert!(answer == again, "call {i}:\n{answer}\n{again}");
        }
        let mut phases = again.phases;
        phases.dedup();
        phases
    }

    fn count(&self, kind: impl Fn(&Call, &str) -> bool) -> usize {
        self.calls.iter().filter(|(c, a)| kind(c, a)).count()
    }

    /// Commands with this status.
    fn commands(&self, status: &str) -> usize {
        let status = format!("status: {status},");
        self.count(|call, answer| matches!(call, Call::Command(_)) && answer.contains(&status))
    }
}

use LaserGuidancePhase::{Approaching, Searching, Tracking};

#[test]
fn a_recorded_run_from_the_overhead_view_gives_the_same_commands() {
    let tape = recorded(ScenarioId::E5OverheadGuidedLaserLock, 4.5, |_| ());
    assert_eq!(
        tape.count(|call, _| matches!(call, Call::Approach(_))),
        1,
        "the overhead view gives the start"
    );
    let phases = tape.check();
    assert_eq!(phases.first(), Some(&Approaching));
    assert_eq!(phases.last(), Some(&Tracking));
    assert!(tape.commands("Approaching") > 20 && tape.commands("Tracking") > 50);
}

#[test]
fn a_recorded_search_gives_the_same_commands() {
    let tape = recorded(ScenarioId::E5BlindSearchAndLock, 5.4, |_| ());
    assert_eq!(tape.check(), [Searching, Tracking]);
    assert!(tape.commands("Searching") > 50 && tape.commands("Tracking") > 50);
}

#[test]
fn a_recorded_fault_of_the_calibration_gives_the_same_commands() {
    let tape = recorded(ScenarioId::E5CrossSensorCalibWatchdog, 1.0, |_| ());
    tape.check();
    let stop = "stop_cause: Some(CalibrationFault)";
    let first = |kind: &dyn Fn(&Call, &str) -> bool| {
        let mut calls = tape.calls.iter();
        calls.position(|(call, answer)| kind(call, answer)).unwrap()
    };
    let is_fault = |update: &SeamUpdate| update.calibration_fault.is_some();
    // The third overhead image shows the fault, and the arm stops when its update has arrived.
    let found = first(&|call, answer| {
        matches!(call, Call::Overhead(_)) && answer.contains("calibration_fault: Some(")
    });
    let told = first(&|call, _| matches!(call, Call::Update(_, update) if is_fault(update)));
    let stopped = first(&|_, answer| answer.contains(stop));
    assert!(found < told && told < stopped, "{found} {told} {stopped}");
    let images = tape.calls[..=found].iter();
    let images = images.filter(|(call, _)| matches!(call, Call::Overhead(_)));
    assert_eq!(images.count(), 3);
}

/// The run that ends in a latched stop, because the line is covered. Then input that is refused, a
/// restart, and the first half second of the run once more, in its old time base.
#[test]
fn a_stop_an_error_and_a_restart_are_repeated_too() {
    let mut tape = recorded(ScenarioId::E5TiltedPlaneLaser, 1.5, |cfg| {
        cfg.render_occlusion_window = Some((0.6, 1.5));
    });
    let stopped = |answer: &str| answer.contains("status: Stopped");
    assert!(stopped(&tape.calls.last().unwrap().1));
    tape.check();

    let run: Vec<Call> = tape.calls.iter().map(|(call, _)| call.clone()).collect();
    let first_half = run
        .iter()
        .position(|c| matches!(c, Call::Command(t_s) if *t_s >= 0.5));
    let old_update = run.iter().find(|c| matches!(c, Call::Update(..))).unwrap();
    let old_image = run
        .iter()
        .rfind(|c| matches!(c, Call::Perceive(_)))
        .unwrap();
    let mut script = run.clone();
    script.push(old_image.clone());
    script.push(Call::State(RobotState {
        t_s: 1000.0,
        q: vec![0.0; 5],
    }));
    script.push(old_update.clone());
    script.push(Call::Command(f64::NAN));
    script.push(Call::Restart);
    script.extend_from_slice(&run[..first_half.unwrap()]);
    let answers = tape.play(&script).answers;
    tape.calls = script.into_iter().zip(answers).collect();

    let errors = tape.count(|_, answer| answer.starts_with("Err("));
    assert!(tape.count(|_, answer| stopped(answer)) > 0 && errors == 4);
    let restart = run.len() + 4;
    assert!(matches!(tape.calls[restart].0, Call::Restart));
    let after = &tape.calls[restart + 1..];
    let moves = after.iter().filter(|(_, a)| a.contains("status: Tracking"));
    assert!(moves.count() > 20);
    assert!(!after.iter().any(|(_, answer)| stopped(answer)));
    tape.check();
}
