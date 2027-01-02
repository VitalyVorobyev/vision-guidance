//! A recording is the list of calls: fresh objects that get the same calls must answer the same, to
//! the last bit.

use std::cell::RefCell;
use std::fmt::Debug;

use nalgebra::Isometry3;
use vg_core::ObservationStatus;
use vg_runtime::{
    PartFollowFrame, PartFollowGuide, PartFollowPerceiver, PartFollowUpdate, PartView, RobotState,
};
use vision_metrology::Image;

use crate::scenarios::{ScenarioConfig, ScenarioId};

/// One call with its arguments.
#[derive(Clone)]
pub(super) enum Call {
    State(RobotState),
    Perceive(Box<Taken>),
    NotFound(Box<Taken>, ObservationStatus, Option<String>),
    Update(f64, Box<PartFollowUpdate>),
    Command(f64),
    Restart,
}

/// The arguments of a [`PartFollowFrame`], and the pose to begin from if the host gave one.
#[derive(Clone)]
pub(super) struct Taken {
    capture_time_s: f64,
    view: PartView,
    image: Image<u8>,
    camera_se3_part: Option<Isometry3<f64>>,
}

impl Call {
    pub(super) fn perceive(
        frame: &PartFollowFrame<'_>,
        camera_se3_part: Option<Isometry3<f64>>,
    ) -> Self {
        Self::Perceive(Box::new(Taken::of(frame, camera_se3_part)))
    }
}

impl Taken {
    pub(super) fn of(frame: &PartFollowFrame<'_>, camera_se3_part: Option<Isometry3<f64>>) -> Self {
        Self {
            capture_time_s: frame.capture_time_s,
            view: frame.view.clone(),
            image: frame.image.clone(),
            camera_se3_part,
        }
    }
}

/// The objects before their first call, and all calls with the text of each answer, which has every
/// digit of its numbers.
struct Tape {
    guide: PartFollowGuide,
    perceiver: PartFollowPerceiver,
    calls: Vec<(Call, String)>,
}

thread_local! {
    /// The recording of the run on this thread; `None` inside if the run has not started.
    static TAPE: RefCell<Option<Option<Tape>>> = const { RefCell::new(None) };
}

pub(super) fn start(guide: &PartFollowGuide, perceiver: &PartFollowPerceiver) {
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
    let run = crate::run_object_follow(&cfg);
    let tape = TAPE.take().flatten().expect("a part-following run");
    run.unwrap();
    tape
}

impl Tape {
    /// What fresh objects answer to `calls`.
    fn play<'a>(&self, calls: impl IntoIterator<Item = &'a Call>) -> Vec<String> {
        let mut guide = self.guide.clone();
        let mut perceiver = self.perceiver.clone();
        let mut answer = |call: &Call| match call {
            Call::State(state) => format!("{:?}", guide.push_robot_state(state.clone())),
            Call::Perceive(taken) | Call::NotFound(taken, ..) => {
                // What the guide knows of the exposure comes from the replay, and not from the tape.
                let view = guide.view_at(taken.capture_time_s).unwrap().value;
                assert_eq!(format!("{view:?}"), format!("{:?}", taken.view));
                let frame = PartFollowFrame {
                    capture_time_s: taken.capture_time_s,
                    view: &view,
                    image: &taken.image,
                };
                let answer = match (call, &taken.camera_se3_part) {
                    (Call::NotFound(_, status, why), _) => {
                        perceiver.not_found(&frame, *status, why.clone())
                    }
                    (_, Some(from)) => perceiver.perceive_from(&frame, from),
                    (_, None) => perceiver.perceive(&frame),
                };
                format!("{answer:?}")
            }
            Call::Update(t_s, update) => {
                format!("{:?}", guide.push_update(*t_s, (**update).clone()))
            }
            Call::Command(t_s) => format!("{:?}", guide.command(*t_s)),
            Call::Restart => {
                perceiver.restart();
                format!("{:?}", guide.restart())
            }
        };
        calls.into_iter().map(&mut answer).collect()
    }

    /// Fresh objects must answer as those of the recorded run.
    fn check(&self) {
        let again = self.play(self.calls.iter().map(|(call, _)| call));
        assert_eq!(again.len(), self.calls.len());
        for (i, ((_, answer), again)) in self.calls.iter().zip(&again).enumerate() {
            assert!(answer == again, "call {i}:\n{answer}\n{again}");
        }
    }

    fn count(&self, kind: impl Fn(&Call, &str) -> bool) -> usize {
        self.calls.iter().filter(|(c, a)| kind(c, a)).count()
    }

    /// Commands with this status.
    fn commands(&self, status: &str) -> usize {
        let status = format!("status: {status},");
        self.count(|call, answer| matches!(call, Call::Command(_)) && answer.contains(&status))
    }

    /// Images in which the part was searched for, and those in which it was tracked.
    fn searched_and_tracked(&self) -> [usize; 2] {
        ["search: Some(", "search: None"].map(|how| {
            self.count(|call, answer| matches!(call, Call::Perceive(_)) && answer.contains(how))
        })
    }
}

#[test]
fn a_recorded_run_with_the_wrist_camera_gives_the_same_commands() {
    let tape = recorded(ScenarioId::G7DomeConveyorWobble, 0.5, |_| ());
    tape.check();
    let [searched, tracked] = tape.searched_and_tracked();
    assert!(searched >= 1 && tracked > 5, "{searched} {tracked}");
    let moves = tape.commands("Tracking");
    assert!(moves > 20, "{moves}");
}

#[test]
fn a_recorded_run_with_the_fixed_camera_gives_the_same_commands() {
    let tape = recorded(ScenarioId::G8StaticGuideOccluded, 0.8, |_| ());
    tape.check();
    let hides = |call: &Call| {
        matches!(call, Call::Perceive(taken) if taken.view.arm.as_ref().is_some_and(|arm| {
            !arm.occluders.boxes.is_empty()
        }))
    };
    assert!(
        tape.count(|call, _| hides(call)) > 5,
        "the arm is predicted"
    );
    // The way is long, so the arm goes as fast as it may.
    let moves = tape.commands("LimitSaturated");
    assert!(moves > 20, "{moves}");
}

/// The run that ends in a latched stop, because the part is covered. Then input that is refused, a
/// restart, and the first part of the run once more, in its old time base.
#[test]
fn a_stop_an_error_and_a_restart_are_repeated_too() {
    let mut tape = recorded(ScenarioId::G7DomeConveyorWobble, 0.9, |cfg| {
        cfg.render_occlusion_window = Some((0.3, 0.9));
        let follow = cfg.object_follow_mut().expect("a part-following run");
        (follow.follow.max_coast_s, follow.follow.max_dropout_s) = (0.15, 0.3);
    });
    let stopped = |answer: &str| answer.contains("status: Stopped");
    assert!(stopped(&tape.calls.last().unwrap().1));
    tape.check();

    let run: Vec<Call> = tape.calls.iter().map(|(call, _)| call.clone()).collect();
    let first_part = run
        .iter()
        .position(|c| matches!(c, Call::Command(t_s) if *t_s >= 0.3))
        .unwrap();
    let old_update = run.iter().find(|c| matches!(c, Call::Update(..)));
    let mut script = run.clone();
    script.push(Call::State(RobotState {
        t_s: 1000.0,
        q: vec![0.0; 5],
    }));
    script.extend(old_update.cloned());
    script.push(Call::Command(f64::NAN));
    script.push(Call::Restart);
    script.extend_from_slice(&run[..first_part]);
    let answers = tape.play(&script);
    tape.calls = script.into_iter().zip(answers).collect();

    let errors = tape.count(|_, answer| answer.starts_with("Err("));
    assert!(tape.count(|_, answer| stopped(answer)) > 0);
    assert_eq!(errors, 3);
    let restart = run.len() + 3;
    assert!(matches!(tape.calls[restart].0, Call::Restart));
    let after = &tape.calls[restart + 1..];
    let moves = after.iter().filter(|(_, a)| a.contains("status: Tracking"));
    assert!(moves.count() > 10);
    assert!(!after.iter().any(|(_, answer)| stopped(answer)));
}
