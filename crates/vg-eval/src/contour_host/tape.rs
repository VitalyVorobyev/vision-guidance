//! A recording is the list of calls: fresh objects that get the same calls must answer the same, to
//! the last bit.

use std::cell::RefCell;
use std::fmt::Debug;

use nalgebra::Isometry3;
use vg_perception::GlobalPoseProposal;
use vg_runtime::{
    ContourFrame, ContourGuide, ContourPerceiver, ContourUpdate, RobotState, WristImages,
};
use vg_sim::Cell;
use vision_metrology::Image;

use crate::scenarios::{ScenarioConfig, ScenarioId};

/// One call with its arguments.
#[derive(Clone)]
pub(super) enum Call {
    State(RobotState),
    Perceive(Box<Taken>),
    Check(f64, f64, Box<GlobalPoseProposal>),
    Update(f64, Box<ContourUpdate>),
    Command(f64),
    Restart,
}

/// The arguments of a [`ContourFrame`].
#[derive(Clone)]
pub(super) struct Taken {
    capture_time_s: f64,
    world_se3_camera: Isometry3<f64>,
    left: Image<u8>,
    right: Option<(Image<u8>, [Isometry3<f64>; 2])>,
}

impl Call {
    pub(super) fn perceive(frame: &ContourFrame<'_>) -> Self {
        let (left, right) = match frame.images {
            WristImages::One(image) => (image, None),
            WristImages::Pair {
                left,
                right,
                world_se3_eyes,
            } => (left, Some((right.clone(), world_se3_eyes))),
        };
        Self::Perceive(Box::new(Taken {
            capture_time_s: frame.capture_time_s,
            world_se3_camera: frame.world_se3_camera,
            left: left.clone(),
            right,
        }))
    }
}

/// The objects before their first call, and all calls with the text of each answer, which has every
/// digit of its numbers.
struct Tape {
    guide: ContourGuide,
    perceiver: Option<ContourPerceiver>,
    calls: Vec<(Call, String)>,
}

thread_local! {
    /// The recording of the run on this thread; `None` inside if the run has not started.
    static TAPE: RefCell<Option<Option<Tape>>> = const { RefCell::new(None) };
}

pub(super) fn start(guide: &ContourGuide, perceiver: Option<&ContourPerceiver>) {
    TAPE.with_borrow_mut(|tape| {
        if let Some(tape) = tape {
            *tape = Some(Tape {
                guide: guide.clone(),
                perceiver: perceiver.cloned(),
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

fn recorded(id: ScenarioId, change: impl FnOnce(&mut ScenarioConfig)) -> Tape {
    let mut cfg = ScenarioConfig::preset(id);
    change(&mut cfg);
    TAPE.set(Some(None));
    crate::run_scenario_with(Cell::built_in(), &cfg, crate::RunOptions::default()).unwrap();
    TAPE.take().flatten().expect("a contour run")
}

impl Tape {
    /// The answers of fresh objects to `calls`.
    fn play<'a>(&self, calls: impl IntoIterator<Item = &'a Call>) -> Vec<String> {
        let mut guide = self.guide.clone();
        let mut perceiver = self.perceiver.clone().expect("a run on images");
        let mut answer = |call: &Call| match call {
            Call::State(state) => format!("{:?}", guide.push_robot_state(state.clone())),
            Call::Perceive(taken) => {
                let t_s = taken.capture_time_s;
                let pose = guide.camera_pose_at(t_s).unwrap().value;
                assert_eq!(pose, taken.world_se3_camera);
                let left = &taken.left;
                let images = match &taken.right {
                    Some((right, eyes)) => {
                        let poses = guide.stereo_poses_at(t_s).unwrap().value;
                        assert_eq!(poses, *eyes);
                        WristImages::Pair {
                            left,
                            right,
                            world_se3_eyes: *eyes,
                        }
                    }
                    None => WristImages::One(left),
                };
                let frame = ContourFrame {
                    capture_time_s: t_s,
                    world_se3_camera: pose,
                    images,
                };
                format!("{:?}", perceiver.perceive(&frame))
            }
            Call::Check(t_now_s, proposed_at_s, proposal) => {
                let outcome = perceiver.check_proposal(*t_now_s, *proposed_at_s, proposal);
                format!("{outcome:?}")
            }
            Call::Update(t_s, update) => {
                format!("{:?}", guide.push_update(*t_s, (**update).clone()))
            }
            Call::Command(t_s) => format!("{:?}", guide.command(*t_s)),
            Call::Restart => format!("{:?}", guide.restart()),
        };
        calls.into_iter().map(&mut answer).collect()
    }

    /// Fresh objects must answer as those of the recorded run.
    fn check(&self) {
        let again = self.play(self.calls.iter().map(|(call, _)| call));
        for (i, ((_, answer), again)) in self.calls.iter().zip(&again).enumerate() {
            assert!(answer == again, "call {i}:\n{answer}\n{again}");
        }
    }

    fn count(&self, kind: impl Fn(&Call, &str) -> bool) -> usize {
        self.calls.iter().filter(|(c, a)| kind(c, a)).count()
    }

    fn images(&self) -> usize {
        self.count(|call, _| matches!(call, Call::Perceive(_)))
    }
}

#[test]
fn a_recorded_run_with_one_camera_gives_the_same_commands() {
    let tape = recorded(ScenarioId::E4EyeInHandContourFollow, |_| ());
    assert!(tape.images() > 50);
    tape.check();
}

#[test]
fn a_recorded_run_with_a_stereo_pair_gives_the_same_commands() {
    let tape = recorded(ScenarioId::E4EyeInHandContourFollow, |cfg| {
        cfg.stereo_rig = vg_core::StereoRigMode::WristStereo;
    });
    let pairs =
        tape.count(|call, _| matches!(call, Call::Perceive(taken) if taken.right.is_some()));
    assert!(pairs > 50 && pairs == tape.images());
    tape.check();
}

/// The run with a proposal of the fixed camera that is accepted.
#[test]
fn a_recorded_run_with_a_recovery_gives_the_same_commands() {
    let tape = recorded(ScenarioId::E3MultirateOcclusionRecovery, |_| ());
    assert!(tape.count(|_, answer| answer.starts_with("Ok(Accepted(")) > 0);
    tape.check();
}

/// The run that ends in a latched stop. Then input that is refused, a restart, and the first second of
/// the run once more, in its old time base.
#[test]
fn a_stop_an_error_and_a_restart_are_repeated_too() {
    let mut tape = recorded(ScenarioId::E4OcclusionHoldStop, |_| ());
    let stopped = |answer: &str| answer.contains("status: Stopped");
    assert!(stopped(&tape.calls.last().unwrap().1));
    tape.check();

    let run: Vec<Call> = tape.calls.iter().map(|(call, _)| call.clone()).collect();
    let first_second = run
        .iter()
        .position(|c| matches!(c, Call::Command(t_s) if *t_s >= 1.0));
    let mut script = run.clone();
    script.push(Call::State(RobotState {
        t_s: 1000.0,
        q: vec![0.0; 5],
    }));
    script.push(Call::Command(f64::NAN));
    script.push(Call::Restart);
    script.extend_from_slice(&run[..first_second.unwrap()]);
    let answers = tape.play(&script);
    tape.calls = script.into_iter().zip(answers).collect();

    let errors = tape.count(|_, answer| answer.starts_with("Err("));
    assert!(tape.count(|_, answer| stopped(answer)) > 0 && errors == 2);
    let restart = run.len() + 2;
    assert!(matches!(tape.calls[restart].0, Call::Restart));
    let after = &tape.calls[restart + 1..];
    assert!(
        after
            .iter()
            .any(|(_, answer)| answer.contains("status: Tracking"))
    );
    assert!(!after.iter().any(|(_, answer)| stopped(answer)));
    tape.check();
}
