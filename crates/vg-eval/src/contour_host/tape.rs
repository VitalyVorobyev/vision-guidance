//! A recording is the list of calls: fresh objects that get the same calls must answer the same, to
//! the last bit.

use std::cell::RefCell;

use nalgebra::Isometry3;
use vg_perception::GlobalPoseProposal;
use vg_runtime::{
    ContourFrame, ContourGuide, ContourPerceiver, ContourUpdate, GuideCommand, ProposalOutcome,
    RobotState, WristImages,
};
use vg_sim::Cell;
use vision_metrology::Image;

use crate::scenarios::{ScenarioConfig, ScenarioId};

/// One call with its arguments and its answer. The text of an answer has every digit of its numbers.
pub(super) enum Call {
    State(RobotState),
    Perceive {
        capture_time_s: f64,
        world_se3_camera: Isometry3<f64>,
        left: Image<u8>,
        right: Option<(Image<u8>, [Isometry3<f64>; 2])>,
        answer: String,
    },
    Check {
        t_now_s: f64,
        proposed_at_s: f64,
        proposal: GlobalPoseProposal,
        answer: String,
    },
    Update(f64, Box<ContourUpdate>),
    Command(f64, GuideCommand),
}

impl Call {
    pub(super) fn perceive(frame: &ContourFrame<'_>, answer: &ContourUpdate) -> Self {
        let (left, right) = match frame.images {
            WristImages::One(image) => (image, None),
            WristImages::Pair {
                left,
                right,
                world_se3_eyes,
            } => (left, Some((right.clone(), world_se3_eyes))),
        };
        Self::Perceive {
            capture_time_s: frame.capture_time_s,
            world_se3_camera: frame.world_se3_camera,
            left: left.clone(),
            right,
            answer: format!("{answer:?}"),
        }
    }

    pub(super) fn check(
        t_now_s: f64,
        proposed_at_s: f64,
        proposal: &GlobalPoseProposal,
        answer: &ProposalOutcome,
    ) -> Self {
        Self::Check {
            t_now_s,
            proposed_at_s,
            proposal: proposal.clone(),
            answer: format!("{answer:?}"),
        }
    }
}

/// The objects before their first call, and all calls.
struct Tape {
    guide: ContourGuide,
    perceiver: Option<ContourPerceiver>,
    calls: Vec<Call>,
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

pub(super) fn record(call: impl FnOnce() -> Call) {
    TAPE.with_borrow_mut(|tape| {
        if let Some(Some(tape)) = tape {
            tape.calls.push(call());
        }
    });
}

fn recorded(cfg: &ScenarioConfig) -> Tape {
    TAPE.set(Some(None));
    crate::run_scenario_with(Cell::built_in(), cfg, crate::RunOptions::default()).unwrap();
    TAPE.take().flatten().expect("a contour run")
}

/// Give the calls of `cfg` to fresh objects and compare. Returns the numbers of images, of pairs, of
/// accepted proposals and of commands.
fn replay(cfg: &ScenarioConfig) -> [usize; 4] {
    let tape = recorded(cfg);
    let (mut guide, mut perceiver) = (tape.guide, tape.perceiver.expect("a run on images"));
    let mut counts = [0; 4];
    for call in tape.calls {
        match call {
            Call::State(state) => guide.push_robot_state(state).unwrap(),
            Call::Perceive {
                capture_time_s,
                world_se3_camera,
                left,
                right,
                answer,
            } => {
                counts[0] += 1;
                counts[1] += usize::from(right.is_some());
                assert_eq!(
                    guide.camera_pose_at(capture_time_s).unwrap(),
                    world_se3_camera
                );
                let images = match &right {
                    Some((right, eyes)) => {
                        assert_eq!(guide.stereo_poses_at(capture_time_s).unwrap(), *eyes);
                        WristImages::Pair {
                            left: &left,
                            right,
                            world_se3_eyes: *eyes,
                        }
                    }
                    None => WristImages::One(&left),
                };
                let frame = ContourFrame {
                    capture_time_s,
                    world_se3_camera,
                    images,
                };
                let update = perceiver.perceive(&frame).unwrap();
                assert!(
                    format!("{update:?}") == answer,
                    "image at {capture_time_s} s"
                );
            }
            Call::Check {
                t_now_s,
                proposed_at_s,
                proposal,
                answer,
            } => {
                let outcome = perceiver.check_proposal(t_now_s, proposed_at_s, &proposal);
                let outcome = outcome.unwrap();
                counts[2] += usize::from(matches!(outcome, ProposalOutcome::Accepted(_)));
                assert!(format!("{outcome:?}") == answer, "proposal at {t_now_s} s");
            }
            Call::Update(t_s, update) => guide.push_update(t_s, *update).unwrap(),
            Call::Command(t_s, command) => {
                counts[3] += 1;
                let again = guide.command(t_s).unwrap();
                assert_eq!(format!("{again:?}"), format!("{command:?}"), "{t_s} s");
            }
        }
    }
    counts
}

#[test]
fn a_recorded_run_with_one_camera_gives_the_same_commands() {
    let cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    let [images, pairs, _, commands] = replay(&cfg);
    assert!(
        images > 50 && pairs == 0 && commands > 200,
        "{images} {commands}"
    );
}

#[test]
fn a_recorded_run_with_a_stereo_pair_gives_the_same_commands() {
    let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    cfg.stereo_rig = vg_core::StereoRigMode::WristStereo;
    let [images, pairs, _, commands] = replay(&cfg);
    assert!(
        images > 50 && pairs == images && commands > 200,
        "{images} {commands}"
    );
}

/// The run with a proposal of the fixed camera that is accepted.
#[test]
fn a_recorded_run_with_a_recovery_gives_the_same_commands() {
    let cfg = ScenarioConfig::preset(ScenarioId::E3MultirateOcclusionRecovery);
    let [images, _, accepted, commands] = replay(&cfg);
    assert!(
        images > 50 && accepted > 0 && commands > 200,
        "{images} {accepted} {commands}"
    );
}
