//! A recording is the list of calls: fresh objects that get the same calls must answer the same, to
//! the last bit.

use std::cell::RefCell;
use std::fmt::Debug;

use nalgebra::Isometry3;
use vg_control::GuidanceLawKind;
use vg_core::{ExperimentLog, StereoRigMode};
use vg_runtime::{
    PartImages, PoseReachFrame, PoseReachGuide, PoseReachPerceiver, PoseReachUpdate, RobotState,
    WristImages,
};
use vg_sim::Cell;
use vision_metrology::Image;

use crate::pose_reach::PoseReachSpec;
use crate::scenarios::{ScenarioConfig, ScenarioId};

/// One call with its arguments.
#[derive(Clone)]
pub(super) enum Call {
    State(RobotState),
    Perceive(Box<Taken>),
    Update(f64, Box<PoseReachUpdate>),
    Command(f64),
    Restart,
}

/// The arguments of a [`PoseReachFrame`].
#[derive(Clone)]
pub(super) struct Taken {
    capture_time_s: f64,
    world_se3_camera: Isometry3<f64>,
    images: Vec<Image<u8>>,
    /// Of the wrist pair; `None` for two images from the fixed one.
    world_se3_eyes: Option<[Isometry3<f64>; 2]>,
}

impl Call {
    pub(super) fn perceive(frame: &PoseReachFrame<'_>) -> Self {
        let (images, world_se3_eyes) = match frame.images {
            PartImages::Wrist(WristImages::One(image)) => (vec![image], None),
            PartImages::Wrist(WristImages::Pair {
                left,
                right,
                world_se3_eyes,
            }) => (vec![left, right], Some(world_se3_eyes)),
            PartImages::FixedPair { left, right } => (vec![left, right], None),
        };
        Self::Perceive(Box::new(Taken {
            capture_time_s: frame.capture_time_s,
            world_se3_camera: frame.world_se3_camera,
            images: images.into_iter().cloned().collect(),
            world_se3_eyes,
        }))
    }
}

/// The objects before their first call, and all calls with the text of each answer, which has every
/// digit of its numbers.
struct Tape {
    guide: PoseReachGuide,
    perceiver: Option<PoseReachPerceiver>,
    calls: Vec<(Call, String)>,
}

thread_local! {
    /// The recording of the run on this thread; `None` inside if the run has not started.
    static TAPE: RefCell<Option<Option<Tape>>> = const { RefCell::new(None) };
}

pub(super) fn start(guide: &PoseReachGuide, perceiver: Option<&PoseReachPerceiver>) {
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

/// The first `seconds` of a run on images, if nothing else is said in `change`.
fn recorded(seconds: f64, law: GuidanceLawKind, change: impl FnOnce(&mut ScenarioConfig)) -> Tape {
    let mut cfg = ScenarioConfig::preset(ScenarioId::G1PoseReachNominal);
    cfg.duration_s = seconds;
    spec(&mut cfg).law = law;
    change(&mut cfg);
    record_run(&cfg).0
}

fn record_run(cfg: &ScenarioConfig) -> (Tape, ExperimentLog) {
    TAPE.set(Some(None));
    let log = crate::run_scenario_with(Cell::built_in(), cfg, crate::RunOptions::default());
    let tape = TAPE.take().flatten().expect("a pose-reach run");
    (tape, log.unwrap())
}

fn spec(cfg: &mut ScenarioConfig) -> &mut PoseReachSpec {
    cfg.pose_reach_mut().unwrap()
}

impl Tape {
    /// The answers of fresh objects to `calls`, with what the guide says of the goal after a command.
    fn play<'a>(&self, calls: impl IntoIterator<Item = &'a Call>) -> Vec<String> {
        let mut guide = self.guide.clone();
        let perceiver = self.perceiver.clone();
        let mut answer = |call: &Call| match call {
            Call::State(state) => format!("{:?}", guide.push_robot_state(state.clone())),
            Call::Perceive(taken) => {
                let t_s = taken.capture_time_s;
                let pose = guide.camera_pose_at(t_s).unwrap().value;
                assert_eq!(pose, taken.world_se3_camera);
                let images = match (&taken.images[..], taken.world_se3_eyes) {
                    ([left, right], Some(world_se3_eyes)) => {
                        let eyes = guide.stereo_poses_at(t_s).unwrap().value;
                        assert_eq!(eyes, world_se3_eyes);
                        PartImages::Wrist(WristImages::Pair {
                            left,
                            right,
                            world_se3_eyes,
                        })
                    }
                    ([left, right], None) => PartImages::FixedPair { left, right },
                    (images, _) => PartImages::Wrist(WristImages::One(&images[0])),
                };
                let frame = PoseReachFrame {
                    capture_time_s: t_s,
                    world_se3_camera: pose,
                    images,
                };
                let perceiver = perceiver.as_ref().expect("a run on images");
                format!("{:?}", perceiver.perceive(&frame))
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

    fn moves(&self) -> usize {
        self.count(|_, answer| answer.contains("status: Tracking"))
    }
}

#[test]
fn a_recorded_run_of_every_law_gives_the_same_commands() {
    for law in GuidanceLawKind::ALL {
        let tape = recorded(1.0, law, |_| ());
        assert!(tape.images() > 20 && tape.moves() > 50, "{law:?}");
        tape.check();
    }
}

#[test]
fn a_recorded_run_with_the_filter_gives_the_same_commands() {
    let tape = recorded(1.0, GuidanceLawKind::Ibvs, |cfg| {
        spec(cfg).use_estimator = true;
        // The filter bridges these images.
        cfg.timing.dropout_windows = vec![(0.4, 0.5)];
    });
    assert!(tape.images() > 20 && tape.moves() > 50);
    tape.check();
}

#[test]
fn a_recorded_run_with_a_stereo_pair_gives_the_same_commands() {
    for rig in [StereoRigMode::WristStereo, StereoRigMode::CeilingStereo] {
        let tape = recorded(0.5, GuidanceLawKind::Pbvs, |cfg| cfg.stereo_rig = rig);
        let of_wrist = |call: &Call, _: &str| matches!(call, Call::Perceive(taken) if taken.world_se3_eyes.is_some());
        let pairs = if rig.has_wrist_stereo() {
            tape.images()
        } else {
            0
        };
        assert_eq!(tape.count(of_wrist), pairs, "{rig:?}");
        assert!(tape.images() > 10 && tape.moves() > 20, "{rig:?}");
        tape.check();
    }
}

/// With both pairs the fixed one is asked only about an exposure that the wrist pair gave nothing for.
#[test]
fn the_fixed_pair_is_asked_when_the_wrist_pair_sees_nothing() {
    let tape = recorded(0.4, GuidanceLawKind::Pbvs, |cfg| {
        cfg.stereo_rig = StereoRigMode::DualStereo;
        cfg.render_occlusion_window = Some((0.1, 0.2));
    });
    let mut asked = std::collections::BTreeMap::new();
    for (call, answer) in &tape.calls {
        if let Call::Perceive(taken) = call {
            let of_wrist = taken.world_se3_eyes.is_some();
            let seen = answer.contains("status: Valid");
            let exposure = (taken.capture_time_s * 1e6) as i64;
            asked
                .entry(exposure)
                .or_insert_with(Vec::new)
                .push((of_wrist, seen));
        }
    }
    assert!(asked.values().any(|calls| calls.len() == 2));
    for calls in asked.values() {
        let (of_wrist, seen) = calls[0];
        assert!(of_wrist);
        assert_eq!(calls.len(), if seen { 1 } else { 2 });
    }
    tape.check();
}

/// The run that ends in a latched stop, because the part is covered. Then input that is refused, a
/// restart, and the first half second of the run once more, in its old time base.
#[test]
fn a_stop_an_error_and_a_restart_are_repeated_too() {
    let mut tape = recorded(1.5, GuidanceLawKind::Pbvs, |cfg| {
        cfg.render_occlusion_window = Some((0.6, 1.5));
    });
    let stopped = |answer: &str| answer.contains("status: Stopped");
    assert!(stopped(&tape.calls.last().unwrap().1));
    tape.check();

    let run: Vec<Call> = tape.calls.iter().map(|(call, _)| call.clone()).collect();
    let first_half = run
        .iter()
        .position(|c| matches!(c, Call::Command(t_s) if *t_s >= 0.5));
    let old = run.iter().find(|c| matches!(c, Call::Update(..))).unwrap();
    let mut script = run.clone();
    script.push(Call::State(RobotState {
        t_s: 1000.0,
        q: vec![0.0; 5],
    }));
    script.push(old.clone());
    script.push(Call::Command(f64::NAN));
    script.push(Call::Restart);
    script.extend_from_slice(&run[..first_half.unwrap()]);
    let answers = tape.play(&script);
    tape.calls = script.into_iter().zip(answers).collect();

    let errors = tape.count(|_, answer| answer.starts_with("Err("));
    assert!(tape.count(|_, answer| stopped(answer)) > 0 && errors == 3);
    let restart = run.len() + 3;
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

/// The guide says that the goal is reached without knowing the true pose. In the cell of the reference
/// run, with the noise of its image points and its delay, the camera is then there. The assumed calibration
/// of this run is the true one. The test `what_is_left_when_the_goal_is_reached` of `vg-runtime` measures
/// how near, and has the same limits.
#[test]
fn what_the_guide_calls_reached_is_the_goal() {
    for law in GuidanceLawKind::ALL
        .into_iter()
        .filter(|law| law.supports_estimator())
    {
        for seed in [1, 2, 3] {
            let mut cfg = ScenarioConfig::preset(ScenarioId::G1PoseReachReference);
            cfg.seed = seed;
            let task = spec(&mut cfg);
            (task.law, task.use_estimator) = (law, true);
            let (tape, log) = record_run(&cfg);
            let mut guide = tape.guide.clone();
            let mut reached_s = None;
            for (call, _) in &tape.calls {
                match call {
                    Call::State(state) => guide.push_robot_state(state.clone()).unwrap(),
                    Call::Update(t_s, update) => {
                        guide.push_update(*t_s, (**update).clone()).unwrap();
                    }
                    Call::Command(t_s) => {
                        guide.command(*t_s).unwrap();
                        let now = guide.goal_reached().map(|_| *t_s);
                        reached_s = reached_s.or(now);
                    }
                    Call::Perceive(_) | Call::Restart => unreachable!("a run without images"),
                }
            }
            let reached_s = reached_s.expect("the goal is reached");
            let step = log.steps.iter().find(|step| step.sim_time_s >= reached_s);
            let error = &step.unwrap().error;
            let (pos_mm, rot_deg) = (error.pose_pos_mm.unwrap(), error.pose_rot_deg.unwrap());
            let what = format!("{law:?}, seed {seed}, {reached_s} s: {pos_mm} mm, {rot_deg} deg");
            assert!(pos_mm < 0.6 && rot_deg < 0.2, "{what}");
        }
    }
}
