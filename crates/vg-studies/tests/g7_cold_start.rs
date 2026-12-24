//! G7 cold-start study: a short deterministic run (the N = 50 study is `vg-cli g7-cold-start`).

use vg_core::{ObjectDetectRefusal, WorkpieceLibrary};
use vg_eval::ScenarioId;
use vg_studies::{ColdStartConfig, ColdStartOutcome, run_cold_start_study};

#[test]
fn cold_start_study_classifies_and_is_deterministic() {
    let cfg = ColdStartConfig {
        trials: 2,
        ..ColdStartConfig::new(ScenarioId::G7DomeConveyorWobble)
    };
    let a = run_cold_start_study(&cfg, &WorkpieceLibrary::default()).expect("study");
    assert_eq!(a.right + a.ambiguous + a.wrong, 2);
    assert_eq!(a.wrong, 0, "{:?}", a.trials);
    assert!(
        a.trials
            .iter()
            .all(|t| t.outcome != ColdStartOutcome::Wrong)
    );
    let b = run_cold_start_study(&cfg, &WorkpieceLibrary::default()).expect("study");
    assert_eq!(a, b);
}

/// Scenes in which the search has no hypothesis near the right pose: the housing 173° off in yaw,
/// the dome one plate thickness too high, the snowflake two arms further.
#[test]
fn a_pose_far_from_every_hypothesis_is_found() {
    for (scenario, seed) in [
        (ScenarioId::G7HousingTurntable, 2_101_804),
        (ScenarioId::G7DomeConveyorWobble, 2_100_978),
        (ScenarioId::G7SnowflakeTurntableTilt, 2_100_766),
    ] {
        let cfg = ColdStartConfig {
            trials: 1,
            base_seed: seed,
            ..ColdStartConfig::new(scenario)
        };
        let r = run_cold_start_study(&cfg, &WorkpieceLibrary::default()).expect("study");
        assert_eq!(
            r.trials[0].outcome,
            ColdStartOutcome::Right,
            "{:?}",
            r.trials[0]
        );
    }
}

/// Domes partly outside the image, with a soft shadow beside the plate. A pose about 3 mm too high
/// fits the border of the shadow on two sides and passes every limit. The right pose fits much
/// better, but the tracker reaches it only from a start at the right height.
#[test]
fn the_border_of_a_shadow_does_not_lift_the_dome() {
    for seed in [2_110_460, 2_110_562] {
        let cfg = ColdStartConfig {
            trials: 1,
            base_seed: seed,
            in_view: Some([0.4, 0.9]),
            ..ColdStartConfig::new(ScenarioId::G7DomeConveyorWobble)
        };
        let r = run_cold_start_study(&cfg, &WorkpieceLibrary::default()).expect("study");
        let t = &r.trials[0];
        assert_eq!(t.outcome, ColdStartOutcome::Right, "{t:?}");
        let [mm, deg] = t.error_mm_deg.expect("a first pose");
        assert!(mm < 1.5 && deg < 1.0, "{t:?}");
    }
}

/// Snowflakes with more than 0.8 of their edges in the image. The first pose lies one arm beside the
/// part, mostly outside the image, and is refused. The image border is not the reason.
#[test]
fn a_wrong_pose_outside_the_image_does_not_blame_the_border() {
    for seed in [2_116_029, 2_116_438] {
        let cfg = ColdStartConfig {
            trials: 1,
            base_seed: seed,
            in_view: Some([0.75, 0.9]),
            ..ColdStartConfig::new(ScenarioId::G7SnowflakeTurntableTilt)
        };
        let r = run_cold_start_study(&cfg, &WorkpieceLibrary::default()).expect("study");
        let t = &r.trials[0];
        assert_eq!(t.refusal, Some(ObjectDetectRefusal::FitUnclear), "{t:?}");
        assert!(t.in_view.is_some_and(|v| v > 0.8), "{t:?}");
        assert!(!t.needs_more_in_view, "{t:?}");
    }
}

/// A snowflake whose short arm is in the image. A pose turned by 120° has the fewest missing edges,
/// but of the 22 edges that only it has the image shows none, and 20 of the 23 of the right one.
#[test]
fn the_edges_that_differ_decide_which_pose_is_judged() {
    let cfg = ColdStartConfig {
        trials: 1,
        base_seed: 2_110_640,
        in_view: Some([0.75, 0.9]),
        ..ColdStartConfig::new(ScenarioId::G7SnowflakeTurntableTilt)
    };
    let r = run_cold_start_study(&cfg, &WorkpieceLibrary::default()).expect("study");
    let t = &r.trials[0];
    let [mm, deg] = t.error_mm_deg.expect("a first pose");
    assert!(mm < 1.5 && deg < 1.0, "{t:?}");
}

/// A dome partly outside the image. The additional starts also settle on poses that lie mostly
/// outside it. Such a pose has few edges that can be missing. This guards the ranking: if edges
/// outside the image cost nothing, one of these poses ranks first here and the start is refused.
#[test]
fn a_pose_mostly_outside_the_image_does_not_win() {
    let cfg = ColdStartConfig {
        trials: 1,
        base_seed: 2_100_013,
        in_view: Some([0.4, 0.9]),
        ..ColdStartConfig::new(ScenarioId::G7DomeConveyorWobble)
    };
    let r = run_cold_start_study(&cfg, &WorkpieceLibrary::default()).expect("study");
    assert_eq!(r.right, 1, "{:?}", r.trials[0]);
}

/// Two equal snowflakes 0 to 8 mm apart. The best hypotheses all lie on the wrong one, so the right
/// one must be looked for on purpose.
#[test]
fn a_second_part_close_by_is_noticed() {
    for seed in [2_120_022, 2_120_191] {
        let cfg = ColdStartConfig {
            trials: 1,
            base_seed: seed,
            second_part: Some(1.0),
            ..ColdStartConfig::new(ScenarioId::G7SnowflakeTurntableTilt)
        };
        let r = run_cold_start_study(&cfg, &WorkpieceLibrary::default()).expect("study");
        let t = &r.trials[0];
        assert_eq!(t.refusal, Some(ObjectDetectRefusal::SecondPart), "{t:?}");
        assert!(t.other_place_support.is_some_and(|s| s > 0.7), "{t:?}");
    }
}

#[test]
fn cold_start_study_rejects_other_families() {
    let cfg = ColdStartConfig::new(ScenarioId::G1PoseReachNominal);
    assert!(run_cold_start_study(&cfg, &WorkpieceLibrary::default()).is_err());
}
