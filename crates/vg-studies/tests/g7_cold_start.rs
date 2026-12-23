//! G7 cold-start study: a short deterministic run (the N = 50 study is `vg-cli g7-cold-start`).

use vg_core::WorkpieceLibrary;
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

#[test]
fn cold_start_study_rejects_other_families() {
    let cfg = ColdStartConfig::new(ScenarioId::G1PoseReachNominal);
    assert!(run_cold_start_study(&cfg, &WorkpieceLibrary::default()).is_err());
}
