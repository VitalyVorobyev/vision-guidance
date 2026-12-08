//! Replay of the committed learned scene proposals (G7 scene identity study,
//! `docs/research/g7-scene-identity-study.md`) without Python or a model: the held-out files
//! carry real provenance, and replaying them through the study reproduces the recorded
//! outcomes.

use vg_core::WorkpieceLibrary;
use vg_eval::ScenarioId;
use vg_eval::object_scene::{SceneProposalFile, SceneScore, resolve_proposal_path};
use vg_studies::{SceneStudyConfig, identity_design, run_scene_study};

const CONDITIONS: [&str; 3] = ["twin", "notwin", "marked"];
const METHODS: [&str; 3] = ["sam2_dinov3", "sam2_pecore", "sam2_intensity"];

fn path(condition: &str, method: &str) -> String {
    format!("assets/proposals/g7_identity/{condition}/{method}.json")
}

#[test]
fn committed_held_out_proposals_carry_real_provenance() {
    for condition in CONDITIONS {
        for method in METHODS {
            let file = SceneProposalFile::load(&resolve_proposal_path(&path(condition, method)))
                .unwrap_or_else(|e| panic!("{condition}/{method}: {e:#}"));
            assert_eq!(file.scenes.len(), 200, "{condition}/{method}");
            assert!(
                file.provider.starts_with("sam2.1_hiera_tiny_grid+"),
                "{}",
                file.provider
            );
            assert!(
                file.model_version.starts_with(
                    "facebook/sam2.1-hiera-tiny@de431c4043854a71d8101e17995dfe596bf101a5"
                ),
                "{}",
                file.model_version
            );
            assert!(file.license.starts_with("apache-2.0"), "{}", file.license);
            if method == "sam2_dinov3" {
                assert!(file.license.contains("DINOv3 License"), "{}", file.license);
            }
            for e in &file.scenes {
                // Held-out scenes only (odd index), with a measured proposer time.
                let k: usize = e.scene_id.rsplit('_').next().unwrap().parse().unwrap();
                assert_eq!(k % 2, 1, "{}", e.scene_id);
                assert!(e.wall_ms > 100.0, "{}: {}", e.scene_id, e.wall_ms);
                assert!(
                    e.proposals
                        .iter()
                        .all(|p| p.label.as_deref() == Some("dome_fixture")),
                    "{}: written with --target-only",
                    e.scene_id
                );
            }
        }
    }
}

/// Held-out scenes replayed with the DINOv3 file, without and with the appearance check:
/// the outcomes recorded in the study (`docs/research/g7-scene-identity-study.md`). Twin scene
/// 53 is one where DINOv3 ranks the brighter twin first and the check rejects it.
#[test]
fn held_out_learned_replay_reproduces_the_recorded_outcomes() {
    use SceneScore::{FoundCorrect, WrongObject};
    let lib = WorkpieceLibrary::builtin_only();
    for (condition, scene, plain, checked) in [
        ("twin", 1, FoundCorrect, FoundCorrect),
        ("twin", 53, WrongObject, FoundCorrect),
        ("notwin", 1, FoundCorrect, FoundCorrect),
        ("marked", 1, FoundCorrect, FoundCorrect),
    ] {
        let (arms, _) = identity_design(&[path(condition, "sam2_dinov3")]);
        // Scene `scene` of the study (seed 9100 + scene) as held-out index 1 of a two-scene set.
        let cfg = SceneStudyConfig {
            scenes: 2,
            base_seed: 9100 + scene - 1,
            split: Some("heldout".into()),
            drop_twins: condition == "notwin",
            marked_twin: condition == "marked",
            arms: arms[4..6].to_vec(),
            threads: 2,
            ..SceneStudyConfig::new(ScenarioId::G7ClutterClassical)
        };
        let r = run_scene_study(&cfg, &lib).expect("study");
        assert!(
            r.arms
                .iter()
                .all(|a| a.proposer_ms_mean.is_some_and(|ms| ms > 100.0)),
            "{condition} {scene}"
        );
        let got: Vec<SceneScore> = r.trials.iter().map(|t| t.score).collect();
        assert_eq!(got, vec![plain, checked], "{condition} scene {scene}");
        if plain != checked {
            assert!(
                r.trials[1].appearance_rejected.is_some_and(|n| n > 0),
                "{:?}",
                r.trials[1]
            );
        }
    }
}
