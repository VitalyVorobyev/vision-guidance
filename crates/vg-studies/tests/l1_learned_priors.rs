//! Replay of the frozen learned priors of the L1 clutter/texture study (ADR 0010).
//!
//! No Python and no model is involved: the priors under `assets/priors/learned/l1_clutter/`
//! were written offline by the sidecar; here the scenes are re-rendered from their seeds,
//! the files are replayed through `JsonFilePriorProvider` (inside `run_l1_study`), refined
//! by the classical subpixel stage and scored against ground truth. The outcome must
//! reproduce the committed `results.json` and the recorded gate outcome.

use std::path::PathBuf;

use vg_eval::resolve_prior_path;
use vg_sim::Shading;
use vg_studies::{
    AcquisitionStatus, L1GateOutcome, L1StudyOptions, L1StudyReport, LearnedPriorManifest,
    StudySplit, l1_gate, l1_gate_best_classical, run_l1_study,
};

const PRIORS: &str = "assets/priors/learned/l1_clutter";
const LIT_PRIORS: &str = "assets/priors/learned/l1_clutter_lit";
/// Tolerance on RMS / p95 values when comparing with the recorded results (mm). The
/// rasteriser uses the platform `sin` / `cos`, so a pixel may differ by one grey level
/// between platforms; outcome classes and counts must still match exactly.
const TOL_MM: f64 = 0.02;

fn priors_dir() -> PathBuf {
    resolve_prior_path(PRIORS)
}

fn recorded() -> L1StudyReport {
    let path = priors_dir().join("results.json");
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    serde_json::from_str(&text).expect("results.json parses")
}

fn close(a: Option<f64>, b: Option<f64>) -> bool {
    match (a, b) {
        (Some(x), Some(y)) => (x - y).abs() <= TOL_MM,
        (None, None) => true,
        _ => false,
    }
}

#[test]
fn frozen_learned_priors_replay_without_python_and_reproduce_recorded_results() {
    let report =
        run_l1_study(Some(&priors_dir()), None, L1StudyOptions::default()).expect("L1 study runs");
    let recorded = recorded();

    assert_eq!(report.scene_ids, recorded.scene_ids);
    assert_eq!(report.scene_ids.len(), 49);
    assert_eq!(report.failure_rms_mm, recorded.failure_rms_mm);
    assert_eq!(report.learned_methods, recorded.learned_methods);
    assert_eq!(report.selection, recorded.selection);
    assert_eq!(
        report.rows.iter().map(|r| &r.row).collect::<Vec<_>>(),
        recorded.rows.iter().map(|r| &r.row).collect::<Vec<_>>()
    );
    for (got, want) in report.rows.iter().zip(&recorded.rows) {
        let row = &got.row;
        assert_eq!(got.n, want.n, "{row}");
        assert_eq!(
            (
                got.failures,
                got.wrong_object,
                got.no_object,
                got.gross_error
            ),
            (
                want.failures,
                want.wrong_object,
                want.no_object,
                want.gross_error
            ),
            "{row}: failure counts differ from results.json"
        );
        assert!(close(got.rms_mean_mm, want.rms_mean_mm), "{row}: RMS mean");
        assert!(close(got.p95_mean_mm, want.p95_mean_mm), "{row}: p95 mean");
        assert_eq!(got.model_wall_ms_mean, want.model_wall_ms_mean, "{row}");
        for (a, b) in got.scenes.iter().zip(&want.scenes) {
            assert_eq!(a.scene_id, b.scene_id);
            assert_eq!(a.status, b.status, "{row} on {}", a.scene_id);
            if a.status == AcquisitionStatus::Success {
                assert!(close(a.rms_mm, b.rms_mm), "{row} on {}", a.scene_id);
            }
        }
    }
}

#[test]
fn every_frozen_prior_names_a_real_model_pinned_to_a_revision() {
    let manifest = LearnedPriorManifest::load(&priors_dir()).expect("manifest loads");
    assert!(!manifest.methods.is_empty());
    for (key, method) in &manifest.methods {
        assert!(!method.models.is_empty(), "{key}");
        for model in &method.models {
            assert!(
                model.repo_id.starts_with("facebook/"),
                "{key}: {}",
                model.repo_id
            );
            assert_eq!(
                model.revision.len(),
                40,
                "{key}: revision is not a commit hash"
            );
            assert!(model.revision.chars().all(|c| c.is_ascii_hexdigit()));
            assert!(!model.license.is_empty() && model.license != "n/a", "{key}");
        }
        for word in ["truth", "perturbed", "sim"] {
            assert!(
                !method.provider.split(['_', '+']).any(|t| t == word),
                "{key}: provider `{}` looks like a simulation label",
                method.provider
            );
        }
    }
    // Every method has one entry per scene.
    for key in manifest.methods.keys() {
        let n = manifest.entries.iter().filter(|e| &e.method == key).count();
        assert_eq!(n, 49, "{key}");
    }
}

#[test]
#[ignore = "whole study: run in release by the CI `whole-study` job (`cargo test --release -- --ignored`)"]
fn heldout_gate_outcome_matches_the_recorded_one() {
    let heldout = run_l1_study(
        Some(&priors_dir()),
        Some(StudySplit::Heldout),
        L1StudyOptions::default(),
    )
    .expect("held-out split runs");
    assert_eq!(heldout.scene_ids.len(), 36);
    let gate = l1_gate(&heldout);
    let path = priors_dir().join("gate_heldout.json");
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let recorded: Vec<vg_studies::L1GateOutcome> =
        serde_json::from_str(&text).expect("gate parses");
    assert_eq!(gate.len(), recorded.len());
    for (got, want) in gate.iter().zip(&recorded) {
        assert_eq!(got.row, want.row);
        assert_eq!(got.comparator, want.comparator);
        assert_eq!(
            (got.failures, got.comparator_failures, got.common_successes),
            (
                want.failures,
                want.comparator_failures,
                want.common_successes
            ),
            "{}",
            got.row
        );
        assert!(
            close(got.rms_mean_common_mm, want.rms_mean_common_mm),
            "{}",
            got.row
        );
        assert_eq!(
            (got.lower_failure_rate, got.accuracy_not_degraded, got.pass),
            (
                want.lower_failure_rate,
                want.accuracy_not_degraded,
                want.pass
            ),
            "{}: gate outcome differs from gate_heldout.json",
            got.row
        );
    }
}

#[test]
#[ignore = "whole study: run in release by the CI `whole-study` job (`cargo test --release -- --ignored`)"]
fn classical_and_simulated_rows_need_no_prior_files() {
    let report = run_l1_study(None, Some(StudySplit::Dev), L1StudyOptions::default())
        .expect("runs without priors");
    assert_eq!(report.scene_ids.len(), 13);
    assert!(report.learned_methods.is_empty());
    assert!(report.rows.iter().all(|r| r.prior_source != "learned"));
    // The E2 cluttered frame is scene 0: the existing classical baseline takes a distractor.
    let otsu = &report.rows[0];
    assert_eq!(otsu.row, "classical_otsu_largest:native");
    assert_eq!(otsu.scenes[0].scene_id, "e2_clutter");
    assert_eq!(otsu.scenes[0].status, AcquisitionStatus::WrongObject);
    // The simulated prior is truth plus bounded noise: after refinement it never fails here.
    let sim = report
        .rows
        .iter()
        .find(|r| r.row == "truth_perturbed_sim:refined")
        .expect("simulated row");
    assert_eq!(sim.failures, 0);
}

#[test]
fn lit_and_overlap_frozen_learned_priors_replay_and_reproduce_recorded_results() {
    let dir = resolve_prior_path(LIT_PRIORS);
    let manifest = LearnedPriorManifest::load(&dir).expect("lit manifest loads");
    assert_eq!(manifest.methods.len(), 5);
    for (key, method) in &manifest.methods {
        assert!(!method.models.is_empty(), "{key}");
        for model in &method.models {
            assert!(model.repo_id.starts_with("facebook/"));
            assert_eq!(model.revision.len(), 40);
            assert!(!model.license.is_empty() && model.license != "n/a");
        }
        assert_eq!(
            manifest.entries.iter().filter(|e| &e.method == key).count(),
            65,
            "{key}"
        );
    }

    let opts = L1StudyOptions {
        shading: Shading::Lit,
        include_q1a: true,
        include_overlap: true,
    };
    let report = run_l1_study(Some(&dir), None, opts).expect("lit L1 study runs");
    assert_eq!(report.scene_ids.len(), 65);

    let recorded_text = std::fs::read_to_string(dir.join("results.json")).expect("results.json");
    let want_report: L1StudyReport = serde_json::from_str(&recorded_text).expect("parses");
    assert_eq!(report.scene_ids, want_report.scene_ids);
    for (got, want) in report.rows.iter().zip(&want_report.rows) {
        assert_eq!(got.row, want.row);
        assert_eq!(
            (
                got.failures,
                got.wrong_object,
                got.no_object,
                got.gross_error
            ),
            (
                want.failures,
                want.wrong_object,
                want.no_object,
                want.gross_error
            ),
            "{}",
            got.row
        );
        assert!(close(got.rms_mean_mm, want.rms_mean_mm), "{}", got.row);
    }

    let heldout =
        run_l1_study(Some(&dir), Some(StudySplit::Heldout), opts).expect("lit heldout runs");
    assert_eq!(heldout.scene_ids.len(), 48);
    let gate = l1_gate_best_classical(&heldout);
    let gate_text =
        std::fs::read_to_string(dir.join("gate_heldout.json")).expect("gate_heldout.json");
    let want_gate: Vec<L1GateOutcome> = serde_json::from_str(&gate_text).expect("gate parses");
    assert_eq!(gate.len(), want_gate.len());
    for (g, w) in gate.iter().zip(&want_gate) {
        assert_eq!(g.row, w.row);
        assert_eq!(g.comparator, w.comparator);
        assert_eq!(
            (g.failures, g.comparator_failures, g.pass),
            (w.failures, w.comparator_failures, w.pass)
        );
    }
}
