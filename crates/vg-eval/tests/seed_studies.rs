//! Multi-seed measurements of single-seed claims via `vg_eval::run_study` (on demand; minutes in release).
//!
//! ```bash
//! cargo test --release -p vg-eval --test seed_studies -- --ignored --nocapture
//! ```
//!
//! Recorded in `docs/dev/status.md` (ADR 0012 / T9 / C9).

use vg_eval::{StudyConfig, StudyKind, format_study_markdown, run_study};
use vg_sim::Shading;

/// Win rates of the active viewpoint over the fixed view (E4 glare) and of the
/// covariance-aware policy over nominal (E4 uncertainty ablation) under both shading models.
#[test]
#[ignore = "multi-seed study; run on demand"]
fn active_view_and_covariance_aware_win_rates() {
    for shading in [Shading::Flat, Shading::Lit] {
        for (kind, base_seed) in [
            (StudyKind::ActiveView, 505),
            (StudyKind::UncertaintyAblation, 406),
        ] {
            let report = run_study(&StudyConfig {
                kind,
                seeds: 10,
                base_seed,
                seed_stride: 7919,
                shading,
            })
            .unwrap();
            println!("{}", format_study_markdown(&report));
        }
    }
}
