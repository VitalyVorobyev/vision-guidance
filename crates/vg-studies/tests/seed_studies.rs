//! Multi-seed measurements of single-seed claims via `vg_studies::run_study` (on demand; minutes in release).
//!
//! ```bash
//! cargo test --release -p vg-studies --test seed_studies -- --ignored --nocapture
//! ```
//!
//! Recorded in `docs/dev/status.md` (ADR 0012 / T9 / C9).

use vg_sim::Shading;
use vg_studies::{SceneSampling, StudyConfig, StudyKind, format_study_markdown, run_study};

/// Win rates of wrist stereo over the fixed monocular view on the E4 specular glare scene
/// under both shading models.
#[test]
#[ignore = "multi-seed study; run on demand"]
fn stereo_glare_win_rates() {
    for shading in [Shading::Flat, Shading::Lit] {
        let report = run_study(&StudyConfig {
            kind: StudyKind::StereoGlare,
            seeds: 10,
            base_seed: 505,
            seed_stride: 7919,
            shading,
            scenes: SceneSampling::PerSeed,
        })
        .unwrap();
        println!("{}", format_study_markdown(&report));
    }
}
