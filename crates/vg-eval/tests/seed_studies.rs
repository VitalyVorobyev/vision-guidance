//! Multi-seed measurements of single-seed claims (on demand; minutes in release).
//!
//! ```bash
//! cargo test --release -p vg-eval --test seed_studies -- --ignored --nocapture
//! ```
//!
//! Recorded in `docs/dev/status.md` (ADR 0012 re-baseline).

use vg_control::UncertaintyPolicy;
use vg_eval::{ScenarioConfig, ScenarioId, run_scenario};
use vg_sim::Shading;

const SEEDS: u64 = 10;
const SEED_STRIDE: u64 = 7919;

fn with_seed(id: ScenarioId, k: u64, shading: Shading) -> ScenarioConfig {
    let mut cfg = ScenarioConfig::preset(id);
    cfg.seed += k * SEED_STRIDE;
    cfg.render.shading = shading;
    cfg
}

fn mean(v: &[f64]) -> f64 {
    v.iter().sum::<f64>() / v.len().max(1) as f64
}

/// Win rates of the active viewpoint over the fixed view (E4 glare) and of the
/// covariance-aware policy over nominal (E4 uncertainty ablation), plus the E4 yaw RMS
/// spread, under both shading models.
#[test]
#[ignore = "multi-seed study; run on demand"]
fn active_view_and_covariance_aware_win_rates() {
    for shading in [Shading::Flat, Shading::Lit] {
        let (mut active_margin, mut cov_margin, mut e4_yaw) = (Vec::new(), Vec::new(), Vec::new());
        for k in 0..SEEDS {
            let mut fixed = with_seed(ScenarioId::E4ActiveGlareAvoidance, k, shading);
            fixed.contour.active_view.enabled = false;
            let active = with_seed(ScenarioId::E4ActiveGlareAvoidance, k, shading);
            let f = run_scenario(&fixed).unwrap().summary.cross_track_rms_mm;
            let a = run_scenario(&active).unwrap().summary.cross_track_rms_mm;
            active_margin.push(f - a);

            let mut nom = with_seed(ScenarioId::E4UncertaintyAblation, k, shading);
            nom.contour.uncertainty_policy = UncertaintyPolicy::Nominal;
            let cov = with_seed(ScenarioId::E4UncertaintyAblation, k, shading);
            let rn = run_scenario(&nom).unwrap().summary.cross_track_rms_mm;
            let rc = run_scenario(&cov).unwrap().summary.cross_track_rms_mm;
            cov_margin.push(rn - rc);

            let e4 = with_seed(ScenarioId::E4EyeInHandContourFollow, k, shading);
            e4_yaw.push(run_scenario(&e4).unwrap().summary.yaw_rms_deg);
        }
        let wins = |v: &[f64]| v.iter().filter(|&&m| m > 0.0).count();
        println!(
            "{shading:?}: active beats fixed {}/{SEEDS} (mean margin {:.3} mm); \
             covariance-aware beats nominal {}/{SEEDS} (mean margin {:.3} mm); \
             E4 yaw RMS mean {:.2} deg, max {:.2} deg",
            wins(&active_margin),
            mean(&active_margin),
            wins(&cov_margin),
            mean(&cov_margin),
            mean(&e4_yaw),
            e4_yaw.iter().copied().fold(0.0, f64::max),
        );
    }
}
