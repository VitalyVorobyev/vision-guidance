//! Pose-reach (G1) law comparison and Monte Carlo.

use axum::Json;
use axum::extract::State;
use vg_control::GuidanceLawKind;
use vg_eval::{
    LawVariant, MonteCarloReport, PoseReachSpec, ScenarioConfig, run_pose_reach_monte_carlo_with,
};

use crate::error::{ApiError, ApiJson};
use crate::routes::runs::build_config_from_request;
use crate::state::{AppState, check_seed, execute_and_cache};
use crate::wire::{
    EstimatorMode, PoseReachCompareRequest, PoseReachCompareResponse, PoseReachCompareRow,
    PoseReachMonteCarloRequest, RunRequest,
};
use crate::{MAX_MC_TRIALS_TIER_A, MAX_MC_TRIALS_TIER_B};

pub(crate) async fn pose_reach_compare_handler(
    State(state): State<AppState>,
    ApiJson(req): ApiJson<PoseReachCompareRequest>,
) -> Result<Json<PoseReachCompareResponse>, ApiError> {
    let (base_cfg, spec) = pose_reach_config(&req.run)?;
    let tolerance = spec.tolerance;
    let laws = req.laws.clone();
    let distinct = laws.iter().enumerate().all(|(i, l)| !laws[..i].contains(l));
    if !(2..=4).contains(&laws.len()) || !distinct {
        return Err(ApiError::bad_request(
            "`laws` must list 2 to 4 distinct guidance laws",
        ));
    }

    let cell = state.cell_of_run(req.run.cell, &base_cfg).await?;
    let jobs = state.jobs.clone();
    let resp = jobs
        .run(
            move |cancel| -> Result<PoseReachCompareResponse, ApiError> {
                let start = std::time::Instant::now();
                let mut rows = Vec::with_capacity(laws.len());
                let mut runs = Vec::with_capacity(laws.len());
                for law in laws {
                    let cfg = with_law(&base_cfg, law);
                    let run = execute_and_cache(&state, &cell.cell, cfg, cancel)?;
                    let report = run
                        .pose_reach
                        .as_ref()
                        .ok_or_else(|| ApiError::internal("pose-reach run produced no report"))?;
                    rows.push(PoseReachCompareRow {
                        law,
                        law_label: report.law_label.clone(),
                        estimator_applied: report.estimator_applied,
                        run_id: run.run_id.clone(),
                        metrics: report.metrics.clone(),
                    });
                    runs.push(run);
                }
                Ok(PoseReachCompareResponse {
                    scenario: base_cfg.id.slug().to_owned(),
                    seed: base_cfg.seed,
                    tolerance,
                    rows,
                    runs,
                    wall_time_ms: start.elapsed().as_secs_f64() * 1000.0,
                })
            },
        )
        .await?;
    Ok(Json(resp))
}

/// The configuration of a pose-reach request and its task.
fn pose_reach_config(run: &RunRequest) -> Result<(ScenarioConfig, PoseReachSpec), ApiError> {
    let cfg = build_config_from_request(run)?;
    match cfg.pose_reach().cloned() {
        Some(spec) => Ok((cfg, spec)),
        None => Err(ApiError::bad_request(format!(
            "`{}` is not a pose-reach (g1_*) scenario",
            run.scenario
        ))),
    }
}

fn with_law(cfg: &ScenarioConfig, law: GuidanceLawKind) -> ScenarioConfig {
    let mut cfg = cfg.clone();
    if let Some(pr) = cfg.pose_reach_mut() {
        pr.law = law;
    }
    cfg
}

pub(crate) async fn pose_reach_monte_carlo_handler(
    State(state): State<AppState>,
    ApiJson(req): ApiJson<PoseReachMonteCarloRequest>,
) -> Result<Json<MonteCarloReport>, ApiError> {
    if req.run.seed.is_some() {
        return Err(ApiError::bad_request(
            "`seed` has no effect in a Monte Carlo study: trial k has the seed `base_seed` + k. \
             Leave out `seed` and set `base_seed`",
        ));
    }
    let (cfg, _) = pose_reach_config(&req.run)?;
    state
        .cells
        .own(&cfg, req.run.cell.as_ref(), "A Monte Carlo study")?;
    let max_trials = if cfg.fidelity() == vg_core::FidelityTier::SyntheticImage {
        MAX_MC_TRIALS_TIER_B
    } else {
        MAX_MC_TRIALS_TIER_A
    };
    if req.trials == 0 || req.trials > max_trials {
        return Err(ApiError::bad_request(format!(
            "`trials` must be between 1 and {max_trials} for a tier {} scenario",
            cfg.fidelity().code()
        )));
    }
    let laws = req
        .laws
        .clone()
        .unwrap_or_else(|| GuidanceLawKind::ALL.to_vec());
    let mut variants: Vec<LawVariant> = Vec::new();
    for law in laws {
        let mut push = |use_estimator: bool| {
            let v = LawVariant { law, use_estimator };
            if !variants.contains(&v) {
                variants.push(v);
            }
        };
        if !law.supports_estimator() {
            push(false);
            continue;
        }
        match req.estimator {
            EstimatorMode::Off => push(false),
            EstimatorMode::On => push(true),
            EstimatorMode::Both => {
                push(false);
                push(true);
            }
        }
    }
    if variants.is_empty() {
        return Err(ApiError::bad_request("`laws` must not be empty"));
    }
    let base_seed = req.base_seed.unwrap_or(1000);
    let trials = req.trials;
    check_seed(
        "base_seed of the last trial",
        base_seed.saturating_add(trials as u64 - 1),
    )?;
    // CPU-bound batch: keep it off the async workers.
    let report = state
        .jobs
        .run(move |cancel| {
            run_pose_reach_monte_carlo_with(&cfg, &variants, trials, base_seed, cancel)
                .map_err(ApiError::internal)
        })
        .await?;
    Ok(Json(report))
}

#[cfg(test)]
mod tests {
    use super::*;
    use vg_eval::list_scenarios;

    /// The page names a scenario and the laws, so a comparison changes only the law and a study
    /// draws its trials from the scenario as it is.
    #[test]
    fn a_law_comparison_and_a_study_start_from_the_preset() {
        let json = |cfg: &ScenarioConfig| serde_json::to_value(cfg).unwrap();
        let mut n = 0;
        for d in list_scenarios() {
            let preset = ScenarioConfig::preset(d.id);
            let compare = serde_json::json!({ "scenario": d.slug, "laws": ["pbvs", "ibvs"] });
            let compare: PoseReachCompareRequest = serde_json::from_value(compare).unwrap();
            let study = serde_json::json!({ "scenario": d.slug, "trials": 1, "laws": ["pbvs"] });
            let study: PoseReachMonteCarloRequest = serde_json::from_value(study).unwrap();
            let Some(own) = preset.pose_reach() else {
                assert!(pose_reach_config(&compare.run).is_err(), "{}", d.slug);
                continue;
            };
            n += 1;
            let (cfg, _) = pose_reach_config(&compare.run).ok().unwrap();
            assert_eq!(json(&with_law(&cfg, own.law)), json(&preset), "{}", d.slug);
            let (cfg, _) = pose_reach_config(&study.run).ok().unwrap();
            assert_eq!(json(&cfg), json(&preset), "{}", d.slug);
        }
        assert!(n >= 5, "{n} pose-reach scenarios");
    }
}
