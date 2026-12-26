//! Paired comparisons and the latency sweep.

use axum::Json;
use axum::extract::State;
use vg_control::GuidanceLawKind;
use vg_core::StereoRigMode;
use vg_eval::{
    ExternalPriorMode, PlanarContourSpec, ScenarioConfig, ScenarioId, SweepPoint, compare_logs,
    fit_to_tool, run_sweep_with,
};
use vg_sim::{CalibrationMismatch, ObjectMotion};

use crate::error::{ApiError, ApiJson};
use crate::routes::runs::build_config_from_request;
use crate::state::{AppState, check_config, execute_and_cache};
use crate::wire::{CompareRequest, CompareResponse, RunRequest, SweepRequest};
use crate::{MAX_SWEEP_DELAY_MS, MAX_SWEEP_DELAYS};

pub(crate) async fn compare_handler(
    State(state): State<AppState>,
    ApiJson(req): ApiJson<CompareRequest>,
) -> Result<Json<CompareResponse>, ApiError> {
    let (base_cfg, cand_cfg) = compared_configs(&req)?;
    let cell_of = |run: &Option<RunRequest>| run.as_ref().and_then(|r| r.cell.clone());
    let named = req.preset.is_none();
    let base_cell = cell_of(&req.baseline)
        .filter(|_| named)
        .or_else(|| req.cell.clone());
    let cand_cell = cell_of(&req.candidate).filter(|_| named).or(req.cell);
    let base_cell = state.cell_of_run(base_cell, &base_cfg).await?;
    let cand_cell = state.cell_of_run(cand_cell, &cand_cfg).await?;
    let base_cfg = fit_to_tool(&base_cell.cell, base_cfg);
    let cand_cfg = fit_to_tool(&cand_cell.cell, cand_cfg);
    let jobs = state.jobs.clone();
    let resp = jobs
        .run(move |cancel| -> Result<CompareResponse, ApiError> {
            // Neither run starts if one of them is refused.
            check_config(&state, &base_cell.cell, &base_cfg)?;
            check_config(&state, &cand_cell.cell, &cand_cfg)?;
            let baseline = execute_and_cache(&state, &base_cell.cell, base_cfg, cancel)?;
            let candidate = execute_and_cache(&state, &cand_cell.cell, cand_cfg, cancel)?;
            let comparison = compare_logs(&baseline.log, &candidate.log);
            Ok(CompareResponse {
                baseline,
                candidate,
                comparison,
            })
        })
        .await?;
    Ok(Json(resp))
}

/// The settings of the task in a contour preset.
fn contour_run(cfg: &mut ScenarioConfig) -> &mut PlanarContourSpec {
    cfg.planar_mut().expect("a contour preset")
}

/// The baseline and the candidate, before they are fitted to their cells.
fn compared_configs(req: &CompareRequest) -> Result<(ScenarioConfig, ScenarioConfig), ApiError> {
    Ok(match req.preset.as_deref() {
        Some("e4_feedback_vs_open") => (
            ScenarioConfig::preset(ScenarioId::E4OpenLoopBaseline),
            ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow),
        ),
        Some("e0_pbvs_vs_ibvs") => (
            ScenarioConfig::preset(ScenarioId::E0IbvsConverge),
            ScenarioConfig::preset(ScenarioId::E0PbvsConverge),
        ),
        Some("e0_calib_mismatch") => (
            ScenarioConfig::preset(ScenarioId::E0CalibrationMismatch),
            ScenarioConfig {
                calibration_mismatch: CalibrationMismatch::default(),
                ..ScenarioConfig::preset(ScenarioId::E0CalibrationMismatch)
            },
        ),
        Some("e3_ekf_vs_no_ekf") => {
            let mut base = ScenarioConfig::preset(ScenarioId::E3DynamicConstantVelocity);
            contour_run(&mut base).contour.use_delay_filter = false;
            (
                base,
                ScenarioConfig::preset(ScenarioId::E3DynamicConstantVelocity),
            )
        }
        Some("e2_coarse_vs_hybrid") => {
            let mut base = ScenarioConfig::preset(ScenarioId::E2HybridTexturedAblation);
            contour_run(&mut base).external_prior_mode = ExternalPriorMode::CoarseMaskOnly;
            (
                base,
                ScenarioConfig::preset(ScenarioId::E2HybridTexturedAblation),
            )
        }
        Some("e5_nominal_vs_calib_mismatch") => (
            ScenarioConfig::preset(ScenarioId::E5LaserCalibMismatch),
            ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser),
        ),
        Some("contour_bound_mpc") => {
            let mut base = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
            base.object_motion = ObjectMotion::Static;
            contour_run(&mut base).contour.nominal_speed_m_s = 0.065;
            let mut cand = base.clone();
            contour_run(&mut cand).contour.bound_mpc.enabled = true;
            (base, cand)
        }
        Some("stereo_vs_mono_pose_reach") => {
            let mut base = ScenarioConfig::preset(ScenarioId::G1PoseReachNominal);
            if let Some(pr) = base.pose_reach_mut() {
                pr.part_elevation_mm = 60.0;
                pr.part_tilt_deg = [6.0, -4.0];
                pr.law = GuidanceLawKind::Pbvs;
            }
            let mut cand = base.clone();
            cand.stereo_rig = StereoRigMode::WristStereo;
            (base, cand)
        }
        Some("stereo_vs_mono_glare") => {
            let base = ScenarioConfig::preset(ScenarioId::E4SpecularGlare);
            let mut cand = base.clone();
            cand.stereo_rig = StereoRigMode::WristStereo;
            (base, cand)
        }
        Some("photometric_polarization") => (
            ScenarioConfig::preset(ScenarioId::E4PhotometricMetallicGlare),
            ScenarioConfig::preset(ScenarioId::E4PhotometricCrossPolarized),
        ),
        _ => {
            let b = req
                .baseline
                .as_ref()
                .ok_or_else(|| ApiError::bad_request("missing baseline config or preset"))?;
            let c = req
                .candidate
                .as_ref()
                .ok_or_else(|| ApiError::bad_request("missing candidate config or preset"))?;
            (build_config_from_request(b)?, build_config_from_request(c)?)
        }
    })
}

pub(crate) async fn sweep_handler(
    State(state): State<AppState>,
    ApiJson(req): ApiJson<SweepRequest>,
) -> Result<Json<Vec<SweepPoint>>, ApiError> {
    let cfg = swept_config(&req)?;
    let cell = state
        .cells
        .own(&cfg, req.cell.as_ref(), "A latency sweep")?;
    let delays = if req.delays_ms.is_empty() {
        vec![0.0, 20.0, 40.0, 80.0, 120.0]
    } else {
        req.delays_ms
    };
    if delays.len() > MAX_SWEEP_DELAYS
        || !delays
            .iter()
            .all(|d| (0.0..=MAX_SWEEP_DELAY_MS).contains(d))
    {
        return Err(ApiError::bad_request(format!(
            "`delays_ms` takes at most {MAX_SWEEP_DELAYS} values between 0 and {MAX_SWEEP_DELAY_MS}"
        )));
    }
    check_config(&state, &cell.cell, &cfg)?;
    let points = state
        .jobs
        .run(move |cancel| run_sweep_with(&cfg, &delays, cancel).map_err(ApiError::internal))
        .await?;
    Ok(Json(points))
}

fn swept_config(req: &SweepRequest) -> Result<ScenarioConfig, ApiError> {
    let id = ScenarioId::from_slug(&req.scenario)
        .ok_or_else(|| ApiError::bad_request(format!("unknown scenario `{}`", req.scenario)))?;
    let mut cfg = ScenarioConfig::preset(id);
    if let Some(seed) = req.seed {
        cfg.seed = seed;
    }
    Ok(cfg)
}

#[cfg(test)]
mod tests {
    use super::*;
    use vg_eval::list_scenarios;

    /// The page names a scenario and nothing else, so both start from the scenario as it is.
    #[test]
    fn a_comparison_and_a_sweep_of_a_scenario_start_from_its_preset() {
        let json = |cfg: &ScenarioConfig| serde_json::to_value(cfg).unwrap();
        for d in list_scenarios() {
            let preset = json(&ScenarioConfig::preset(d.id));
            let run = serde_json::json!({ "scenario": d.slug });
            let compare = serde_json::json!({ "baseline": run, "candidate": run });
            let sides = compared_configs(&serde_json::from_value(compare).unwrap());
            let (baseline, candidate) = sides.ok().unwrap();
            assert_eq!(json(&baseline), preset, "{}", d.slug);
            assert_eq!(json(&candidate), preset, "{}", d.slug);

            let sweep = serde_json::json!({ "scenario": d.slug, "delays_ms": [0.0] });
            let swept = swept_config(&serde_json::from_value(sweep).unwrap());
            assert_eq!(json(&swept.ok().unwrap()), preset, "{}", d.slug);
        }
    }
}
