//! Vision Lab: L1 learned-prior studies, live ML proposals and closed-loop handoff.

use axum::Json;
use axum::extract::{Path, State};
use serde::{Deserialize, Serialize};
use vg_core::CellId;
use vg_eval::{ScenarioConfig, ScenarioId};
use vg_perception::{PriorProposal, TaskPrompt};
use vg_sim::Shading;
use vg_studies::{
    L1MethodInspection, L1SceneInspection, L1StudyCatalog, L1StudyOptions,
    build_closed_loop_config_for_l1_scene, evaluate_live_prior_on_l1_scene, inspect_l1_scene,
    l1_study_catalog, load_frozen_l1_proposal, render_l1_scene_gray,
};

use crate::error::{ApiError, ApiJson};
use crate::ml_bridge;
use crate::render::encode_gray_png_base64;
use crate::state::{AppState, execute_and_cache};
use crate::wire::RunResponse;

/// Wire payload for `GET /api/learned/studies/{study}/scenes/{scene_id}`.
#[derive(Clone, Debug, Serialize)]
pub(crate) struct L1SceneInspectionWire {
    #[serde(flatten)]
    inspection: L1SceneInspection,
    png_base64: String,
}

#[derive(Clone, Debug, Deserialize)]
pub(crate) struct LiveProposeRequest {
    study: String,
    scene_id: String,
    backend: String,
    device: Option<String>,
    label: Option<String>,
    click_px: Option<[f32; 2]>,
}

#[derive(Clone, Debug, Serialize)]
pub(crate) struct LiveProposeResponse {
    proposal: PriorProposal,
    inspection: L1MethodInspection,
}

#[derive(Clone, Debug, Deserialize)]
pub(crate) struct RunLearnedGuidanceRequest {
    study: String,
    scene_id: String,
    method: Option<String>,
    proposal: Option<PriorProposal>,
    /// The studies are made in the cell of their scenario; naming another one is an error.
    #[serde(default)]
    cell: Option<CellId>,
}

pub(crate) fn learned_study_spec(
    study: &str,
) -> Result<(&'static str, &'static str, L1StudyOptions), ApiError> {
    match study {
        "l1_clutter_lit" => Ok((
            "l1_clutter_lit",
            "L1 Lit + Overlap (Shading::Lit, 65 scenes)",
            L1StudyOptions {
                shading: Shading::Lit,
                include_q1a: true,
                include_overlap: true,
            },
        )),
        "l1_clutter" => Ok((
            "l1_clutter",
            "L1 Flat Baseline (Shading::Flat, 49 scenes)",
            L1StudyOptions {
                shading: Shading::Flat,
                include_q1a: true,
                include_overlap: false,
            },
        )),
        other => Err(ApiError::not_found(format!(
            "unknown learned study `{other}`"
        ))),
    }
}

pub(crate) async fn ml_status_handler(
    State(state): State<AppState>,
) -> Json<ml_bridge::MlSidecarStatus> {
    Json(ml_bridge::probe_ml_health(&state.ml_url).await)
}

pub(crate) async fn learned_studies_handler(
    State(state): State<AppState>,
) -> Result<Json<Vec<L1StudyCatalog>>, ApiError> {
    let base_dir = state.learned_priors_dir.clone();
    let catalogs = tokio::task::spawn_blocking(move || -> Result<Vec<L1StudyCatalog>, ApiError> {
        let mut out = Vec::new();
        for slug in ["l1_clutter_lit", "l1_clutter"] {
            let dir = base_dir.join(slug);
            if dir.join("manifest.json").is_file() {
                let (id, label, opts) = learned_study_spec(slug)?;
                out.push(l1_study_catalog(id, label, &dir, opts).map_err(ApiError::internal)?);
            }
        }
        Ok(out)
    })
    .await
    .map_err(ApiError::internal)??;
    Ok(Json(catalogs))
}

pub(crate) async fn learned_scene_handler(
    State(state): State<AppState>,
    Path((study, scene_id)): Path<(String, String)>,
) -> Result<Json<L1SceneInspectionWire>, ApiError> {
    let (study_id, _label, opts) = learned_study_spec(&study)?;
    let priors_dir = state.learned_priors_dir.join(study_id);
    if !priors_dir.join("manifest.json").is_file() {
        return Err(ApiError::not_found(format!(
            "missing manifest for study `{study_id}`"
        )));
    }
    let wire = tokio::task::spawn_blocking(move || -> Result<L1SceneInspectionWire, ApiError> {
        let inspection = inspect_l1_scene(study_id, &priors_dir, opts, &scene_id)
            .map_err(|e| ApiError::not_found(e.to_string()))?;
        let png_base64 = encode_gray_png_base64(&inspection.image)?;
        Ok(L1SceneInspectionWire {
            inspection,
            png_base64,
        })
    })
    .await
    .map_err(ApiError::internal)??;
    Ok(Json(wire))
}

pub(crate) async fn learned_propose_handler(
    State(state): State<AppState>,
    ApiJson(req): ApiJson<LiveProposeRequest>,
) -> Result<Json<LiveProposeResponse>, ApiError> {
    let (_study_id, _label, opts) = learned_study_spec(&req.study)?;
    let scene_id = req.scene_id.clone();
    let (scene, img, default_click) =
        tokio::task::spawn_blocking(move || render_l1_scene_gray(opts, &scene_id))
            .await
            .map_err(ApiError::internal)?
            .map_err(|e| ApiError::not_found(e.to_string()))?;

    let use_click = req.click_px.is_some()
        || req.backend != "sam3"
        || req.label.as_deref().is_none_or(|s| s.trim().is_empty());
    let prompt = TaskPrompt {
        label: req
            .label
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_else(|| scene.target.text_prompt().to_owned()),
        reference_hint_px: if use_click {
            Some(req.click_px.unwrap_or(default_click))
        } else {
            None
        },
        target_closed: true,
    };

    let proposal = ml_bridge::request_ml_proposal(
        &state.ml_url,
        img.width(),
        img.height(),
        img.data(),
        &prompt,
        Some(req.backend.as_str()),
        req.device.as_deref(),
    )
    .await
    .map_err(|e| ApiError::bad_gateway(e.to_string()))?;

    let scene_id_eval = req.scene_id;
    let prop_eval = proposal.clone();
    let inspection = tokio::task::spawn_blocking(move || {
        evaluate_live_prior_on_l1_scene(opts, &scene_id_eval, &prop_eval)
    })
    .await
    .map_err(ApiError::internal)?
    .map_err(ApiError::internal)?;

    Ok(Json(LiveProposeResponse {
        proposal,
        inspection,
    }))
}

pub(crate) async fn learned_run_guidance_handler(
    State(state): State<AppState>,
    ApiJson(req): ApiJson<RunLearnedGuidanceRequest>,
) -> Result<Json<RunResponse>, ApiError> {
    // Every scene of the studies is made from this scenario.
    let made_from = ScenarioConfig::preset(ScenarioId::E6PriorGuidedAcquisitionMoved);
    let cell = state
        .cells
        .own(&made_from, req.cell.as_ref(), "A learned study")?;
    let (study_id, _label, opts) = learned_study_spec(&req.study)?;
    let priors_dir = state.learned_priors_dir.join(study_id);
    let proposal = match req.proposal {
        Some(p) => p,
        None => {
            let method = req.method.ok_or_else(|| {
                ApiError::bad_request("expected either `proposal` or `method` in request body")
            })?;
            let scene_id = req.scene_id.clone();
            tokio::task::spawn_blocking(move || {
                load_frozen_l1_proposal(&priors_dir, opts, &scene_id, &method)
            })
            .await
            .map_err(ApiError::internal)?
            .map_err(|e| ApiError::bad_request(e.to_string()))?
        }
    };
    let scene_id = req.scene_id;
    let cfg = tokio::task::spawn_blocking(move || {
        build_closed_loop_config_for_l1_scene(opts, &scene_id, proposal)
    })
    .await
    .map_err(ApiError::internal)?
    .map_err(|e| ApiError::bad_request(e.to_string()))?;

    let jobs = state.jobs.clone();
    let resp = jobs
        .run(move |cancel| execute_and_cache(&state, &cell.cell, cfg, cancel))
        .await?;
    Ok(Json(resp))
}
