//! Scenarios, runs, scene preview and per-step frames.

use std::sync::Arc;

use axum::Json;
use axum::extract::{Path, Query, State};
use serde::Deserialize;
use vg_core::CellId;
use vg_eval::{
    ReadConfig, ScenarioCategory, ScenarioConfig, ScenarioId, change_task, editable_preset,
    fit_to_tool, list_scenarios, scenario_schema, with_editable_fields,
};

use crate::cells::StudioCell;
use crate::error::{ApiError, ApiJson};
use crate::render::{build_frame_response, build_stereo_frame_response};
use crate::saved_log::SavedLog;
use crate::scene::build_preview_scene;
use crate::state::{AppState, FrameCamera, check_config, check_seed, execute_and_cache};
use crate::wire::{
    CellQuery, ChangeTaskRequest, ChangeTaskResponse, ConfigPayloadRequest, DrawnRun, FrameQuery,
    FrameResponse, LoggedRun, PreviewSceneResponse, ReadConfigResponse, RunRequest, RunResponse,
    SavedRun, ScenarioEntry, StereoFrameQuery, StereoFrameResponse,
};

/// The preset that the request names, with its changes. The caller fits it to the tool of the cell
/// with [`fit_to_tool`] once it knows the cell.
pub(crate) fn build_config_from_request(req: &RunRequest) -> Result<ScenarioConfig, ApiError> {
    let id = ScenarioId::from_slug(&req.scenario)
        .ok_or_else(|| ApiError::bad_request(format!("unknown scenario `{}`", req.scenario)))?;
    Ok(req.overrides().build(id)?)
}

pub(crate) async fn health() -> Json<serde_json::Value> {
    Json(serde_json::json!({
        "status": "ok",
        "service": "vg-server",
        "version": env!("CARGO_PKG_VERSION"),
    }))
}

/// Query of `GET /api/scenarios`.
#[derive(Debug, Default, Deserialize)]
pub(crate) struct ScenarioListQuery {
    /// `regression` also lists the regression-set presets hidden from the Studio.
    include: Option<String>,
}

pub(crate) async fn scenarios(Query(q): Query<ScenarioListQuery>) -> Json<Vec<ScenarioEntry>> {
    let with_regression = q.include.as_deref() == Some("regression");
    Json(
        list_scenarios()
            .into_iter()
            .filter(|d| with_regression || d.category == ScenarioCategory::Showcase)
            .map(ScenarioEntry::new)
            .collect(),
    )
}

/// `GET /api/scenario-schema`: JSON Schema of a [`ScenarioConfig`], see [`scenario_schema`].
pub(crate) async fn scenario_schema_handler() -> Json<serde_json::Value> {
    Json(scenario_schema())
}

/// `GET /api/scenarios/{slug}/config`: the preset, with the geometry it gets in the cell of the
/// query ([`CellQuery`]) written out.
pub(crate) async fn scenario_config_handler(
    State(state): State<AppState>,
    Path(slug): Path<String>,
    Query(q): Query<CellQuery>,
) -> Result<Json<ScenarioConfig>, ApiError> {
    let id = ScenarioId::from_slug(&slug)
        .ok_or_else(|| ApiError::not_found(format!("unknown scenario `{slug}`")))?;
    let cell = match (q.cell, q.content_hash) {
        (Some(name), Some(content_hash)) => Some(CellId { name, content_hash }),
        (None, None) => None,
        _ => {
            return Err(ApiError::bad_request(
                "`cell` and `content_hash` belong together: give both or neither",
            ));
        }
    };
    let cell = state.cell_of_run(cell, &ScenarioConfig::preset(id)).await?;
    let cfg = editable_preset(&cell.cell, id).map_err(|e| ApiError::from_run(&e))?;
    Ok(Json(cfg))
}

pub(crate) async fn run_handler(
    State(state): State<AppState>,
    ApiJson(req): ApiJson<RunRequest>,
) -> Result<Json<RunResponse>, ApiError> {
    let cfg = build_config_from_request(&req)?;
    let cell = state.cell_of_run(req.cell, &cfg).await?;
    let cfg = fit_to_tool(&cell.cell, cfg);
    run(state, cell, cfg).await
}

async fn run(
    state: AppState,
    cell: Arc<StudioCell>,
    cfg: impl Into<ReadConfig>,
) -> Result<Json<RunResponse>, ApiError> {
    let cfg = cfg.into();
    let jobs = state.jobs.clone();
    let resp = jobs
        .run(move |cancel| execute_and_cache(&state, &cell.cell, cfg, cancel))
        .await?;
    Ok(Json(resp))
}

pub(crate) async fn run_config_handler(
    State(state): State<AppState>,
    ApiJson(req): ApiJson<ConfigPayloadRequest>,
) -> Result<Json<RunResponse>, ApiError> {
    req.config.config.validate().map_err(ApiError::validation)?;
    let cell = state.cell_of_run(req.cell, &req.config.config).await?;
    run(state, cell, req.config).await
}

/// `GET /api/runs/{run_id}`: the full response of a cached run, as `POST /api/run` returned it.
/// The Studio fetches it when a live run ends.
pub(crate) async fn run_response_handler(
    State(state): State<AppState>,
    Path(run_id): Path<String>,
) -> Result<Json<RunResponse>, ApiError> {
    let cached = state.cached_run(&run_id)?;
    let resp = tokio::task::spawn_blocking(move || crate::scene::to_run_response(run_id, &cached))
        .await
        .map_err(ApiError::internal)??;
    Ok(Json(resp))
}

/// `GET /api/saved-run`: the run that the Studio opens with, or `null` if the server was started
/// without a log.
pub(crate) async fn saved_run_handler(
    State(state): State<AppState>,
) -> Result<Json<Option<SavedRun>>, ApiError> {
    let run = match state.saved_log.clone() {
        None => return Ok(Json(None)),
        Some(SavedLog::LogOnly(run)) => SavedRun::LogOnly(Box::new(LoggedRun::clone(&run))),
        Some(SavedLog::Drawn {
            run_id,
            no_repeat,
            program_note,
            scene_note,
        }) => {
            let Json(run) = run_response_handler(State(state), Path(run_id)).await?;
            SavedRun::Drawn(Box::new(DrawnRun {
                run,
                no_repeat,
                program_note,
                scene_note,
            }))
        }
    };
    Ok(Json(Some(run)))
}

/// `POST /api/read-config`: the configuration as the server reads it, with every omitted
/// optional field at its default and the geometry the runner would choose written out, as
/// [`scenario_config_handler`] does for a preset. Not validated: the Editor's form needs a complete
/// configuration, also one it is about to repair. Only settings that this version does not know and a
/// seed that the page would round are refused. The Editor takes a problem with a path for the former
/// and offers to read the configuration without them.
pub(crate) async fn read_config_handler(
    State(state): State<AppState>,
    ApiJson(req): ApiJson<ConfigPayloadRequest>,
) -> Result<Json<ReadConfigResponse>, ApiError> {
    let left_out = req.config.notes();
    let cfg = req.config.config;
    check_seed("seed", cfg.seed)?;
    let cell = state.cell_of_run(req.cell, &cfg).await?;
    let config = with_editable_fields(&cell.cell, cfg).map_err(|e| ApiError::from_run(&e))?;
    Ok(Json(ReadConfigResponse {
        notes: config.notes(),
        config,
        left_out,
    }))
}

/// `POST /api/change-task`: the configuration of the Editor after the user has chosen another task,
/// controller or fidelity, see [`change_task`]. Not validated, like [`read_config_handler`].
pub(crate) async fn change_task_handler(
    State(state): State<AppState>,
    ApiJson(req): ApiJson<ChangeTaskRequest>,
) -> Result<Json<ChangeTaskResponse>, ApiError> {
    let cell = match req.cell {
        Some(id) => Some(state.cell(id).await?),
        None => None,
    };
    let cell = cell.as_ref().map(|c| &c.cell);
    let changed = change_task(cell, req.config.as_written(), req.kept, req.change);
    let (config, kept) = changed.map_err(|e| ApiError::from_run(&e))?;
    Ok(Json(ChangeTaskResponse { config, kept }))
}

pub(crate) async fn preview_scene_handler(
    State(state): State<AppState>,
    ApiJson(req): ApiJson<ConfigPayloadRequest>,
) -> Result<Json<PreviewSceneResponse>, ApiError> {
    // What the user is typing: an unfit title is refused here and not replaced, as it is in a file.
    let cfg = req.config.as_written();
    cfg.validate().map_err(ApiError::validation)?;
    let cell = state.cell_of_run(req.cell, &cfg).await?;
    check_config(&state, &cell.cell, &cfg)?;
    let previews = state.previews.clone();
    let resp = previews
        .run(move |_| build_preview_scene(&cell.cell, &cfg, &state.workpieces))
        .await?;
    Ok(Json(resp))
}

pub(crate) async fn frame_handler(
    State(state): State<AppState>,
    Path((run_id, step_index)): Path<(String, usize)>,
    Query(query): Query<FrameQuery>,
) -> Result<Json<FrameResponse>, ApiError> {
    let cached = state.cached_run(&run_id)?;
    let camera = FrameCamera::parse(query.camera.as_deref())?;

    // Rendering and PNG encoding are CPU-bound: keep them off the async workers.
    let resp = tokio::task::spawn_blocking(move || {
        build_frame_response(&cached, run_id, step_index, step_index, camera, true)
    })
    .await
    .map_err(ApiError::internal)??;
    // The image may have made the run larger.
    state.runs.lock().expect("runs lock").evict();
    Ok(Json(resp))
}

pub(crate) async fn stereo_frame_handler(
    State(state): State<AppState>,
    Path((run_id, step_index)): Path<(String, usize)>,
    Query(query): Query<StereoFrameQuery>,
) -> Result<Json<StereoFrameResponse>, ApiError> {
    let cached = state.cached_run(&run_id)?;
    let rig = query.rig.unwrap_or_else(|| "eih".to_owned());

    let resp = tokio::task::spawn_blocking(move || {
        build_stereo_frame_response(&cached, run_id, step_index, &rig)
    })
    .await
    .map_err(ApiError::internal)??;
    state.runs.lock().expect("runs lock").evict();
    Ok(Json(resp))
}

#[cfg(test)]
mod request_compat_tests {
    //! The request → configuration mapping is pinned by
    //! `tests/fixtures/run_request_configs.jsonl`, generated at commit `990ea29` (before
    //! `ScenarioOverrides`): one line per request of [`request_battery`] with the FNV-1a hash
    //! of the resulting configuration JSON, or of the error status and message.

    use super::*;
    use crate::wire::ScenarioSettings;
    use vg_eval::scenario_workcell;

    fn request_battery() -> Vec<serde_json::Value> {
        let combos: Vec<serde_json::Value> = vec![
            serde_json::json!({}),
            serde_json::json!({"seed": 7, "delay_ms": 35.0}),
            serde_json::json!({"delay_ms": -5.0}),
            serde_json::json!({"disturbance_mm": 3.0, "disturbance_yaw_deg": 1.0}),
            serde_json::json!({"disturbance_yaw_deg": 2.0}),
            serde_json::json!({"disturbance_mm": 0.0}),
            serde_json::json!({"dropout_enabled": true}),
            serde_json::json!({"dropout_enabled": false}),
            serde_json::json!({"calib_mismatch_mm": 1.5, "calib_mismatch_deg": 0.5, "calib_mismatch_z_mm": 2.0}),
            serde_json::json!({"contour_offset_mm": -2.0}),
            serde_json::json!({"controller": "open_loop_baseline"}),
            serde_json::json!({"controller": "contour_closed_loop", "shape_preset": "plate"}),
            serde_json::json!({"stereo_rig": "wrist_stereo", "part_elevation_mm": 40.0, "part_tilt_deg": [5.0, -3.0]}),
            serde_json::json!({"guidance_law": "ibvs", "use_estimator": true}),
            serde_json::json!({"use_estimator": false}),
            serde_json::json!({"fov_governor": true}),
            serde_json::json!({"bound_mpc": true}),
            serde_json::json!({"bound_mpc": false}),
            serde_json::json!({"part_tilt_deg": [50.0, 0.0]}),
            serde_json::json!({"part_tilt_deg": [50.0, 0.0], "bound_mpc": true}),
            serde_json::json!({"part_tilt_deg": [50.0, 0.0], "guidance_law": "pbvs"}),
            serde_json::json!({"part_elevation_mm": 500.0, "fov_governor": true}),
        ];
        let mut out = Vec::new();
        for d in list_scenarios() {
            for c in &combos {
                let mut r = c.clone();
                r["scenario"] = serde_json::Value::String(d.slug.clone());
                out.push(r);
            }
        }
        out.push(serde_json::json!({"scenario": "nope"}));
        out.push(serde_json::json!({"scenario": "e6_teach_repeat_rigid", "seed": 3}));
        out
    }

    fn outcome(req: &serde_json::Value) -> serde_json::Value {
        let parsed: RunRequest = serde_json::from_value(req.clone()).unwrap();
        match build_config_from_request(&parsed) {
            Ok(cfg) => serde_json::json!({"req": req, "ok": cfg}),
            Err(e) => {
                // The words only: the records are older than the paths.
                let texts = e.validation_errors.map(|errors| {
                    let texts = errors.into_iter().map(|error| error.text);
                    texts.collect::<Vec<_>>()
                });
                serde_json::json!({
                    "req": req,
                    "status": e.status.as_u16(),
                    "err": e.error,
                    "validation_errors": texts,
                })
            }
        }
    }

    /// The configuration of a request that names `id` and the given fields.
    fn config(id: ScenarioId, fields: serde_json::Value) -> Option<ScenarioConfig> {
        let mut req = fields;
        req["scenario"] = id.slug().into();
        build_config_from_request(&serde_json::from_value(req).unwrap()).ok()
    }

    fn json(cfg: &ScenarioConfig) -> serde_json::Value {
        serde_json::to_value(cfg).unwrap()
    }

    /// The Studio names a scenario and what the user has changed, so this is a run without a
    /// change: what `vg-cli run` does with the name alone.
    #[test]
    fn a_request_with_only_a_name_is_the_preset() {
        for d in list_scenarios() {
            let cfg = config(d.id, serde_json::json!({})).unwrap();
            assert_eq!(
                json(&cfg),
                json(&ScenarioConfig::preset(d.id)),
                "{}",
                d.slug
            );
        }
    }

    /// The Studio shows these values as those of the scenario, so each has to mean what a request
    /// means by it: given back alone, it changes nothing.
    #[test]
    fn the_settings_of_a_scenario_change_nothing_when_they_are_given_back() {
        for d in list_scenarios() {
            let preset = ScenarioConfig::preset(d.id);
            let settings = serde_json::to_value(ScenarioSettings::of(&preset)).unwrap();
            for (field, value) in settings.as_object().unwrap() {
                // A text for the reader, and what a request cannot give back.
                if ["motion", "takes_step"].contains(&field.as_str()) || value.is_null() {
                    continue;
                }
                let cfg = config(d.id, serde_json::json!({ field: value }))
                    .unwrap_or_else(|| panic!("{} refuses {field}", d.slug));
                let mut expected = preset.clone();
                if field == "delay_ms" && expected.timing.pipeline_latency.take().is_some() {
                    expected.timing.delay_s = cfg.timing.delay_s;
                }
                assert_eq!(json(&cfg), json(&expected), "{} {field}", d.slug);
            }
        }
    }

    /// The ends and the choices of what the Studio offers for each setting.
    fn offered() -> Vec<(&'static str, Vec<serde_json::Value>)> {
        use serde_json::json;
        let on_off = || vec![json!(false), json!(true)];
        let shapes = "kidney bracket_l plate_with_hole plate plate_variant straight_edge";
        let words = |words: &str| words.split(' ').map(|w| json!(w)).collect();
        vec![
            ("seed", vec![json!(0), json!(99_999)]),
            ("shape_preset", words(shapes)),
            (
                "disturbance_mm",
                vec![json!(-10.0), json!(0.0), json!(10.0)],
            ),
            (
                "disturbance_yaw_deg",
                vec![json!(-6.0), json!(0.0), json!(6.0)],
            ),
            ("delay_ms", vec![json!(0.0), json!(150.0)]),
            ("dropout_enabled", on_off()),
            ("calib_mismatch_mm", vec![json!(-5.0), json!(5.0)]),
            ("calib_mismatch_deg", vec![json!(-3.0), json!(3.0)]),
            ("calib_mismatch_z_mm", vec![json!(-6.0), json!(6.0)]),
            (
                "stereo_rig",
                words("mono wrist_stereo ceiling_stereo dual_stereo"),
            ),
            ("part_elevation_mm", vec![json!(-20.0), json!(120.0)]),
            (
                "part_tilt_deg",
                vec![json!([-15.0, 15.0]), json!([0.0, 0.0])],
            ),
            ("bound_mpc", on_off()),
            (
                "guidance_law",
                words("look_then_move pbvs ibvs hybrid_2_5d"),
            ),
            ("use_estimator", on_off()),
            ("fov_governor", on_off()),
            ("feedforward", on_off()),
        ]
    }

    /// The page sends the settings that the entry of the scenario has with the chosen controller.
    /// For every scenario and controller the server accepts any two of them together.
    #[test]
    fn a_request_can_have_the_settings_that_the_list_names_with_its_controller() {
        let offered = offered();
        for d in list_scenarios() {
            let (id, slug) = (d.id, d.slug.clone());
            let entry = ScenarioEntry::new(d);
            assert!([0, 4].contains(&entry.with_controller.len()), "{slug}");
            let own = std::iter::once((None, &entry.settings));
            let chosen = entry.with_controller.iter().map(|s| (s.controller, s));
            for (controller, settings) in own.chain(chosen) {
                let step = settings.takes_step;
                let settings = serde_json::to_value(settings).unwrap();
                let takes = |name: &str| {
                    !settings[name].is_null() || (step && name.starts_with("disturbance_"))
                };
                let request = |fields: &[(&str, &serde_json::Value)]| {
                    let mut req = serde_json::json!({});
                    if let Some(controller) = controller {
                        req["controller"] = serde_json::to_value(controller).unwrap();
                    }
                    for (name, value) in fields {
                        req[*name] = (*value).clone();
                    }
                    let cfg = config(id, req.clone());
                    let runs =
                        cfg.filter(|cfg| scenario_workcell(cfg.own_cell().unwrap(), cfg).is_ok());
                    assert!(runs.is_some(), "{slug} refuses {req}");
                };
                let taken: Vec<_> = offered.iter().filter(|(name, _)| takes(name)).collect();
                for (i, (a, first)) in taken.iter().enumerate() {
                    for x in first {
                        request(&[(a, x)]);
                        for (b, second) in &taken[i + 1..] {
                            for y in second {
                                request(&[(a, x), (b, y)]);
                            }
                        }
                    }
                }
            }
        }
    }

    /// The Studio offers the height and the tilt of the part by these values.
    #[test]
    fn a_scenario_that_refuses_a_raised_or_tilted_part_has_no_such_setting() {
        for d in list_scenarios() {
            let settings = ScenarioSettings::of(&ScenarioConfig::preset(d.id));
            let accepts = |fields| config(d.id, fields).is_some();
            let raised = accepts(serde_json::json!({"part_elevation_mm": 10.0}));
            assert_eq!(settings.part_elevation_mm.is_some(), raised, "{}", d.slug);
            let tilted = accepts(serde_json::json!({"part_tilt_deg": [0.0, 5.0]}));
            assert_eq!(settings.part_tilt_deg.is_some(), tilted, "{}", d.slug);
        }
    }

    /// An override changes what it names and leaves the rest of the step to the scenario.
    #[test]
    fn a_step_keeps_what_the_request_does_not_name() {
        let id = ScenarioId::E3MultirateOcclusionRecovery;
        let step = |fields| match config(id, fields).unwrap().object_motion {
            vg_sim::ObjectMotion::StepShift {
                at_s,
                delta_x_mm,
                delta_y_mm,
                delta_yaw_deg,
            } => [at_s, delta_x_mm, delta_y_mm, delta_yaw_deg],
            other => panic!("{other:?}"),
        };
        let [at_s, x, _, yaw] = step(serde_json::json!({}));
        let changed = step(serde_json::json!({ "disturbance_mm": 3.0 }));
        assert_eq!(changed, [at_s, x, 3.0, yaw]);
    }

    fn fnv1a64(text: &str) -> String {
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        for &b in text.as_bytes() {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
        format!("{h:016x}")
    }

    #[test]
    fn run_requests_map_to_the_pinned_configurations_and_errors() {
        let pinned = include_str!("../../tests/fixtures/run_request_configs.jsonl");
        let battery = request_battery();
        let lines: Vec<&str> = pinned.lines().collect();
        assert_eq!(lines.len(), battery.len(), "request battery changed");
        for (line, req) in lines.iter().zip(&battery) {
            let pinned: serde_json::Value = serde_json::from_str(line).unwrap();
            assert_eq!(&pinned["req"], req, "battery order changed");
            let got = serde_json::to_string(&outcome(req)).unwrap();
            assert_eq!(
                pinned["fnv"].as_str().unwrap(),
                fnv1a64(&got),
                "request {req} now gives {got}"
            );
        }
    }
}
