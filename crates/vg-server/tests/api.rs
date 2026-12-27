#[path = "../../vg-eval/tests/older_form/mod.rs"]
mod older_form;

use axum::body::Body;
use axum::http::{Request, StatusCode};
use http_body_util::BodyExt;
use serde_json::Value;
use tower::ServiceExt;
use vg_server::{AppState, build_router};

#[tokio::test]
async fn server_health_scenarios_run_and_frame_work_end_to_end() {
    let app = build_router(AppState::new(), None);

    // 1. GET /api/health
    let resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/api/health")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::OK);
    let body = resp.into_body().collect().await.unwrap().to_bytes();
    let json: Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(json["status"], "ok");

    // 2. GET /api/scenarios
    let resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/api/scenarios")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::OK);
    let body = resp.into_body().collect().await.unwrap().to_bytes();
    let scenarios: Vec<Value> = serde_json::from_slice(&body).unwrap();
    assert!(scenarios.len() >= 9);

    // 3. POST /api/run
    let run_req = serde_json::json!({
        "scenario": "e4_eye_in_hand_contour_follow"
    });
    let resp = app
        .clone()
        .oneshot(
            Request::builder()
                .method("POST")
                .uri("/api/run")
                .header("content-type", "application/json")
                .body(Body::from(run_req.to_string()))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::OK);
    let body = resp.into_body().collect().await.unwrap().to_bytes();
    let run_json: Value = serde_json::from_slice(&body).unwrap();
    let run_id = run_json["run_id"].as_str().unwrap().to_owned();
    assert!(run_json["log"]["summary"]["success"].as_bool().unwrap());
    assert!(!run_json["link_keyframes"].as_array().unwrap().is_empty());

    // 4. GET /api/runs/:run_id/frame/0
    let resp = app
        .oneshot(
            Request::builder()
                .uri(format!("/api/runs/{run_id}/frame/0"))
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::OK);
    let body = resp.into_body().collect().await.unwrap().to_bytes();
    let frame_json: Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(frame_json["width"], 320);
    assert_eq!(frame_json["height"], 240);
    assert!(!frame_json["png_base64"].as_str().unwrap().is_empty());
}

async fn get_json(app: &axum::Router, uri: &str) -> (StatusCode, Vec<u8>) {
    let resp = app
        .clone()
        .oneshot(Request::builder().uri(uri).body(Body::empty()).unwrap())
        .await
        .unwrap();
    let status = resp.status();
    let body = resp.into_body().collect().await.unwrap().to_bytes();
    (status, body.to_vec())
}

async fn post_run(app: &axum::Router, req: Value) -> Value {
    let resp = app
        .clone()
        .oneshot(
            Request::builder()
                .method("POST")
                .uri("/api/run")
                .header("content-type", "application/json")
                .body(Body::from(req.to_string()))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::OK);
    let body = resp.into_body().collect().await.unwrap().to_bytes();
    serde_json::from_slice(&body).unwrap()
}

#[tokio::test]
async fn scenario_metadata_describes_goal_criteria_and_pipeline_for_every_scenario() {
    let app = build_router(AppState::new(), None);
    let (status, body) = get_json(&app, "/api/scenarios?include=regression").await;
    assert_eq!(status, StatusCode::OK);
    let scenarios: Vec<Value> = serde_json::from_slice(&body).unwrap();
    assert!(!scenarios.is_empty());

    let allowed_stages = ["camera", "perception", "estimator", "controller", "robot"];
    for sc in &scenarios {
        let slug = sc["slug"].as_str().unwrap();
        let experiment = sc["experiment"].as_str().unwrap();
        assert!(
            ["E0", "E1", "E2", "E3", "E4", "E5", "E6", "G1", "G7", "G8"].contains(&experiment),
            "{slug}: experiment `{experiment}`"
        );
        assert!(
            slug.starts_with(&experiment.to_lowercase()),
            "{slug}: experiment `{experiment}` does not match slug"
        );
        assert!(!sc["goal"].as_str().unwrap().is_empty(), "{slug}: goal");
        assert!(
            !sc["fidelity_note"].as_str().unwrap().is_empty(),
            "{slug}: fidelity_note"
        );

        let criteria = sc["success_criteria"].as_array().unwrap();
        assert!(!criteria.is_empty(), "{slug}: success_criteria");
        assert!(
            criteria.iter().all(|c| !c.as_str().unwrap().is_empty()),
            "{slug}: empty criterion"
        );

        let pipeline = sc["pipeline"].as_array().unwrap();
        assert!(pipeline.len() >= 3, "{slug}: pipeline too short");
        let mut last_rank = 0usize;
        for stage in pipeline {
            let kind = stage["stage"].as_str().unwrap();
            let rank = allowed_stages
                .iter()
                .position(|s| *s == kind)
                .unwrap_or_else(|| panic!("{slug}: unknown stage `{kind}`"));
            assert!(rank >= last_rank, "{slug}: pipeline stages out of order");
            last_rank = rank;
            assert!(
                !stage["label"].as_str().unwrap().is_empty(),
                "{slug}: label"
            );
            assert!(
                !stage["detail"].as_str().unwrap().is_empty(),
                "{slug}: detail"
            );
        }
        assert_eq!(pipeline.first().unwrap()["stage"], "camera", "{slug}");
        assert_eq!(pipeline.last().unwrap()["stage"], "robot", "{slug}");
    }

    // Criteria are generated from the preset gate (E4 milestone: 1.0 mm cross-track RMS).
    let e4 = scenarios
        .iter()
        .find(|s| s["slug"] == "e4_eye_in_hand_contour_follow")
        .unwrap();
    assert!(
        e4["success_criteria"]
            .as_array()
            .unwrap()
            .iter()
            .any(|c| c == "Cross-track RMS ≤ 1.0 mm")
    );
}

#[tokio::test]
async fn e4_run_serves_cached_tracker_input_frames_and_events() {
    let app = build_router(AppState::new(), None);
    let run = post_run(
        &app,
        serde_json::json!({ "scenario": "e4_eye_in_hand_contour_follow" }),
    )
    .await;
    let run_id = run["run_id"].as_str().unwrap();

    // 20 Hz camera on a 100 Hz sim loop.
    let stride = run["capture_stride_steps"].as_u64().unwrap();
    assert_eq!(stride, 5);

    let events = run["events"].as_array().unwrap();
    let disturbance = events
        .iter()
        .find(|e| e["kind"] == "disturbance")
        .expect("E4 preset schedules a step-shift disturbance");
    assert!((disturbance["t_start_s"].as_f64().unwrap() - 2.0).abs() < 1e-9);
    assert!(disturbance["t_end_s"].is_null());
    assert!(!disturbance["label"].as_str().unwrap().is_empty());

    // A step between captures snaps back to the frame the tracker actually processed.
    let requested = 2 * stride + 2;
    let uri = format!("/api/runs/{run_id}/frame/{requested}?camera=eih");
    let (status, first) = get_json(&app, &uri).await;
    assert_eq!(status, StatusCode::OK);
    let frame: Value = serde_json::from_slice(&first).unwrap();
    assert_eq!(frame["source"], "tracker_input");
    assert_eq!(frame["step_index"].as_u64().unwrap(), 2 * stride);
    assert!(frame["step_index"].as_u64().unwrap() <= requested);
    let dt = run["log"]["steps"][1]["sim_time_s"].as_f64().unwrap();
    assert!((frame["sim_time_s"].as_f64().unwrap() - (2 * stride) as f64 * dt).abs() < 1e-9);
    assert!(!frame["png_base64"].as_str().unwrap().is_empty());

    // Repeat request is a cache lookup returning byte-identical output.
    let (_, second) = get_json(&app, &uri).await;
    assert_eq!(first, second);

    // The external camera is never a tracker input: it is re-rendered (and cached too).
    let ext_uri = format!("/api/runs/{run_id}/frame/{requested}?camera=ext");
    let (status, ext_first) = get_json(&app, &ext_uri).await;
    assert_eq!(status, StatusCode::OK);
    let ext: Value = serde_json::from_slice(&ext_first).unwrap();
    assert_eq!(ext["source"], "re_render");
    assert_eq!(ext["step_index"].as_u64().unwrap(), requested);
    let (_, ext_second) = get_json(&app, &ext_uri).await;
    assert_eq!(ext_first, ext_second);

    let (status, _) = get_json(&app, &format!("/api/runs/{run_id}/frame/999999")).await;
    assert_eq!(status, StatusCode::NOT_FOUND);
}

#[tokio::test]
async fn analytical_run_reports_events_and_ninth_run_evicts_the_first() {
    let app = build_router(AppState::new(), None);

    // Run 1: analytical scenario with a requested disturbance and dropout window.
    let first = post_run(
        &app,
        serde_json::json!({
            "scenario": "e0_line_follow_disturbance",
            "disturbance_mm": 3.0,
            "dropout_enabled": true
        }),
    )
    .await;
    assert_eq!(first["run_id"], "run-1");
    assert_eq!(first["capture_stride_steps"].as_u64().unwrap(), 1);
    let events = first["events"].as_array().unwrap();
    let disturbance = events.iter().find(|e| e["kind"] == "disturbance").unwrap();
    assert_eq!(disturbance["t_start_s"], 1.4, "the time of the scenario");
    let dropout = events.iter().find(|e| e["kind"] == "dropout").unwrap();
    assert!(dropout["t_end_s"].as_f64().unwrap() > dropout["t_start_s"].as_f64().unwrap());

    // Analytical runs have no tracker image: the frame is an on-demand re-render.
    let (status, body) = get_json(&app, "/api/runs/run-1/frame/3").await;
    assert_eq!(status, StatusCode::OK);
    let frame: Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(frame["source"], "re_render");
    assert_eq!(frame["step_index"].as_u64().unwrap(), 3);

    // Runs 2..=8 fill the cache; everything is still present.
    for _ in 2..=vg_server::MAX_CACHED_RUNS {
        post_run(&app, serde_json::json!({ "scenario": "e0_pbvs_converge" })).await;
    }
    // Touch every run except run-1 so that run-1 is the least recently used.
    for i in 2..=vg_server::MAX_CACHED_RUNS {
        let (status, _) = get_json(&app, &format!("/api/runs/run-{i}/frame/0")).await;
        assert_eq!(status, StatusCode::OK);
    }

    // The 9th run evicts the 1st.
    let ninth = post_run(&app, serde_json::json!({ "scenario": "e0_pbvs_converge" })).await;
    assert_eq!(ninth["run_id"], "run-9");
    let (status, _) = get_json(&app, "/api/runs/run-1/frame/0").await;
    assert_eq!(status, StatusCode::NOT_FOUND);
    for i in [2, 9] {
        let (status, _) = get_json(&app, &format!("/api/runs/run-{i}/frame/0")).await;
        assert_eq!(status, StatusCode::OK);
    }
}

#[tokio::test]
async fn legacy_scenario_slug_is_accepted_and_reported_under_its_canonical_id() {
    let app = build_router(AppState::new(), None);

    // The listing only advertises canonical slugs.
    let (_, body) = get_json(&app, "/api/scenarios").await;
    let scenarios: Vec<Value> = serde_json::from_slice(&body).unwrap();
    for legacy in [
        "e5_active_glare_avoidance",
        "e6_teach_repeat_rigid",
        "e6_teach_repeat_variant",
    ] {
        assert!(scenarios.iter().all(|s| s["slug"] != legacy));
    }

    // A request that still uses a legacy slug runs the renamed scenario.
    let run = post_run(
        &app,
        serde_json::json!({ "scenario": "e6_teach_repeat_rigid" }),
    )
    .await;
    assert_eq!(
        run["log"]["scenario_id"],
        "e6_prior_guided_acquisition_moved"
    );
    // The prior is declared as a simulation, never as a learned model.
    let provenance = run["log"]["summary"]["prior_provenance"].as_str().unwrap();
    assert!(
        provenance.starts_with("truth_perturbed_sim"),
        "{provenance}"
    );
}

async fn post_json(app: &axum::Router, uri: &str, req: Value) -> (StatusCode, Value) {
    let resp = app
        .clone()
        .oneshot(
            Request::builder()
                .method("POST")
                .uri(uri)
                .header("content-type", "application/json")
                .body(Body::from(req.to_string()))
                .unwrap(),
        )
        .await
        .unwrap();
    let status = resp.status();
    let body = resp.into_body().collect().await.unwrap().to_bytes();
    let json = serde_json::from_slice(&body).unwrap_or(Value::Null);
    (status, json)
}

#[tokio::test]
async fn pose_reach_scenarios_list_their_guidance_laws_and_tolerance() {
    let app = build_router(AppState::new(), None);
    let (_, body) = get_json(&app, "/api/scenarios?include=regression").await;
    let scenarios: Vec<Value> = serde_json::from_slice(&body).unwrap();

    let g1: Vec<&Value> = scenarios
        .iter()
        .filter(|s| s["experiment"] == "G1")
        .collect();
    assert_eq!(g1.len(), 5);
    for s in &g1 {
        let laws: Vec<&str> = s["guidance_laws"]
            .as_array()
            .unwrap()
            .iter()
            .map(|l| l["id"].as_str().unwrap())
            .collect();
        assert_eq!(laws, ["look_then_move", "pbvs", "ibvs", "hybrid_2_5d"]);
        for l in s["guidance_laws"].as_array().unwrap() {
            assert!(!l["label"].as_str().unwrap().is_empty());
            assert!(!l["description"].as_str().unwrap().is_empty());
            assert_eq!(
                l["supports_estimator"].as_bool().unwrap(),
                l["id"] != "look_then_move"
            );
        }
        assert_eq!(s["default_guidance_law"], "pbvs");
        assert_eq!(s["pose_tolerance"]["pos_mm"], 1.0);
        assert_eq!(s["pose_tolerance"]["rot_deg"], 0.5);
    }
    // Other scenarios advertise no guidance-law axis.
    let e0 = scenarios
        .iter()
        .find(|s| s["slug"] == "e0_pbvs_converge")
        .unwrap();
    assert!(e0["guidance_laws"].as_array().unwrap().is_empty());
    assert!(e0["default_guidance_law"].is_null());
}

#[tokio::test]
async fn pose_reach_run_accepts_a_law_and_reports_target_errors_and_detection() {
    let app = build_router(AppState::new(), None);
    let run = post_run(
        &app,
        serde_json::json!({
            "scenario": "g1_pose_reach_nominal",
            "guidance_law": "hybrid_2_5d",
            "use_estimator": true
        }),
    )
    .await;
    let pr = &run["pose_reach"];
    assert_eq!(pr["law"], "hybrid_2_5d");
    assert_eq!(pr["use_estimator"], true);
    assert_eq!(pr["estimator_applied"], true);
    assert_eq!(pr["fidelity"], "synthetic_image");
    assert_eq!(pr["tolerance"]["pos_mm"], 1.0);
    assert!(pr["metrics"]["success"].as_bool().unwrap());
    assert!(pr["metrics"]["final_pos_err_mm"].as_f64().unwrap() < 0.1);
    assert!(pr["metrics"]["time_to_converge_s"].as_f64().unwrap() < 2.5);

    // Per-step pose error against the target, on the same axis as the log steps.
    let n = run["log"]["steps"].as_array().unwrap().len();
    assert_eq!(pr["time_s"].as_array().unwrap().len(), n);
    assert_eq!(pr["pos_err_mm"].as_array().unwrap().len(), n);
    assert_eq!(pr["rot_err_deg"].as_array().unwrap().len(), n);
    // Target pose (part -> camera goal) and where it lies in the true world.
    assert!(pr["part_se3_cam_goal"].is_object() || pr["part_se3_cam_goal"].is_array());
    assert!(!pr["true_world_se3_cam_goal"].is_null());
    assert_eq!(pr["goal_pixels"].as_array().unwrap().len(), 6);
    // Detected versus true part pose, for display.
    let first = &pr["detection"]["first"];
    assert_eq!(first["detected_mm_deg"].as_array().unwrap().len(), 3);
    assert_eq!(first["true_mm_deg"].as_array().unwrap().len(), 3);
    assert!(first["pos_err_mm"].as_f64().unwrap() < 0.2);
    for k in 0..3 {
        let drawn = pr["draw"]["part_pose_mm_deg"][k].as_f64().unwrap();
        let truth = first["true_mm_deg"][k].as_f64().unwrap();
        assert!((drawn - truth).abs() < 1e-9);
    }
    // The part outline is served for the scene view.
    assert!(run["true_contour_obj_mm"].as_array().unwrap().len() > 20);
    assert!(pr["part_outline_mm"].as_array().unwrap().len() > 20);

    // A tier B run serves the tracker input image.
    let run_id = run["run_id"].as_str().unwrap();
    let (status, body) = get_json(&app, &format!("/api/runs/{run_id}/frame/0")).await;
    assert_eq!(status, StatusCode::OK);
    let frame: Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(frame["source"], "tracker_input");

    // The law axis is rejected outside the pose-reach family.
    let (status, _) = post_json(
        &app,
        "/api/run",
        serde_json::json!({ "scenario": "e0_pbvs_converge", "guidance_law": "ibvs" }),
    )
    .await;
    assert_eq!(status, StatusCode::BAD_REQUEST);
    // Unknown law names are rejected at deserialisation.
    let (status, _) = post_json(
        &app,
        "/api/run",
        serde_json::json!({ "scenario": "g1_pose_reach_reference", "guidance_law": "magic" }),
    )
    .await;
    assert!(status.is_client_error());
}

#[tokio::test]
async fn pose_reach_compare_runs_each_law_from_the_same_conditions() {
    let app = build_router(AppState::new(), None);
    let (status, cmp) = post_json(
        &app,
        "/api/pose-reach/compare",
        serde_json::json!({
            "scenario": "g1_pose_reach_reference",
            "seed": 42,
            "laws": ["look_then_move", "pbvs", "ibvs", "hybrid_2_5d"]
        }),
    )
    .await;
    assert_eq!(status, StatusCode::OK);
    assert_eq!(cmp["scenario"], "g1_pose_reach_reference");
    assert_eq!(cmp["seed"], 42);
    assert_eq!(cmp["tolerance"]["pos_mm"], 1.0);
    assert!(cmp["wall_time_ms"].as_f64().unwrap() > 0.0);
    let rows = cmp["rows"].as_array().unwrap();
    let runs = cmp["runs"].as_array().unwrap();
    assert_eq!((rows.len(), runs.len()), (4, 4));
    for (i, law) in ["look_then_move", "pbvs", "ibvs", "hybrid_2_5d"]
        .iter()
        .enumerate()
    {
        assert_eq!(rows[i]["law"], *law);
        assert_eq!(rows[i]["run_id"], runs[i]["run_id"]);
        assert_eq!(runs[i]["pose_reach"]["law"], *law);
        assert_eq!(rows[i]["metrics"], runs[i]["pose_reach"]["metrics"]);
        assert!(rows[i]["metrics"]["final_pos_err_mm"].is_number());
        // Identical seeded conditions for every law.
        assert_eq!(runs[i]["pose_reach"]["draw"], runs[0]["pose_reach"]["draw"]);
        assert_eq!(runs[i]["log"]["seed"], 42);
    }
    assert!(rows[1]["metrics"]["success"].as_bool().unwrap());
    // Each run is cached and its frames can be fetched.
    let id = runs[3]["run_id"].as_str().unwrap();
    let (status, _) = get_json(&app, &format!("/api/runs/{id}/frame/0")).await;
    assert_eq!(status, StatusCode::OK);

    for bad in [
        serde_json::json!({ "scenario": "g1_pose_reach_reference", "laws": ["pbvs"] }),
        serde_json::json!({ "scenario": "g1_pose_reach_reference", "laws": ["pbvs", "pbvs"] }),
        serde_json::json!({ "scenario": "e0_pbvs_converge", "laws": ["pbvs", "ibvs"] }),
    ] {
        let (status, _) = post_json(&app, "/api/pose-reach/compare", bad).await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
    }
}

#[tokio::test]
async fn pose_reach_monte_carlo_returns_rates_records_and_wall_time() {
    let app = build_router(AppState::new(), None);
    let req = serde_json::json!({
        "scenario": "g1_pose_reach_reference",
        "trials": 12,
        "base_seed": 7,
        "laws": ["pbvs", "ibvs"],
        "estimator": "both"
    });
    let (status, mc) = post_json(&app, "/api/pose-reach/monte-carlo", req.clone()).await;
    assert_eq!(status, StatusCode::OK);
    assert_eq!(mc["scenario"], "g1_pose_reach_reference");
    assert_eq!(mc["base_seed"], 7);
    assert_eq!(mc["trials"], 12);
    assert!(mc["wall_time_ms"].as_f64().unwrap() > 0.0);
    let summary = mc["summary"].as_array().unwrap();
    assert_eq!(summary.len(), 4);
    for row in summary {
        assert_eq!(row["trials"], 12);
        let successes = row["successes"].as_u64().unwrap();
        assert!(successes <= 12);
        assert!((row["success_rate"].as_f64().unwrap() - successes as f64 / 12.0).abs() < 1e-9);
        assert!(row["final_pos_err_mm"]["p50"].is_number());
        assert!(row["final_pos_err_mm"]["p95"].is_number());
        assert!(row["final_rot_err_deg"]["p95"].is_number());
        assert!(row["fov_exit_trials"].is_number());
        assert!(row["saturation_trials"].is_number());
    }
    assert_eq!(summary[0]["law"], "pbvs");
    assert_eq!(summary[0]["use_estimator"], false);
    assert_eq!(summary[1]["use_estimator"], true);
    assert_eq!(summary[0]["successes"], 12);
    let records = mc["records"].as_array().unwrap();
    assert_eq!(records.len(), 48);
    assert!(records[0]["start_offset_pos_mm"].as_f64().unwrap() > 0.0);
    assert!(records[0]["success"].is_boolean());

    // Deterministic: the same request gives the same numbers.
    let (_, again) = post_json(&app, "/api/pose-reach/monte-carlo", req).await;
    assert_eq!(mc["summary"], again["summary"]);
    assert_eq!(mc["records"], again["records"]);

    // Bounded trial count, per tier.
    for (scenario, trials) in [
        (
            "g1_pose_reach_reference",
            vg_server::MAX_MC_TRIALS_TIER_A + 1,
        ),
        ("g1_pose_reach_nominal", vg_server::MAX_MC_TRIALS_TIER_B + 1),
        ("g1_pose_reach_reference", 0),
    ] {
        let (status, _) = post_json(
            &app,
            "/api/pose-reach/monte-carlo",
            serde_json::json!({ "scenario": scenario, "trials": trials }),
        )
        .await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
    }
    let (status, _) = post_json(
        &app,
        "/api/pose-reach/monte-carlo",
        serde_json::json!({ "scenario": "e0_pbvs_converge", "trials": 3 }),
    )
    .await;
    assert_eq!(status, StatusCode::BAD_REQUEST);
    for seed in [7, vg_server::MAX_SEED + 1] {
        let body = serde_json::json!({
            "scenario": "g1_pose_reach_reference", "trials": 1, "seed": seed
        });
        let (status, answer) = post_json(&app, "/api/pose-reach/monte-carlo", body).await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
        let error = answer["error"].as_str().unwrap();
        assert!(error.contains("`base_seed`"), "{error}");
    }
}

/// H27 / ADR 0012: an E1 run with the plate-with-hole preset sends the part's exact outline
/// (one hole), the cell it was rendered in, and the planned path from the external line.
#[tokio::test]
async fn e1_run_sends_exact_workpiece_cell_and_planned_path() {
    let app = build_router(AppState::new(), None);
    let run = post_run(
        &app,
        serde_json::json!({
            "scenario": "e1_external_line_open_loop",
            "shape_preset": "plate_with_hole"
        }),
    )
    .await;

    let wp = &run["workpiece"]["primary"];
    assert_eq!(wp["holes_mm"].as_array().unwrap().len(), 1);
    let outer = wp["outer_mm"].as_array().unwrap();
    assert!(outer.len() > 100);
    // Every outer vertex is on the 110 x 80 mm rounded plate (none collapsed to the origin).
    for p in outer {
        let (x, y) = (p[0].as_f64().unwrap(), p[1].as_f64().unwrap());
        assert!(
            x.abs().max(y.abs() * 55.0 / 40.0) > 54.0 - 2.0,
            "vertex ({x}, {y})"
        );
    }

    let cell = &run["cell"];
    let size = cell["table"]["size_m"].as_array().unwrap();
    assert!(size[0].as_f64().unwrap() >= 0.5 && size[1].as_f64().unwrap() >= 0.4);
    assert!(cell["part"]["thickness_m"].as_f64().unwrap() > 0.0);
    let light_z = cell["light"]["world_se3_light"]["translation"][2]
        .as_f64()
        .unwrap();
    let top_z = cell["table"]["world_se3_top"]["translation"][2]
        .as_f64()
        .unwrap();
    assert!(light_z > top_z + 1.0, "light {light_z} above table {top_z}");

    let path = run["log"]["planned_path_world_m"].as_array().unwrap();
    assert!(path.len() > 10);
    let table_z = run["table_centre_world_m"][2].as_f64().unwrap();
    for p in path {
        assert!(
            (p[2].as_f64().unwrap() - table_z).abs() < 1e-6,
            "path lies on the work plane"
        );
    }
}

#[tokio::test]
async fn cell_textures_are_served_as_png_with_mean_128() {
    let app = build_router(AppState::new(), None);
    let id = vg_sim::Cell::built_in().id();
    let base = format!("/api/cells/{}/{}/textures", id.name, id.content_hash);
    for (name, w, h) in [("table.png", 1200, 1000), ("part.png", 512, 512)] {
        let (status, body) = get_json(&app, &format!("{base}/{name}")).await;
        assert_eq!(status, StatusCode::OK, "{name}");
        let decoder = png::Decoder::new(std::io::Cursor::new(body));
        let mut reader = decoder.read_info().unwrap();
        let mut buf = vec![0; reader.output_buffer_size().unwrap()];
        let info = reader.next_frame(&mut buf).unwrap();
        assert_eq!((info.width, info.height), (w, h), "{name}");
        let mean = buf[..info.buffer_size()]
            .iter()
            .map(|&v| f64::from(v))
            .sum::<f64>()
            / info.buffer_size() as f64;
        assert!((mean - 128.0).abs() < 1.5, "{name} mean {mean}");
    }
    let (status, _) = get_json(&app, &format!("{base}/nope.png")).await;
    assert_eq!(status, StatusCode::NOT_FOUND);
}

#[tokio::test]
async fn e5_laser_run_serves_surface_mesh_and_overhead_surface_frame() {
    let app = build_router(AppState::new(), None);
    let run = post_run(
        &app,
        serde_json::json!({ "scenario": "e5_tilted_plane_laser" }),
    )
    .await;
    let run_id = run["run_id"].as_str().unwrap();

    assert!(run["workpiece"].is_null());
    let mesh = &run["surface_mesh"];
    assert_eq!(mesh["kind"], "tilted_plane");
    assert!(!mesh["positions"].as_array().unwrap().is_empty());
    assert!(!mesh["normals"].as_array().unwrap().is_empty());
    assert!(!mesh["indices"].as_array().unwrap().is_empty());
    assert!(!mesh["seam_curve"].as_array().unwrap().is_empty());

    let (status, body) = get_json(&app, &format!("/api/runs/{run_id}/frame/0?camera=ext")).await;
    assert_eq!(status, StatusCode::OK);
    let ext: Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(ext["camera"], "ext");
    assert_eq!(ext["source"], "re_render");
    assert_eq!(ext["width"], 640);
    assert_eq!(ext["height"], 480);
    assert!(!ext["png_base64"].as_str().unwrap().is_empty());
}

#[tokio::test]
async fn scenario_config_endpoint_returns_editable_preset_with_surface_3d() {
    let app = build_router(AppState::new(), None);

    let (status, body) =
        get_json(&app, "/api/scenarios/e4_eye_in_hand_contour_follow/config").await;
    assert_eq!(status, StatusCode::OK);
    let e4_cfg: Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(e4_cfg["id"], "e4_eye_in_hand_contour_follow");
    assert_eq!(e4_cfg["task"]["shape_preset"], "kidney");
    assert!(e4_cfg["task"]["surface_3d"].is_null());

    let (status, body) = get_json(&app, "/api/scenarios/e5_tilted_plane_laser/config").await;
    assert_eq!(status, StatusCode::OK);
    let e5_cfg: Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(e5_cfg["task"]["surface_3d"]["kind"], "tilted_plane_seam");

    let (status, _) = get_json(&app, "/api/scenarios/nonexistent_slug/config").await;
    assert_eq!(status, StatusCode::NOT_FOUND);
}

/// What a run logs for drawing is in the pixels of the wrist camera. On the image of the ceiling
/// camera it would lie beside the part.
#[tokio::test]
async fn the_ceiling_image_does_not_carry_the_drawing_of_the_wrist_image() {
    let app = build_router(AppState::new(), None);
    for scenario in ["g1_pose_reach_nominal", "e5_tilted_plane_laser"] {
        let (status, run) = post_json(
            &app,
            "/api/run",
            serde_json::json!({ "scenario": scenario }),
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        let id = run["run_id"].as_str().unwrap();
        for (camera, drawn) in [("eih", true), ("ext", false)] {
            let uri = format!("/api/runs/{id}/frame/100?camera={camera}");
            let (_, frame) = get_json(&app, &uri).await;
            let frame: Value = serde_json::from_slice(&frame).unwrap();
            let lines = frame["overlay"]["polylines"].as_array().unwrap();
            assert_eq!(!lines.is_empty(), drawn, "{scenario} {camera}");
        }
    }
}

#[tokio::test]
async fn preview_scene_returns_mesh_and_frames_for_custom_e5_and_planar() {
    let app = build_router(AppState::new(), None);

    // 1. Planar preview (E4)
    let (_, e4_body) = get_json(&app, "/api/scenarios/e4_eye_in_hand_contour_follow/config").await;
    let e4_cfg: Value = serde_json::from_slice(&e4_body).unwrap();
    let (status, preview_planar) = post_json(
        &app,
        "/api/preview-scene",
        serde_json::json!({ "config": e4_cfg }),
    )
    .await;
    assert_eq!(status, StatusCode::OK);
    assert!(preview_planar["workpiece"].is_object());
    assert!(preview_planar["surface_mesh"].is_null());
    assert!(
        !preview_planar["eih_png_base64"]
            .as_str()
            .unwrap()
            .is_empty()
    );
    assert!(
        !preview_planar["ext_png_base64"]
            .as_str()
            .unwrap()
            .is_empty()
    );
    assert_eq!(
        preview_planar["link_frames"]["samples"]
            .as_array()
            .unwrap()
            .len(),
        1
    );

    // 2. E5 laser preview with edited surface tilt
    let (_, e5_body) = get_json(&app, "/api/scenarios/e5_tilted_plane_laser/config").await;
    let mut e5_cfg: Value = serde_json::from_slice(&e5_body).unwrap();
    e5_cfg["task"]["surface_3d"]["tilt_x_deg"] = serde_json::json!(14.0);
    let (status, preview_laser) = post_json(
        &app,
        "/api/preview-scene",
        serde_json::json!({ "config": e5_cfg }),
    )
    .await;
    assert_eq!(status, StatusCode::OK);
    assert_eq!(preview_laser["surface_mesh"]["kind"], "tilted_plane");
    assert!(!preview_laser["eih_png_base64"].as_str().unwrap().is_empty());
    assert!(!preview_laser["ext_png_base64"].as_str().unwrap().is_empty());
}

#[tokio::test]
async fn run_config_executes_valid_config_and_rejects_invalid_config() {
    let app = build_router(AppState::new(), None);

    // Valid custom config
    let (_, e5_body) = get_json(&app, "/api/scenarios/e5_tilted_plane_laser/config").await;
    let mut e5_cfg: Value = serde_json::from_slice(&e5_body).unwrap();
    e5_cfg["custom_title"] = serde_json::json!("Steeper bevel test");
    e5_cfg["duration_s"] = serde_json::json!(0.8);
    e5_cfg["task"]["surface_3d"]["tilt_x_deg"] = serde_json::json!(12.0);
    let (status, run_resp) = post_json(
        &app,
        "/api/run-config",
        serde_json::json!({ "config": e5_cfg }),
    )
    .await;
    assert_eq!(status, StatusCode::OK);
    assert_eq!(
        run_resp["log"]["config"]["custom_title"],
        "Steeper bevel test"
    );
    assert_eq!(run_resp["surface_mesh"]["kind"], "tilted_plane");

    // Invalid config returns 400 with structured validation_errors
    e5_cfg["dt_s"] = serde_json::json!(-1.0);
    let (status, err_resp) = post_json(
        &app,
        "/api/run-config",
        serde_json::json!({ "config": e5_cfg }),
    )
    .await;
    assert_eq!(status, StatusCode::BAD_REQUEST);
    let expected = "dt_s must be finite and within [0.001, 0.1] s";
    let expected = serde_json::json!([{ "path": "dt_s", "text": expected }]);
    assert_eq!(err_resp["validation_errors"], expected);
}

#[tokio::test]
async fn scenario_listing_shows_showcases_and_hides_the_regression_set_by_default() {
    let app = build_router(AppState::new(), None);
    let (_, body) = get_json(&app, "/api/scenarios").await;
    let shown: Vec<Value> = serde_json::from_slice(&body).unwrap();
    assert!(shown.iter().all(|s| s["category"] == "showcase"));
    assert!(
        shown
            .iter()
            .any(|s| s["slug"] == "e4_eye_in_hand_contour_follow")
    );
    assert!(shown.iter().all(|s| s["slug"] != "e0_pbvs_converge"));

    let (_, body) = get_json(&app, "/api/scenarios?include=regression").await;
    let all: Vec<Value> = serde_json::from_slice(&body).unwrap();
    assert!(all.len() > shown.len());
    assert!(all.iter().any(|s| s["category"] == "regression"));
}

#[tokio::test]
async fn scenarios_endpoint_supports_gzip_compression() {
    let app = build_router(AppState::new(), None);

    let plain_resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/api/scenarios")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(plain_resp.status(), StatusCode::OK);
    let plain_bytes = plain_resp.into_body().collect().await.unwrap().to_bytes();

    let gz_resp = app
        .oneshot(
            Request::builder()
                .uri("/api/scenarios")
                .header("accept-encoding", "gzip")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(gz_resp.status(), StatusCode::OK);
    assert_eq!(
        gz_resp
            .headers()
            .get("content-encoding")
            .and_then(|v| v.to_str().ok()),
        Some("gzip")
    );
    let gz_bytes = gz_resp.into_body().collect().await.unwrap().to_bytes();
    assert!(
        gz_bytes.starts_with(&[0x1f, 0x8b]),
        "expected gzip magic header"
    );
    assert!(
        gz_bytes.len() < plain_bytes.len(),
        "expected compressed payload ({}) < raw ({})",
        gz_bytes.len(),
        plain_bytes.len()
    );
}

#[tokio::test]
async fn stereo_run_and_stereo_frame_endpoints_serve_parallax_pairs() {
    let app = build_router(AppState::new(), None);
    let (status, run_resp) = post_json(
        &app,
        "/api/run",
        serde_json::json!({
            "scenario": "g1_pose_reach_nominal",
            "seed": 702,
            "guidance_law": "pbvs",
            "stereo_rig": "wrist_stereo",
            "part_elevation_mm": 60.0,
            "part_tilt_deg": [6.0, -4.0]
        }),
    )
    .await;
    assert_eq!(status, StatusCode::OK, "stereo run failed: {run_resp}");
    assert_eq!(run_resp["stereo_rig"]["mode"], "wrist_stereo");
    assert!(run_resp["stereo_rig"]["eih_left_in_cam"].is_object());
    assert!(run_resp["stereo_rig"]["eih_right_in_cam"].is_object());
    assert!(run_resp["stereo_rig"]["eih_baseline_mm"].as_f64().unwrap() > 70.0);
    assert_eq!(run_resp["pose_reach"]["metrics"]["success"], true);

    let run_id = run_resp["run_id"].as_str().unwrap();
    let stereo_req = Request::builder()
        .uri(format!("/api/runs/{run_id}/stereo-frame/0?rig=eih"))
        .body(Body::empty())
        .unwrap();
    let stereo_resp = app.clone().oneshot(stereo_req).await.unwrap();
    assert_eq!(stereo_resp.status(), StatusCode::OK);
    let stereo_bytes = stereo_resp.into_body().collect().await.unwrap().to_bytes();
    let stereo_json: serde_json::Value = serde_json::from_slice(&stereo_bytes).unwrap();
    assert_eq!(stereo_json["rig"], "eih");
    assert_eq!(stereo_json["left"]["camera"], "eih_left");
    assert_eq!(stereo_json["right"]["camera"], "eih_right");
    assert_eq!(
        stereo_json["left"]["step_index"],
        stereo_json["right"]["step_index"]
    );
    assert_ne!(
        stereo_json["left"]["png_base64"], stereo_json["right"]["png_base64"],
        "left and right stereo PNGs should show geometric parallax"
    );

    let single_right_req = Request::builder()
        .uri(format!("/api/runs/{run_id}/frame/0?camera=eih_right"))
        .body(Body::empty())
        .unwrap();
    let single_right_resp = app.oneshot(single_right_req).await.unwrap();
    assert_eq!(single_right_resp.status(), StatusCode::OK);
}

#[tokio::test]
async fn preview_scene_honors_dual_stereo_and_part_elevation() {
    let app = build_router(AppState::new(), None);
    let get_req = Request::builder()
        .uri("/api/scenarios/e4_eye_in_hand_contour_follow/config")
        .body(Body::empty())
        .unwrap();
    let cfg_resp = app.clone().oneshot(get_req).await.unwrap();
    assert_eq!(cfg_resp.status(), StatusCode::OK);
    let cfg_bytes = cfg_resp.into_body().collect().await.unwrap().to_bytes();
    let mut cfg: serde_json::Value = serde_json::from_slice(&cfg_bytes).unwrap();
    let flat_z = cfg["table_centre_world_m"].as_f64().unwrap_or(0.0);

    cfg["stereo_rig"] = serde_json::json!("dual_stereo");
    cfg["task"]["part_elevation_mm"] = serde_json::json!(50.0);
    let (status_flat, flat_prev) = {
        let mut flat_cfg = cfg.clone();
        flat_cfg["task"]["part_elevation_mm"] = serde_json::json!(0.0);
        post_json(
            &app,
            "/api/preview-scene",
            serde_json::json!({ "config": flat_cfg }),
        )
        .await
    };
    assert_eq!(status_flat, StatusCode::OK);
    let (status_elev, elev_prev) = post_json(
        &app,
        "/api/preview-scene",
        serde_json::json!({ "config": cfg }),
    )
    .await;
    assert_eq!(status_elev, StatusCode::OK);
    let _ = flat_z;
    let z_flat = flat_prev["true_world_se3_object"]["translation"][2]
        .as_f64()
        .unwrap();
    let z_elev = elev_prev["true_world_se3_object"]["translation"][2]
        .as_f64()
        .unwrap();
    assert!((z_elev - z_flat - 0.05).abs() < 1e-4);
    assert_eq!(elev_prev["stereo_rig"]["mode"], "dual_stereo");
    assert!(elev_prev["stereo_rig"]["eih_left_in_cam"].is_object());
    assert!(elev_prev["stereo_rig"]["ext_left_world"].is_object());
}

#[tokio::test]
async fn vision_lab_studies_inspect_and_closed_loop_handoff_work() {
    let app = build_router(AppState::new().with_ml_url("http://127.0.0.1:9"), None);

    // 1. Offline ML status returns HTTP 200 with connected=false.
    let (status, body) = get_json(&app, "/api/ml/status").await;
    assert_eq!(status, StatusCode::OK);
    let ml_status: Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(ml_status["connected"], false);

    // 2. Learned studies catalog returns both l1_clutter_lit (65) and l1_clutter (49).
    let (status, body) = get_json(&app, "/api/learned/studies").await;
    assert_eq!(status, StatusCode::OK);
    let studies: Vec<Value> = serde_json::from_slice(&body).unwrap();
    let lit = studies
        .iter()
        .find(|s| s["study_id"] == "l1_clutter_lit")
        .expect("l1_clutter_lit study present");
    assert_eq!(lit["scene_count"], 65);
    let flat = studies
        .iter()
        .find(|s| s["study_id"] == "l1_clutter")
        .expect("l1_clutter study present");
    assert_eq!(flat["scene_count"], 49);

    // 3. Single-scene inspection returns PNG, truth contour, classical + frozen learned rows.
    let (status, body) = get_json(
        &app,
        "/api/learned/studies/l1_clutter_lit/scenes/e2_clutter",
    )
    .await;
    assert_eq!(status, StatusCode::OK);
    let insp: Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(insp["scene_id"], "e2_clutter");
    assert!(!insp["png_base64"].as_str().unwrap().is_empty());
    assert!(!insp["true_boundary_px"].as_array().unwrap().is_empty());
    let methods = insp["methods"].as_array().unwrap();
    let sam2 = methods
        .iter()
        .find(|m| m["method"] == "sam2_click")
        .expect("sam2_click method present");
    assert_eq!(sam2["is_learned"], true);
    assert_eq!(sam2["status"], "success");
    assert!(!sam2["coarse_boundary_px"].as_array().unwrap().is_empty());
    assert!(!sam2["refined_boundary_px"].as_array().unwrap().is_empty());

    // 4. Closed-loop guidance handoff from frozen SAM 2.1 proposal on cluttered L1 scene.
    let (status, run_json) = post_json(
        &app,
        "/api/learned/run-guidance",
        serde_json::json!({
            "study": "l1_clutter_lit",
            "scene_id": "e2_clutter",
            "method": "sam2_click",
        }),
    )
    .await;
    assert_eq!(status, StatusCode::OK);
    let prov = run_json["log"]["summary"]["prior_provenance"]
        .as_str()
        .unwrap();
    assert!(
        prov.contains("sam2.1_hiera_tiny_click"),
        "unexpected provenance: {prov}"
    );
    assert!(
        prov.contains("facebook/sam2.1-hiera-tiny"),
        "missing model provenance: {prov}"
    );
    assert!(run_json["log"]["steps"].as_array().unwrap().len() > 50);
    let coverage = run_json["log"]["summary"]["tracking_coverage_pct"]
        .as_f64()
        .unwrap();
    assert!(
        coverage > 50.0,
        "expected closed-loop tracking coverage > 50%, got {coverage}"
    );

    // 5. The Studio repeats this run with the configuration of its log.
    let config = &run_json["log"]["config"];
    let body = serde_json::json!({ "config": config });
    let (status, again) = post_json(&app, "/api/run-config", body).await;
    assert_eq!(status, StatusCode::OK, "{}", again["error"]);
    assert_eq!(&again["log"]["config"], config);
    assert_eq!(again["log"]["cell"], run_json["log"]["cell"]);
    let joints = |run: &Value| -> Vec<Value> {
        let steps = run["log"]["steps"].as_array().unwrap();
        steps.iter().map(|s| s["q"].clone()).collect()
    };
    assert_eq!(joints(&again), joints(&run_json));
}

#[tokio::test]
async fn vision_lab_live_ml_proxy_refines_and_scores_proposal() {
    use axum::routing::{get, post};
    use axum::{Json, Router};

    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();

    // Load a real frozen proposal from e2_clutter as the mock sidecar response so the
    // proxy test validates HTTP transport + Rust refinement + truth scoring end-to-end.
    let priors_dir = std::path::PathBuf::from(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/priors/learned/l1_clutter_lit"
    ));
    let proposal_json: Value = serde_json::from_str(
        &std::fs::read_to_string(priors_dir.join("sam2_click/e2_clutter.json")).unwrap(),
    )
    .unwrap();
    let proposal_clone = proposal_json.clone();

    let mock_sidecar = Router::new()
        .route(
            "/health",
            get(|| async {
                Json(serde_json::json!({
                    "status": "ok",
                    "backend": "numpy",
                    "device": "cpu",
                    "learned_available": true,
                    "available_backends": ["numpy", "sam2", "sam3"]
                }))
            }),
        )
        .route(
            "/propose",
            post(move |Json(req): Json<Value>| {
                let mut out = proposal_clone.clone();
                async move {
                    assert_eq!(req["width"], 640);
                    assert_eq!(req["height"], 480);
                    assert_eq!(req["backend"], "sam2");
                    assert!(req["prompt"]["reference_hint_px"].is_array());
                    assert!(req.get("pose").is_none());
                    out["provider"] = serde_json::json!("mock_sam2");
                    Json(out)
                }
            }),
        );
    let handle = tokio::spawn(async move {
        axum::serve(listener, mock_sidecar).await.unwrap();
    });

    let app = build_router(AppState::new().with_ml_url(format!("http://{addr}")), None);

    let (status, body) = get_json(&app, "/api/ml/status").await;
    assert_eq!(status, StatusCode::OK);
    let ml_status: Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(ml_status["connected"], true);
    assert_eq!(ml_status["learned_available"], true);

    let (status, resp) = post_json(
        &app,
        "/api/learned/propose",
        serde_json::json!({
            "study": "l1_clutter_lit",
            "scene_id": "e2_clutter",
            "backend": "sam2",
            "device": "cpu"
        }),
    )
    .await;
    assert_eq!(status, StatusCode::OK);
    assert_eq!(resp["proposal"]["provider"], "mock_sam2");
    assert_eq!(resp["inspection"]["status"], "success");
    assert!(resp["inspection"]["rms_mm"].as_f64().unwrap() < 0.5);
    assert!(
        !resp["inspection"]["refined_boundary_px"]
            .as_array()
            .unwrap()
            .is_empty()
    );

    handle.abort();
}

#[tokio::test]
async fn photometric_scenario_run_and_frame_api_work() {
    let app = build_router(AppState::new(), None);
    let (status, run_json) = post_json(
        &app,
        "/api/run",
        serde_json::json!({ "scenario": "e4_photometric_cross_polarized" }),
    )
    .await;
    assert_eq!(status, StatusCode::OK);
    let run_id = run_json["run_id"].as_str().unwrap();
    assert!(
        run_json["log"]["summary"]["success"].as_bool().unwrap(),
        "failures: {:?}",
        run_json["log"]["summary"]["failure_reasons"]
    );
    let (f_status, frame_bytes) =
        get_json(&app, &format!("/api/runs/{run_id}/frame/0?camera=eih")).await;
    assert_eq!(f_status, StatusCode::OK);
    let frame: Value = serde_json::from_slice(&frame_bytes).unwrap();
    assert!(!frame["png_base64"].as_str().unwrap().is_empty());
}

#[tokio::test]
async fn governor_toggles_reach_the_config_and_are_rejected_on_the_wrong_scenario_family() {
    let app = build_router(AppState::new(), None);
    let run = post_run(
        &app,
        serde_json::json!({ "scenario": "e4_eye_in_hand_contour_follow", "bound_mpc": true }),
    )
    .await;
    assert_eq!(
        run["log"]["config"]["task"]["contour"]["bound_mpc"]["enabled"],
        true
    );

    for (scenario, field) in [
        ("g1_pose_reach_nominal", "bound_mpc"),
        ("e4_eye_in_hand_contour_follow", "fov_governor"),
        ("e5_tilted_plane_laser", "bound_mpc"),
    ] {
        let resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/api/run")
                    .header("content-type", "application/json")
                    .body(Body::from(
                        serde_json::json!({ "scenario": scenario, field: true }).to_string(),
                    ))
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(
            resp.status(),
            StatusCode::BAD_REQUEST,
            "{scenario} + {field}"
        );
    }
}

#[tokio::test]
async fn object_follow_run_carries_the_workpiece_report_and_frames() {
    let app = build_router(AppState::new(), None);
    let slug = "g7_dome_conveyor_wobble";
    let (status, body) = get_json(&app, &format!("/api/scenarios/{slug}/config")).await;
    assert_eq!(status, StatusCode::OK);
    let mut cfg: Value = serde_json::from_slice(&body).unwrap();
    cfg["duration_s"] = serde_json::json!(0.2);

    let resp = app
        .clone()
        .oneshot(
            Request::builder()
                .method("POST")
                .uri("/api/run-config")
                .header("content-type", "application/json")
                .body(Body::from(
                    serde_json::to_vec(&serde_json::json!({ "config": cfg })).unwrap(),
                ))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::OK);
    let body = resp.into_body().collect().await.unwrap().to_bytes();
    let run: Value = serde_json::from_slice(&body).unwrap();

    let asset = &run["object_asset"];
    assert_eq!(asset["asset_id"], "dome_fixture");
    assert_eq!(asset["glb_url"], "/api/workpieces/dome_fixture/model.glb");
    assert!(!asset["tracking_edges_obj_m"].as_array().unwrap().is_empty());
    assert!(
        run["workpiece"].is_null(),
        "no planar outline for a 3D part"
    );
    let report = &run["object_follow"];
    assert_eq!(report["scenario"], slug);
    assert_eq!(
        report["time_s"].as_array().unwrap().len(),
        run["log"]["steps"].as_array().unwrap().len()
    );
    let steps = run["log"]["steps"].as_array().unwrap();
    assert!(
        steps
            .iter()
            .any(|s| !s["object_pose"]["est_world_se3_object"].is_null())
    );

    // The wrist image is the 2× tracker input; the external one a mesh re-render.
    let run_id = run["run_id"].as_str().unwrap();
    for (camera, width) in [("eih", 640), ("ext", 0)] {
        let (status, body) =
            get_json(&app, &format!("/api/runs/{run_id}/frame/3?camera={camera}")).await;
        assert_eq!(status, StatusCode::OK, "{camera}");
        let frame: Value = serde_json::from_slice(&body).unwrap();
        if width > 0 {
            assert_eq!(frame["width"], width, "{camera}");
        }
        assert!(!frame["png_base64"].as_str().unwrap().is_empty());
    }

    let (status, body) = get_json(&app, "/api/workpieces/dome_fixture/model.glb").await;
    assert_eq!(status, StatusCode::OK);
    assert_eq!(&body[..4], b"glTF");
    for uri in [
        "/api/workpieces/nope/model.glb",
        "/api/workpieces/dome_fixture/dome_fixture.blend",
        "/api/workpieces/dome_fixture/..%2Fgeometry.json",
    ] {
        let (status, _) = get_json(&app, uri).await;
        assert_eq!(status, StatusCode::NOT_FOUND, "{uri}");
    }
}

#[tokio::test]
async fn object_follow_preview_draws_the_start_scene() {
    let app = build_router(AppState::new(), None);
    let (_, body) = get_json(&app, "/api/scenarios/g7_snowflake_turntable_tilt/config").await;
    let cfg: Value = serde_json::from_slice(&body).unwrap();
    let resp = app
        .clone()
        .oneshot(
            Request::builder()
                .method("POST")
                .uri("/api/preview-scene")
                .header("content-type", "application/json")
                .body(Body::from(
                    serde_json::to_vec(&serde_json::json!({ "config": cfg })).unwrap(),
                ))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::OK);
    let body = resp.into_body().collect().await.unwrap().to_bytes();
    let preview: Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(preview["object_asset"]["asset_id"], "bead_snowflake");
    assert_eq!(preview["image_width"], 640);
    assert!(preview["ik_warning"].is_null(), "{}", preview["ik_warning"]);
    assert!(
        preview["eih_png_base64"]
            .as_str()
            .is_some_and(|s| !s.is_empty())
    );
}

async fn status_with(
    app: &axum::Router,
    method: &str,
    uri: &str,
    headers: &[(&str, &str)],
) -> (StatusCode, axum::http::HeaderMap) {
    let mut req = Request::builder().method(method).uri(uri);
    for (k, v) in headers {
        req = req.header(*k, *v);
    }
    let resp = app
        .clone()
        .oneshot(req.body(Body::empty()).unwrap())
        .await
        .unwrap();
    (resp.status(), resp.headers().clone())
}

#[tokio::test]
async fn foreign_pages_cannot_use_the_api() {
    let app = build_router(AppState::new(), None);
    let uri = "/api/workpieces";
    let local = [
        ("host", "127.0.0.1:8787"),
        ("origin", "http://localhost:5174"),
    ];
    let (status, headers) = status_with(&app, "GET", uri, &local).await;
    assert_eq!(status, StatusCode::OK);
    assert!(
        !headers.contains_key("access-control-allow-origin"),
        "no CORS grant"
    );
    for foreign in [
        [
            ("host", "127.0.0.1:8787"),
            ("origin", "https://example.org"),
        ],
        [("host", "rebound.example"), ("accept", "*/*")],
        [("host", "127.0.0.1:8787"), ("sec-fetch-site", "cross-site")],
    ] {
        let (status, _) = status_with(&app, "GET", uri, &foreign).await;
        assert_eq!(status, StatusCode::FORBIDDEN, "{foreign:?}");
    }
    let named = build_router(AppState::new().with_allowed_host("lab-pc"), None);
    let (status, _) = status_with(&named, "GET", uri, &[("host", "lab-pc:8787")]).await;
    assert_eq!(status, StatusCode::OK);
}

#[tokio::test]
async fn the_page_answers_only_to_allowed_hosts() {
    let dir = std::env::temp_dir().join(format!("vg-page-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("index.html"), "page").unwrap();
    std::fs::write(dir.join("app.js"), "script").unwrap();
    let state = AppState::new().with_allowed_host("lab-pc");
    let app = build_router(state, Some(dir.clone()));
    for uri in ["/", "/app.js"] {
        for host in [
            "127.0.0.1:8787",
            "localhost:8787",
            "[::1]:8787",
            "lab-pc:8787",
        ] {
            let (status, _) = status_with(&app, "GET", uri, &[("host", host)]).await;
            assert_eq!(status, StatusCode::OK, "{uri} {host}");
        }
        for host in [
            "rebound.example",
            "rebound.example:8787",
            "127.0.0.1.example",
        ] {
            let (status, _) = status_with(&app, "GET", uri, &[("host", host)]).await;
            assert_eq!(status, StatusCode::FORBIDDEN, "{uri} {host}");
        }
    }
    // A link on another site opens the page, but cannot reach the API.
    let link = [("host", "127.0.0.1:8787"), ("sec-fetch-site", "cross-site")];
    let (status, _) = status_with(&app, "GET", "/", &link).await;
    assert_eq!(status, StatusCode::OK);
    let (status, _) = status_with(&app, "GET", "/api/health", &link).await;
    assert_eq!(status, StatusCode::FORBIDDEN);
    std::fs::remove_dir_all(&dir).unwrap();
}

/// The page, its files and the API: also a refusal, and an address that has no file.
#[tokio::test]
async fn every_answer_lets_a_page_load_only_from_this_server() {
    let dir = std::env::temp_dir().join(format!("vg-policy-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("index.html"), "page").unwrap();
    let app = build_router(AppState::new(), Some(dir.clone()));
    for (uri, host) in [
        ("/", "localhost"),
        ("/no-such-page", "localhost"),
        ("/api/health", "localhost"),
        ("/api/cells/none/0/robot/assets/x.glb", "localhost"),
        ("/", "rebound.example"),
    ] {
        let request = Request::builder().uri(uri).header("host", host);
        let request = request.body(Body::empty()).unwrap();
        let answer = app.clone().oneshot(request).await.unwrap();
        let policy = answer.headers()["content-security-policy"]
            .to_str()
            .unwrap();
        for directive in policy.split("; ") {
            let mut words = directive.split(' ');
            let name = words.next().unwrap();
            for source in words {
                let inline_style = name == "style-src" && source == "'unsafe-inline'";
                let own = ["'none'", "'self'", "data:", "blob:"].contains(&source);
                assert!(own || inline_style, "{uri}: {directive}");
            }
        }
        assert!(
            policy.starts_with("default-src 'none'; script-src 'self';"),
            "{policy}"
        );
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

#[tokio::test]
async fn a_configuration_cannot_name_a_file_outside_assets() {
    let app = build_router(AppState::new(), None);
    let (_, raw) = get_json(
        &app,
        "/api/scenarios/e6_prior_guided_acquisition_moved/config",
    )
    .await;
    let base: Value = serde_json::from_slice(&raw).unwrap();
    for path in ["/etc/hosts", "../../Cargo.toml", "assets/../x.json"] {
        let mut config = base.clone();
        config["task"]["external_prior_mode"] =
            serde_json::json!({ "mode": "frozen_json_prior", "path": path });
        for uri in ["/api/run-config", "/api/preview-scene", "/api/live"] {
            let (status, body) =
                post_json(&app, uri, serde_json::json!({ "config": config })).await;
            assert_eq!(status, StatusCode::BAD_REQUEST, "{uri} {path}");
            assert!(
                body["error"].as_str().unwrap().contains("assets"),
                "{uri} {path}: {body}"
            );
        }
    }
}

#[tokio::test]
async fn a_sweep_is_bounded() {
    let app = build_router(AppState::new(), None);
    let sweep = |delays: Vec<f64>| serde_json::json!({ "scenario": "e0_line_follow_disturbance", "delays_ms": delays });
    for bad in [vec![0.0; 21], vec![-1.0], vec![1e9]] {
        let (status, _) = post_json(&app, "/api/sweep", sweep(bad)).await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
    }
    let (status, points) = post_json(&app, "/api/sweep", sweep(vec![0.0, 40.0])).await;
    assert_eq!(status, StatusCode::OK);
    assert_eq!(points.as_array().unwrap().len(), 2);
    assert!(points[0]["cross_track_rms_mm"].is_number());
    assert_eq!(points[0].get("final_pose_pos_mm"), None);
    let to_pose = serde_json::json!({ "scenario": "e0_pbvs_converge", "delays_ms": [0.0] });
    let (status, points) = post_json(&app, "/api/sweep", to_pose).await;
    assert_eq!(status, StatusCode::OK);
    for field in ["final_pose_pos_mm", "final_pose_rot_deg"] {
        assert!(points[0][field].is_number(), "{field}: {points}");
    }
}

/// Send `body` as it is (not necessarily JSON) and return the status and the raw answer.
async fn post_raw(
    app: &axum::Router,
    uri: &str,
    content_type: Option<&str>,
    body: &str,
) -> (StatusCode, String) {
    let mut req = Request::builder().method("POST").uri(uri);
    if let Some(ct) = content_type {
        req = req.header("content-type", ct);
    }
    let resp = app
        .clone()
        .oneshot(req.body(Body::from(body.to_owned())).unwrap())
        .await
        .unwrap();
    let status = resp.status();
    let bytes = resp.into_body().collect().await.unwrap().to_bytes();
    (status, String::from_utf8_lossy(&bytes).into_owned())
}

#[tokio::test]
async fn malformed_bodies_are_refused_with_the_json_error_shape() {
    let app = build_router(AppState::new(), None);
    let json = Some("application/json");
    // Above axum's default limit of 2 MB.
    let too_large = format!("\"{}\"", "x".repeat(3_000_000));
    for uri in [
        "/api/run",
        "/api/run-config",
        "/api/read-config",
        "/api/preview-scene",
        "/api/live",
        "/api/compare",
        "/api/sweep",
        "/api/pose-reach/compare",
        "/api/pose-reach/monte-carlo",
        "/api/learned/propose",
        "/api/learned/run-guidance",
    ] {
        for (content_type, body, expected) in [
            (json, "{ not json", StatusCode::BAD_REQUEST),
            (json, "3", StatusCode::UNPROCESSABLE_ENTITY),
            (None, "{}", StatusCode::UNSUPPORTED_MEDIA_TYPE),
            (json, too_large.as_str(), StatusCode::PAYLOAD_TOO_LARGE),
        ] {
            let (status, text) = post_raw(&app, uri, content_type, body).await;
            let sent = &body[..body.len().min(40)];
            assert_eq!(status, expected, "{uri} {sent}: {text}");
            let answer: Value = serde_json::from_str(&text)
                .unwrap_or_else(|e| panic!("{uri} {sent}: not JSON ({e}): {text}"));
            assert!(
                answer["error"].as_str().is_some_and(|m| !m.is_empty()),
                "{uri} {sent}: {text}"
            );
        }
    }
}

#[tokio::test]
async fn a_config_with_a_wrong_field_is_refused_naming_the_field() {
    let app = build_router(AppState::new(), None);
    let (_, raw) = get_json(&app, "/api/scenarios/e4_eye_in_hand_contour_follow/config").await;
    let mut config: Value = serde_json::from_slice(&raw).unwrap();
    config["dt_s"] = serde_json::json!("fast");
    for uri in ["/api/run-config", "/api/preview-scene"] {
        let (status, body) = post_json(&app, uri, serde_json::json!({ "config": config })).await;
        assert_eq!(status, StatusCode::UNPROCESSABLE_ENTITY, "{uri}");
        let message = body["error"].as_str().unwrap();
        assert!(message.contains("config.dt_s"), "{uri}: {message}");
        assert!(!message.contains("at line"), "{uri}: {message}");
    }
}

/// A setting that nothing reads would change nothing, and the user would not notice.
#[tokio::test]
async fn a_setting_that_does_not_exist_is_refused_wherever_a_configuration_is_sent() {
    let app = build_router(AppState::new(), None);
    let (_, raw) = get_json(&app, "/api/scenarios/e4_eye_in_hand_contour_follow/config").await;
    let mut config: Value = serde_json::from_slice(&raw).unwrap();
    config["part_elevation"] = 60.into();
    let spot =
        serde_json::json!({ "center_obj_mm": [0, 0], "radius_mm": 5, "peak_dn": 90, "r": 1 });
    config["render"]["glare_spots"] = serde_json::json!([spot]);
    for uri in [
        "/api/run-config",
        "/api/preview-scene",
        "/api/live",
        "/api/read-config",
    ] {
        let (status, body) = post_json(&app, uri, serde_json::json!({ "config": config })).await;
        assert_eq!(status, StatusCode::BAD_REQUEST, "{uri}");
        let errors = body["validation_errors"].as_array().unwrap();
        let paths: Vec<_> = errors.iter().map(|e| e["path"].as_str().unwrap()).collect();
        assert_eq!(paths, ["part_elevation", "render.glare_spots.0.r"], "{uri}");
        let text = errors[0]["text"].as_str().unwrap();
        assert!(
            text.contains("did you mean task.part_elevation_mm?"),
            "{uri}: {text}"
        );
        assert!(body["error"].as_str().unwrap().contains(text), "{uri}");
    }

    // The Editor can open it without them, and only when it says so.
    let without =
        |ignore: bool| serde_json::json!({ "config": config, "ignore_unknown_fields": ignore });
    let (status, read) = post_json(&app, "/api/read-config", without(true)).await;
    assert_eq!(status, StatusCode::OK, "{read}");
    assert!(read["config"].get("part_elevation").is_none());
    assert_eq!(read["config"]["render"]["glare_spots"][0]["radius_mm"], 5.0);
    let (status, _) = post_json(&app, "/api/read-config", without(false)).await;
    assert_eq!(status, StatusCode::BAD_REQUEST);
}

/// What the types skip and `serde_json::Value` cannot hold must not switch the check off.
#[tokio::test]
async fn a_configuration_that_cannot_be_checked_is_refused() {
    let app = build_router(AppState::new(), None);
    let (_, raw) = get_json(&app, "/api/scenarios/e0_pbvs_converge/config").await;
    let config = String::from_utf8(raw).unwrap();
    let deep = format!("{}{}", "[".repeat(300), "]".repeat(300));
    for more in [
        r#""tool_gap": 1e999"#,
        r#""tool_gap": 5, "warp": -1e999"#,
        r#""tool_gap": "\ud800""#,
        &format!(r#""tool_gap": {deep}"#),
    ] {
        let body = format!(r#"{{"config": {{{more}, {}}}"#, &config[1..]);
        for uri in [
            "/api/run-config",
            "/api/preview-scene",
            "/api/live",
            "/api/read-config",
        ] {
            let (status, text) = post_raw(&app, uri, Some("application/json"), &body).await;
            let sent = &more[..more.len().min(40)];
            assert_eq!(status, StatusCode::BAD_REQUEST, "{uri} {sent}");
            assert!(text.contains("config."), "{uri} {sent}: {text}");
        }
    }
    // The same in a request without a configuration, whose types ignore it.
    let run = r#"{"scenario": "e0_pbvs_converge", "tool_gap": 1e999}"#;
    let (status, _) = post_raw(&app, "/api/run", Some("application/json"), run).await;
    assert_eq!(status, StatusCode::OK);
}

/// A live request is a run or a configuration, and the reason why it cannot be read is that of the
/// route that takes only this one.
#[tokio::test]
async fn a_live_request_that_cannot_be_read_says_why() {
    let app = build_router(AppState::new(), None);
    let (_, raw) = get_json(&app, "/api/scenarios/g8_static_guide/config").await;
    let good: Value = serde_json::from_slice(&raw).unwrap();
    let mut wrong_type = good.clone();
    wrong_type["dt_s"] = "fast".into();
    // The camera of an older version, for which the refusal has the settings of a cell.
    let preset = vg_eval::ScenarioConfig::preset(vg_eval::ScenarioId::G8StaticGuide);
    let mut own_camera = older_form::with_word(&preset);
    own_camera["object_follow"]["static_camera"]["focal_px"] = 1290.0.into();
    for (body, uri, expected) in [
        (
            serde_json::json!({ "config": wrong_type }),
            "/api/run-config",
            "config.dt_s",
        ),
        (
            serde_json::json!({ "config": own_camera }),
            "/api/run-config",
            "the static camera is the external camera of the cell now",
        ),
        (serde_json::json!({ "scenario": 5 }), "/api/run", "scenario"),
        (serde_json::json!({}), "/api/run", "scenario"),
    ] {
        let (status, live) = post_json(&app, "/api/live", body.clone()).await;
        assert!(status.is_client_error(), "{status} {live}");
        let error = live["error"].as_str().unwrap();
        assert!(error.contains(expected), "{error}");
        assert_eq!(post_json(&app, uri, body).await, (status, live));
    }
}

/// A request that names a scenario too would otherwise run that one, without a word.
#[tokio::test]
async fn a_live_request_with_a_configuration_is_never_read_as_a_named_run() {
    let app = build_router(AppState::new(), None);
    let (_, raw) = get_json(&app, "/api/scenarios/e4_eye_in_hand_contour_follow/config").await;
    let good: Value = serde_json::from_slice(&raw).unwrap();
    let mut bad = good.clone();
    bad["dt_s"] = "fast".into();
    for (config, ignore, expected) in [
        (&good, Value::from("yes"), "ignore_unknown_fields"),
        (&bad, false.into(), "dt_s"),
        (&bad, true.into(), "dt_s"),
        (&Value::Null, false.into(), "config"),
    ] {
        let body = serde_json::json!({
            "config": config, "scenario": "e0_pbvs_converge", "ignore_unknown_fields": ignore,
        });
        let (status, body) = post_json(&app, "/api/live", body).await;
        assert!(status.is_client_error(), "{expected}: {status} {body}");
        let error = body["error"].as_str().unwrap();
        assert!(error.contains(expected), "{expected}: {error}");
    }

    // Two configurations, of which a reader may take either.
    let good = good.to_string();
    let body = format!(
        r#"{{"config": {good}, "config": {{"tool_gap": 5, {}, "scenario": "e0_pbvs_converge"}}"#,
        &good[1..]
    );
    let (status, text) = post_raw(&app, "/api/live", Some("application/json"), &body).await;
    assert!(status.is_client_error(), "{status} {text}");
    assert!(text.contains("duplicate field `config`"), "{text}");
}

/// The log of a run of version 0.2.0, cut to two steps, with a setting in it that later versions
/// do not have.
#[tokio::test]
async fn a_saved_log_with_a_setting_from_another_version_is_shown_with_a_note() {
    let text = include_str!("fixtures/log_v0.2.0_old_setting.json");
    let log = vg_core::ExperimentLog::from_json(text).unwrap();
    let config = log.config.clone();
    let mut state = AppState::new();
    assert_eq!(state.open_log(log), None);
    let run = saved_run(state).await;
    assert_eq!(run["log"]["steps"].as_array().unwrap().len(), 2);
    let notes: Vec<_> = run["no_repeat"].as_array().unwrap().iter().collect();
    let note = notes.iter().filter_map(|n| n.as_str());
    let note: Vec<_> = note
        .filter(|n| n.contains("`timing.old_delay_s`"))
        .collect();
    assert!(
        note.len() == 1 && note[0].contains("refuses to repeat"),
        "{notes:?}"
    );

    let has =
        |notes: &[&Value], text: &str| notes.iter().any(|n| n.as_str().unwrap().contains(text));
    assert!(has(&notes, "Editor can open it"), "{notes:?}");

    // The log says what its run does only by the name of the scenario; the page gets the task, and
    // the log as it is.
    assert_eq!(run["log"]["config"], config);
    assert_eq!(config.get("task"), None);
    assert_eq!(run["config"]["task"]["kind"], "set_point");
    assert!(
        !run["description"]["pipeline"]
            .as_array()
            .unwrap()
            .is_empty()
    );

    // The Editor refuses a seed that the page would round.
    let mut log = vg_core::ExperimentLog::from_json(text).unwrap();
    log.seed = 9_007_199_254_740_993;
    log.config["seed"] = log.seed.into();
    let mut state = AppState::new();
    assert_eq!(state.open_log(log), None);
    let large = saved_run(state).await;
    let notes: Vec<_> = large["no_repeat"].as_array().unwrap().iter().collect();
    assert!(has(&notes, "`timing.old_delay_s`"), "{notes:?}");
    assert!(!has(&notes, "Editor can open it"), "{notes:?}");

    // The note is true.
    let app = build_router(AppState::new(), None);
    let again = serde_json::json!({ "config": config });
    let (status, body) = post_json(&app, "/api/run-config", again).await;
    assert_eq!(status, StatusCode::BAD_REQUEST, "{body}");
}

/// What the user is typing is refused where it is typed. A file is opened and run, with a note.
#[tokio::test]
async fn a_name_that_does_not_fit_is_refused_in_the_editor_and_replaced_in_a_file() {
    let app = build_router(AppState::new(), None);
    let (_, body) = get_json(&app, "/api/scenarios/e0_pbvs_converge/config").await;
    let mut config: Value = serde_json::from_slice(&body).unwrap();
    config["custom_title"] = format!("a\n{}", "b".repeat(100)).into();
    let now = format!("a {}", "b".repeat(78));
    let sent = serde_json::json!({ "config": config });

    let (status, body) = post_json(&app, "/api/preview-scene", sent.clone()).await;
    assert_eq!(status, StatusCode::BAD_REQUEST);
    let text = "custom_title must have at most 80 characters, at least one that can be seen, and no line \
                breaks or other control characters";
    let expected = serde_json::json!([{ "path": "custom_title", "text": text }]);
    assert_eq!(body["validation_errors"], expected);

    let is_noted = |left_out: &Value| {
        let notes = left_out.as_array().unwrap();
        assert_eq!(notes.len(), 1, "{notes:?}");
        assert!(
            notes[0]
                .as_str()
                .unwrap()
                .starts_with("custom_title is now")
        );
    };
    let (status, read) = post_json(&app, "/api/read-config", sent.clone()).await;
    assert_eq!(status, StatusCode::OK);
    assert_eq!(read["config"]["custom_title"], now);
    is_noted(&read["left_out"]);
    let (status, run) = post_json(&app, "/api/run-config", sent).await;
    assert_eq!(status, StatusCode::OK, "{run}");
    assert_eq!(run["log"]["config"]["custom_title"], now);
    is_noted(&run["left_out"]);

    // A saved log keeps what it has, and the page gets the name to show.
    let mut log: vg_core::ExperimentLog = serde_json::from_value(run["log"].clone()).unwrap();
    log.config = config.clone();
    let mut state = AppState::new();
    assert_eq!(state.open_log(log), None);
    let saved = saved_run(state).await;
    assert_eq!(
        saved["log"]["config"]["custom_title"],
        config["custom_title"]
    );
    assert_eq!(saved["config"]["custom_title"], now);
    is_noted(&saved["left_out"]);
    let refused = saved["no_repeat"].as_array();
    assert!(refused.is_none_or(Vec::is_empty), "{refused:?}");
}

/// A changed scenario is described by its settings, whatever its name says.
#[tokio::test]
async fn a_run_is_described_by_what_it_does() {
    let app = build_router(AppState::new(), None);
    let (_, raw) = get_json(&app, "/api/scenarios?include=regression").await;
    let scenarios: Value = serde_json::from_slice(&raw).unwrap();
    let tags = |slug: &str| {
        let all = scenarios.as_array().unwrap();
        all.iter().find(|s| s["slug"] == slug).unwrap()["tags"].clone()
    };
    let (_, raw) = get_json(&app, "/api/scenarios/e0_pbvs_converge/config").await;
    let mut config: Value = serde_json::from_slice(&raw).unwrap();
    config["id"] = "e4_eye_in_hand_contour_follow".into();
    let body = serde_json::json!({ "config": config });
    let (status, run) = post_json(&app, "/api/run-config", body).await;
    assert_eq!(status, StatusCode::OK, "{run}");
    assert_eq!(run["description"]["tags"], tags("e0_pbvs_converge"));
    assert_ne!(
        run["description"]["tags"],
        tags("e4_eye_in_hand_contour_follow")
    );
    assert_eq!(
        run["changes"][0],
        "Task: set point (scenario: planar contour)"
    );
    assert_eq!(run.get("config"), None, "the log has it as it is");
}

/// The Editor's form gets only what this returns, so it must be complete even when the text the
/// user wrote is not, and must not refuse a configuration that is merely invalid.
#[tokio::test]
async fn read_config_completes_optional_fields_and_names_a_missing_one() {
    let app = build_router(AppState::new(), None);
    let (_, raw) = get_json(&app, "/api/scenarios/e4_eye_in_hand_contour_follow/config").await;
    let preset: Value = serde_json::from_slice(&raw).unwrap();
    let read = |config: Value| {
        let app = app.clone();
        async move {
            post_json(
                &app,
                "/api/read-config",
                serde_json::json!({ "config": config }),
            )
            .await
        }
    };

    let mut partial = preset.clone();
    let task = partial["task"].as_object_mut().unwrap();
    assert!(task.remove("external_prior_mode").is_some());
    let fields = partial.as_object_mut().unwrap();
    for optional in ["render", "stereo_mismatch"] {
        assert!(fields.remove(optional).is_some(), "{optional}");
    }
    fields.insert("dt_s".to_owned(), serde_json::json!(-1.0));
    let (status, completed) = read(partial).await;
    assert_eq!(status, StatusCode::OK);
    for key in preset.as_object().unwrap().keys() {
        assert!(completed["config"].get(key).is_some(), "{key} is missing");
    }
    assert_eq!(completed["config"]["task"], preset["task"]);

    let (status, body) = read(serde_json::json!({ "id": preset["id"] })).await;
    assert_eq!(status, StatusCode::UNPROCESSABLE_ENTITY);
    assert!(body["error"].as_str().unwrap().contains("missing field `"));
}

#[tokio::test]
async fn read_config_returns_every_preset_unchanged() {
    let app = build_router(AppState::new(), None);
    let (_, raw) = get_json(&app, "/api/scenarios?include=regression").await;
    let scenarios: Vec<Value> = serde_json::from_slice(&raw).unwrap();
    assert!(scenarios.iter().any(|s| s["category"] == "regression"));
    for scenario in scenarios {
        let slug = scenario["slug"].as_str().unwrap();
        let (_, raw) = get_json(&app, &format!("/api/scenarios/{slug}/config")).await;
        let preset: Value = serde_json::from_slice(&raw).unwrap();
        let (status, same) = post_json(
            &app,
            "/api/read-config",
            serde_json::json!({ "config": preset }),
        )
        .await;
        assert_eq!(status, StatusCode::OK, "{slug}");
        let unchanged = serde_json::json!({ "config": preset, "left_out": [], "notes": [] });
        assert_eq!(same, unchanged, "{slug}");
    }
}

/// A run's log has only the `seam_kind` when the run chose the surface, and an older one not even
/// that; the Editor opens it with the surface written out, and keeps one that is given.
#[tokio::test]
async fn read_config_writes_out_the_surface_of_a_laser_scenario() {
    let app = build_router(AppState::new(), None);
    let (_, raw) = get_json(&app, "/api/scenarios/e5_lap_joint_laser/config").await;
    let preset: Value = serde_json::from_slice(&raw).unwrap();
    let mut without = preset.clone();
    let fields = without["task"].as_object_mut().unwrap();
    assert!(fields.remove("surface_3d").is_some());
    without["task"]["seam_kind"] = "lap_joint_seam".into();
    let older = vg_eval::ScenarioConfig::preset(vg_eval::ScenarioId::E5LapJointLaser);
    let older = older_form::without_task(&older);
    assert!(older.get("seam_kind").is_none() && older.get("surface_3d").is_none());
    let mut tilted = preset.clone();
    tilted["task"]["surface_3d"]["tilt_x_deg"] = serde_json::json!(14.0);
    for (sent, expected) in [
        (without, &preset),
        (older, &preset),
        (tilted.clone(), &tilted),
    ] {
        let body = serde_json::json!({ "config": sent });
        let (status, read) = post_json(&app, "/api/read-config", body).await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(&read["config"], expected);
    }
}

/// A block that an older version ignored without a word: everyone who opens the file hears of it.
#[tokio::test]
async fn a_block_that_is_left_out_of_an_older_configuration_is_named() {
    let app = build_router(AppState::new(), None);
    let (_, raw) = get_json(&app, "/api/scenarios/e5_lap_joint_laser/config").await;
    let panel: Value = serde_json::from_slice(&raw).unwrap();
    let cfg = vg_eval::ScenarioConfig::preset(vg_eval::ScenarioId::E0LineFollowDisturbance);
    let panel = &panel["task"]["surface_3d"];

    // In a configuration of today it is a contradiction.
    let body = |config: &Value| serde_json::json!({ "config": config });
    let mut config = serde_json::to_value(&cfg).unwrap();
    config["surface_3d"] = panel.clone();
    let (status, refused) = post_json(&app, "/api/run-config", body(&config)).await;
    assert_eq!(status, StatusCode::UNPROCESSABLE_ENTITY);
    let why = refused["error"].as_str().unwrap();
    assert!(
        why.contains("surface_3d stands beside the block task"),
        "{why}"
    );

    let mut config = older_form::without_task(&cfg);
    config["surface_3d"] = panel.clone();
    let named = |left_out: &Value| {
        let notes = left_out.as_array().expect("the block is named");
        assert_eq!(notes.len(), 1, "{left_out}");
        let note = notes[0].as_str().unwrap();
        assert!(note.starts_with("surface_3d is left out"), "{note}");
    };
    let (status, read) = post_json(&app, "/api/read-config", body(&config)).await;
    assert_eq!(status, StatusCode::OK);
    named(&read["left_out"]);
    assert_eq!(read["config"]["task"]["kind"], "planar_contour");
    assert!(read["config"].get("surface_3d").is_none());

    let (status, run) = post_json(&app, "/api/run-config", body(&config)).await;
    assert_eq!(status, StatusCode::OK, "{run}");
    named(&run["left_out"]);
    let uri = format!("/api/runs/{}", run["run_id"].as_str().unwrap());
    let (_, again) = get_json(&app, &uri).await;
    named(&serde_json::from_slice::<Value>(&again).unwrap()["left_out"]);
    let (_, plain) = post_json(&app, "/api/run-config", body(&read["config"])).await;
    assert!(plain.get("left_out").is_none());

    // A saved log, drawn and without its cell.
    let mut log = vg_eval::run_scenario(&cfg).unwrap();
    log.config = config;
    for is_drawn in [true, false] {
        if !is_drawn {
            log.cell.as_mut().unwrap().content_hash = "0".repeat(16);
        }
        let mut state = AppState::new();
        assert_eq!(state.open_log(log.clone()).is_none(), is_drawn);
        named(&saved_run(state).await["left_out"]);
    }
}

/// The Editor's validity badge is this answer: every rule of `ScenarioConfig::validate`, one
/// message each.
#[tokio::test]
async fn preview_scene_lists_every_validation_error() {
    let app = build_router(AppState::new(), None);
    let (_, raw) = get_json(&app, "/api/scenarios/g7_dome_conveyor_wobble/config").await;
    let mut config: Value = serde_json::from_slice(&raw).unwrap();
    config["object_motion"] = serde_json::json!({ "type": "static" });
    config["dt_s"] = serde_json::json!(1.0);
    let (status, body) = post_json(
        &app,
        "/api/preview-scene",
        serde_json::json!({ "config": config }),
    )
    .await;
    assert_eq!(status, StatusCode::BAD_REQUEST);
    let errors: Vec<&str> = body["validation_errors"]
        .as_array()
        .unwrap()
        .iter()
        .map(|e| e["text"].as_str().unwrap())
        .collect();
    assert_eq!(errors.len(), 2, "{errors:?}");
    assert!(errors.iter().any(|e| e.contains("rigid6_dof")));
    assert!(errors.iter().any(|e| e.contains("dt_s")));
}

async fn saved_run(state: AppState) -> Value {
    let request = Request::builder().uri("/api/saved-run");
    let resp = build_router(state, None)
        .oneshot(request.body(Body::empty()).unwrap())
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::OK);
    let body = resp.into_body().collect().await.unwrap().to_bytes();
    serde_json::from_slice(&body).unwrap()
}

/// A log saved before logs named their cell opens in the built-in cell, which was the only one
/// then, and the page says so.
#[tokio::test]
async fn a_saved_log_without_a_cell_still_opens() {
    assert_eq!(saved_run(AppState::new()).await, Value::Null);

    let cfg = vg_eval::ScenarioConfig::preset(vg_eval::ScenarioId::E4EyeInHandContourFollow);
    let log = vg_eval::run_scenario(&cfg).unwrap();
    let mut json = serde_json::to_value(&log).unwrap();
    json.as_object_mut().unwrap().remove("cell").unwrap();
    let old = vg_core::ExperimentLog::from_json(&json.to_string()).unwrap();
    assert_eq!(old.cell, None);

    let mut state = AppState::new();
    assert_eq!(state.open_log(old), None);
    let run = saved_run(state).await;
    let why = run["no_repeat"][0].as_str().unwrap();
    assert!(why.contains("does not name its cell"), "{why}");
    let steps = run["log"]["steps"].as_array().unwrap();
    assert_eq!(steps.len(), log.steps.len());
    assert!(run["log"].get("cell").is_none());
    assert_eq!(run["cell"]["id"]["name"], "ur5e-bench");
    let note = run["cell_notes"]["mismatch"][0].as_str().unwrap();
    assert!(note.contains("does not name the cell"), "{note}");
}

/// The versions in which a scenario stated its static camera made the run in the bench and put this
/// camera into it. The log is drawn with it, and the log is repeated only if a cell has it.
#[tokio::test]
async fn a_saved_log_with_a_camera_of_its_own_is_drawn_with_it() {
    let mut cfg = vg_eval::ScenarioConfig::preset(vg_eval::ScenarioId::G8StaticGuideCalibError);
    cfg.duration_s = 0.2;
    let log = vg_eval::run_scenario(&cfg).unwrap();
    let opened = async |log: vg_core::ExperimentLog| {
        let mut state = AppState::new();
        assert_eq!(state.open_log(log), None);
        saved_run(state).await
    };
    let today = opened(log.clone()).await;
    for form in [older_form::with_cell_in_task, older_form::with_word] {
        let mut older = log.clone();
        older.cell = Some(vg_sim::Cell::built_in().id().clone());
        older.config = form(&cfg);
        let run = opened(older.clone()).await;
        assert_eq!(run["external_camera_pose"], today["external_camera_pose"]);
        assert_eq!(run["ext_border_rays_z1"], today["ext_border_rays_z1"]);
        assert_eq!(run["cell"]["id"]["name"], vg_sim::FIXED_CAMERA_CELL);
        assert_eq!(run["config"], today["log"]["config"]);
        assert_eq!(run["cell_notes"]["mismatch"], serde_json::json!([]));
        assert_eq!(run["no_repeat"], Value::Null);

        // A camera that no built-in cell has.
        let block = if older.config["task"].is_object() {
            "task"
        } else {
            "object_follow"
        };
        older.config[block]["static_camera"]["focal_px"] = serde_json::json!(1365.0);
        // The Editor shows the refusal to the user, so it starts with the settings.
        let body = serde_json::json!({ "config": older.config });
        let (status, refused) = post_json(
            &build_router(AppState::new(), None),
            "/api/read-config",
            body,
        )
        .await;
        assert_eq!(status, StatusCode::UNPROCESSABLE_ENTITY);
        let why = refused["error"].as_str().unwrap();
        assert!(why.starts_with(&format!("{block}.static_camera.")), "{why}");
        let run = opened(older.clone()).await;
        assert_eq!(run["external_camera_pose"], today["external_camera_pose"]);
        // Half the focal length: twice as wide.
        let ray = |run: &Value| run["ext_border_rays_z1"][0].as_f64().unwrap();
        assert!(
            ray(&run) / ray(&today) > 1.8,
            "{} {}",
            ray(&run),
            ray(&today)
        );
        assert_eq!(run["cell_notes"]["mismatch"], serde_json::json!([]));
        let why = run["no_repeat"][0].as_str().unwrap();
        for part in [
            "refuses to repeat",
            "focal_px",
            "scene.cameras[1].params = ",
        ] {
            assert!(why.contains(part), "{why}");
        }

        // Its cell is not here, so the log has no scene. The reason is said all the same.
        older.cell.as_mut().unwrap().content_hash = "0".repeat(16);
        let mut state = AppState::new();
        assert!(state.open_log(older).is_some());
        let run = saved_run(state).await;
        assert!(run["no_repeat"][0].as_str().unwrap().contains("focal_px"));
    }
}

/// What the page must know before it calls a saved run "up to date".
#[tokio::test]
async fn a_saved_log_says_why_its_run_cannot_be_repeated() {
    let cfg = vg_eval::ScenarioConfig::preset(vg_eval::ScenarioId::E4EyeInHandContourFollow);
    let log = vg_eval::run_scenario(&cfg).unwrap();
    let opened = |edit: &dyn Fn(&mut vg_core::ExperimentLog)| {
        let mut edited = log.clone();
        edit(&mut edited);
        let mut state = AppState::new();
        assert_eq!(state.open_log(edited), None);
        state
    };
    // Also a configuration without a field that has a default.
    assert_eq!(saved_run(opened(&|_| {})).await["no_repeat"], Value::Null);
    let no_defaults = opened(&|l| {
        let gate = l.config["gate"].as_object_mut().unwrap();
        gate.remove("max_standoff_rms_mm").unwrap();
    });
    assert_eq!(saved_run(no_defaults).await["no_repeat"], Value::Null);

    let one = |run: Value| {
        let reasons = &run["no_repeat"];
        assert_eq!(reasons.as_array().map(Vec::len), Some(1), "{reasons}");
        reasons[0].as_str().unwrap().to_owned()
    };
    // It had no effect when the run was made, so the run can be drawn, but it is refused now.
    let ignored = opened(&|l| l.config["timing"]["pixel_noise_std_px"] = 0.3.into());
    let ignored = one(saved_run(ignored).await);
    assert!(ignored.contains("refuses to repeat"), "{ignored}");
    assert!(ignored.contains("timing.pixel_noise_std_px"), "{ignored}");

    let unknown = opened(&|l| {
        l.config["warp_drive"] = 9.into();
        l.config["timing"]["old_delay"] = serde_json::json!({ "ms": 5 });
    });
    let unknown = one(saved_run(unknown).await);
    assert!(
        unknown.contains("`timing.old_delay`, `warp_drive`"),
        "{unknown}"
    );
    assert!(!unknown.contains("ms"), "{unknown}");

    let large = opened(&|l| {
        l.seed = 9_007_199_254_740_993;
        l.config["seed"] = l.seed.into();
    });
    let large = one(saved_run(large).await);
    assert!(large.contains("the seed 9007199254740993"), "{large}");

    let other = one(saved_run(opened(&|l| l.seed = 5)).await);
    assert!(other.contains("seed 5"), "{other}");

    let pins = one(saved_run(opened(&|l| l.upstream_pins = "etendue@old".to_owned())).await);
    assert!(pins.contains("(etendue@old)"), "{pins}");
}

/// The log names a local workpiece and a frozen file, but not their content.
#[tokio::test]
async fn a_saved_log_says_that_a_file_it_names_can_have_another_content() {
    let assets = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets");
    let dir = std::env::temp_dir().join(format!("vg-saved-workpiece-{}", std::process::id()));
    std::fs::create_dir_all(dir.join("mypart")).unwrap();
    let dome = std::fs::read_to_string(assets.join("workpieces/dome_fixture/model.json")).unwrap();
    let mypart = dome.replace(r#""object_id":"dome_fixture""#, r#""object_id":"mypart""#);
    std::fs::write(dir.join("mypart/model.json"), mypart).unwrap();
    let open = |cfg: &vg_eval::ScenarioConfig| {
        let mut state = AppState::new().with_workpiece_dir(&dir);
        let log = vg_eval::run_scenario(&vg_eval::ScenarioConfig {
            duration_s: 0.05,
            ..vg_eval::ScenarioConfig::preset(vg_eval::ScenarioId::E0PbvsConverge)
        });
        let mut log = log.unwrap();
        log.config = serde_json::to_value(cfg).unwrap();
        log.seed = cfg.seed;
        assert_eq!(state.open_log(log), None);
        state
    };
    let mut cfg = vg_eval::ScenarioConfig::preset(vg_eval::ScenarioId::G7DomeConveyorWobble);
    assert_eq!(saved_run(open(&cfg)).await["no_repeat"], Value::Null);
    cfg.object_follow_mut().unwrap().asset = vg_core::WorkpieceRef::parse("mypart").unwrap();
    let run = saved_run(open(&cfg)).await;
    let reason = run["no_repeat"][0].as_str().unwrap();
    assert!(reason.contains("the local workpiece `mypart`"), "{reason}");
    assert!(reason.contains("does not say which content"), "{reason}");
    assert!(run["scene_note"].as_str().unwrap().contains("`mypart`"));

    // A distractor is drawn from its file as well.
    let mut cfg = vg_eval::ScenarioConfig::preset(vg_eval::ScenarioId::G7ClutterProposals);
    let scene = cfg.object_follow_mut().unwrap().scene.as_mut().unwrap();
    scene.distractors[2].asset = vg_core::WorkpieceRef::parse("mypart").unwrap();
    let run = saved_run(open(&cfg)).await;
    let reason = run["no_repeat"][0].as_str().unwrap();
    assert!(reason.contains("the local workpiece `mypart`"), "{reason}");
    assert!(run["scene_note"].as_str().unwrap().contains("`mypart`"));

    let frozen = vg_eval::ScenarioId::E6PriorGuidedAcquisitionScaled;
    let run = saved_run(open(&vg_eval::ScenarioConfig::preset(frozen))).await;
    let reason = run["no_repeat"][0].as_str().unwrap();
    assert!(reason.contains("the file `assets/"), "{reason}");
    let note = run["scene_note"].as_str().unwrap();
    assert!(
        note.contains("the outline from the file `assets/"),
        "{note}"
    );
    // The path in the 3D view is the one that the log holds.
    assert!(
        note.starts_with("The image of the external camera shows "),
        "{note}"
    );
    std::fs::remove_dir_all(&dir).unwrap();
}

/// The log of a run that the server made has the content of its files, so the server can tell
/// whether they are still the same, and which program wrote it.
#[tokio::test]
async fn a_saved_log_names_the_files_that_changed_since_its_run() {
    let assets = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets");
    let dir = std::env::temp_dir().join(format!("vg-saved-content-{}", std::process::id()));
    std::fs::create_dir_all(dir.join("mypart")).unwrap();
    let dome = std::fs::read_to_string(assets.join("workpieces/dome_fixture/model.json")).unwrap();
    let mypart = dome.replace(r#""object_id":"dome_fixture""#, r#""object_id":"mypart""#);
    let file = dir.join("mypart/model.json");
    std::fs::write(&file, &mypart).unwrap();

    let mut cfg = vg_eval::ScenarioConfig::preset(vg_eval::ScenarioId::G7DomeConveyorWobble);
    cfg.duration_s = 0.2;
    cfg.object_follow_mut().unwrap().asset = vg_core::WorkpieceRef::parse("mypart").unwrap();
    let app = build_router(AppState::new().with_workpiece_dir(&dir), None);
    let (status, run) = post_json(
        &app,
        "/api/run-config",
        serde_json::json!({ "config": cfg }),
    )
    .await;
    assert_eq!(status, StatusCode::OK, "{run}");
    let log = run["log"].clone();
    let hash = vg_core::content_hash(mypart.as_bytes());
    let files = serde_json::json!([{ "name": "mypart", "content_hash": hash }]);
    assert_eq!(log["files"], files);
    assert_eq!(log["program"], vg_program::PROGRAM);

    let open = |log: &Value| {
        let mut state = AppState::new().with_workpiece_dir(&dir);
        let log = vg_core::ExperimentLog::from_json(&log.to_string()).unwrap();
        (state.open_log(log), state)
    };
    let mut other_version = log.clone();
    other_version["program"] = "0.0.1 (0123456789ab)".into();
    let same = saved_run(open(&other_version).1).await;
    assert_eq!(same["no_repeat"], Value::Null);
    assert_eq!(same["scene_note"], Value::Null);
    let note = same["program_note"].as_str().unwrap();
    assert!(
        note.contains("saved run of version 0.0.1 (0123456789ab)"),
        "{note}"
    );

    std::fs::write(&file, mypart.replacen("0.0", "0.00", 1)).unwrap();
    let changed = saved_run(open(&log).1).await;
    let reasons = &changed["no_repeat"];
    assert_eq!(reasons.as_array().map(Vec::len), Some(1), "{reasons}");
    let reason = reasons[0].as_str().unwrap();
    assert!(
        reason.contains("`mypart`, which has another content now"),
        "{reason}"
    );
    assert!(reason.contains(&hash), "{reason}");
    let note = changed["scene_note"].as_str().unwrap();
    assert!(note.contains("The run had another content"), "{note}");

    std::fs::remove_file(&file).unwrap();
    let (no_scene, state) = open(&log);
    assert!(no_scene.unwrap().contains("unknown workpiece `mypart`"));
    let gone = saved_run(state).await;
    assert_eq!(gone["no_repeat"], Value::Null, "said once, by `no_scene`");
    std::fs::remove_dir_all(&dir).unwrap();
}

/// A log can come from somebody else: the server reads none of the files outside `assets/` that
/// it names, not even for a hash.
#[tokio::test]
async fn a_saved_log_makes_the_server_read_no_other_file() {
    let secret = std::env::temp_dir().join(format!("vg-saved-secret-{}.json", std::process::id()));
    std::fs::write(&secret, "secret").unwrap();
    let mut cfg =
        vg_eval::ScenarioConfig::preset(vg_eval::ScenarioId::E6PriorGuidedAcquisitionScaled);
    cfg.duration_s = 0.2;
    let mut log = vg_eval::run_scenario(&cfg).unwrap();
    let path = secret.to_str().unwrap().to_owned();
    log.files[0].name.clone_from(&path);
    cfg.planar_mut().unwrap().external_prior_mode =
        vg_eval::ExternalPriorMode::FrozenJsonPrior { path };
    log.config = serde_json::to_value(&cfg).unwrap();
    let mut state = AppState::new();
    let no_scene = state.open_log(log).unwrap();
    assert!(
        no_scene.contains("under `assets/` are accepted"),
        "{no_scene}"
    );
    let run = saved_run(state).await.to_string();
    assert!(!run.contains(&vg_core::content_hash(b"secret")));
    std::fs::remove_file(&secret).unwrap();
}

/// A seed that the page would round is refused wherever one can be given, and the largest one
/// that it keeps is taken.
#[tokio::test]
async fn a_seed_that_the_page_would_round_is_refused() {
    let app = build_router(AppState::new(), None);
    let mut config = serde_json::to_value(vg_eval::ScenarioConfig::preset(
        vg_eval::ScenarioId::E0PbvsConverge,
    ))
    .unwrap();
    for (seed, status) in [
        (vg_server::MAX_SEED, StatusCode::OK),
        (vg_server::MAX_SEED + 1, StatusCode::BAD_REQUEST),
        (u64::MAX, StatusCode::BAD_REQUEST),
    ] {
        config["seed"] = seed.into();
        let slug = "e0_pbvs_converge";
        let g1 = "g1_pose_reach_reference";
        for (uri, body) in [
            (
                "/api/run",
                serde_json::json!({ "scenario": slug, "seed": seed }),
            ),
            ("/api/run-config", serde_json::json!({ "config": config })),
            ("/api/read-config", serde_json::json!({ "config": config })),
            (
                "/api/preview-scene",
                serde_json::json!({ "config": config }),
            ),
            (
                "/api/sweep",
                serde_json::json!({ "scenario": slug, "seed": seed, "delays_ms": [0.0] }),
            ),
            (
                "/api/pose-reach/monte-carlo",
                serde_json::json!({ "scenario": g1, "trials": 1, "base_seed": seed, "laws": ["pbvs"] }),
            ),
        ] {
            let request = Request::builder()
                .method("POST")
                .uri(uri)
                .header("content-type", "application/json")
                .body(Body::from(body.to_string()))
                .unwrap();
            let resp = app.clone().oneshot(request).await.unwrap();
            assert_eq!(resp.status(), status, "{uri} {seed}");
            if status != StatusCode::OK {
                let body = resp.into_body().collect().await.unwrap().to_bytes();
                let body: Value = serde_json::from_slice(&body).unwrap();
                let error = body["error"].as_str().unwrap();
                assert!(
                    error.contains("seed") && error.contains("9007199254740991"),
                    "{error}"
                );
            }
        }
    }
}

/// `--log`: a file that no run can have written is refused, a too large one without reading it.
#[test]
fn a_log_that_no_run_can_have_written_is_refused() {
    let file = std::env::temp_dir().join(format!("vg-log-{}.json", std::process::id()));
    let error = |write: &dyn Fn(&std::path::Path)| {
        write(&file);
        let error = vg_server::read_log(&file).unwrap_err();
        std::fs::remove_file(&file).unwrap();
        format!("{error:#}")
    };
    let large = error(&|path| {
        // Only the length is set, so the disk does not hold it.
        let file = std::fs::File::create(path).unwrap();
        file.set_len(vg_server::MAX_LOG_BYTES + 1).unwrap();
    });
    assert!(large.contains("larger than 1.97 GB"), "{large}");

    let mut cfg = vg_eval::ScenarioConfig::preset(vg_eval::ScenarioId::E0PbvsConverge);
    cfg.duration_s = 0.2;
    let mut log = vg_eval::run_scenario(&cfg).unwrap();
    let mut json = serde_json::to_value(&log).unwrap();
    json["steps"][3]["q"][1] = Value::Null;
    let null = error(&|path| std::fs::write(path, json.to_string()).unwrap());
    assert!(null.contains("steps[3].q[1]: invalid type: null"), "{null}");

    log.steps = vec![log.steps[0].clone(); vg_eval::MAX_RUN_STEPS + 1];
    let long = serde_json::to_string(&log).unwrap();
    let long = error(&|path| std::fs::write(path, &long).unwrap());
    assert!(
        long.contains("30001 steps") && long.contains("30000"),
        "{long}"
    );

    log.steps.pop();
    std::fs::write(&file, serde_json::to_string(&log).unwrap()).unwrap();
    let read = vg_server::read_log(&file);
    std::fs::remove_file(&file).unwrap();
    assert_eq!(read.unwrap().steps.len(), vg_eval::MAX_RUN_STEPS);
}

/// What cannot be drawn is said, and the log is shown all the same.
#[tokio::test]
async fn a_saved_log_with_an_unusable_configuration_shows_only_the_log() {
    let cfg = vg_eval::ScenarioConfig::preset(vg_eval::ScenarioId::E4EyeInHandContourFollow);
    let log = vg_eval::run_scenario(&cfg).unwrap();
    let reason_for = |edit: &dyn Fn(&mut vg_core::ExperimentLog)| {
        let mut edited = log.clone();
        edit(&mut edited);
        let mut state = AppState::new();
        let reason = state.open_log(edited).expect("not drawn");
        (state, reason)
    };
    for (edit, expected) in [
        (
            &(|l: &mut vg_core::ExperimentLog| l.config["id"] = "e99_unknown".into())
                as &dyn Fn(&mut vg_core::ExperimentLog),
            "cannot read the configuration in the log: id: ",
        ),
        (&|l| l.config["dt_s"] = (-1.0).into(), "dt_s"),
        (&|l| l.steps[3].q.truncate(2), "has 2 joint values"),
    ] {
        let (state, reason) = reason_for(edit);
        assert!(reason.contains(expected), "{reason}");
        let run = saved_run(state).await;
        assert_eq!(run["no_scene"], reason);
        assert_eq!(
            run["log"]["steps"].as_array().unwrap().len(),
            log.steps.len()
        );
        assert!(run.get("cell").is_none());
    }
}

/// What the run does not read is said wherever the configuration is read, drawn, run or opened.
#[tokio::test]
async fn a_setting_without_effect_is_named_in_every_answer() {
    let app = build_router(AppState::new(), None);
    let mut cfg = vg_eval::ScenarioConfig::preset(vg_eval::ScenarioId::E4EyeInHandContourFollow);
    let config = |cfg: &vg_eval::ScenarioConfig| serde_json::json!({ "config": cfg });
    let (_, plain) = post_json(&app, "/api/preview-scene", config(&cfg)).await;
    assert_eq!(plain["notes"], serde_json::json!([]));

    cfg.render.lit_lens_psf = true;
    let notes = serde_json::json!(cfg.notes());
    let note = notes[0].as_str().unwrap();
    assert!(
        note.starts_with("render.lit_lens_psf has no effect"),
        "{note}"
    );
    for uri in ["/api/read-config", "/api/preview-scene", "/api/run-config"] {
        let (status, answer) = post_json(&app, uri, config(&cfg)).await;
        assert_eq!(status, StatusCode::OK, "{answer}");
        assert_eq!(answer["notes"], notes, "{uri}");
    }

    let mut log = vg_eval::run_scenario(&cfg).unwrap();
    for is_drawn in [true, false] {
        if !is_drawn {
            log.cell.as_mut().unwrap().content_hash = "0".repeat(16);
        }
        let mut state = AppState::new();
        assert_eq!(state.open_log(log.clone()).is_none(), is_drawn);
        let (_, run) = get_json(&build_router(state, None), "/api/saved-run").await;
        let run: Value = serde_json::from_slice(&run).unwrap();
        assert_eq!(run["notes"], notes);
    }
}
