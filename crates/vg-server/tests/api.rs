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
    let (status, body) = get_json(&app, "/api/scenarios").await;
    assert_eq!(status, StatusCode::OK);
    let scenarios: Vec<Value> = serde_json::from_slice(&body).unwrap();
    assert!(!scenarios.is_empty());

    let allowed_stages = ["camera", "perception", "estimator", "controller", "robot"];
    for sc in &scenarios {
        let slug = sc["slug"].as_str().unwrap();
        let experiment = sc["experiment"].as_str().unwrap();
        assert!(
            ["E0", "E1", "E2", "E3", "E4", "E5", "E6"].contains(&experiment),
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
    let duration_s = first["log"]["config"]["duration_s"].as_f64().unwrap();
    let events = first["events"].as_array().unwrap();
    let disturbance = events.iter().find(|e| e["kind"] == "disturbance").unwrap();
    assert!((disturbance["t_start_s"].as_f64().unwrap() - 0.42 * duration_s).abs() < 1e-9);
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
