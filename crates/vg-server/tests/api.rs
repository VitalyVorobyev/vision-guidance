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
