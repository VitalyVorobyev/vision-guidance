//! `POST /api/live` and its Server-Sent Events stream (backlog F33).

use axum::Router;
use axum::body::Body;
use axum::http::{Request, StatusCode};
use http_body_util::BodyExt;
use serde_json::Value;
use tower::ServiceExt;
use vg_server::{AppState, build_router};

const SLUG: &str = "g7_dome_conveyor_wobble";

async fn call(
    app: &Router,
    method: &str,
    uri: &str,
    body: Option<&Value>,
) -> (StatusCode, Vec<u8>) {
    let mut req = Request::builder().method(method).uri(uri);
    let body = match body {
        Some(b) => {
            req = req.header("content-type", "application/json");
            Body::from(b.to_string())
        }
        None => Body::empty(),
    };
    let resp = app.clone().oneshot(req.body(body).unwrap()).await.unwrap();
    let status = resp.status();
    let bytes = resp.into_body().collect().await.unwrap().to_bytes();
    (status, bytes.to_vec())
}

async fn json(app: &Router, method: &str, uri: &str, body: Option<&Value>) -> Value {
    let (status, bytes) = call(app, method, uri, body).await;
    assert_eq!(
        status,
        StatusCode::OK,
        "{uri}: {}",
        String::from_utf8_lossy(&bytes)
    );
    serde_json::from_slice(&bytes).unwrap()
}

async fn short_config(app: &Router, duration_s: f64) -> Value {
    let mut cfg = json(app, "GET", &format!("/api/scenarios/{SLUG}/config"), None).await;
    cfg["duration_s"] = duration_s.into();
    serde_json::json!({ "config": cfg })
}

/// `(event name, data)` of every complete event in `text`.
fn parse_events(text: &str) -> Vec<(String, Value)> {
    text.split("\n\n")
        .filter_map(|block| {
            let mut name = None;
            let mut data = String::new();
            for line in block.lines() {
                if let Some(n) = line.strip_prefix("event:") {
                    name = Some(n.trim().to_owned());
                } else if let Some(d) = line.strip_prefix("data:") {
                    data.push_str(d.trim_start());
                }
            }
            Some((name?, serde_json::from_str(&data).ok()?))
        })
        .collect()
}

fn scrub(v: &mut Value) {
    match v {
        Value::Object(map) => {
            map.retain(|k, _| !k.starts_with("stage_wall"));
            for (k, child) in map.iter_mut() {
                if matches!(
                    k.as_str(),
                    "wall_step_ms" | "total_wall_time_ms" | "wall_time_ms"
                ) {
                    *child = Value::from(0.0);
                } else {
                    scrub(child);
                }
            }
        }
        Value::Array(items) => items.iter_mut().for_each(scrub),
        _ => {}
    }
}

#[tokio::test]
async fn a_live_run_streams_every_step_and_caches_the_normal_run() {
    let app = build_router(AppState::new(), None);
    let req = short_config(&app, 0.5).await;

    let started = json(&app, "POST", "/api/live", Some(&req)).await;
    let live_id = started["live_id"].as_str().unwrap().to_owned();
    let (status, bytes) = call(&app, "GET", started["events_url"].as_str().unwrap(), None).await;
    assert_eq!(status, StatusCode::OK);
    let events = parse_events(std::str::from_utf8(&bytes).unwrap());

    let names: Vec<&str> = events.iter().map(|(n, _)| n.as_str()).collect();
    assert_eq!(names.first(), Some(&"start"));
    assert_eq!(names.last(), Some(&"done"), "{names:?}");
    let steps: Vec<&Value> = events
        .iter()
        .filter(|(n, _)| n == "step")
        .map(|(_, d)| d)
        .collect();
    assert_eq!(steps.len(), 50, "one step event per step");
    for (i, s) in steps.iter().enumerate() {
        assert_eq!(s["record"]["step"], i);
        assert!(s["live"]["rtf"].as_f64().unwrap() <= 1.0 + 1e-9);
        assert!(s["live"]["camera_period_ms"].as_f64().unwrap() > 0.0);
        assert!(s["live"]["over_budget"].is_boolean());
        assert!(!s["link_keyframe"].as_array().unwrap().is_empty());
    }
    let frames: Vec<&Value> = events
        .iter()
        .filter(|(n, _)| n == "frame")
        .map(|(_, d)| d)
        .collect();
    assert!(!frames.is_empty(), "the tracker image is streamed");
    assert!(frames.len() < 50, "frames are rate-limited");
    assert!(frames[0]["png_base64"].as_str().unwrap().len() > 100);
    assert_eq!(
        events[0].1["response"]["log"]["steps"]
            .as_array()
            .unwrap()
            .len(),
        0
    );

    // Pacing: emission follows simulated time (0.5 s of it).
    let last_rtf = steps.last().unwrap()["live"]["rtf"].as_f64().unwrap();
    assert!(last_rtf > 0.0);

    // The finished run is cached and equals a normal run of the same configuration.
    let done = &events.last().unwrap().1;
    let run_id = done["run_id"].as_str().unwrap();
    let mut cached = json(&app, "GET", &format!("/api/runs/{run_id}"), None).await;
    let mut normal = json(&app, "POST", "/api/run-config", Some(&req)).await;
    cached["run_id"] = Value::Null;
    normal["run_id"] = Value::Null;
    scrub(&mut cached);
    scrub(&mut normal);
    assert_eq!(cached, normal);
    assert_eq!(done["summary"]["total_steps"], 50);

    // The same records were streamed and cached.
    assert_eq!(
        steps.last().unwrap()["record"]["sim_time_s"],
        normal["log"]["steps"][49]["sim_time_s"]
    );
    // The entry is gone once the run ended; the cached run's frames serve as usual.
    let (status, _) = call(&app, "DELETE", &format!("/api/live/{live_id}"), None).await;
    assert_eq!(status, StatusCode::NOT_FOUND);
    let (status, _) = call(&app, "GET", &format!("/api/runs/{run_id}/frame/10"), None).await;
    assert_eq!(status, StatusCode::OK);
}

/// The `start` event is sent before the run has read its files; the finished run names them.
#[tokio::test]
async fn a_finished_live_run_names_the_files_that_it_read() {
    let app = build_router(AppState::new(), None);
    let uri = "/api/scenarios/g7_clutter_learned/config";
    let mut config = json(&app, "GET", uri, None).await;
    config["duration_s"] = 0.2.into();
    let req = serde_json::json!({ "config": config });
    let started = json(&app, "POST", "/api/live", Some(&req)).await;
    let (_, bytes) = call(&app, "GET", started["events_url"].as_str().unwrap(), None).await;
    let events = parse_events(std::str::from_utf8(&bytes).unwrap());
    let (name, done) = events.last().unwrap();
    assert_eq!(name, "done", "{done}");
    let uri = format!("/api/runs/{}", done["run_id"].as_str().unwrap());
    let live = json(&app, "GET", &uri, None).await;
    let normal = json(&app, "POST", "/api/run-config", Some(&req)).await;
    assert_eq!(live["log"]["files"].as_array().unwrap().len(), 1);
    assert_eq!(live["log"]["files"], normal["log"]["files"]);
}

#[tokio::test]
async fn cancelling_mid_stream_stops_the_run_and_frees_the_entry() {
    let app = build_router(AppState::new(), None);
    let req = short_config(&app, 5.0).await; // 500 steps, 5 s paced
    let started = json(&app, "POST", "/api/live", Some(&req)).await;
    let id = started["live_id"].as_str().unwrap().to_owned();

    let resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri(started["events_url"].as_str().unwrap())
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::OK);
    // A second stream on the same run is refused.
    let (status, _) = call(&app, "GET", started["events_url"].as_str().unwrap(), None).await;
    assert_eq!(status, StatusCode::CONFLICT);

    let mut body = resp.into_body();
    let mut text = String::new();
    while text.matches("event: step").count() < 5 {
        let frame = body.frame().await.expect("stream ended early").unwrap();
        if let Ok(data) = frame.into_data() {
            text.push_str(std::str::from_utf8(&data).unwrap());
        }
    }
    let (status, _) = call(&app, "DELETE", &format!("/api/live/{id}"), None).await;
    assert_eq!(status, StatusCode::NO_CONTENT);
    // The stream ends without a `done` event, well before the 5 s run would have.
    let t0 = std::time::Instant::now();
    while let Some(frame) = body.frame().await {
        if let Ok(data) = frame.unwrap().into_data() {
            text.push_str(std::str::from_utf8(&data).unwrap());
        }
    }
    assert!(t0.elapsed().as_secs_f64() < 2.0, "the run stopped promptly");
    assert!(!text.contains("event: done"));
    assert!(text.matches("event: step").count() < 100);
    // The entry is freed.
    let (status, _) = call(&app, "DELETE", &format!("/api/live/{id}"), None).await;
    assert_eq!(status, StatusCode::NOT_FOUND);
}

#[tokio::test]
async fn a_run_that_never_streams_is_dropped_by_delete_and_pose_reach_is_refused() {
    let app = build_router(AppState::new(), None);
    let started = json(
        &app,
        "POST",
        "/api/live",
        Some(&serde_json::json!({ "scenario": SLUG })),
    )
    .await;
    let id = started["live_id"].as_str().unwrap();
    let (status, _) = call(&app, "DELETE", &format!("/api/live/{id}"), None).await;
    assert_eq!(status, StatusCode::NO_CONTENT);
    let (status, _) = call(&app, "GET", &format!("/api/live/{id}/events"), None).await;
    assert_eq!(status, StatusCode::NOT_FOUND);

    let (status, body) = call(
        &app,
        "POST",
        "/api/live",
        Some(&serde_json::json!({ "scenario": "g1_pose_reach_nominal" })),
    )
    .await;
    let text = String::from_utf8_lossy(&body);
    assert_eq!(status, StatusCode::BAD_REQUEST, "{text}");
    assert!(text.contains("pose-reach"), "{text}");
}

#[tokio::test]
async fn abandoned_live_runs_free_their_places() {
    let ttl = std::time::Duration::from_millis(200);
    let app = build_router(AppState::new().with_live_pending_ttl(ttl), None);
    let body = short_config(&app, 0.5).await;
    let start = || call(&app, "POST", "/api/live", Some(&body));
    assert_eq!(start().await.0, StatusCode::OK);
    assert_eq!(start().await.0, StatusCode::OK);
    assert_eq!(start().await.0, StatusCode::TOO_MANY_REQUESTS);
    tokio::time::sleep(ttl * 2).await;
    assert_eq!(start().await.0, StatusCode::OK, "expired places are free");
}
