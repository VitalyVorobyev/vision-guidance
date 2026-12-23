//! A run ends when the connection of its request does, over a real socket: only the server
//! notices that a client has gone away.

use std::time::Duration;

use serde_json::{Value, json};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;
use vg_eval::{ScenarioConfig, ScenarioId};
use vg_server::{AppState, MAX_CONCURRENT_JOBS, build_router};

async fn send(address: &str, uri: &str, body: &Value) -> TcpStream {
    let body = body.to_string();
    let head = format!(
        "POST {uri} HTTP/1.1\r\nhost: {address}\r\ncontent-type: application/json\r\n\
         connection: close\r\ncontent-length: {}\r\n\r\n",
        body.len()
    );
    let mut stream = TcpStream::connect(address).await.unwrap();
    stream.write_all(head.as_bytes()).await.unwrap();
    stream.write_all(body.as_bytes()).await.unwrap();
    stream
}

#[tokio::test]
async fn runs_of_a_closed_page_make_room_for_the_next() {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let address = listener.local_addr().unwrap().to_string();
    let app = build_router(AppState::new(), None);
    tokio::spawn(async move { axum::serve(listener, app).await.unwrap() });

    // 6000 images of a part, each drawn and searched on one thread. A release build needs about
    // 14 minutes for them on a busy Mac; the test waits for two minutes at most.
    let mut long = ScenarioConfig::preset(ScenarioId::G7HousingTurntable);
    long.duration_s = 30.0;
    long.dt_s = 0.001;
    long.timing.camera_fps = 200.0;
    long.object_follow.as_mut().unwrap().render_threads = 1;
    let long = json!({ "config": long });
    let short = json!({ "scenario": ScenarioId::E0PbvsConverge.slug() });

    let mut page = Vec::new();
    for _ in 0..MAX_CONCURRENT_JOBS {
        page.push(send(&address, "/api/run-config", &long).await);
    }
    // A run that gets no answer waits for a place. The first ones may come before the long runs.
    let mut waiting = None;
    for _ in 0..20 {
        let mut next = send(&address, "/api/run", &short).await;
        let answer = tokio::time::timeout(Duration::from_secs(3), next.read_u8()).await;
        if answer.is_err() {
            waiting = Some(next);
            break;
        }
    }
    let mut next = waiting.expect("the long runs hold their places");

    drop(page);
    let mut answer = Vec::new();
    let done = tokio::time::timeout(Duration::from_secs(60), next.read_to_end(&mut answer));
    done.await.expect("the long runs ended").unwrap();
    let answer = String::from_utf8_lossy(&answer);
    assert!(answer.starts_with("HTTP/1.1 200"), "{:.300}", answer);
}
