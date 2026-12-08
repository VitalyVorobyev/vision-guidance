//! Async HTTP/1.1 client for communicating with the optional local `vg-ml-server` sidecar.
//!
//! Keeps `vg-server` free of extra HTTP client crates while enforcing explicit timeouts,
//! clean error surfacing, and strict truth isolation (only grayscale pixels + operator
//! prompts leave Rust).

use std::time::Duration;

use anyhow::{Context, Result, bail};
use base64::Engine as _;
use base64::engine::general_purpose::STANDARD as BASE64_STANDARD;
use serde::{Deserialize, Serialize};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;
use tokio::time::timeout;
use vg_perception::{PriorProposal, TaskPrompt};

/// Connection status and available backends reported by `GET /api/ml/status`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MlSidecarStatus {
    /// Configured sidecar base URL (e.g. `http://127.0.0.1:8765`).
    pub url: String,
    /// Whether `GET /health` succeeded cleanly.
    pub connected: bool,
    /// Configured default backend reported by the sidecar, if connected.
    pub default_backend: Option<String>,
    /// Configured default device (`cpu` / `mps` / `cuda`), if connected.
    pub default_device: Option<String>,
    /// Whether `torch` and `transformers` are installed in the sidecar environment.
    pub learned_available: bool,
    /// Available backend identifiers (`numpy`, `sam2`, `sam3`, ...).
    pub available_backends: Vec<String>,
    /// Diagnostic message when disconnected or degraded.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

#[derive(Debug, Deserialize)]
struct SidecarHealthWire {
    status: String,
    #[serde(default)]
    backend: Option<String>,
    #[serde(default)]
    device: Option<String>,
    #[serde(default)]
    learned_available: bool,
    #[serde(default)]
    available_backends: Vec<String>,
}

#[derive(Serialize)]
struct SidecarProposeWire<'a> {
    width: usize,
    height: usize,
    image_u8_b64: String,
    prompt: &'a TaskPrompt,
    #[serde(skip_serializing_if = "Option::is_none")]
    backend: Option<&'a str>,
    #[serde(skip_serializing_if = "Option::is_none")]
    device: Option<&'a str>,
}

#[derive(Deserialize)]
struct FastApiDetailWire {
    detail: String,
}

fn parse_http_url(raw: &str) -> Result<(String, String)> {
    let trimmed = raw.trim().trim_end_matches('/');
    let rest = trimmed
        .strip_prefix("http://")
        .with_context(|| format!("ML sidecar URL must start with http:// (got `{raw}`)"))?;
    let (host_port, base_path) = match rest.find('/') {
        Some(idx) => (&rest[..idx], rest[idx..].to_owned()),
        None => (rest, String::new()),
    };
    let addr = if host_port.contains(':') {
        host_port.to_owned()
    } else {
        format!("{host_port}:80")
    };
    Ok((addr, base_path))
}

async fn http_json_exchange(
    ml_url: &str,
    method: &str,
    path: &str,
    body: Option<&[u8]>,
    op_timeout: Duration,
) -> Result<(u16, Vec<u8>)> {
    let (addr, base_path) = parse_http_url(ml_url)?;
    let full_path = format!("{base_path}{path}");
    let req_path = full_path.clone();

    let fut = async move {
        let mut stream = TcpStream::connect(&addr)
            .await
            .with_context(|| format!("failed to connect to ML sidecar at {addr}"))?;

        let mut req =
            format!("{method} {req_path} HTTP/1.1\r\nHost: {addr}\r\nConnection: close\r\n");
        if let Some(payload) = body {
            req.push_str("Content-Type: application/json\r\n");
            req.push_str(&format!("Content-Length: {}\r\n", payload.len()));
            req.push_str("\r\n");
            stream.write_all(req.as_bytes()).await?;
            stream.write_all(payload).await?;
        } else {
            req.push_str("\r\n");
            stream.write_all(req.as_bytes()).await?;
        }
        stream.flush().await?;

        let mut raw = Vec::new();
        stream.read_to_end(&mut raw).await?;
        parse_http_response(&raw)
    };

    timeout(op_timeout, fut)
        .await
        .with_context(|| format!("ML sidecar request {method} {full_path} timed out"))?
}

fn parse_http_response(raw: &[u8]) -> Result<(u16, Vec<u8>)> {
    let header_end = raw
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .context("malformed HTTP response from ML sidecar (missing header terminator)")?;
    let head =
        std::str::from_utf8(&raw[..header_end]).context("non-UTF8 HTTP headers from ML sidecar")?;
    let mut lines = head.split("\r\n");
    let status_line = lines
        .next()
        .context("empty HTTP response from ML sidecar")?;
    let status: u16 = status_line
        .split_whitespace()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .with_context(|| format!("invalid HTTP status line `{status_line}`"))?;

    let mut is_chunked = false;
    let mut content_length: Option<usize> = None;
    for line in lines {
        if let Some((name, val)) = line.split_once(':') {
            let lname = name.trim().to_ascii_lowercase();
            let lval = val.trim().to_ascii_lowercase();
            if lname == "transfer-encoding" && lval.contains("chunked") {
                is_chunked = true;
            } else if lname == "content-length" {
                content_length = lval.parse::<usize>().ok();
            }
        }
    }

    let body_slice = &raw[header_end + 4..];
    let body = if is_chunked {
        decode_chunked(body_slice)?
    } else if let Some(len) = content_length {
        body_slice[..body_slice.len().min(len)].to_vec()
    } else {
        body_slice.to_vec()
    };
    Ok((status, body))
}

fn decode_chunked(mut data: &[u8]) -> Result<Vec<u8>> {
    let mut out = Vec::new();
    while let Some(pos) = data.windows(2).position(|w| w == b"\r\n") {
        let size_str = std::str::from_utf8(&data[..pos])?
            .split(';')
            .next()
            .unwrap_or("")
            .trim();
        let size = usize::from_str_radix(size_str, 16)
            .with_context(|| format!("invalid chunked size `{size_str}`"))?;
        data = &data[pos + 2..];
        if size == 0 {
            break;
        }
        if data.len() < size {
            bail!("truncated HTTP chunk from ML sidecar");
        }
        out.extend_from_slice(&data[..size]);
        data = &data[size..];
        if data.starts_with(b"\r\n") {
            data = &data[2..];
        }
    }
    Ok(out)
}

/// Probe `GET /health` on `ml_url` with a short timeout (never blocks Studio).
pub async fn probe_ml_health(ml_url: &str) -> MlSidecarStatus {
    match http_json_exchange(ml_url, "GET", "/health", None, Duration::from_millis(800)).await {
        Ok((200, body)) => match serde_json::from_slice::<SidecarHealthWire>(&body) {
            Ok(h) if h.status == "ok" => MlSidecarStatus {
                url: ml_url.to_owned(),
                connected: true,
                default_backend: h.backend,
                default_device: h.device,
                learned_available: h.learned_available,
                available_backends: if h.available_backends.is_empty() {
                    vec!["numpy".to_owned()]
                } else {
                    h.available_backends
                },
                error: None,
            },
            Ok(h) => MlSidecarStatus {
                url: ml_url.to_owned(),
                connected: false,
                default_backend: h.backend,
                default_device: h.device,
                learned_available: h.learned_available,
                available_backends: h.available_backends,
                error: Some(format!("unexpected sidecar health status `{}`", h.status)),
            },
            Err(err) => MlSidecarStatus {
                url: ml_url.to_owned(),
                connected: false,
                default_backend: None,
                default_device: None,
                learned_available: false,
                available_backends: Vec::new(),
                error: Some(format!("invalid /health JSON: {err}")),
            },
        },
        Ok((status, body)) => MlSidecarStatus {
            url: ml_url.to_owned(),
            connected: false,
            default_backend: None,
            default_device: None,
            learned_available: false,
            available_backends: Vec::new(),
            error: Some(format!(
                "HTTP {status}: {}",
                String::from_utf8_lossy(&body).trim()
            )),
        },
        Err(err) => MlSidecarStatus {
            url: ml_url.to_owned(),
            connected: false,
            default_backend: None,
            default_device: None,
            learned_available: false,
            available_backends: Vec::new(),
            error: Some(err.to_string()),
        },
    }
}

/// Forward raw grayscale image pixels and a semantic prompt to `POST /propose` on `ml_url`.
pub async fn request_ml_proposal(
    ml_url: &str,
    width: usize,
    height: usize,
    gray_bytes: &[u8],
    prompt: &TaskPrompt,
    backend: Option<&str>,
    device: Option<&str>,
) -> Result<PriorProposal> {
    let payload = serde_json::to_vec(&SidecarProposeWire {
        width,
        height,
        image_u8_b64: BASE64_STANDARD.encode(gray_bytes),
        prompt,
        backend,
        device,
    })?;

    // Cold model load (especially SAM 3) can take tens of seconds on first request.
    let (status, body) = http_json_exchange(
        ml_url,
        "POST",
        "/propose",
        Some(&payload),
        Duration::from_secs(120),
    )
    .await?;

    if status != 200 {
        if let Ok(detail) = serde_json::from_slice::<FastApiDetailWire>(&body) {
            bail!("ML sidecar returned HTTP {status}: {}", detail.detail);
        }
        bail!(
            "ML sidecar returned HTTP {status}: {}",
            String::from_utf8_lossy(&body).trim()
        );
    }
    let proposal: PriorProposal =
        serde_json::from_slice(&body).context("invalid PriorProposal JSON from ML sidecar")?;
    Ok(proposal)
}
