//! Request guards: who may call the API, which files a configuration may name, and how much
//! work the server takes on at once.
//!
//! The Studio is a local tool without accounts. It must still not answer a page the user happens
//! to have open: a foreign page can send requests to `127.0.0.1`, and with DNS rebinding it can
//! make them look same-origin. So the API checks the `Host` and `Origin` of every request and
//! sends no CORS headers.

use std::path::{Component, Path};
use std::sync::Arc;

use axum::extract::{Request, State};
use axum::http::{HeaderMap, StatusCode, Uri, header};
use axum::middleware::Next;
use axum::response::{IntoResponse, Response};
use tokio::sync::Semaphore;
use vg_eval::object_scene::ProposalSource;
use vg_eval::{ExternalPriorMode, ScenarioConfig, resolve_prior_path};

use crate::error::ApiError;

/// Host names a request may be addressed to and come from, whatever the port.
pub(crate) const LOOPBACK_HOSTS: [&str; 3] = ["localhost", "127.0.0.1", "[::1]"];

/// Largest prior or proposal file a configuration may name.
pub const MAX_CONFIG_FILE_BYTES: u64 = 16 * 1024 * 1024;

/// Simulations that run at the same time (live runs have their own limit).
pub const MAX_CONCURRENT_JOBS: usize = 2;

/// Simulations admitted at the same time, running or waiting. More are refused with 429.
pub const MAX_ADMITTED_JOBS: usize = 8;

/// `host` of `host[:port]`, keeping the brackets of an IPv6 address.
fn host_name(authority: &str) -> &str {
    if authority.starts_with('[') {
        return authority
            .find(']')
            .map_or(authority, |end| &authority[..=end]);
    }
    authority.split(':').next().unwrap_or(authority)
}

/// Why a request may not use the API, or `None`.
fn refusal(headers: &HeaderMap, uri: &Uri, allowed: &[String]) -> Option<&'static str> {
    let is_allowed = |authority: &str| {
        let name = host_name(authority);
        allowed.iter().any(|a| a.eq_ignore_ascii_case(name))
    };
    let host = match headers.get(header::HOST) {
        Some(v) => Some(v.to_str().unwrap_or_default()),
        None => uri.authority().map(axum::http::uri::Authority::as_str),
    };
    if host.is_some_and(|h| !is_allowed(h)) {
        return Some("this server does not answer to that host name (see `--allow-host`)");
    }
    if let Some(origin) = headers.get(header::ORIGIN) {
        let from = origin.to_str().ok().and_then(|o| {
            o.strip_prefix("http://")
                .or_else(|| o.strip_prefix("https://"))
        });
        if !from.is_some_and(is_allowed) {
            return Some("requests from other origins are refused");
        }
    }
    if headers
        .get("sec-fetch-site")
        .is_some_and(|v| v.as_bytes() == b"cross-site")
    {
        return Some("cross-site requests are refused");
    }
    None
}

/// Middleware: answer only requests addressed to, and coming from, an allowed host.
pub(crate) async fn same_origin(
    State(allowed): State<Arc<Vec<String>>>,
    req: Request,
    next: Next,
) -> Response {
    match refusal(req.headers(), req.uri(), &allowed) {
        Some(why) => ApiError {
            status: StatusCode::FORBIDDEN,
            error: why.to_owned(),
            validation_errors: None,
        }
        .into_response(),
        None => next.run(req).await,
    }
}

/// Files named by `cfg` must be JSON files under this checkout's `assets/` (or `assets/` in
/// the working directory), of at most [`MAX_CONFIG_FILE_BYTES`]. The command line, which the
/// user types, has no such limit.
pub(crate) fn check_config_files(cfg: &ScenarioConfig) -> Result<(), ApiError> {
    if let ExternalPriorMode::FrozenJsonPrior { path } = &cfg.external_prior_mode {
        check_asset_file(path)?;
    }
    if let Some(ProposalSource::Frozen { path, .. }) = cfg
        .object_follow
        .as_ref()
        .and_then(|of| of.scene.as_ref())
        .map(|scene| &scene.proposals)
    {
        check_asset_file(path)?;
    }
    Ok(())
}

fn check_asset_file(path: &str) -> Result<(), ApiError> {
    let refuse = |why: &str| Err(ApiError::bad_request(format!("file `{path}`: {why}")));
    let mut parts = Path::new(path).components();
    let under_assets = parts.next() == Some(Component::Normal("assets".as_ref()))
        && parts.all(|c| matches!(c, Component::Normal(_)));
    if !under_assets || !path.ends_with(".json") {
        return refuse("only relative paths to JSON files under `assets/` are accepted");
    }
    let Ok(file) = resolve_prior_path(path).canonicalize() else {
        return refuse("no such file");
    };
    // The checks above are on the text; this one follows symbolic links.
    let roots = [
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets"),
        Path::new("assets").to_path_buf(),
    ];
    let inside = roots
        .iter()
        .filter_map(|r| r.canonicalize().ok())
        .any(|r| file.starts_with(r));
    if !inside {
        return refuse("no such file");
    }
    match file.metadata() {
        Ok(m) if m.is_file() && m.len() <= MAX_CONFIG_FILE_BYTES => Ok(()),
        Ok(m) if m.is_file() => refuse("too large"),
        _ => refuse("no such file"),
    }
}

/// Admission of CPU-bound jobs: a few run, a few wait, the rest are refused.
#[derive(Clone)]
pub(crate) struct JobGate {
    running: Arc<Semaphore>,
    admitted: Arc<Semaphore>,
}

impl JobGate {
    pub(crate) fn new() -> Self {
        Self {
            running: Arc::new(Semaphore::new(MAX_CONCURRENT_JOBS)),
            admitted: Arc::new(Semaphore::new(MAX_ADMITTED_JOBS)),
        }
    }

    /// Run `job` on a blocking thread once a place is free. The place is held until the job
    /// itself ends, also when the client has gone away.
    pub(crate) async fn run<T, F>(&self, job: F) -> Result<T, ApiError>
    where
        T: Send + 'static,
        F: FnOnce() -> Result<T, ApiError> + Send + 'static,
    {
        let admitted = Arc::clone(&self.admitted)
            .try_acquire_owned()
            .map_err(|_| ApiError {
                status: StatusCode::TOO_MANY_REQUESTS,
                error: format!("{MAX_ADMITTED_JOBS} simulations are already running or waiting"),
                validation_errors: None,
            })?;
        let running = Arc::clone(&self.running)
            .acquire_owned()
            .await
            .map_err(ApiError::internal)?;
        tokio::task::spawn_blocking(move || {
            let _places = (admitted, running);
            job()
        })
        .await
        .map_err(ApiError::internal)?
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn check(pairs: &[(&'static str, &'static str)]) -> bool {
        let mut h = HeaderMap::new();
        for (k, v) in pairs {
            h.insert(*k, v.parse().unwrap());
        }
        let allowed: Vec<String> = LOOPBACK_HOSTS.iter().map(|s| (*s).to_owned()).collect();
        refusal(&h, &Uri::from_static("/api/health"), &allowed).is_none()
    }

    #[test]
    fn only_loopback_hosts_and_origins_pass() {
        assert!(check(&[]));
        assert!(check(&[("host", "127.0.0.1:8787")]));
        assert!(check(&[("host", "[::1]:8787")]));
        // The Vite dev server proxies from its own port.
        assert!(check(&[
            ("host", "127.0.0.1:8787"),
            ("origin", "http://localhost:5174")
        ]));
        assert!(!check(&[("host", "rebound.example:8787")]));
        assert!(!check(&[("host", "127.0.0.1.example")]));
        assert!(!check(&[("origin", "https://example.org")]));
        assert!(!check(&[("origin", "http://localhost.example.org")]));
        assert!(!check(&[("origin", "null")]));
        assert!(!check(&[("sec-fetch-site", "cross-site")]));
        assert!(check(&[("sec-fetch-site", "same-origin")]));
    }

    #[test]
    fn a_configuration_may_only_name_json_files_under_assets() {
        for bad in [
            "/etc/hosts",
            "/etc/secret.json",
            "../../secret.json",
            "assets/../Cargo.json",
            "assets/robots/ur5e/robot.yaml",
            "assets/no_such_file.json",
            "docs/x.json",
            "",
        ] {
            assert!(check_asset_file(bad).is_err(), "{bad}");
        }
        assert!(check_asset_file("assets/priors/learned/l4_variant_tier_c/manifest.json").is_ok());
    }

    #[tokio::test]
    async fn a_full_job_gate_refuses_and_frees_its_places() {
        let gate = JobGate::new();
        let (release, wait) = std::sync::mpsc::channel::<()>();
        let wait = Arc::new(std::sync::Mutex::new(wait));
        let jobs: Vec<_> = (0..MAX_ADMITTED_JOBS)
            .map(|_| {
                let (g, w) = (gate.clone(), Arc::clone(&wait));
                tokio::spawn(async move {
                    g.run(move || {
                        w.lock().unwrap().recv().unwrap();
                        Ok(())
                    })
                    .await
                    .is_ok()
                })
            })
            .collect();
        while gate.admitted.available_permits() > 0 {
            tokio::task::yield_now().await;
        }
        let refused = gate.run(|| Ok(())).await;
        assert_eq!(
            refused.map_err(|e| e.status),
            Err(StatusCode::TOO_MANY_REQUESTS)
        );
        for _ in 0..MAX_ADMITTED_JOBS {
            release.send(()).unwrap();
        }
        for j in jobs {
            assert!(j.await.unwrap());
        }
        assert!(gate.run(|| Ok(())).await.is_ok());
    }
}
