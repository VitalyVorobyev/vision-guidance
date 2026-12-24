//! Request guards: who may call the API, which files a configuration may name, and how much
//! work the server takes on at once.
//!
//! The Studio is a local tool without accounts. It must still not answer a page the user happens
//! to have open: a foreign page can send requests to `127.0.0.1`, and with DNS rebinding it can
//! make them look same-origin. So the API checks the `Host` and `Origin` of every request and
//! sends no CORS headers. The web page checks the `Host` only: a link on another site may open it.
//! What the page itself may load is stated in [`CONTENT_SECURITY_POLICY`].

use std::path::{Component, Path};
use std::sync::Arc;

use axum::extract::{Request, State};
use axum::http::{HeaderMap, HeaderValue, StatusCode, Uri, header};
use axum::middleware::Next;
use axum::response::{IntoResponse, Response};
use tokio::sync::Semaphore;
use vg_core::{LOCAL_WORKPIECES_DIR_ENV, WorkpieceLibrary};
use vg_eval::{
    CancelFlag, ContentRef, InstallRoot, MAX_CONFIG_FILE_BYTES, ScenarioConfig, content_hash_here,
    install_root,
};

use crate::error::ApiError;

/// What the web page may load: only what this server sends. The page draws files that a user may
/// have got from somebody else, so this holds even if a check of such a file misses something.
///
/// Beyond the server's own files:
/// - `data:` images are the camera images, which come inside the JSON answers;
/// - `blob:` addresses are made by the page. The 3D view reads the textures inside a mesh through
///   one, with `fetch` or, in some browsers, as an image;
/// - inline styles are written by the dialogs, which stop the page from scrolling.
const CONTENT_SECURITY_POLICY: &str = "default-src 'none'; script-src 'self'; \
     style-src 'self' 'unsafe-inline'; font-src 'self'; img-src 'self' data: blob:; \
     connect-src 'self' blob:; base-uri 'none'; form-action 'none'; frame-ancestors 'none'";

/// Host names a request may be addressed to and come from, whatever the port.
pub(crate) const LOOPBACK_HOSTS: [&str; 3] = ["localhost", "127.0.0.1", "[::1]"];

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

/// Whether `authority` (`host[:port]`) names an allowed host.
fn is_allowed(authority: &str, allowed: &[String]) -> bool {
    let name = host_name(authority);
    allowed.iter().any(|a| a.eq_ignore_ascii_case(name))
}

/// Why a request is addressed to the wrong host, or `None`.
fn host_refusal(headers: &HeaderMap, uri: &Uri, allowed: &[String]) -> Option<&'static str> {
    let host = match headers.get(header::HOST) {
        Some(v) => Some(v.to_str().unwrap_or_default()),
        None => uri.authority().map(axum::http::uri::Authority::as_str),
    };
    host.is_some_and(|h| !is_allowed(h, allowed))
        .then_some("this server does not answer to that host name (see `--allow-host`)")
}

/// Why a request may not use the API, or `None`.
fn refusal(headers: &HeaderMap, uri: &Uri, allowed: &[String]) -> Option<&'static str> {
    if let Some(why) = host_refusal(headers, uri, allowed) {
        return Some(why);
    }
    if let Some(origin) = headers.get(header::ORIGIN) {
        let from = origin.to_str().ok().and_then(|o| {
            o.strip_prefix("http://")
                .or_else(|| o.strip_prefix("https://"))
        });
        if !from.is_some_and(|o| is_allowed(o, allowed)) {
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
        Some(why) => forbidden(why),
        None => next.run(req).await,
    }
}

/// Middleware for the web page and its files: answer only requests addressed to an allowed host.
pub(crate) async fn known_host(
    State(allowed): State<Arc<Vec<String>>>,
    req: Request,
    next: Next,
) -> Response {
    match host_refusal(req.headers(), req.uri(), &allowed) {
        Some(why) => forbidden(why),
        None => next.run(req).await,
    }
}

/// Middleware: every answer carries the policy, because a browser can open any of them as a page.
pub(crate) async fn content_security_policy(mut response: Response) -> Response {
    response.headers_mut().insert(
        header::CONTENT_SECURITY_POLICY,
        HeaderValue::from_static(CONTENT_SECURITY_POLICY),
    );
    response
}

fn forbidden(why: &str) -> Response {
    ApiError {
        status: StatusCode::FORBIDDEN,
        error: why.to_owned(),
        validation_errors: None,
    }
    .into_response()
}

/// The local workpieces that `cfg` names must be in `workpieces`. Its files must be JSON files
/// under the `assets/` of the unpacked release or, in a development build, of the source checkout
/// (or `assets/` in the working directory), of at most [`MAX_CONFIG_FILE_BYTES`]. The command
/// line, which the user types, has no such limit.
pub(crate) fn check_content(
    workpieces: &WorkpieceLibrary,
    cfg: &ScenarioConfig,
) -> Result<(), ApiError> {
    let refs = cfg.content_refs();
    refs.iter().try_for_each(|r| check_file(workpieces, r))
}

/// The part of [`check_content`] for one workpiece or file.
fn check_file(workpieces: &WorkpieceLibrary, content: &ContentRef<'_>) -> Result<(), ApiError> {
    match content {
        ContentRef::Workpiece(id) => match workpieces.model(id) {
            Ok(_) => Ok(()),
            Err(e) => Err(ApiError::bad_request(e.to_string())),
        },
        ContentRef::File(path) => {
            check_asset_file(install_root(), path)?;
            let file = install_root().resolve(path);
            let private = workpieces.local_dir();
            if private.is_some_and(|dir| is_inside(&file, dir)) {
                let why = format!(
                    "it is in the folder of the local workpieces, which this server was started \
                     with (`--workpiece-dir` or `{LOCAL_WORKPIECES_DIR_ENV}`), and no file there \
                     is read by a path. Start the server with a folder that holds only workpieces"
                );
                return Err(refused_file(path, &why));
            }
            Ok(())
        }
    }
}

/// Hash of a workpiece or file that a run may use. Another one is not read.
pub(crate) fn checked_hash(
    workpieces: &WorkpieceLibrary,
    content: &ContentRef<'_>,
) -> Result<String, String> {
    check_file(workpieces, content).map_err(|e| e.error)?;
    content_hash_here(content, workpieces).map_err(|e| e.to_string())
}

/// Folder under `assets/` for local workpieces that are in no repository and in no release.
const PRIVATE_WORKPIECES: &str = "privatepieces";

const NOT_BY_PATH: &str =
    "a local workpiece is named by its slug, and its files are not read by a path";

fn refused_file(path: &str, why: &str) -> ApiError {
    ApiError::bad_request(format!("file `{path}`: {why}"))
}

/// Whether both exist and `file` is in `dir`, with symbolic links followed.
fn is_inside(file: &Path, dir: &Path) -> bool {
    match (file.canonicalize(), dir.canonicalize()) {
        (Ok(file), Ok(dir)) => file.starts_with(dir),
        _ => false,
    }
}

fn check_asset_file(root: &InstallRoot, path: &str) -> Result<(), ApiError> {
    let refuse = |why: &str| Err(refused_file(path, why));
    let mut parts = Path::new(path).components();
    let under_assets = parts.next() == Some(Component::Normal("assets".as_ref()))
        && parts.all(|c| matches!(c, Component::Normal(_)));
    if !under_assets || !path.ends_with(".json") {
        return refuse("only relative paths to JSON files under `assets/` are accepted");
    }
    let Ok(file) = root.resolve(path).canonicalize() else {
        return refuse("no such file");
    };
    // The checks above are on the text; this one follows symbolic links.
    let roots = [
        root.path().join("assets"),
        Path::new("assets").to_path_buf(),
    ];
    let inside = roots
        .iter()
        .filter_map(|r| r.canonicalize().ok())
        .any(|r| file.starts_with(r));
    if !inside {
        return refuse("no such file");
    }
    if roots
        .iter()
        .any(|r| is_inside(&file, &r.join(PRIVATE_WORKPIECES)))
    {
        return refuse(NOT_BY_PATH);
    }
    match file.metadata() {
        Ok(m) if m.is_file() && m.len() <= MAX_CONFIG_FILE_BYTES => Ok(()),
        Ok(m) if m.is_file() => refuse("too large"),
        _ => refuse("no such file"),
    }
}

/// Sets the flag when it is dropped.
struct CancelOnDrop(CancelFlag);

impl Drop for CancelOnDrop {
    fn drop(&mut self) {
        self.0.cancel();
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
    /// itself ends. When the client goes away, the server drops this future, and that sets the
    /// flag that `job` got: a job that takes long must stop on it. A run looks at it between two
    /// steps, so its place is free after its set-up or its current step. With the static camera
    /// that can take some seconds.
    pub(crate) async fn run<T, F>(&self, job: F) -> Result<T, ApiError>
    where
        T: Send + 'static,
        F: FnOnce(&CancelFlag) -> Result<T, ApiError> + Send + 'static,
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
        let cancel = CancelFlag::default();
        let _guard = CancelOnDrop(cancel.clone());
        tokio::task::spawn_blocking(move || {
            let _places = (admitted, running);
            job(&cancel)
        })
        .await
        .map_err(ApiError::internal)?
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CHECKOUT_FILE: &str = "assets/priors/learned/l4_variant_tier_c/manifest.json";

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
            assert!(check_asset_file(install_root(), bad).is_err(), "{bad}");
        }
        assert!(check_asset_file(install_root(), CHECKOUT_FILE).is_ok());
    }

    /// A private part has no licence to be read by its path: neither a run nor its hash.
    #[test]
    fn the_folder_of_the_private_workpieces_is_not_read_by_a_path() {
        let dir = std::env::temp_dir().join(format!("vg-guard-private-{}", std::process::id()));
        for (name, text) in [
            ("assets/vision-guidance-release.json", "{}"),
            ("assets/privatepieces/part/model.json", "{}"),
            ("assets/private/own.json", "{}"),
            ("vg-server", ""),
        ] {
            let file = dir.join(name);
            std::fs::create_dir_all(file.parent().unwrap()).unwrap();
            std::fs::write(file, text).unwrap();
        }
        let root = InstallRoot::of_executable(Some(&dir.join("vg-server")));
        assert!(check_asset_file(&root, "assets/private/own.json").is_ok());
        let mut bad = vec![
            "assets/privatepieces/part/model.json",
            "assets/PrivatePieces/part/model.json",
        ];
        #[cfg(unix)]
        {
            std::os::unix::fs::symlink("privatepieces/part", dir.join("assets/link")).unwrap();
            bad.push("assets/link/model.json");
        }
        for path in bad {
            assert!(check_asset_file(&root, path).is_err(), "{path}");
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// The folder of `--workpiece-dir` can lie anywhere under `assets/`.
    #[test]
    fn the_folder_of_the_local_workpieces_is_not_read_by_a_path() {
        let folder = |path: &str| {
            WorkpieceLibrary::with_local_dir(install_root().path().join("assets").join(path))
        };
        let file = ContentRef::File(CHECKOUT_FILE);
        assert!(check_file(&WorkpieceLibrary::builtin_only(), &file).is_ok());
        assert!(check_file(&folder("robots"), &file).is_ok());
        for around in ["", "priors/learned", "priors/learned/l4_variant_tier_c"] {
            let library = folder(around);
            let error = check_file(&library, &file).unwrap_err().error;
            assert!(error.contains("started with (`--workpiece-dir`"), "{error}");
            assert_eq!(checked_hash(&library, &file).unwrap_err(), error);
        }
    }

    /// The assets of a package replace those of the checkout, and nothing outside them is read.
    #[test]
    fn in_a_package_only_its_own_assets_are_read() {
        let top = std::env::temp_dir().join(format!("vg-guard-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&top);
        let dir = top.join("package");
        std::fs::create_dir_all(dir.join("assets")).unwrap();
        for name in [
            "assets/vision-guidance-release.json",
            "assets/own.json",
            "outside.json",
            "vg-server",
        ] {
            std::fs::write(dir.join(name), "{}").unwrap();
        }
        std::fs::write(top.join("secret.json"), "{}").unwrap();
        let root = InstallRoot::of_executable(Some(&dir.join("vg-server")));
        assert!(matches!(root, InstallRoot::Package(_)));

        assert!(check_asset_file(&root, "assets/own.json").is_ok());
        let absolute = top.join("secret.json").display().to_string();
        for bad in [
            "outside.json",
            "assets/../outside.json",
            "assets/../../secret.json",
            absolute.as_str(),
            CHECKOUT_FILE,
        ] {
            assert!(check_asset_file(&root, bad).is_err(), "{bad}");
        }
        #[cfg(unix)]
        {
            use std::os::unix::fs::symlink;
            symlink(top.join("secret.json"), dir.join("assets/file_link.json")).unwrap();
            symlink(&top, dir.join("assets/dir_link")).unwrap();
            // Under the assets of the checkout, which a package does not add to its own.
            let checkout = install_root().path().join(CHECKOUT_FILE);
            symlink(checkout, dir.join("assets/checkout_link.json")).unwrap();
            symlink(
                dir.join("assets/own.json"),
                dir.join("assets/inner_link.json"),
            )
            .unwrap();
            for bad in [
                "assets/file_link.json",
                "assets/dir_link/secret.json",
                "assets/checkout_link.json",
            ] {
                assert!(check_asset_file(&root, bad).is_err(), "{bad}");
            }
            assert!(check_asset_file(&root, "assets/inner_link.json").is_ok());
        }
        std::fs::remove_dir_all(&top).unwrap();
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
                    g.run(move |_| {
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
        let refused = gate.run(|_| Ok(())).await;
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
        assert!(gate.run(|_| Ok(())).await.is_ok());
    }

    #[tokio::test]
    async fn a_job_whose_client_is_gone_gets_the_cancel_flag() {
        let gate = JobGate::new();
        let (started, on_start) = tokio::sync::oneshot::channel();
        let request = gate.run(move |cancel| {
            started.send(cancel.clone()).unwrap();
            while !cancel.is_cancelled() {
                std::thread::yield_now();
            }
            Ok(())
        });
        let cancel = tokio::select! {
            flag = on_start => flag.unwrap(),
            _ = request => unreachable!("the job waits for the flag"),
        };
        assert!(cancel.is_cancelled(), "the request was dropped");
        while gate.running.available_permits() < MAX_CONCURRENT_JOBS {
            tokio::task::yield_now().await;
        }
    }
}
