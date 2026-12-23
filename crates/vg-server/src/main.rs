//! Local Axum HTTP/JSON server entrypoint for Vision Guidance Studio.

use std::fs;
use std::net::SocketAddr;
use std::path::PathBuf;

use anyhow::{Context, Result};
use clap::Parser;
use tracing::{info, warn};
use vg_core::{ExperimentLog, WorkpieceLibrary};
use vg_eval::install_root;
use vg_server::{AppState, build_router};
use vg_sim::CellFolder;

#[derive(Parser)]
#[command(
    name = "vg-server",
    version,
    about = "HTTP/JSON backend for Vision Guidance Studio"
)]
struct Args {
    /// Listen host.
    #[arg(long, default_value = "127.0.0.1")]
    host: String,
    /// Host name or address (no port) this server also answers to, besides `localhost`,
    /// `127.0.0.1`, `[::1]` and `--host`. Needed for access from another machine. Repeatable.
    #[arg(long)]
    allow_host: Vec<String>,
    /// Listen port.
    #[arg(long, default_value_t = 8787)]
    port: u16,
    /// Directory of the built web page, e.g. `web/dist` (default: `web/` of an unpacked
    /// release; a development build serves no page without this option).
    #[arg(long)]
    static_dir: Option<PathBuf>,
    /// Folder with cell files in `cells/*.json` and the robots they name, laid out like `assets`
    /// (default: the `assets` of the release or the checkout). The Studio offers these cells
    /// next to the built-in one. No file outside the folder is read for them. Whoever can open
    /// the page can read parts of what lies in the folder, so give it nothing else: not a home
    /// folder.
    #[arg(long)]
    cell_dir: Option<PathBuf>,
    /// Directory holding `<robot id>/meshes/*.glb` of the built-in cell's robot (default:
    /// `assets/robots` of the release or the checkout; in a checkout,
    /// `scripts/fetch-robot-meshes.sh` fills it).
    #[arg(long)]
    robot_assets_dir: Option<PathBuf>,
    /// Local, uncommitted workpiece directory holding `<slug>/model.json` (and optionally
    /// `<slug>/<slug>.glb`), offered next to the built-ins (default:
    /// `$VG_LOCAL_WORKPIECES_DIR`, else built-ins only).
    #[arg(long)]
    workpiece_dir: Option<PathBuf>,
    /// Directory holding committed frozen learned-prior studies (default: `assets/priors/learned`).
    #[arg(long)]
    learned_priors_dir: Option<PathBuf>,
    /// Directory holding L4 Tier C variant-transfer dataset (default: `assets/datasets/l4_variant_tier_c`).
    #[arg(long)]
    l4_dataset_dir: Option<PathBuf>,
    /// Directory holding frozen L4 correspondence priors (default: `assets/priors/learned/l4_variant_tier_c`).
    #[arg(long)]
    l4_priors_dir: Option<PathBuf>,
    /// Optional local `vg-ml-server` HTTP URL for live learned proposals in Vision Lab
    /// (defaults to `VG_ML_URL` env var or `http://127.0.0.1:8765`).
    #[arg(long)]
    ml_url: Option<String>,
    /// Saved run (ExperimentLog JSON) that the Studio opens with, in the cell that made it. That
    /// cell has to be the built-in one or in the cell folder; without it only the log is shown.
    #[arg(long)]
    log: Option<PathBuf>,
}

#[tokio::main]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| "vg_server=info,tower_http=info".into()),
        )
        .init();

    let args = Args::parse();
    install_root().check()?;
    let mut state = AppState::new();
    if let Some(url) = args.ml_url {
        state = state.with_ml_url(url);
    }
    if let Some(dir) = args.cell_dir {
        let folder = CellFolder::open(&dir)
            .with_context(|| format!("--cell-dir {} is not a folder to read", dir.display()))?;
        state = state.with_cell_folder(folder);
    }
    if let Some(dir) = args.robot_assets_dir {
        state = state.with_robot_assets_dir(dir);
    }
    let workpieces = WorkpieceLibrary::from_dir_or_env(args.workpiece_dir);
    if workpieces.local_dir().is_some() {
        info!("local workpiece directory enabled");
    }
    state = state.with_workpieces(workpieces);
    if let Some(dir) = args.learned_priors_dir {
        state = state.with_learned_priors_dir(dir);
    }
    if let Some(dir) = args.l4_dataset_dir {
        state = state.with_l4_dataset_dir(dir);
    }
    if let Some(dir) = args.l4_priors_dir {
        state = state.with_l4_priors_dir(dir);
    }
    if let Some(log_path) = args.log {
        let path = log_path.display();
        let raw = fs::read_to_string(&log_path)
            .with_context(|| format!("--log {path} cannot be read"))?;
        let log = ExperimentLog::from_json(&raw)
            .with_context(|| format!("--log {path} is not the log of a run"))?;
        info!("the Studio opens with the run of {path}");
        if let Some(why) = state.open_log(log) {
            warn!("only the log of this run is shown. {why}");
        }
    }

    let addr: SocketAddr = format!("{}:{}", args.host, args.port).parse()?;
    if addr.ip().is_unspecified() && args.allow_host.is_empty() {
        warn!(
            "listening on all interfaces, but only loopback names are answered; add --allow-host"
        );
    }
    if !addr.ip().is_unspecified() {
        state = state.with_allowed_host(args.host);
    }
    for host in args.allow_host {
        state = state.with_allowed_host(host);
    }
    let static_dir = args.static_dir.or_else(|| install_root().web_dir());
    let app = build_router(state, static_dir);
    let listener = tokio::net::TcpListener::bind(addr).await?;
    info!("vg-server listening on http://{addr}");
    axum::serve(listener, app).await?;
    Ok(())
}
