//! Axum HTTP/JSON server and static SPA host for the Vision Guidance Studio workbench.
//!
//! | Module | Holds |
//! |---|---|
//! | `wire` | request and response types (the JSON wire shape) |
//! | `error` | [`ApiError`] |
//! | `cells` | the built-in cell and the checked cells of the cell folder |
//! | `guard` | host and origin check, file and job limits |
//! | `state` | [`AppState`], the run store and the per-run frame cache |
//! | `saved_log` | the saved run that the server was started with |
//! | `scene` | cell, rig, link-frame and workpiece geometry for the Studio; run responses |
//! | `render` | per-step frame images (captured or re-rendered), PNG encoding |
//! | `routes::*` | handlers: `runs`, `live` (SSE live runs), `pose_reach`, `compare_sweep`, `learned`, `l4`, `mapmaker`, `workpieces`, `cells` (list, robot, meshes, textures) |

pub mod ml_bridge;

mod cells;
mod changes;
mod error;
mod glb;
mod guard;
mod render;
mod routes;
mod saved_log;
mod scene;
mod state;
mod wire;

use std::path::PathBuf;

use axum::Router;
use axum::routing::{delete, get, post};
use tower_http::compression::CompressionLayer;
use tower_http::services::{ServeDir, ServeFile};
use tower_http::trace::TraceLayer;

pub use cells::MAX_LISTED_CELLS;
pub use error::ApiError;
pub use guard::{MAX_ADMITTED_JOBS, MAX_CONCURRENT_JOBS};
pub use saved_log::{MAX_LOG_BYTES, read_log};
pub use state::AppState;
pub use vg_eval::MAX_CONFIG_FILE_BYTES;
pub use wire::{
    CellInfo, CellList, CellQuery, CellState, CellWire, CompareRequest, CompareResponse,
    ConfigPayloadRequest, DrawnRun, EstimatorMode, FrameQuery, FrameResponse, FrameSource,
    LINK_POSE_STRIDE, LightWire, LinkFrames, LoggedRun, OutlineWire, PartWire, PedestalWire,
    PoseReachCompareRequest, PoseReachCompareResponse, PoseReachCompareRow,
    PoseReachMonteCarloRequest, PreviewSceneResponse, RobotInfo, RobotVisualInfo, RunRequest,
    RunResponse, SavedRun, ScenarioEntry, ScenarioSettings, StereoFrameQuery, StereoFrameResponse,
    StereoRigWire, SurfaceMeshWire, SweepRequest, TableWire, WorkpieceWire,
};

use routes::{
    cells::{
        built_in_robot_handler, cell_texture_handler, cells_handler, robot_asset_handler,
        robot_info_handler,
    },
    compare_sweep::{compare_handler, sweep_handler},
    l4::{l4_catalog_handler, l4_image_handler, l4_run_guidance_handler, l4_scene_handler},
    learned::{
        learned_propose_handler, learned_run_guidance_handler, learned_scene_handler,
        learned_studies_handler, ml_status_handler,
    },
    live::{cancel_live_handler, live_events_handler, start_live_handler},
    mapmaker::mapmaker_handler,
    pose_reach::{pose_reach_compare_handler, pose_reach_monte_carlo_handler},
    runs::{
        frame_handler, health, preview_scene_handler, read_config_handler, run_config_handler,
        run_handler, run_response_handler, saved_run_handler, scenario_config_handler,
        scenario_schema_handler, scenarios, stereo_frame_handler,
    },
    workpieces::{workpiece_asset_handler, workpieces_handler},
};

/// Command that provisions the (uncommitted) link meshes, relative to the repository root.
pub const ROBOT_MESH_SETUP_COMMAND: &str = "scripts/fetch-robot-meshes.sh";

/// Maximum number of evictable runs kept in memory (a preloaded replay run is not counted).
pub const MAX_CACHED_RUNS: usize = 8;

/// Memory for the runs kept (bytes). The least recently used ones go first; the last one stays
/// even if it is larger. A run in the built-in cell takes at most about 0.3 GB, once all its
/// images have been looked at.
pub const MAX_CACHED_RUN_BYTES: usize = 2 * 1024 * 1024 * 1024;

/// Largest [`vg_eval::RunMemory`] of a run that is started (bytes). A default run of part
/// following in a cell with a wrist camera of 1920 x 1200 pixels needs 3.4 GB.
///
/// The worst case of all places together is about 22 GB: [`MAX_CONCURRENT_JOBS`] runs and two
/// live runs of this size, a kept run of this size (the last one stays, whatever
/// [`MAX_CACHED_RUN_BYTES`] says), and the rays of two previews with the largest cameras that a
/// cell can have (1.2 GB each). To this come the working memory and the logs, which the bound
/// leaves out.
pub const MAX_RUN_BYTES: u64 = 4 * 1024 * 1024 * 1024;

/// Largest seed that a request may have: 2^53 - 1. The page keeps numbers as `f64`, so it would
/// show a larger seed rounded, and run with the rounded one.
pub const MAX_SEED: u64 = (1 << 53) - 1;

/// Largest number of Monte Carlo trials per law variant on a tier A pose-reach scenario.
pub const MAX_MC_TRIALS_TIER_A: usize = 500;

/// Largest number of Monte Carlo trials per law variant on a tier B pose-reach scenario
/// (every run renders and processes ~125 images).
pub const MAX_MC_TRIALS_TIER_B: usize = 60;

/// Largest number of delays in one `POST /api/sweep`.
pub const MAX_SWEEP_DELAYS: usize = 20;

/// Largest delay of a sweep point (ms).
pub const MAX_SWEEP_DELAY_MS: f64 = 2000.0;

/// Build the Axum [`Router`] with optional static SPA directory hosting.
pub fn build_router(state: AppState, static_dir: Option<PathBuf>) -> Router {
    let allowed_hosts = std::sync::Arc::clone(&state.allowed_hosts);
    let api = Router::new()
        .route("/api/health", get(health))
        .route("/api/ml/status", get(ml_status_handler))
        .route("/api/learned/studies", get(learned_studies_handler))
        .route(
            "/api/learned/studies/{study}/scenes/{scene_id}",
            get(learned_scene_handler),
        )
        .route("/api/learned/propose", post(learned_propose_handler))
        .route(
            "/api/learned/run-guidance",
            post(learned_run_guidance_handler),
        )
        .route("/api/learned/l4/catalog", get(l4_catalog_handler))
        .route("/api/learned/l4/scenes/{scene_id}", get(l4_scene_handler))
        .route("/api/learned/l4/images/{filename}", get(l4_image_handler))
        .route(
            "/api/learned/l4/run-guidance",
            post(l4_run_guidance_handler),
        )
        .route("/api/scenarios", get(scenarios))
        .route("/api/scenario-schema", get(scenario_schema_handler))
        .route("/api/scenarios/{slug}/config", get(scenario_config_handler))
        .route("/api/run", post(run_handler))
        .route("/api/run-config", post(run_config_handler))
        .route("/api/live", post(start_live_handler))
        .route("/api/live/{live_id}", delete(cancel_live_handler))
        .route("/api/live/{live_id}/events", get(live_events_handler))
        .route("/api/saved-run", get(saved_run_handler))
        .route("/api/runs/{run_id}", get(run_response_handler))
        .route("/api/read-config", post(read_config_handler))
        .route("/api/preview-scene", post(preview_scene_handler))
        .route("/api/compare", post(compare_handler))
        .route("/api/sweep", post(sweep_handler))
        .route("/api/pose-reach/compare", post(pose_reach_compare_handler))
        .route(
            "/api/pose-reach/monte-carlo",
            post(pose_reach_monte_carlo_handler),
        )
        .route("/api/runs/{run_id}/frame/{step_index}", get(frame_handler))
        .route(
            "/api/runs/{run_id}/stereo-frame/{step_index}",
            get(stereo_frame_handler),
        )
        .route("/api/runs/{run_id}/mapmaker", get(mapmaker_handler))
        .route("/api/cells", get(cells_handler))
        .route("/api/robot", get(built_in_robot_handler))
        .route(
            "/api/cells/{name}/{content_hash}/robot",
            get(robot_info_handler),
        )
        .route(
            "/api/cells/{name}/{content_hash}/robot/assets/{*path}",
            get(robot_asset_handler),
        )
        .route(
            "/api/cells/{name}/{content_hash}/textures/{file}",
            get(cell_texture_handler),
        )
        .route("/api/workpieces", get(workpieces_handler))
        .route(
            "/api/workpieces/{asset}/{file}",
            get(workpiece_asset_handler),
        )
        .with_state(state)
        .layer(CompressionLayer::new())
        .layer(axum::middleware::from_fn_with_state(
            std::sync::Arc::clone(&allowed_hosts),
            guard::same_origin,
        ))
        .layer(TraceLayer::new_for_http());

    let app = if let Some(dir) = static_dir {
        let index = dir.join("index.html");
        let page = Router::new()
            .fallback_service(ServeDir::new(dir).not_found_service(ServeFile::new(index)))
            .layer(axum::middleware::from_fn_with_state(
                allowed_hosts,
                guard::known_host,
            ));
        api.fallback_service(page)
    } else {
        api
    };
    app.layer(axum::middleware::map_response(
        guard::content_security_policy,
    ))
}
