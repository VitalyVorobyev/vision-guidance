//! MEANDER MapMaker reports of cached runs.

use axum::Json;
use axum::extract::{Path, State};
use vg_studies::{MapMakerReport, build_mapmaker_report};

use crate::error::ApiError;
use crate::state::AppState;

pub(crate) async fn mapmaker_handler(
    State(state): State<AppState>,
    Path(run_id): Path<String>,
) -> Result<Json<MapMakerReport>, ApiError> {
    let cached = state
        .runs
        .lock()
        .expect("runs lock")
        .get(&run_id)
        .ok_or_else(|| ApiError::not_found(format!("unknown run_id `{run_id}`")))?;
    let report = build_mapmaker_report(&cached.log);
    Ok(Json(report))
}
