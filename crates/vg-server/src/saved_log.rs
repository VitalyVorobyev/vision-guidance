//! The saved run that the server was started with (`--log`): drawn in the cell that made it, or
//! shown without images and 3D scene when that cell is not here.

use std::sync::Arc;

use vg_core::{CellId, ExperimentLog};
use vg_eval::{ScenarioConfig, run_memory};
use vg_sim::Cell;

use crate::MAX_RUN_BYTES;
use crate::cells::StudioCell;
use crate::error::read_json;
use crate::state::{AppState, RunReports, build_cached_run, check_files_and_workpiece};
use crate::wire::LoggedRun;

/// Identifier of the saved run.
const RUN_ID: &str = "replay-0";

/// How the saved run is shown.
#[derive(Clone)]
pub(crate) enum SavedLog {
    /// Kept as a run like any other, under this id.
    Drawn(String),
    /// Its cell or its configuration is not to be had.
    LogOnly(Arc<LoggedRun>),
}

impl AppState {
    /// Open the Studio with a saved run instead of the default scenario. Returns why the run is
    /// shown without images and 3D scene, or `None` if it is drawn in its cell.
    ///
    /// Call it after the cell folder and the workpieces are set: the cell of the log is looked
    /// up here.
    pub fn open_log(&mut self, log: ExperimentLog) -> Option<String> {
        let cfg = read_json::<ScenarioConfig>(&log.config);
        let events = cfg.as_ref().map(ScenarioConfig::scheduled_events);
        let events = events.unwrap_or_default();
        let drawn = cfg
            .map_err(|e| format!("This version cannot read the configuration in the log: {e}."))
            .and_then(|cfg| self.cell_to_draw(&log, &cfg).map(|cell| (cell, cfg)))
            .and_then(|(cell, cfg)| {
                build_cached_run(
                    &cell.cell,
                    cfg,
                    log.clone(),
                    Vec::new(),
                    RunReports::default(),
                    Arc::clone(&self.workpieces),
                )
                .map_err(|e| format!("The scene of the log cannot be built: {e:#}."))
            });
        match drawn {
            Ok(run) => {
                let mut runs = self.runs.lock().expect("runs lock");
                runs.insert(RUN_ID.to_owned(), Arc::new(run), true);
                self.saved_log = Some(SavedLog::Drawn(RUN_ID.to_owned()));
                None
            }
            Err(no_scene) => {
                self.saved_log = Some(SavedLog::LogOnly(Arc::new(LoggedRun {
                    run_id: RUN_ID.to_owned(),
                    log,
                    events,
                    no_scene: no_scene.clone(),
                })));
                Some(no_scene)
            }
        }
    }

    /// The cell of the log, if the run can be drawn in it.
    fn cell_to_draw(
        &self,
        log: &ExperimentLog,
        cfg: &ScenarioConfig,
    ) -> Result<Arc<StudioCell>, String> {
        let cell = match &log.cell {
            Some(id) => self
                .cells
                .with_content_of(id)
                .ok_or_else(|| self.missing_cell(id))?,
            // From the time when there was only the built-in cell; `to_run_response` says so.
            None => Arc::clone(self.cells.built_in()),
        };
        let unfit = |why: String| format!("The configuration in the log cannot be drawn: {why}.");
        cfg.validate().map_err(|errors| unfit(errors.join("; ")))?;
        check_files_and_workpiece(self, cfg).map_err(|e| unfit(e.error))?;
        check_joints(&cell.cell, log)?;
        let memory = run_memory(&cell.cell, cfg).map_err(|e| unfit(format!("{e:#}")))?;
        if memory.rays > MAX_RUN_BYTES {
            return Err(unfit("its camera images are too large".to_owned()));
        }
        Ok(cell)
    }

    fn missing_cell(&self, made_in: &CellId) -> String {
        let CellId { name, content_hash } = made_in;
        let here = if self.cells.has_name(name) {
            "The cell of that name on this server has another content."
        } else {
            "This server has no such cell."
        };
        format!(
            "The run was made in the cell `{name}` (content {content_hash}). {here} To see the 3D \
             scene and the camera images, put the files of that cell into the cell folder and start \
             the server again."
        )
    }
}

/// A log edited by hand may have joint values that are not those of the robot.
fn check_joints(cell: &Cell, log: &ExperimentLog) -> Result<(), String> {
    let joints = cell.robot().dof();
    match log.steps.iter().find(|s| s.q.len() != joints) {
        None => Ok(()),
        Some(s) => Err(format!(
            "Step {} of the log has {} joint values, but the robot of the cell has {joints} joints.",
            s.step,
            s.q.len()
        )),
    }
}
