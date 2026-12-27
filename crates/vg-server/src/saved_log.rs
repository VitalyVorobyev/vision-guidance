//! The saved run that the server was started with (`--log`): drawn in the cell that made it, or
//! shown without images and 3D scene when that cell is not here.

use std::fs::File;
use std::io::Read;
use std::path::Path;
use std::sync::Arc;

use anyhow::{Context, Result as AnyResult, bail};
use vg_core::{CellId, ExperimentLog};
use vg_eval::{
    ConfigError, ContentRef, ExternalPriorMode, FileDoubt, LoggedConfig, MAX_RUN_STEPS, ReadConfig,
    RunFiles, ScenarioConfig, StatedCell, UPSTREAM_PINS, UnknownFields, doubtful_files, file_note,
    program_note, run_memory, unknown_fields,
};
use vg_program::PROGRAM;
use vg_sim::Cell;

use crate::cells::StudioCell;
use crate::changes::{NOT_COMPARED, changes, depends_on_cell};
use crate::error::read_json;
use crate::guard::checked_hash;
use crate::scene::read_differently;
use crate::state::{
    AppState, RunReports, build_cached_run, check_config, check_files_and_workpiece, check_seed,
};
use crate::wire::LoggedRun;
use crate::{MAX_RUN_BYTES, MAX_SEED};

/// Identifier of the saved run.
const RUN_ID: &str = "replay-0";

/// Largest file that [`read_log`] opens: 64 KiB for each of [`MAX_RUN_STEPS`] steps, 1.97 GB.
///
/// The longest possible run with a static camera at 200 images per second, the largest logs of
/// all scenarios, needs at most about 1.6 GB: measured were 5.3 kB per step and up to 240 kB for
/// the marks of one image. A run whose tracker keeps more candidates than any
/// scenario asks for (a `detect_refine_top` of 9 or more) can write a log over this limit.
pub const MAX_LOG_BYTES: u64 = 64 * 1024 * MAX_RUN_STEPS as u64;

/// Read the log of a run from a file.
///
/// # Errors
/// Returns an error if the file cannot be read, is larger than [`MAX_LOG_BYTES`] (it is then not
/// read), is not the log of a run, or has more than [`MAX_RUN_STEPS`] steps.
pub fn read_log(path: &Path) -> AnyResult<ExperimentLog> {
    let file = File::open(path)?;
    let mut bytes = file.metadata()?.len();
    let mut text = String::new();
    if bytes <= MAX_LOG_BYTES {
        // What is no regular file has no length, and a file can grow.
        bytes = file.take(MAX_LOG_BYTES + 1).read_to_string(&mut text)? as u64;
    }
    if bytes > MAX_LOG_BYTES {
        bail!(
            "the file is larger than {:.2} GB, the most that the log of a run can need",
            MAX_LOG_BYTES as f64 / 1e9
        );
    }
    let log = ExperimentLog::from_json(&text).context("this is not the log of a run")?;
    if log.steps.len() > MAX_RUN_STEPS {
        bail!(
            "the log has {} steps, but a run has at most {MAX_RUN_STEPS}",
            log.steps.len()
        );
    }
    Ok(log)
}

/// How the saved run is shown.
#[derive(Clone)]
pub(crate) enum SavedLog {
    /// Kept as a run like any other, under this id.
    Drawn {
        run_id: String,
        no_repeat: Vec<String>,
        program_note: Option<String>,
        scene_note: Option<String>,
    },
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
        let read = read_json::<LoggedConfig>(&log.config).map(|LoggedConfig(read)| read);
        let description = read.as_ref().ok().map(|read| read.config.describe());
        let config = read.as_ref().ok();
        let config = config.and_then(|read| read_differently(&log, &read.config));
        let left_out = read.as_ref().map(ReadConfig::notes).unwrap_or_default();
        let cfg = read.as_ref().map(|read| &read.config);
        let events = cfg.map(ScenarioConfig::scheduled_events);
        let notes = cfg.map(ScenarioConfig::notes).unwrap_or_default();
        let stated = read
            .as_ref()
            .ok()
            .and_then(|read| read.stated_cell.as_ref());
        let made_in = log.cell.as_ref();
        let made_in = made_in.and_then(|id| self.cells.with_content_of(id));
        let made_in = made_in.and_then(|cell| with_stated(cell, stated).ok());
        let cell = made_in.as_ref().map(|c| &c.cell);
        let changes = cfg.map(|cfg| changes(cell, cfg));
        let changes = changes.unwrap_or_default();
        let not_compared = cell.is_none() && cfg.is_ok_and(depends_on_cell);
        let events = events.unwrap_or_default();
        let seed_refused = cfg.ok().and_then(|cfg| {
            let refused = check_seed("seed", cfg.seed).err()?;
            Some(refusal(cfg, &refused.error))
        });
        let known = cfg.ok().map(|cfg| {
            let files = doubtful_files(&log, cfg, |r| checked_hash(&self.workpieces, r));
            // A run with such a file is not drawn, and `no_scene` may give the same reason.
            let unreadable = files.iter().filter_map(|(file, doubt)| match doubt {
                FileDoubt::Unreadable(why) => Some((why.clone(), file_note(file, doubt))),
                _ => None,
            });
            let unreadable: Vec<_> = unreadable.collect();
            (
                no_repeat(&log, cfg, &files),
                scene_note(cfg, &files),
                unreadable,
            )
        });
        let (mut no_repeat, scene_note, unreadable) = known.unwrap_or_default();
        let way_to_run = stated.and_then(StatedCell::way_to_run);
        no_repeat.extend(
            way_to_run
                .zip(cfg.ok())
                .map(|(why, cfg)| refusal(cfg, &why)),
        );
        let program_note = program_note(&log, PROGRAM);
        let drawn = read
            .map_err(|e| format!("This version cannot read the configuration in the log: {e}."))
            .and_then(|read| Ok((self.cell_to_draw(&log, &read)?, read)))
            .and_then(|(cell, read)| {
                let cfg = &read.config;
                let refused = check_config(self, &cell.cell, cfg).err();
                let refused = refused.map(|e| refusal(cfg, &e.error));
                let files = RunFiles::of(cfg, Some(&self.workpieces))
                    .map_err(|e| format!("The scene of the log cannot be built: {e:#}."))?;
                let run = build_cached_run(
                    &cell.cell,
                    read,
                    log.clone(),
                    &files,
                    Vec::new(),
                    RunReports::default(),
                    Arc::clone(&self.workpieces),
                )
                .map_err(|e| format!("The scene of the log cannot be built: {e:#}."))?;
                Ok((run, refused))
            });
        match drawn {
            Ok((run, refused)) => {
                no_repeat.extend(refused);
                let mut runs = self.runs.lock().expect("runs lock");
                runs.insert(RUN_ID.to_owned(), Arc::new(run), true);
                self.saved_log = Some(SavedLog::Drawn {
                    run_id: RUN_ID.to_owned(),
                    no_repeat,
                    program_note,
                    scene_note,
                });
                None
            }
            Err(no_scene) => {
                let unsaid = unreadable.iter().filter(|(why, _)| !no_scene.contains(why));
                no_repeat.extend(unsaid.map(|(_, note)| note.clone()));
                no_repeat.extend(seed_refused);
                no_repeat.extend(not_compared.then(|| NOT_COMPARED.to_owned()));
                self.saved_log = Some(SavedLog::LogOnly(Arc::new(LoggedRun {
                    run_id: RUN_ID.to_owned(),
                    log,
                    events,
                    description,
                    config,
                    changes: changes.texts,
                    changes_total: changes.total,
                    left_out,
                    notes,
                    no_scene: no_scene.clone(),
                    no_repeat,
                    program_note,
                })));
                Some(no_scene)
            }
        }
    }

    /// The cell of the log, if the run can be drawn in it.
    fn cell_to_draw(
        &self,
        log: &ExperimentLog,
        read: &ReadConfig,
    ) -> Result<Arc<StudioCell>, String> {
        let cfg = &read.config;
        let cell = match &log.cell {
            Some(id) => self
                .cells
                .with_content_of(id)
                .ok_or_else(|| self.missing_cell(id))?,
            // From the time when there was only the bench; `to_run_response` says so.
            None => Arc::clone(self.cells.bench()),
        };
        let unfit = |why: String| format!("The configuration in the log cannot be drawn: {why}.");
        let cell = with_stated(cell, read.stated_cell.as_ref()).map_err(unfit)?;
        cfg.validate_to_draw()
            .map_err(|errors| unfit(ConfigError::join(&errors)))?;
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

/// `cell` with what the configuration of an older log stated about it.
fn with_stated(
    cell: Arc<StudioCell>,
    stated: Option<&StatedCell>,
) -> Result<Arc<StudioCell>, String> {
    let Some(stated) = stated else {
        return Ok(cell);
    };
    let cell = stated.in_cell(&cell.cell).map_err(|e| e.to_string())?;
    Ok(StudioCell::new(cell))
}

fn refusal(cfg: &ScenarioConfig, why: &str) -> String {
    let seed = match cfg.seed {
        ..=MAX_SEED => String::new(),
        // The page has it rounded.
        seed => format!(", which has the seed {seed}"),
    };
    format!("The server refuses to repeat this run{seed}: {why}.")
}

/// Why a run with the configuration of the log can differ from the saved one, except for the files
/// that cannot be read.
fn no_repeat(
    log: &ExperimentLog,
    cfg: &ScenarioConfig,
    files: &[(ContentRef<'_>, FileDoubt)],
) -> Vec<String> {
    let mut reasons = Vec::new();
    if log.cell.is_none() {
        reasons.push(
            "The log does not name its cell. The next run is made in the chosen cell, and its \
             values can differ."
                .to_owned(),
        );
    }
    if log.seed != cfg.seed {
        reasons.push(format!(
            "The log names the seed {}, but its configuration has the seed {}, which the next run \
             takes.",
            log.seed, cfg.seed
        ));
    }
    let other = files.iter();
    let other = other.filter(|(_, doubt)| !matches!(doubt, FileDoubt::Unreadable(_)));
    reasons.extend(other.map(|(file, doubt)| file_note(file, doubt)));
    if log.upstream_pins != UPSTREAM_PINS {
        reasons.push(format!(
            "The run was made with other versions of the libraries it computes with ({}) than \
             this server has ({UPSTREAM_PINS}).",
            log.upstream_pins
        ));
    }
    let ignored = cfg.ignored_settings();
    if !ignored.is_empty() {
        reasons.push(refusal(cfg, &ConfigError::join(&ignored)));
    }
    let UnknownFields {
        fields,
        more,
        unchecked,
    } = unknown_fields(&log.config);
    if !fields.is_empty() {
        let names: Vec<_> = fields.iter().map(|f| format!("`{}`", f.name)).collect();
        let more = if more { " and more" } else { "" };
        // It refuses such a seed too.
        let editor = if check_seed("seed", cfg.seed).is_ok() {
            ". The Editor can open it without them"
        } else {
            ""
        };
        let why = format!(
            "this version does not know these fields in the configuration of the log: {}{more}{editor}",
            names.join(", ")
        );
        reasons.push(refusal(cfg, &why));
    }
    reasons.extend(unchecked.map(|why| refusal(cfg, &why)));
    reasons
}

/// What the 3D view and the images of a saved run can show wrongly. Frozen proposals are drawn from
/// the log.
fn scene_note(cfg: &ScenarioConfig, files: &[(ContentRef<'_>, FileDoubt)]) -> Option<String> {
    let note = |file: &ContentRef<'_>, doubt: &FileDoubt| {
        let shown = match file {
            ContentRef::Workpiece(id) => {
                format!("The 3D view and the camera images show the local workpiece `{id}`")
            }
            // The path in the 3D view is that of the log.
            ContentRef::File(path) => {
                let ExternalPriorMode::FrozenJsonPrior { path: prior } =
                    &cfg.planar()?.external_prior_mode
                else {
                    return None;
                };
                if prior != path {
                    return None;
                }
                format!("The image of the external camera shows the outline from the file `{path}`")
            }
        };
        let then = match doubt {
            FileDoubt::Changed { .. } => "The run had another content.",
            FileDoubt::NotInLog => "The log does not say which content the run had.",
            FileDoubt::Unreadable(_) => return None,
        };
        Some(format!(
            "{shown} with the content that this server has now. {then}"
        ))
    };
    let notes: Vec<_> = files.iter().filter_map(|(f, d)| note(f, d)).collect();
    (!notes.is_empty()).then(|| notes.join(" "))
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
