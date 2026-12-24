//! The saved run that the server was started with (`--log`): drawn in the cell that made it, or
//! shown without images and 3D scene when that cell is not here.

use std::fs::File;
use std::io::Read;
use std::path::Path;
use std::sync::Arc;

use anyhow::{Context, Result as AnyResult, bail};
use serde::Deserialize;
use serde_json::{Value, json};
use vg_core::{CellId, ExperimentLog};
use vg_eval::{
    ConfigError, ContentRef, ExternalPriorMode, FileDoubt, MAX_RUN_STEPS, RunFiles, ScenarioConfig,
    UPSTREAM_PINS, doubtful_files, file_note, program_note, run_memory,
};
use vg_program::PROGRAM;
use vg_sim::Cell;

use crate::cells::StudioCell;
use crate::changes::{NOT_COMPARED, changes, depends_on_cell};
use crate::error::read_json;
use crate::guard::checked_hash;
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

/// Most fields that are named as unknown.
const MAX_NAMED_FIELDS: usize = 20;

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
        let cfg = read_json::<ScenarioConfig>(&log.config);
        let events = cfg.as_ref().map(ScenarioConfig::scheduled_events);
        let made_in = log.cell.as_ref();
        let made_in = made_in.and_then(|id| self.cells.with_content_of(id));
        let cell = made_in.as_ref().map(|c| &c.cell);
        let changes = cfg.as_ref().map(|cfg| changes(cell, cfg));
        let changes = changes.unwrap_or_default();
        let not_compared = cell.is_none() && cfg.as_ref().is_ok_and(depends_on_cell);
        let events = events.unwrap_or_default();
        let seed_refused = cfg.as_ref().ok().and_then(|cfg| {
            let refused = check_seed("seed", cfg.seed).err()?;
            Some(refusal(cfg, &refused.error))
        });
        let known = cfg.as_ref().ok().map(|cfg| {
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
        let program_note = program_note(&log, PROGRAM);
        let drawn = cfg
            .map_err(|e| format!("This version cannot read the configuration in the log: {e}."))
            .and_then(|cfg| self.cell_to_draw(&log, &cfg).map(|cell| (cell, cfg)))
            .and_then(|(cell, cfg)| {
                let refused = check_config(self, &cell.cell, &cfg).err();
                let refused = refused.map(|e| refusal(&cfg, &e.error));
                let files = RunFiles::of(&cfg, Some(&self.workpieces))
                    .map_err(|e| format!("The scene of the log cannot be built: {e:#}."))?;
                let run = build_cached_run(
                    &cell.cell,
                    cfg,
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
                    changes,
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
    let unknown = unknown_fields(&log.config);
    if !unknown.is_empty() {
        let more = if unknown.len() == MAX_NAMED_FIELDS {
            " and perhaps more"
        } else {
            ""
        };
        reasons.push(format!(
            "This version does not know these fields in the configuration of the log, and the next \
             run is made without them: `{}`{more}.",
            unknown.join("`, `")
        ));
    }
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
                let ExternalPriorMode::FrozenJsonPrior { path: prior } = &cfg.external_prior_mode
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

/// The fields of a readable `config` that have no meaning in this version, by their paths, at
/// most [`MAX_NAMED_FIELDS`].
///
/// Such a field can be told from the others without a list of names: the configuration can be
/// read whatever its value is. No known field takes both an empty object and `true`.
fn unknown_fields(config: &Value) -> Vec<String> {
    fn readable(config: &Value) -> bool {
        ScenarioConfig::deserialize(config).is_ok()
    }
    fn look_into(config: &mut Value, at: &str, name: &str, found: &mut Vec<String>) {
        let inner: Vec<(String, String, bool)> = match config.pointer(at) {
            Some(Value::Object(fields)) => fields
                .keys()
                .map(|key| {
                    let escaped = key.replace('~', "~0").replace('/', "~1");
                    let dot = if name.is_empty() { "" } else { "." };
                    (format!("{at}/{escaped}"), format!("{name}{dot}{key}"), true)
                })
                .collect(),
            Some(Value::Array(items)) => (0..items.len())
                .filter(|&i| items[i].is_object() || items[i].is_array())
                .map(|i| (format!("{at}/{i}"), format!("{name}[{i}]"), false))
                .collect(),
            _ => return,
        };
        for (at, name, is_field) in inner {
            if found.len() == MAX_NAMED_FIELDS {
                return;
            }
            let unknown = is_field && {
                let value = config.pointer(&at).cloned().unwrap_or_default();
                let any_value = [json!({}), json!(true)].into_iter().all(|other| {
                    if let Some(field) = config.pointer_mut(&at) {
                        *field = other;
                    }
                    readable(config)
                });
                if let Some(field) = config.pointer_mut(&at) {
                    *field = value;
                }
                any_value
            };
            if unknown {
                found.push(name);
            } else {
                look_into(config, &at, &name, found);
            }
        }
    }
    let mut found = Vec::new();
    if readable(config) {
        look_into(&mut config.clone(), "", "", &mut found);
    }
    found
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
