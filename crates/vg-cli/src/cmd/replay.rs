//! `vg-cli replay`: summarize a saved ExperimentLog and say what a repeat of its run would change.

use std::fs;
use std::path::PathBuf;

use anyhow::{Result, anyhow};
use clap::Args;
use serde::Deserialize;
use vg_core::{ExperimentLog, WorkpieceLibrary};
use vg_eval::{
    LoggedConfig, StatedCell, content_hash_here, doubtful_files, file_note, program_note,
};
use vg_program::PROGRAM;

use crate::print::{in_one_line, print_summary};

#[derive(Args, Debug)]
pub struct ReplayArgs {
    /// Path to ExperimentLog JSON.
    pub log: PathBuf,
    /// Local workpiece directory to compare the workpieces of the run with (default:
    /// `$VG_LOCAL_WORKPIECES_DIR`, else built-ins only).
    #[arg(long)]
    pub workpiece_dir: Option<PathBuf>,
}

pub fn run(args: ReplayArgs) -> Result<()> {
    // The error quotes a word of the log that it does not know.
    let parsed = ExperimentLog::from_json(&fs::read_to_string(&args.log)?)
        .map_err(|e| anyhow!(in_one_line(&e.to_string())))?;
    print_summary(&parsed);
    for note in repeat_notes(
        &parsed,
        &WorkpieceLibrary::from_dir_or_env(args.workpiece_dir),
    ) {
        println!("  note: {note}");
    }
    Ok(())
}

/// What makes a repeat of the run differ, as far as the log and the files here tell.
fn repeat_notes(log: &ExperimentLog, workpieces: &WorkpieceLibrary) -> Vec<String> {
    let mut notes = Vec::new();
    // The log of a dataset has no scenario configuration, and its files are not in the log.
    if let Ok(LoggedConfig(read)) = LoggedConfig::deserialize(&log.config) {
        let here = |r: &_| content_hash_here(r, workpieces).map_err(|e| format!("{e:#}"));
        let doubts = doubtful_files(log, &read.config, here);
        // The names of files and versions come from the log.
        let of_files = doubts.iter().map(|(file, doubt)| file_note(file, doubt));
        notes.extend(of_files.map(|note| in_one_line(&note)));
        notes.extend(read.notes().iter().map(|note| in_one_line(note)));
        // It has lines to copy, and of the log only numbers.
        notes.extend(read.stated_cell.as_ref().and_then(StatedCell::way_to_run));
    }
    notes.extend(program_note(log, PROGRAM).map(|note| in_one_line(&note)));
    notes
}

#[cfg(test)]
#[path = "../../../vg-eval/tests/older_form/mod.rs"]
mod older_form;

#[cfg(test)]
mod tests {
    use vg_eval::{ScenarioConfig, ScenarioId, run_scenario};

    use super::*;

    #[test]
    fn replay_names_a_file_that_differs_and_another_program() {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E6PriorGuidedAcquisitionScaled);
        cfg.duration_s = 0.1;
        let mut log = run_scenario(&cfg).unwrap();
        let workpieces = WorkpieceLibrary::builtin_only();
        log.program = Some("0.0.1 (0123456789ab)".to_owned());
        let notes = repeat_notes(&log, &workpieces);
        assert_eq!(notes.len(), 1, "{notes:?}");
        assert!(notes[0].contains("version 0.0.1 (0123456789ab)"));

        log.files[0].content_hash = "0123456789abcdef".to_owned();
        let notes = repeat_notes(&log, &workpieces);
        assert_eq!(notes.len(), 2, "{notes:?}");
        assert!(notes[0].contains(&log.files[0].name) && notes[0].contains("another content"));

        // From a version without tasks, and with a setting that the run never read.
        log.config = older_form::without_task(&cfg);
        let config = log.config.as_object_mut().unwrap();
        config.insert("seam_kind".to_owned(), "lap_joint_seam".into());
        let notes = repeat_notes(&log, &workpieces);
        assert_eq!(notes.len(), 3, "{notes:?}");
        assert!(notes[1].starts_with("seam_kind is left out"), "{notes:?}");

        // With a static camera of its own, for which there has to be a cell.
        let mut cfg = ScenarioConfig::preset(ScenarioId::G8StaticMeasure);
        cfg.duration_s = 0.1;
        let mut log = run_scenario(&cfg).unwrap();
        log.program = Some("0.0.1 (0123456789ab)".to_owned());
        log.config = older_form::with_cell_in_task(&cfg);
        assert_eq!(repeat_notes(&log, &workpieces).len(), 1);
        log.config["task"]["static_camera"]["range_m"] = 0.8.into();
        let notes = repeat_notes(&log, &workpieces);
        assert_eq!(notes.len(), 2, "{notes:?}");
        assert!(
            notes[0].contains("range_m") && notes[0].contains("--cell"),
            "{notes:?}"
        );
    }
}
