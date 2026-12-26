//! The files that a run reads besides its cell, and whether they are still those of a saved run.

use std::io::Read;

use anyhow::{Context, Result, ensure};
use vg_core::{ExperimentLog, FileContent, WorkpieceLibrary, content_hash};

use crate::golden::GoldenHashes;
use crate::install::resolve_prior_path;
use crate::scenarios::{ContentRef, ScenarioConfig};

/// Largest file that a run reads by the path in its configuration (bytes, 16 MiB).
pub const MAX_CONFIG_FILE_BYTES: u64 = 16 * 1024 * 1024;

/// Every file that a configuration names ([`ScenarioConfig::content_refs`]), read once when the
/// run begins. The run takes the text from here, so that its log cannot name another content.
///
/// A caller that needs a file after the run reads them itself, gives them to the run
/// ([`RunOptions::with_files`](crate::RunOptions::with_files)) and keeps them.
#[derive(Clone, Debug, Default)]
pub struct RunFiles {
    contents: Vec<FileContent>,
    /// Path in the configuration and text of the files that are no workpieces.
    texts: Vec<(String, String)>,
}

impl RunFiles {
    /// Read the files of `cfg`. Without `workpieces` there are only the built-in ones.
    ///
    /// # Errors
    /// A file or a workpiece cannot be read.
    pub fn of(cfg: &ScenarioConfig, workpieces: Option<&WorkpieceLibrary>) -> Result<Self> {
        Self::read(&cfg.content_refs(), workpieces)
    }

    /// The files of a run of `cfg`: those that its caller has read (`given`), or read now.
    pub(crate) fn for_run(
        cfg: &ScenarioConfig,
        given: Option<&Self>,
        workpieces: Option<&WorkpieceLibrary>,
    ) -> Result<Self> {
        let Some(given) = given else {
            return Self::of(cfg, workpieces);
        };
        let given_names = given.contents.iter().map(|f| f.name.as_str());
        ensure!(
            given_names.eq(cfg.content_refs().iter().map(ContentRef::name)),
            "the files given to the run are not those of its configuration"
        );
        Ok(given.clone())
    }

    pub(crate) fn read(
        refs: &[ContentRef<'_>],
        workpieces: Option<&WorkpieceLibrary>,
    ) -> Result<Self> {
        let mut files = Self::default();
        for r in refs {
            let hash = match r {
                ContentRef::Workpiece(_) => {
                    let builtin = WorkpieceLibrary::builtin_only();
                    content_hash_here(r, workpieces.unwrap_or(&builtin))?
                }
                ContentRef::File(path) => {
                    let text = read_text(path)?;
                    let hash = content_hash(text.as_bytes());
                    files.texts.push(((*path).to_owned(), text));
                    hash
                }
            };
            files.contents.push(FileContent {
                name: r.name().to_owned(),
                content_hash: hash,
            });
        }
        Ok(files)
    }

    /// The text of a file, by its path in the configuration.
    pub(crate) fn text(&self, path: &str) -> Result<&str> {
        let file = self.texts.iter().find(|(p, _)| p == path);
        file.map(|(_, text)| text.as_str())
            .with_context(|| format!("the run did not read the file `{path}` when it began"))
    }

    /// What the log says about the files.
    pub(crate) fn contents(&self) -> &[FileContent] {
        &self.contents
    }
}

const TOO_LARGE: &str = "it is larger than 16 MiB";

fn read_text(path: &str) -> Result<String> {
    let read = || {
        let file = resolve_prior_path(path);
        // Before it is opened: to open a named pipe waits for a writer.
        let about = std::fs::metadata(&file)?;
        ensure!(about.is_file(), "it is not a regular file");
        ensure!(about.len() <= MAX_CONFIG_FILE_BYTES, TOO_LARGE);
        let mut text = String::new();
        let mut limited = std::fs::File::open(&file)?.take(MAX_CONFIG_FILE_BYTES + 1);
        limited.read_to_string(&mut text)?;
        ensure!(text.len() as u64 <= MAX_CONFIG_FILE_BYTES, TOO_LARGE);
        Ok(text)
    };
    read().with_context(|| format!("cannot read the file `{path}`"))
}

/// [`content_hash`] of what `content` holds now, as a run would read it.
///
/// # Errors
/// The file or the workpiece cannot be read.
pub fn content_hash_here(
    content: &ContentRef<'_>,
    workpieces: &WorkpieceLibrary,
) -> Result<String> {
    match content {
        ContentRef::Workpiece(id) => workpieces
            .content_hash(id)?
            .with_context(|| format!("the workpiece `{id}` is built in and has no file")),
        ContentRef::File(path) => Ok(content_hash(read_text(path)?.as_bytes())),
    }
}

/// Why a file is not known to be the one of a saved run.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FileDoubt {
    /// It has another content now.
    Changed {
        /// Hash in the log.
        then: String,
        /// Hash of the file here.
        now: String,
    },
    /// The log does not say which content it had.
    NotInLog,
    /// It cannot be read here; the reason names it.
    Unreadable(String),
}

/// The files of `cfg`, the configuration of `log`, that are not known to be the same here.
/// `here` gives the hash of a file as it is now, for example [`content_hash_here`], or says why
/// there is none.
#[must_use]
pub fn doubtful_files<'a>(
    log: &ExperimentLog,
    cfg: &'a ScenarioConfig,
    here: impl Fn(&ContentRef<'a>) -> std::result::Result<String, String>,
) -> Vec<(ContentRef<'a>, FileDoubt)> {
    let doubt = |r: ContentRef<'a>| {
        let then = log.files.iter().find(|f| f.name == r.name());
        let doubt = match (then, here(&r)) {
            (_, Err(why)) => FileDoubt::Unreadable(why),
            (None, Ok(_)) => FileDoubt::NotInLog,
            (Some(then), Ok(now)) if then.content_hash == now => return None,
            (Some(then), Ok(now)) => FileDoubt::Changed {
                then: then.content_hash.clone(),
                now,
            },
        };
        Some((r, doubt))
    };
    cfg.content_refs().into_iter().filter_map(doubt).collect()
}

/// One sentence about a file that [`doubtful_files`] names.
#[must_use]
pub fn file_note(content: &ContentRef<'_>, doubt: &FileDoubt) -> String {
    let what = match content {
        ContentRef::Workpiece(id) => format!("the local workpiece `{id}`"),
        ContentRef::File(path) => format!("the file `{path}`"),
    };
    match doubt {
        FileDoubt::Changed { then, now } => format!(
            "The run used {what}, which has another content now ({now}, in the run {then}). A \
             repeat takes the content that is here now."
        ),
        FileDoubt::NotInLog => format!(
            "The run used {what}. The log does not say which content it had, and a repeat takes \
             the content that is here now."
        ),
        // The reason names the file.
        FileDoubt::Unreadable(why) => format!("The run cannot be repeated here: {why}."),
    }
}

/// What to know about the program that wrote a log before its run is repeated with the program
/// `here`: nothing if both were built from the same commit without other changes and run on the same
/// platform.
///
/// A program is named by its version and its commit, `0.1.0 (0123456789ab)`. A commit that ends in
/// `-dirty` had changes that no commit holds, and two such programs can differ under the same
/// name.
#[must_use]
pub fn program_note(log: &ExperimentLog, here: &str) -> Option<String> {
    let Some(then) = &log.program else {
        return Some(format!(
            "The log does not say which version of the program made this run. A repeat with this \
             version, {here}, can differ."
        ));
    };
    if then != here {
        return Some(format!(
            "This is a saved run of version {then}. A repeat with this version, {here}, can differ."
        ));
    }
    let platform = GoldenHashes::platform_key();
    let why = if !here.ends_with(')') {
        "The name does not say from which commit it was built"
    } else if here.ends_with("-dirty)") {
        "It was built with changes that are in no commit"
    } else {
        return match log.host_platform.as_deref() {
            Some(then) if then == platform => None,
            Some(then) => Some(format!(
                "This run was made by the same version of the program on another platform ({then}; \
                 this one is {platform}). A repeat can differ in the last digits."
            )),
            None => Some(format!(
                "This run was made by the same version of the program, but the log does not name \
                 its platform (this one is {platform}). A repeat can differ in the last digits."
            )),
        };
    };
    Some(format!(
        "This is a saved run of version {then}, and this program has the same name. {why}, so a \
         repeat can differ."
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{RunOptions, ScenarioId, run_scenario};

    /// A short run that reads a file, without the time that a whole one takes.
    fn log_of(id: ScenarioId) -> (ScenarioConfig, ExperimentLog) {
        let mut cfg = ScenarioConfig::preset(id);
        cfg.duration_s = 0.1;
        let log = run_scenario(&cfg).unwrap();
        (cfg, log)
    }

    #[test]
    fn a_log_has_the_content_of_the_files_that_its_run_read() {
        let library = WorkpieceLibrary::builtin_only();
        let here = |r: &ContentRef<'_>| content_hash_here(r, &library).map_err(|e| e.to_string());
        for id in [
            ScenarioId::E6PriorGuidedAcquisitionScaled,
            ScenarioId::G7ClutterLearned,
        ] {
            let (cfg, log) = log_of(id);
            let ContentRef::File(path) = cfg.content_refs()[0] else {
                panic!("{id:?} reads a file");
            };
            let bytes = std::fs::read(resolve_prior_path(path)).unwrap();
            let read = FileContent {
                name: path.to_owned(),
                content_hash: content_hash(&bytes),
            };
            assert_eq!(log.files, [read]);
            assert_eq!(doubtful_files(&log, &cfg, here), []);
        }
        let (_, log) = log_of(ScenarioId::E0PbvsConverge);
        assert_eq!(log.files, []);
        assert!(!serde_json::to_string(&log).unwrap().contains("\"files\""));
    }

    #[test]
    fn a_file_is_named_that_changed_or_is_missing_or_that_the_log_does_not_know() {
        let (cfg, mut log) = log_of(ScenarioId::E6PriorGuidedAcquisitionScaled);
        let refs = cfg.content_refs();
        let path = refs[0].name();
        let then = log.files[0].content_hash.clone();
        let doubt = |log: &ExperimentLog, here: &dyn Fn() -> Result<String, String>| {
            let doubts = doubtful_files(log, &cfg, |_| here());
            assert_eq!(doubts.len(), 1);
            assert_eq!(doubts[0].0, refs[0]);
            file_note(&doubts[0].0, &doubts[0].1)
        };
        let changed = doubt(&log, &|| Ok("0123456789abcdef".to_owned()));
        assert!(changed.contains(path) && changed.contains("another content now"));
        assert!(changed.contains(&format!("(0123456789abcdef, in the run {then})")));
        let library = WorkpieceLibrary::builtin_only();
        let gone = content_hash_here(&ContentRef::File("assets/none.json"), &library);
        let gone = format!("{:#}", gone.unwrap_err());
        let missing = doubt(&log, &|| Err(gone.clone()));
        assert!(
            missing.contains("cannot be repeated here: cannot read the file `assets/none.json`")
        );
        log.files.clear();
        let unknown = doubt(&log, &|| Ok(then.clone()));
        assert!(unknown.contains(path) && unknown.contains("does not say which content"));
    }

    /// The log of somebody else can name any path. A named pipe would block who opens it.
    #[test]
    fn only_a_regular_file_of_a_limited_size_is_read() {
        let dir = std::env::temp_dir().join(format!("vg-run-files-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let read = |name: &str| {
            let path = dir.join(name).to_str().unwrap().to_owned();
            let (tx, rx) = std::sync::mpsc::channel();
            std::thread::spawn(move || {
                let library = WorkpieceLibrary::builtin_only();
                let hash = content_hash_here(&ContentRef::File(&path), &library);
                tx.send(hash.map_err(|e| format!("{e:#}")))
            });
            rx.recv_timeout(std::time::Duration::from_secs(10))
                .expect("the reader does not wait for the file")
        };
        let large = std::fs::File::create(dir.join("large.json")).unwrap();
        large.set_len(16 * 1024 * 1024 + 1).unwrap();
        let error = read("large.json").unwrap_err();
        assert!(error.contains("larger than 16 MiB"), "{error}");
        large.set_len(16 * 1024 * 1024).unwrap();
        read("large.json").unwrap();
        #[cfg(unix)]
        {
            let pipe = dir.join("pipe.json");
            let made = std::process::Command::new("mkfifo").arg(&pipe).status();
            assert!(made.unwrap().success());
            let error = read("pipe.json").unwrap_err();
            assert!(error.contains("not a regular file"), "{error}");
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// The outline that is drawn after the run is that of the content that the log names.
    #[test]
    fn a_file_replaced_during_a_run_does_not_reach_what_is_drawn_after_it() {
        let cell = vg_sim::Cell::built_in();
        let mut cfg = ScenarioConfig::preset(ScenarioId::E6PriorGuidedAcquisitionScaled);
        cfg.duration_s = 0.1;
        let source = resolve_prior_path(cfg.content_refs()[0].name());
        let copy = std::env::temp_dir().join(format!("vg-replaced-{}.json", std::process::id()));
        std::fs::copy(source, &copy).unwrap();
        cfg.planar_mut().unwrap().external_prior_mode = crate::ExternalPriorMode::FrozenJsonPrior {
            path: copy.to_str().unwrap().to_owned(),
        };
        let files = RunFiles::of(&cfg, None).unwrap();
        let draw = |files| crate::extract_external_overlay_for_run(cell, &cfg, files).unwrap();
        let before = draw(&files);
        std::fs::remove_file(&copy).unwrap();
        let opts = RunOptions::default().with_files(&files);
        let log = crate::run_scenario_with(cell, &cfg, opts).unwrap();
        assert_eq!(log.files, files.contents());
        assert_eq!(
            serde_json::to_value(draw(&files)).unwrap(),
            serde_json::to_value(before).unwrap()
        );
        let other = ScenarioConfig::preset(ScenarioId::E0PbvsConverge);
        let opts = RunOptions::default().with_files(&files);
        assert!(crate::run_scenario_with(cell, &other, opts).is_err());
    }

    #[test]
    fn a_missing_file_ends_the_run_before_it_begins() {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E6PriorGuidedAcquisitionScaled);
        cfg.planar_mut().unwrap().external_prior_mode = crate::ExternalPriorMode::FrozenJsonPrior {
            path: "assets/priors/none.json".to_owned(),
        };
        let error = run_scenario(&cfg).unwrap_err().to_string();
        assert_eq!(error, "cannot read the file `assets/priors/none.json`");
    }

    #[test]
    fn only_the_same_clean_commit_is_the_same_program() {
        let (_, mut log) = log_of(ScenarioId::E0PbvsConverge);
        let clean = "0.1.0 (0123456789ab)";
        assert!(program_note(&log, clean).unwrap().contains("does not say"));
        let mut note = |then: &str, here: &str| {
            log.program = Some(then.to_owned());
            program_note(&log, here)
        };
        assert_eq!(note(clean, clean), None);
        let other = note(clean, "0.1.0 (ba9876543210)").unwrap();
        assert!(
            other.contains("saved run of version 0.1.0 (0123456789ab)"),
            "{other}"
        );
        assert!(
            other.contains("this version, 0.1.0 (ba9876543210), can differ"),
            "{other}"
        );
        for unsure in ["0.1.0 (0123456789ab-dirty)", "0.1.0"] {
            assert!(note(unsure, unsure).unwrap().contains("can differ"));
            assert!(note(unsure, clean).is_some());
            assert!(note(clean, unsure).is_some());
        }

        log.program = Some(clean.to_owned());
        log.host_platform = Some("riscv64-linux".to_owned());
        let platform = program_note(&log, clean).unwrap();
        assert!(platform.contains("(riscv64-linux; this one is "));
        assert!(platform.contains("in the last digits"));
        log.host_platform = None;
        let unknown = program_note(&log, clean).unwrap();
        assert!(unknown.contains("does not name its platform") && !unknown.contains("another"));
    }
}
