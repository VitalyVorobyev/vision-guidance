//! Golden log hashes: a bit-exact fingerprint of every preset's seeded run.
//!
//! Hashed per preset: the canonical `ExperimentLog` JSON with host wall-clock fields zeroed and
//! the echoed inputs `config` and `cell` and the `upstream_pins` string removed and a fixed schema
//! version (a schema or version change is not a result change; `tests/upstream_pins.rs` checks the
//! pins), plus the pose-reach report or the laser diagnostics. Floating-point results can differ between platforms (system
//! `libm`), so [`GoldenHashes`] stores them per platform key (`<arch>-<os>`).
//!
//! `vg-cli regress` hashes the runs it measures anyway; `tests/golden_logs.rs` hashes the
//! presets on their own.

use std::collections::BTreeMap;
use std::path::Path;

use anyhow::{Context, Result};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use vg_core::{ExperimentLog, fnv1a64};
use vg_sim::Cell;

use crate::frame_sink::RunOptions;
use crate::laser_runner::{E5RunDiagnostics, run_laser_scenario_with};
use crate::object_follow::{ObjectFollowOutcome, run_object_follow_with};
use crate::pose_reach::{PoseReachOutcome, run_pose_reach_with};
use crate::runner::{RunnerKind, run_scenario_with, runner_kind};
use crate::scenarios::ScenarioConfig;

const WALL_KEYS: [&str; 3] = ["wall_step_ms", "total_wall_time_ms", "wall_time_ms"];
/// Per-stage timing keys: removed (not zeroed) so hashes of logs without them are unchanged.
const TIMING_KEYS: [&str; 3] = ["stage_wall_ms", "stage_wall_p50_ms", "stage_wall_p95_ms"];

/// The full output of one scenario run, whichever runner it used.
#[derive(Clone, Debug)]
pub enum ScenarioRun {
    /// Pose-reach run.
    PoseReach(Box<PoseReachOutcome>),
    /// Object-follow run (wrist or static camera).
    ObjectFollow(Box<ObjectFollowOutcome>),
    /// Laser seam run.
    Laser(Box<E5RunDiagnostics>),
    /// Analytical or image run, whose only output is the log.
    Log(Box<ExperimentLog>),
}

impl ScenarioRun {
    /// Run `cfg` in `cell` with the runner it selects.
    ///
    /// # Errors
    /// Returns an error if the scenario cannot run (as opposed to failing its gate).
    pub fn run(cell: &Cell, cfg: &ScenarioConfig) -> Result<Self> {
        let opts = RunOptions::default();
        Ok(match runner_kind(cfg) {
            RunnerKind::PoseReach => {
                Self::PoseReach(Box::new(run_pose_reach_with(cell, cfg, opts)?))
            }
            RunnerKind::ObjectFollow => {
                Self::ObjectFollow(Box::new(run_object_follow_with(cell, cfg, opts)?))
            }
            RunnerKind::Laser => Self::Laser(Box::new(run_laser_scenario_with(cell, cfg, opts)?)),
            RunnerKind::Image | RunnerKind::Analytical => {
                Self::Log(Box::new(run_scenario_with(cell, cfg, opts)?))
            }
        })
    }

    /// The experiment log of the run.
    #[must_use]
    pub fn log(&self) -> &ExperimentLog {
        match self {
            Self::PoseReach(out) => &out.log,
            Self::ObjectFollow(out) => &out.log,
            Self::Laser(out) => &out.log,
            Self::Log(log) => log,
        }
    }

    /// Golden hash of the run, 16 hexadecimal digits.
    ///
    /// # Errors
    /// Returns an error if the output does not serialise.
    pub fn golden_hash(&self) -> Result<String> {
        let text = match self {
            Self::PoseReach(out) => {
                format!("{}|{}", canonical(&out.log)?, canonical(&out.report)?)
            }
            Self::Laser(d) => format!(
                "{}|{}|{}|{}|{:016x}",
                canonical(&d.log)?,
                d.normal_flip_count,
                d.total_grazing_rejected,
                d.total_spatter_rejected,
                d.surface_pos_3d_rms_mm.to_bits()
            ),
            Self::ObjectFollow(out) => canonical(&out.log)?,
            Self::Log(log) => canonical(log)?,
        };
        Ok(format!("{:016x}", fnv1a64(text.as_bytes())))
    }
}

fn scrub(v: &mut Value) {
    match v {
        Value::Object(map) => {
            map.retain(|k, _| !TIMING_KEYS.contains(&k.as_str()));
            for (k, child) in map.iter_mut() {
                if WALL_KEYS.contains(&k.as_str()) {
                    *child = Value::from(0.0);
                } else {
                    scrub(child);
                }
            }
        }
        Value::Array(items) => items.iter_mut().for_each(scrub),
        _ => {}
    }
}

fn canonical<T: Serialize>(x: &T) -> Result<String> {
    let mut v = serde_json::to_value(x)?;
    if let Value::Object(map) = &mut v {
        map.remove("config");
        map.remove("cell");
        map.remove("upstream_pins");
        // The recorded hashes hold a 1 here, so a new schema version alone changes no hash.
        if let Some(version) = map.get_mut("schema_version") {
            *version = Value::from(1);
        }
    }
    scrub(&mut v);
    Ok(serde_json::to_string(&v)?)
}

/// Hashes of one platform, keyed by scenario slug.
pub type PlatformHashes = BTreeMap<String, String>;

/// Recorded golden hashes of every platform (`tests/golden/log_hashes.json`).
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(transparent)]
pub struct GoldenHashes(pub BTreeMap<String, PlatformHashes>);

impl GoldenHashes {
    /// Platform key of this build, `<arch>-<os>`.
    #[must_use]
    pub fn platform_key() -> String {
        format!("{}-{}", std::env::consts::ARCH, std::env::consts::OS)
    }

    /// Read the file at `path`.
    ///
    /// # Errors
    /// Returns an error if the file is missing or malformed.
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("read golden hashes {}", path.display()))?;
        serde_json::from_str(&text)
            .with_context(|| format!("parse golden hashes {}", path.display()))
    }

    /// Replace the hashes of this platform and write the file, keeping the other platforms.
    ///
    /// # Errors
    /// Returns an error if the file cannot be written.
    pub fn bless(mut self, path: &Path, current: PlatformHashes) -> Result<()> {
        self.0.insert(Self::platform_key(), current);
        std::fs::write(path, format!("{}\n", serde_json::to_string_pretty(&self)?))
            .with_context(|| format!("write golden hashes {}", path.display()))
    }

    /// Differences between `current` and the hashes recorded for this platform, one line each;
    /// `None` when none are recorded for it. A recorded preset that is absent from `current`
    /// is a difference only if `expected_in_run` says that the run should contain it.
    #[must_use]
    pub fn compare(
        &self,
        current: &PlatformHashes,
        expected_in_run: impl Fn(&str) -> bool,
    ) -> Option<Vec<String>> {
        let expected = self.0.get(&Self::platform_key())?;
        let mut diffs = Vec::new();
        for (slug, h) in current {
            match expected.get(slug) {
                Some(e) if e == h => {}
                Some(e) => diffs.push(format!("{slug}: {e} -> {h}")),
                None => diffs.push(format!("{slug}: new preset ({h})")),
            }
        }
        for slug in expected.keys() {
            if !current.contains_key(slug) && expected_in_run(slug) {
                diffs.push(format!("{slug}: absent from this run"));
            }
        }
        Some(diffs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hashes(entries: &[(&str, &str)]) -> PlatformHashes {
        entries
            .iter()
            .map(|(k, v)| ((*k).to_owned(), (*v).to_owned()))
            .collect()
    }

    #[test]
    fn a_new_schema_version_changes_no_hash_and_new_content_does() {
        let log = |version: u32, seed: u32| {
            let log = serde_json::json!({"schema_version": version, "seed": seed});
            canonical(&log).unwrap()
        };
        assert_eq!(log(1, 7), log(ExperimentLog::SCHEMA_VERSION, 7));
        assert_ne!(log(1, 7), log(1, 8));
    }

    #[test]
    fn compare_reports_changed_new_and_absent_presets() {
        let golden = GoldenHashes(BTreeMap::from([(
            GoldenHashes::platform_key(),
            hashes(&[("a", "1"), ("b", "2"), ("c", "3")]),
        )]));
        let same = hashes(&[("a", "1"), ("b", "2"), ("c", "3")]);
        assert_eq!(golden.compare(&same, |_| true), Some(vec![]));

        let run = hashes(&[("a", "9"), ("b", "2"), ("d", "4")]);
        assert_eq!(
            golden.compare(&run, |_| true).unwrap(),
            ["a: 1 -> 9", "d: new preset (4)", "c: absent from this run"]
        );
        assert_eq!(golden.compare(&run, |s| s != "c").unwrap().len(), 2);
    }

    #[test]
    fn a_platform_without_hashes_is_not_compared() {
        let golden = GoldenHashes(BTreeMap::from([(
            "no-such-platform".to_owned(),
            hashes(&[("a", "1")]),
        )]));
        assert_eq!(golden.compare(&hashes(&[("a", "2")]), |_| true), None);
    }

    #[test]
    fn only_wall_clock_inputs_and_pins_are_scrubbed() {
        let log = |wall: f64, pins: &str, x: f64| {
            serde_json::json!({
                "config": {"seed": wall}, "upstream_pins": pins, "cell": {"name": pins},
                "steps": [{"wall_step_ms": wall, "stage_wall_ms": {"control": wall}, "x": x}],
            })
        };
        let reference = canonical(&log(1.0, "p", 0.5)).unwrap();
        assert_eq!(reference, canonical(&log(2.0, "q", 0.5)).unwrap());
        assert_ne!(reference, canonical(&log(1.0, "p", 0.6)).unwrap());
    }
}
