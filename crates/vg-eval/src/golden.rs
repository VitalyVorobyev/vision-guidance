//! Golden log hashes: a bit-exact fingerprint of every preset's seeded run.
//!
//! Each run has two hashes ([`RunHashes`]). The motion hash covers what the robot did and what it
//! was told: joints, commands, true poses and observations ([`MOTION_FIELDS`]). The other covers
//! the rest: errors, stated uncertainties, summary and reports. A change of the scoring alone
//! therefore leaves the motion hash as it is.
//!
//! Hashed per preset: the canonical `ExperimentLog` JSON with host wall-clock fields zeroed and
//! the echoed inputs `config` and `cell` and the `upstream_pins` string removed and a fixed schema
//! version (a schema or version change is not a result change; `tests/upstream_pins.rs` checks the
//! pins), plus the pose-reach report or the laser diagnostics. Floating-point results can differ
//! between platforms (system `libm`), so [`GoldenHashes`] stores them per platform key
//! (`<arch>-<os>`).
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

/// The fields of a step that make up the motion hash, as paths in its JSON. A new field of the log
/// is in the other hash until it is added here. The stated uncertainties and the texts are left
/// out: where they act on the robot, its commands change.
pub const MOTION_FIELDS: [&str; 34] = [
    "step",
    "sim_time_s",
    "q",
    "q_dot",
    "true_world_se3_tcp",
    "true_world_se3_cam",
    "true_world_se3_object",
    "assumed_world_se3_tcp",
    "assumed_world_se3_cam",
    "actuator_saturated",
    "command.joint_vel_rad_s",
    "command.tcp_twist_base",
    "command.status",
    "observation.seq",
    "observation.status",
    "observation.age_ms",
    "observation.quality",
    "observation.observed_lateral_mm",
    "observation.is_predicted",
    "profile_3d_world_m",
    "estimated_normal_world",
    "groove_area_mm2",
    "commanded_feed_mm_s",
    "cross_sensor_residual_px",
    "cross_sensor_unevaluated",
    "object_pose.track_state",
    "object_pose.detection",
    "object_pose.est_world_se3_object",
    "object_pose.goal_world_se3_cam",
    "object_pose.update",
    "object_pose.static_view.captured",
    "object_pose.static_view.blind",
    "object_pose.static_view.visible_fraction",
    "object_pose.static_view.goal_world_se3_tool",
];

/// The two hashes of a run, 16 hexadecimal digits each.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RunHashes {
    /// Joints, commands, true poses and observations of every step ([`MOTION_FIELDS`]).
    pub motion: String,
    /// Everything else in the log, and the reports.
    pub rest: String,
}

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

    /// Golden hashes of the run.
    ///
    /// # Errors
    /// Returns an error if the output does not serialise.
    pub fn golden_hashes(&self) -> Result<RunHashes> {
        let report = match self {
            Self::PoseReach(out) => serde_json::to_string(&canonical(&out.report)?)?,
            Self::Laser(d) => format!(
                "{}|{}|{}|{:016x}",
                d.normal_flip_count,
                d.total_grazing_rejected,
                d.total_spatter_rejected,
                d.surface_pos_3d_rms_mm.to_bits()
            ),
            Self::ObjectFollow(_) | Self::Log(_) => String::new(),
        };
        let mut log = canonical(self.log())?;
        let motion = take_motion(&mut log)?;
        Ok(RunHashes {
            motion: hash(&serde_json::to_string(&motion)?),
            rest: hash(&format!("{}|{report}", serde_json::to_string(&log)?)),
        })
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

/// Take the value at the dotted `path` out of `v`.
fn take(v: &mut Value, path: &str) -> Option<Value> {
    match path.split_once('.') {
        Some((key, rest)) => take(v.get_mut(key)?, rest),
        None => v.as_object_mut()?.remove(path),
    }
}

/// Take the [`MOTION_FIELDS`] of every step out of `log`, one object for each step.
fn take_motion(log: &mut Value) -> Result<Vec<Value>> {
    let steps = log["steps"].as_array_mut().context("a log has steps")?;
    let motion: Vec<Value> = steps
        .iter_mut()
        .map(|step| {
            MOTION_FIELDS
                .iter()
                .filter_map(|path| Some(((*path).to_owned(), take(step, path)?)))
                .collect::<serde_json::Map<_, _>>()
                .into()
        })
        .collect();
    Ok(motion)
}

fn hash(text: &str) -> String {
    format!("{:016x}", fnv1a64(text.as_bytes()))
}

fn canonical<T: Serialize>(x: &T) -> Result<Value> {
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
    Ok(v)
}

/// Hashes of one platform, keyed by scenario slug.
pub type PlatformHashes = BTreeMap<String, RunHashes>;

impl RunHashes {
    /// What changed from these recorded hashes to `new`.
    fn change_to(&self, new: &Self) -> String {
        let change = |what: &str, old: &str, new: &str| {
            if old == new {
                format!("{what} is the same")
            } else {
                format!("{what} {old} -> {new}")
            }
        };
        format!(
            "{}, {}",
            change("motion", &self.motion, &new.motion),
            change("rest", &self.rest, &new.rest)
        )
    }
}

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
                Some(e) => diffs.push(format!("{slug}: {}", e.change_to(h))),
                None => diffs.push(format!("{slug}: new preset")),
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
            .map(|(k, v)| {
                let hashes = RunHashes {
                    motion: (*v).to_owned(),
                    rest: "0".to_owned(),
                };
                ((*k).to_owned(), hashes)
            })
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
            [
                "a: motion 1 -> 9, rest is the same",
                "d: new preset",
                "c: absent from this run"
            ]
        );
        assert_eq!(golden.compare(&run, |s| s != "c").unwrap().len(), 2);
    }

    /// One value of a real log changed, first of the scoring, then of the motion.
    #[test]
    fn scoring_changes_the_rest_and_only_motion_changes_the_motion() {
        let cfg = ScenarioConfig::preset(crate::ScenarioId::E0LostObservationStop);
        let log = crate::run_scenario(&cfg).unwrap();
        let hashes = |edit: &dyn Fn(&mut ExperimentLog)| {
            let mut log = log.clone();
            edit(&mut log);
            ScenarioRun::Log(Box::new(log)).golden_hashes().unwrap()
        };
        let before = hashes(&|_| {});
        let scoring: [&dyn Fn(&mut ExperimentLog); 4] = [
            &|l| l.summary.final_standoff_mm = None,
            &|l| l.steps[3].error.along_track_mm += 1e-9,
            &|l| l.steps[3].observation.sigma_lat_mm = Some(1.0),
            &|l| l.steps[3].command.reason = Some("other words".to_owned()),
        ];
        for (i, edit) in scoring.iter().enumerate() {
            let after = hashes(edit);
            assert_eq!(before.motion, after.motion, "scoring edit {i}");
            assert_ne!(before.rest, after.rest, "scoring edit {i}");
        }
        let motion: [&dyn Fn(&mut ExperimentLog); 4] = [
            &|l| l.steps[3].command.joint_vel_rad_s[0] += 1e-12,
            &|l| l.steps[3].true_world_se3_tcp.translation.x += 1e-12,
            &|l| l.steps[3].observation.quality += 1e-12,
            &|l| l.steps[3].q[0] += 1e-12,
        ];
        for (i, edit) in motion.iter().enumerate() {
            let after = hashes(edit);
            assert_ne!(before.motion, after.motion, "motion edit {i}");
            assert_eq!(before.rest, after.rest, "motion edit {i}");
        }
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
