//! Golden log hashes: a bit-exact fingerprint of every preset's seeded run.
//!
//! Each run has two hashes ([`RunHashes`]). The motion hash covers what the robot did, saw and
//! decided: joints, commands, true poses, observations and detections ([`MOTION_FIELDS`]). The
//! other covers the rest: errors, stated uncertainties, summary and reports ([`REST_FIELDS`]). A
//! change of the scoring alone therefore leaves the motion hash as it is.
//!
//! Hashed per preset: the canonical `ExperimentLog` JSON with host wall-clock fields zeroed and
//! the echoed inputs `config`, `cell`, `tool` and `files` and the names `upstream_pins`, `program`
//! and `host_platform` removed and a fixed schema version (a schema or version change is not a
//! result change; `tests/upstream_pins.rs` checks the pins), plus the pose-reach or object-follow
//! report or the laser diagnostics. The same names are removed from a report. Floating-point
//! results can differ between platforms (system `libm`), so [`GoldenHashes`] stores them per
//! platform key (`<arch>-<os>`).
//!
//! `vg-cli regress` hashes the runs it measures anyway; `tests/golden_logs.rs` hashes the
//! presets on their own.

use std::collections::BTreeMap;
use std::path::Path;

use anyhow::{Context, Result, bail};
use serde::{Deserialize, Serialize};
use serde_json::{Map, Value};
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

/// What the robot did, saw and decided: the fields of the motion hash, as paths in the JSON of the
/// log. `steps.` stands for every step. A path with fields below it covers them all.
///
/// Of a camera overlay only the points are here. Its polylines mix drawing (model outline, goal)
/// with measured lines such as the laser stripe, whose triangulated points are in
/// `profile_3d_world_m`. An object run logs only a part of its edge points.
pub const MOTION_FIELDS: [&str; 51] = [
    "planned_path_world_m",
    "steps.step",
    "steps.sim_time_s",
    "steps.q",
    "steps.q_dot",
    "steps.true_world_se3_tcp",
    "steps.true_world_se3_cam",
    "steps.true_world_se3_object",
    "steps.assumed_world_se3_tcp",
    "steps.assumed_world_se3_cam",
    "steps.actuator_saturated",
    "steps.command.joint_vel_rad_s",
    "steps.command.tcp_twist_base",
    "steps.command.status",
    "steps.command.stop_cause",
    "steps.observation.seq",
    "steps.observation.status",
    "steps.observation.age_ms",
    "steps.observation.quality",
    "steps.observation.observed_lateral_mm",
    "steps.observation.is_predicted",
    "steps.recovery_event.kind",
    "steps.overlay.points",
    "steps.profile_3d_world_m",
    "steps.estimated_normal_world",
    "steps.seam_direction_source",
    "steps.seam_direction.direction_world",
    "steps.seam_point_basis",
    "steps.groove_area_mm2",
    "steps.commanded_feed_mm_s",
    "steps.cross_sensor_residual_px",
    "steps.cross_sensor_unevaluated",
    "steps.stereo_pitch_check",
    "steps.stereo_pitch_residual_px",
    "steps.object_pose.track_state",
    "steps.object_pose.detection",
    "steps.object_pose.detect",
    "steps.object_pose.scene",
    "steps.object_pose.est_world_se3_object",
    "steps.object_pose.goal_world_se3_cam",
    "steps.object_pose.update",
    "steps.object_pose.nis",
    "steps.object_pose.coast_s",
    "steps.object_pose.inlier_ratio",
    "steps.object_pose.residual_px",
    "steps.object_pose.static_view.captured",
    "steps.object_pose.static_view.blind",
    "steps.object_pose.static_view.blind_reason",
    "steps.object_pose.static_view.visible_fraction",
    "steps.object_pose.static_view.n_masked",
    "steps.object_pose.static_view.goal_world_se3_tool",
];

/// Everything else in a log: errors against the truth, stated uncertainties, texts, drawing and
/// the summary. Where a stated uncertainty acts on the robot, its commands change. Hashing fails
/// for a field that is in neither list.
pub const REST_FIELDS: [&str; 38] = [
    "schema_version",
    "scenario_id",
    "fidelity",
    "seed",
    "summary",
    "steps.wall_step_ms",
    "steps.has_ground_truth_poses",
    "steps.assumed_calibration_version",
    "steps.manipulability",
    "steps.min_joint_margin_rad",
    "steps.joint_limits",
    "steps.error",
    "steps.nees",
    "steps.nees_scale",
    "steps.normal_err_deg",
    "steps.seam_direction.sigma_deg",
    "steps.seam_direction.samples",
    "steps.seam_direction.dropped",
    "steps.command.reason",
    "steps.observation.sigma_lat_mm",
    "steps.observation.sigma_yaw_deg",
    "steps.observation.tip_sigma_lat_mm",
    "steps.observation.tip_sigma_yaw_deg",
    "steps.observation.perception_lat_err_mm",
    "steps.observation.perception_yaw_err_deg",
    "steps.recovery_event.detail",
    "steps.overlay.width",
    "steps.overlay.height",
    "steps.overlay.polylines",
    "steps.object_pose.est_sigma_mm_deg",
    "steps.object_pose.est_pos_err_mm",
    "steps.object_pose.est_rot_err_deg",
    "steps.object_pose.object_in_view",
    "steps.object_pose.static_view.true_hidden_fraction",
    "steps.object_pose.static_view.tool_err_mm",
    "steps.object_pose.static_view.tool_err_without_joint_error_deg",
    "steps.object_pose.static_view.tool_err_without_joint_error_mm",
    "steps.object_pose.static_view.tool_err_deg",
];

/// The two hashes of a run, 16 hexadecimal digits each.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RunHashes {
    /// What the robot did, saw and decided ([`MOTION_FIELDS`]).
    pub motion: String,
    /// Everything else in the log ([`REST_FIELDS`]), and the report of the run.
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
            Self::ObjectFollow(out) => serde_json::to_string(&canonical(&out.report)?)?,
            Self::Log(_) => String::new(),
        };
        hash_log(canonical(self.log())?, &report)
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

/// Move the [`MOTION_FIELDS`] out of the object `v`, whose own path is `prefix`, into the result.
/// What is left in `v` belongs to the [`REST_FIELDS`].
///
/// # Errors
/// Returns an error for a field that is in neither list.
fn take_motion(v: &mut Value, prefix: &str) -> Result<Map<String, Value>> {
    let mut motion = Map::new();
    let mut rest = Map::new();
    let fields = v.as_object_mut().map(std::mem::take).unwrap_or_default();
    for (key, mut child) in fields {
        let path = format!("{prefix}{key}");
        let taken = if MOTION_FIELDS.contains(&path.as_str()) {
            motion.insert(key, child);
            continue;
        } else if REST_FIELDS.contains(&path.as_str()) {
            None
        } else if let Value::Array(items) = &mut child
            && path == "steps"
        {
            let steps: Result<Vec<Value>> = items
                .iter_mut()
                .map(|step| Ok(take_motion(step, "steps.")?.into()))
                .collect();
            Some(steps?.into())
        } else if child.is_object() {
            Some(take_motion(&mut child, &format!("{path}."))?.into())
        } else {
            bail!("log field `{path}` is in neither MOTION_FIELDS nor REST_FIELDS");
        };
        if let Some(taken) = taken {
            motion.insert(key.clone(), taken);
        }
        rest.insert(key, child);
    }
    *v = rest.into();
    Ok(motion)
}

/// The two hashes of a canonical log and the text of its report.
fn hash_log(mut log: Value, report: &str) -> Result<RunHashes> {
    let motion = take_motion(&mut log, "")?;
    Ok(RunHashes {
        motion: hash(&serde_json::to_string(&motion)?),
        rest: hash(&format!("{}|{report}", serde_json::to_string(&log)?)),
    })
}

fn hash(text: &str) -> String {
    format!("{:016x}", fnv1a64(text.as_bytes()))
}

fn canonical<T: Serialize>(x: &T) -> Result<Value> {
    let mut v = serde_json::to_value(x)?;
    if let Value::Object(map) = &mut v {
        map.remove("config");
        map.remove("cell");
        map.remove("tool");
        map.remove("files");
        map.remove("upstream_pins");
        map.remove("program");
        map.remove("host_platform");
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

    /// Differences between `current` and the hashes recorded for this platform, one line each. A
    /// platform without recorded hashes is a difference. A recorded preset that is absent from `current`
    /// is a difference only if `expected_in_run` says that the run should contain it.
    #[must_use]
    pub fn compare(
        &self,
        current: &PlatformHashes,
        expected_in_run: impl Fn(&str) -> bool,
    ) -> Vec<String> {
        let key = Self::platform_key();
        let Some(expected) = self.0.get(&key) else {
            return vec![format!("no hashes are recorded for {key}")];
        };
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
        diffs
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Isometry3;
    use vg_core::*;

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
    fn a_log_from_before_the_seam_direction_fields_reads_with_the_same_hashes() {
        // Three steps of a laser run, written before these fields existed. The hashes are those of
        // the program that wrote it.
        let text = include_str!("../tests/fixtures/log_v2_e5_variable_gap_adaptive_speed.json");
        let log = ExperimentLog::from_json(text).unwrap();
        assert!(log.steps[1].laser.estimated_normal_world.is_some());
        assert_eq!(log.steps[1].laser.seam_direction, None);
        assert_eq!(log.steps[1].laser.seam_direction_source, None);
        let hashes = hash_log(canonical(&log).unwrap(), "").unwrap();
        assert_eq!(
            (hashes.motion.as_str(), hashes.rest.as_str()),
            ("c87328f75f655d66", "5f9cf9c8eb065bbd")
        );
    }

    #[test]
    fn compare_reports_changed_new_and_absent_presets() {
        let golden = GoldenHashes(BTreeMap::from([(
            GoldenHashes::platform_key(),
            hashes(&[("a", "1"), ("b", "2"), ("c", "3")]),
        )]));
        let same = hashes(&[("a", "1"), ("b", "2"), ("c", "3")]);
        assert!(golden.compare(&same, |_| true).is_empty());

        let run = hashes(&[("a", "9"), ("b", "2"), ("d", "4")]);
        assert_eq!(
            golden.compare(&run, |_| true),
            [
                "a: motion 1 -> 9, rest is the same",
                "d: new preset",
                "c: absent from this run"
            ]
        );
        assert_eq!(golden.compare(&run, |s| s != "c").len(), 2);
    }

    /// A log with one step in which every field is present. No `..Default::default()` here: a new
    /// field does not compile until it gets a value, which has to be one that is written out.
    fn filled_log() -> Value {
        let pose = Isometry3::translation(0.1, 0.2, 0.3);
        let detect = ObjectDetectEvidence {
            candidates: vec![ObjectDetectCandidate {
                est_world_se3_object: pose,
                score: 0.5,
                inlier_ratio: 0.5,
                misses: 3,
            }],
            choice_log10_odds: Some(4.0),
            min_choice_log10_odds: 2.0,
            other_place_support: Some(0.5),
            ambiguous: false,
            refusal: Some(ObjectDetectRefusal::FitUnclear),
            needs_more_in_view: true,
            in_view_ratio: Some(0.5),
            hypotheses: 9,
        };
        let step = StepRecord {
            step: 0,
            sim_time_s: 0.5,
            wall_step_ms: 0.5,
            q: vec![0.5; 6],
            q_dot: vec![0.5; 6],
            true_world_se3_tcp: pose,
            true_world_se3_cam: pose,
            true_world_se3_object: pose,
            assumed_world_se3_tcp: Some(pose),
            assumed_world_se3_cam: Some(pose),
            has_ground_truth_poses: true,
            observation: ObservationSummary {
                seq: Some(1),
                status: ObservationStatus::Valid,
                age_ms: 0.5,
                quality: 0.5,
                observed_lateral_mm: Some(0.5),
                sigma_lat_mm: Some(0.5),
                sigma_yaw_deg: Some(0.5),
                tip_sigma_lat_mm: Some(0.5),
                tip_sigma_yaw_deg: Some(0.5),
                perception_lat_err_mm: Some(0.5),
                perception_yaw_err_deg: Some(0.5),
                is_predicted: true,
            },
            assumed_calibration_version: "a".to_owned(),
            command: RobotCommand {
                joint_vel_rad_s: vec![0.5; 6],
                tcp_twist_base: [0.5; 6],
                status: ControllerStatus::Hold,
                reason: Some("a".to_owned()),
                stop_cause: Some(StopCause::ObservationLost),
            },
            actuator_saturated: true,
            manipulability: 0.5,
            min_joint_margin_rad: Some(0.5),
            joint_limits: Some(JointLimitsStep {
                at_position: vec![1],
                ..JointLimitsStep::default()
            }),
            error: TaskError {
                cross_track_mm: Some(0.5),
                along_track_mm: 0.5,
                standoff_mm: Some(0.5),
                yaw_deg: Some(0.5),
                pose_pos_mm: Some(0.5),
                pose_rot_deg: Some(0.5),
                tilt_along_deg: Some(0.5),
                tilt_across_deg: Some(0.5),
                progress_frac: Some(0.5),
            },
            nees: Some(0.5),
            nees_scale: NeesScale::Chi2Dof6,
            recovery_event: Some(RecoveryEvent {
                kind: RecoveryEventKind::SeamLocked,
                detail: "a".to_owned(),
            }),
            overlay: Some(OverlaySnapshot2D {
                width: 640,
                height: 480,
                polylines: vec![OverlayPolyline2D {
                    label: "a".to_owned(),
                    points: vec![[0.5, 0.5]],
                    closed: false,
                }],
                points: vec![OverlayPoint2D {
                    u: 0.5,
                    v: 0.5,
                    valid: true,
                }],
            }),
            laser: LaserStepExt {
                profile_3d_world_m: vec![[0.5; 3]],
                estimated_normal_world: Some([0.5; 3]),
                seam_direction_source: Some(SeamDirectionSource::Measured),
                seam_direction: Some(SeamDirection {
                    direction_world: [0.5; 3],
                    sigma_deg: 0.5,
                    samples: 9,
                    dropped: 1,
                }),
                seam_point_basis: Some(SeamPointBasis::WithDirection),
                groove_area_mm2: Some(0.5),
                commanded_feed_mm_s: Some(0.5),
                cross_sensor_residual_px: Some(0.5),
                cross_sensor_unevaluated: true,
                normal_err_deg: Some(0.5),
            },
            stereo: StereoStepExt {
                stereo_pitch_check: Some(StereoPitchVerdict::InOrder),
                stereo_pitch_residual_px: Some(0.5),
            },
            object_pose: Some(ObjectPoseStep {
                track_state: Some(ObjectTrackState::Tracked),
                detection: true,
                detect: Some(detect.clone()),
                est_world_se3_object: Some(pose),
                est_sigma_mm_deg: Some([0.5; 6]),
                goal_world_se3_cam: Some(pose),
                update: Some(ObjectPoseUpdate::Accepted),
                nis: Some(0.5),
                coast_s: 0.5,
                inlier_ratio: Some(0.5),
                residual_px: Some(0.5),
                est_pos_err_mm: Some(0.5),
                est_rot_err_deg: Some(0.5),
                object_in_view: true,
                scene: Some(Box::new(SceneUnderstandingRecord {
                    source: "none".to_owned(),
                    attempt: 0,
                    capture_time_s: 0.5,
                    outcome: UnderstandOutcome::Found,
                    proposals: Vec::new(),
                    est_world_se3_object: Some(pose),
                    detect: Some(detect),
                    hypotheses: 9,
                    refined: 2,
                    modelled_latency_s: 0.5,
                    wall_time_ms: 0.5,
                    appearance: None,
                })),
                static_view: Some(StaticViewStep {
                    captured: true,
                    visible_fraction: Some(0.5),
                    n_masked: Some(3),
                    blind: true,
                    blind_reason: Some("a".to_owned()),
                    true_hidden_fraction: Some(0.5),
                    goal_world_se3_tool: Some(pose),
                    tool_err_mm: Some(0.5),
                    tool_err_deg: Some(0.5),
                    tool_err_without_joint_error_mm: Some(0.5),
                    tool_err_without_joint_error_deg: Some(0.5),
                }),
            }),
            timing: TimingStepExt {
                stage_wall_ms: Some(StageWallMs::default()),
            },
        };
        let log = ExperimentLog {
            schema_version: ExperimentLog::SCHEMA_VERSION,
            scenario_id: "a".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            seed: 7,
            upstream_pins: "a".to_owned(),
            program: Some("a".to_owned()),
            host_platform: Some("a".to_owned()),
            cell: Some(Cell::built_in().id().clone()),
            tool: None,
            config: Value::Null,
            files: vec![vg_core::FileContent {
                name: "a".to_owned(),
                content_hash: "a".to_owned(),
            }],
            summary: crate::metrics::summarize_run(
                std::slice::from_ref(&step),
                1.0,
                &crate::AcceptanceGate::NONE,
            ),
            steps: vec![step],
            planned_path_world_m: vec![[0.5; 3]],
        };
        canonical(&log).unwrap()
    }

    /// JSON pointer to a listed path in [`filled_log`].
    fn pointer(path: &str) -> String {
        let path = path.replace('.', "/");
        match path.strip_prefix("steps/") {
            Some(field) => format!("/steps/0/{field}"),
            None => format!("/{path}"),
        }
    }

    #[test]
    fn every_log_field_is_in_exactly_one_list_and_every_listed_field_exists() {
        let log = filled_log();
        let mut listed: Vec<&str> = MOTION_FIELDS.into_iter().chain(REST_FIELDS).collect();
        for path in &listed {
            assert!(log.pointer(&pointer(path)).is_some(), "no field {path}");
        }
        listed.sort_unstable();
        for pair in listed.windows(2) {
            let below = format!("{}.", pair[0]);
            assert!(
                pair[0] != pair[1] && !pair[1].starts_with(&below),
                "{pair:?}"
            );
        }
        hash_log(log, "").expect("no field outside the lists");
    }

    #[test]
    fn a_field_in_neither_list_is_an_error() {
        for (parent, path) in [
            ("", "new_field"),
            ("/steps/0", "steps.new_field"),
            ("/steps/0/command", "steps.command.new_field"),
            (
                "/steps/0/object_pose/static_view",
                "steps.object_pose.static_view.new_field",
            ),
        ] {
            let mut log = filled_log();
            log.pointer_mut(parent).unwrap()["new_field"] = Value::from(1);
            let e = hash_log(log, "").unwrap_err().to_string();
            assert!(e.contains(&format!("`{path}`")), "{e}");
        }
    }

    /// One changed value for each kind of field, and which hash it moves. The kinds are written
    /// out here and not taken from the lists, so a field in the wrong list fails.
    #[test]
    fn each_kind_of_field_moves_one_hash() {
        let motion = [
            "/planned_path_world_m/0/1",
            "/steps/0/q/3",
            "/steps/0/q_dot/3",
            "/steps/0/true_world_se3_cam/translation/0",
            "/steps/0/assumed_world_se3_tcp/translation/0",
            "/steps/0/command/joint_vel_rad_s/0",
            "/steps/0/command/tcp_twist_base/5",
            "/steps/0/command/status",
            "/steps/0/observation/status",
            "/steps/0/observation/quality",
            "/steps/0/observation/observed_lateral_mm",
            "/steps/0/recovery_event/kind",
            "/steps/0/overlay/points/0/u",
            "/steps/0/overlay/points/0/valid",
            "/steps/0/profile_3d_world_m/0/2",
            "/steps/0/cross_sensor_unevaluated",
            "/steps/0/stereo_pitch_check",
            "/steps/0/stereo_pitch_residual_px",
            "/steps/0/object_pose/est_world_se3_object/translation/0",
            "/steps/0/object_pose/detect/candidates/0/misses",
            "/steps/0/object_pose/detect/ambiguous",
            "/steps/0/object_pose/scene/outcome",
            "/steps/0/object_pose/residual_px",
            "/steps/0/object_pose/inlier_ratio",
            "/steps/0/object_pose/nis",
            "/steps/0/object_pose/coast_s",
            "/steps/0/object_pose/static_view/n_masked",
            "/steps/0/object_pose/static_view/blind_reason",
        ];
        let rest = [
            "/summary/success",
            "/summary/cross_track_rms_mm",
            "/steps/0/error/standoff_mm",
            "/steps/0/nees",
            "/steps/0/normal_err_deg",
            "/steps/0/manipulability",
            "/steps/0/command/reason",
            "/steps/0/observation/sigma_lat_mm",
            "/steps/0/observation/tip_sigma_lat_mm",
            "/steps/0/observation/perception_lat_err_mm",
            "/steps/0/recovery_event/detail",
            "/steps/0/overlay/polylines/0/label",
            "/steps/0/object_pose/est_sigma_mm_deg/0",
            "/steps/0/object_pose/est_pos_err_mm",
            "/steps/0/object_pose/static_view/true_hidden_fraction",
            "/steps/0/object_pose/static_view/tool_err_mm",
        ];
        let before = hash_log(filled_log(), "").unwrap();
        let edits = motion.map(|p| (p, true)).into_iter();
        for (at, moves_motion) in edits.chain(rest.map(|p| (p, false))) {
            let mut log = filled_log();
            *log.pointer_mut(at).unwrap_or_else(|| panic!("no {at}")) = Value::from("changed");
            let after = hash_log(log, "").unwrap();
            assert_eq!(before.motion != after.motion, moves_motion, "{at}");
            assert_eq!(before.rest == after.rest, moves_motion, "{at}");
        }
        let report = hash_log(filled_log(), "changed").unwrap();
        assert_eq!(before.motion, report.motion);
        assert_ne!(before.rest, report.rest);
    }

    /// The report of an object-follow run is hashed, with its log.
    #[test]
    fn the_object_follow_report_is_in_the_rest() {
        let mut cfg = ScenarioConfig::preset(crate::ScenarioId::G8StaticMeasure);
        cfg.duration_s = 0.1;
        let ScenarioRun::ObjectFollow(mut out) = ScenarioRun::run(Cell::built_in(), &cfg).unwrap()
        else {
            panic!("object-follow run");
        };
        let hashes = |out: &ObjectFollowOutcome| {
            let run = ScenarioRun::ObjectFollow(Box::new(out.clone()));
            run.golden_hashes().unwrap()
        };
        let before = hashes(&out);
        out.report.frames.total += 1;
        let frames = hashes(&out);
        assert_eq!(before.motion, frames.motion);
        assert_ne!(before.rest, frames.rest);
        // The carrier of the workpiece, not the computer.
        out.report.platform.half_x_mm += 1.0;
        assert_ne!(frames.rest, hashes(&out).rest);
    }

    #[test]
    fn a_platform_without_hashes_is_a_difference() {
        let golden = GoldenHashes(BTreeMap::from([(
            "no-such-platform".to_owned(),
            hashes(&[("a", "1")]),
        )]));
        let diffs = golden.compare(&hashes(&[("a", "2")]), |_| true);
        assert_eq!(diffs.len(), 1);
        assert!(diffs[0].starts_with("no hashes are recorded for "));
    }

    #[test]
    fn only_wall_clock_inputs_and_pins_are_scrubbed() {
        let log = |wall: f64, pins: &str, x: f64| {
            serde_json::json!({
                "config": {"seed": wall}, "upstream_pins": pins, "cell": {"name": pins}, "tool": pins,
                "program": pins, "host_platform": pins, "files": [{"name": pins, "content_hash": pins}],
                "steps": [{"wall_step_ms": wall, "stage_wall_ms": {"control": wall}, "x": x}],
            })
        };
        let reference = canonical(&log(1.0, "p", 0.5)).unwrap();
        assert_eq!(reference, canonical(&log(2.0, "q", 0.5)).unwrap());
        assert_ne!(reference, canonical(&log(1.0, "p", 0.6)).unwrap());
    }
}
