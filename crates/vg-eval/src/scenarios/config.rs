//! The serializable run configuration ([`ScenarioConfig`]) and its sub-configurations.
//!
//! The JSON shape of these types is a contract: the Studio, saved logs (`log.config`) and the
//! CLI `--config` files all read it. `crates/vg-eval/tests/scenario_json_compat.rs` pins
//! every preset's serialized form.

use serde::de::{Error as _, IntoDeserializer};
use serde::{Deserialize, Deserializer, Serialize};
use vg_control::{
    ContourControlConfig, DEFAULT_STANDOFF_M, GuidanceLawKind, IbvsConfig, PbvsConfig,
    Surface3dControlConfig,
};
use vg_core::frames::mm_to_m;
use vg_core::{FidelityTier, Pose2D, StereoRigMode, StopCause};
use vg_sim::{
    ActuatorLimits, CalibrationMismatch, LaserCalibrationMismatch, LaserRenderHazards,
    ObjectMotion, RenderConfig, StereoCalibrationMismatch, Surface3D, TimingPerturbations,
};

use super::fmt_num;
use super::id::ScenarioId;
use crate::pose_reach::PoseReachSpec;
use crate::runner::{RunnerKind, runner_kind};

/// Laser triangulation sensor architecture used in E5 scenarios.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LaserSensorMode {
    /// Wrist-mounted camera + laser stripe only (local 3D sensing or blind raster search).
    #[default]
    WristOnly,
    /// Overhead external camera localizes the shifted panel at startup to guide wrist lock-on.
    OverheadGuided,
    /// Wrist laser tracks while overhead camera cross-checks stripe reprojection for calibration faults.
    OverheadWatchdog,
}

/// Complete E5 laser runner configuration serialized inside `ScenarioConfig::laser`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct LaserRunConfig {
    /// Sensor fusion / watchdog mode.
    #[serde(default)]
    pub sensor_mode: LaserSensorMode,
    /// 6-DOF surface follower, look-ahead, adaptive speed, and search parameters.
    #[serde(default)]
    pub control: Surface3dControlConfig,
    /// Photometric laser hazards (ghost specular stripe and spatter sparks).
    #[serde(default)]
    pub hazards: LaserRenderHazards,
    /// Initial wrist search offset `[du_mm, dv_mm, dn_mm, dyaw_deg]`: `du` along the seam, the
    /// others in the seam frame at that place.
    #[serde(default)]
    pub initial_search_offset_mm_deg: [f64; 4],
    /// Rigid base panel shift relative to table nominal origin `[dx_mm, dy_mm, dyaw_deg]`.
    #[serde(default)]
    pub panel_pose_offset_mm_deg: [f64; 3],
}

/// Procedural workpiece shape preset for tier B (synthetic image) experiments.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ShapePreset {
    /// Rounded bar with long straight edges (E1).
    StraightEdge,
    /// Rounded rectangular plate.
    Plate,
    /// Non-convex kidney-shaped contour (E2 & E4 central demonstrator).
    #[default]
    Kidney,
    /// Concave L-bracket.
    BracketL,
    /// Plate with internal circular hole.
    PlateWithHole,
    /// Scaled/aspect-ratio plate variant for the E6 scaled-part acquisition scenario.
    PlateVariant,
}

/// Strategy for acquiring the initial contour prior from external images (E2/E6).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case")]
pub enum ExternalPriorMode {
    /// Classical Otsu thresholding + connected components + EdgeTracker refinement.
    #[default]
    Otsu,
    /// Unrefined simulated coarse prior (truth-perturbed polygon) lifted directly to the
    /// table (ablation baseline).
    CoarseMaskOnly,
    /// Simulated coarse prior (truth-perturbed polygon generated inside the eval harness,
    /// standing in for a coarse segmenter) refined by deterministic two-pass `EdgeTracker`.
    /// No learned model is involved.
    HybridSubpixelFromPrior,
    /// Replay an offline frozen `PriorProposal` JSON file refined by two-pass `EdgeTracker`.
    /// The bundled files under `assets/priors/` hold the same simulated prior, not model output.
    FrozenJsonPrior {
        /// Path relative to workspace root or absolute path to JSON fixture.
        path: String,
    },
    /// Inline `PriorProposal` supplied directly (e.g. from an offline L1 asset or live ML sidecar)
    /// and refined classically via two-pass `EdgeTracker`.
    InlinePrior {
        /// Coarse pixel-space boundary proposal.
        proposal: vg_perception::PriorProposal,
    },
}

/// Visual controller mode selected for a run (the JSON `controller` field).
///
/// The planar modes are [`ContourClosedLoop`](Self::ContourClosedLoop) and
/// [`OpenLoopBaseline`](Self::OpenLoopBaseline). `Pbvs` and `Ibvs` stay in this enum only so
/// the wire format of the E0 set-point presets (`"controller": "pbvs"`) is unchanged: the
/// runner maps them to a [`GuidanceLawKind`] with [`Self::guidance_law`] and builds the law
/// through [`vg_control::build_guidance_law`], the same path G1 uses.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ControllerMode {
    /// Position-based visual servoing (E0 point target).
    Pbvs,
    /// Image-based visual servoing (E0 point target).
    Ibvs,
    /// Closed-loop planar contour following.
    ContourClosedLoop,
    /// Open-loop path execution baseline (ignores live eye-in-hand feedback).
    OpenLoopBaseline,
}

impl ControllerMode {
    /// The guidance law of an E0 set-point mode, `None` for the planar modes.
    #[must_use]
    pub const fn guidance_law(self) -> Option<GuidanceLawKind> {
        match self {
            Self::Pbvs => Some(GuidanceLawKind::Pbvs),
            Self::Ibvs => Some(GuidanceLawKind::Ibvs),
            Self::ContourClosedLoop | Self::OpenLoopBaseline => None,
        }
    }
}

/// Length of the time before the observation is taken away over which a run that has to stop is
/// judged (s).
pub const BEFORE_EVENT_S: f64 = 0.3;

/// Reads [`AcceptanceGate::expect_stopped`]. Files from before the reason was named have `false`,
/// which still means no stop, or `true`, which accepted every reason.
fn expected_stop<'de, D: Deserializer<'de>>(de: D) -> Result<Option<StopCause>, D::Error> {
    #[derive(Deserialize)]
    #[serde(untagged)]
    enum Value {
        Flag(bool),
        Cause(String),
    }
    match Option::<Value>::deserialize(de)? {
        None | Some(Value::Flag(false)) => Ok(None),
        // An unknown word is answered with the list of the known ones.
        Some(Value::Cause(cause)) => StopCause::deserialize(cause.into_deserializer()).map(Some),
        Some(Value::Flag(true)) => Err(D::Error::custom(
            "`expect_stopped: true` is no longer accepted, because it accepted a stop for any \
             reason; name the reason instead, such as \"observation_lost\"",
        )),
    }
}

/// Acceptance criteria evaluated by `vg-eval` at the end of a run.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct AcceptanceGate {
    /// Maximum acceptable cross-track RMS (mm).
    pub max_cross_track_rms_mm: Option<f64>,
    /// Maximum acceptable final position error (mm) for setpoint tasks.
    pub max_final_pos_mm: Option<f64>,
    /// Maximum acceptable yaw RMS (deg): the rotation about the path normal.
    pub max_yaw_rms_deg: Option<f64>,
    /// Maximum RMS of the tilt of the tool (deg), along and across the path together. Only a planar
    /// contour run measures it; the rotation about the normal of the part has its own limit.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_tilt_rms_deg: Option<f64>,
    /// Maximum acceptable RMS angle between the tool axis and the surface normal (deg), for 3D
    /// laser surface following.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_normal_rms_deg: Option<f64>,
    /// Maximum acceptable stand-off RMS (mm). A contour run with a stereo rig gets one when it
    /// starts, see [`ScenarioConfig::with_stereo_height_limit`].
    #[serde(default)]
    pub max_standoff_rms_mm: Option<f64>,
    /// Maximum acceptable stand-off error at the end of the run (mm), whatever its sign. An RMS
    /// hides an error that comes late.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_final_standoff_mm: Option<f64>,
    /// Longest approach to the height, as a fraction of the path. With this limit the stand-off
    /// RMS counts from the first step at which the error is within `max_standoff_rms_mm`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_height_approach_frac: Option<f64>,
    /// The controller has to latch a stop, for this reason and no other. When the scenario takes
    /// the observation away, the stop also has to come in time, see
    /// [`ScenarioConfig::stop_event`]. Without it, a run in which the controller stops fails.
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        deserialize_with = "expected_stop"
    )]
    pub expect_stopped: Option<StopCause>,
    /// The scene itself hides what the robot follows from the first frame on, so the stop counts
    /// from the start of the run. For `expect_stopped = "observation_lost"`.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub view_lost_from_start: bool,
    /// Maximum cross-track RMS (mm) over the last [`BEFORE_EVENT_S`] before the scenario takes the
    /// observation away. A run that has to stop is judged up to that event.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_cross_track_before_event_mm: Option<f64>,
    /// Maximum yaw RMS (deg) over the same time.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_yaw_before_event_deg: Option<f64>,
    /// Minimum fraction of the task path covered by the end of the run, so that a controller
    /// that stands still cannot pass on a small tracking error.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_progress_frac: Option<f64>,
    /// Minimum share of steps with a usable observation (%). A replay without this limit gets
    /// [`crate::MIN_REPLAY_COVERAGE_PCT`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_tracking_coverage_pct: Option<f64>,
    /// Minimum fraction of the cross-sensor watchdog's readings that it could judge, so that a
    /// watchdog that sees no stripe cannot pass as a healthy one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_watchdog_evaluated_frac: Option<f64>,
    /// Require the laser watchdog or the stereo pitch check to report a calibration fault. Lost
    /// observations stop the robot too, so a stop alone does not show that the fault was found. A
    /// report of a fault that does not exist fails every run, with or without this gate.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub expect_calibration_fault: bool,
}

impl AcceptanceGate {
    /// A gate with no threshold and no stop expectation (an ungated reference run).
    pub const NONE: Self = Self {
        max_cross_track_rms_mm: None,
        max_final_pos_mm: None,
        max_yaw_rms_deg: None,
        max_tilt_rms_deg: None,
        max_normal_rms_deg: None,
        max_standoff_rms_mm: None,
        max_final_standoff_mm: None,
        max_height_approach_frac: None,
        expect_stopped: None,
        view_lost_from_start: false,
        max_cross_track_before_event_mm: None,
        max_yaw_before_event_deg: None,
        min_progress_frac: None,
        min_tracking_coverage_pct: None,
        min_watchdog_evaluated_frac: None,
        expect_calibration_fault: false,
    };

    /// Human-readable pass criteria, one line per active threshold.
    #[must_use]
    pub fn describe(&self) -> Vec<String> {
        let mut out = Vec::new();
        if let Some(v) = self.max_cross_track_rms_mm {
            out.push(format!("Cross-track RMS ≤ {} mm", fmt_num(v)));
        }
        if let Some(v) = self.max_standoff_rms_mm {
            out.push(format!("Standoff RMS ≤ {} mm", fmt_num(v)));
        }
        if let Some(v) = self.max_final_standoff_mm {
            out.push(format!("Final standoff error ≤ {} mm", fmt_num(v)));
        }
        if let Some(v) = self.max_height_approach_frac {
            out.push(format!(
                "At height within {} % of the path",
                fmt_num(100.0 * v)
            ));
        }
        if let Some(v) = self.max_final_pos_mm {
            out.push(format!("Final position error ≤ {} mm", fmt_num(v)));
        }
        if let Some(v) = self.max_yaw_rms_deg {
            out.push(format!("Orientation RMS ≤ {}°", fmt_num(v)));
        }
        if let Some(v) = self.max_tilt_rms_deg {
            out.push(format!("Tilt of the tool RMS ≤ {}°", fmt_num(v)));
        }
        if let Some(v) = self.max_normal_rms_deg {
            out.push(format!("Normal error RMS ≤ {}°", fmt_num(v)));
        }
        if let Some(v) = self.min_progress_frac {
            out.push(format!("Path progress ≥ {} %", fmt_num(100.0 * v)));
        }
        if let Some(v) = self.min_tracking_coverage_pct {
            out.push(if v > 0.0 {
                format!("Tracking coverage ≥ {} %", fmt_num(v))
            } else {
                "No tracking coverage required".to_owned()
            });
        }
        if let Some(v) = self.min_watchdog_evaluated_frac {
            out.push(format!(
                "Watchdog can judge ≥ {:.0} % of its readings",
                100.0 * v
            ));
        }
        if self.expect_calibration_fault {
            out.push("Watchdog reports a calibration fault that exists".to_owned());
        }
        let before = format!("in the last {BEFORE_EVENT_S} s before the observation is lost");
        if let Some(v) = self.max_cross_track_before_event_mm {
            out.push(format!("Cross-track RMS ≤ {} mm {before}", fmt_num(v)));
        }
        if let Some(v) = self.max_yaw_before_event_deg {
            out.push(format!("Orientation RMS ≤ {}° {before}", fmt_num(v)));
        }
        if let Some(cause) = self.expect_stopped {
            out.push(format!(
                "Controller latches a safe stop because of {}",
                cause.label()
            ));
        }
        out
    }
}

impl Default for AcceptanceGate {
    fn default() -> Self {
        Self {
            max_cross_track_rms_mm: Some(2.5),
            max_yaw_rms_deg: Some(3.0),
            max_tilt_rms_deg: None,
            ..Self::NONE
        }
    }
}

/// Largest stand-off limit of a contour run with a stereo rig (mm), as for the laser seams.
const MAX_STEREO_STANDOFF_MM: f64 = 1.0;

/// Longest approach to the height in a contour run with a stereo rig, as a fraction of the path.
const MAX_HEIGHT_APPROACH_FRAC: f64 = 0.10;

impl ScenarioConfig {
    /// The configuration that a run is scored and logged with. A contour run with a stereo rig is
    /// judged by the height of the tool too: a gate without a stand-off limit gets that of the
    /// cross-track error, at most 1 mm. The tool must reach the height within the first tenth of
    /// the path. From there on the limit holds for the RMS, and also for the end of the run.
    ///
    /// Only the wrist pair measures the height during the motion. The ceiling pair measures it
    /// before the start, and such a run fails if the tool does not keep the height.
    #[must_use]
    pub fn with_stereo_height_limit(mut self) -> Self {
        if self.stereo_rig != StereoRigMode::Mono
            && crate::runner::runner_kind(&self) == crate::runner::RunnerKind::Image
        {
            let gate = &mut self.gate;
            let limit_mm = *gate.max_standoff_rms_mm.get_or_insert(
                gate.max_cross_track_rms_mm
                    .map_or(MAX_STEREO_STANDOFF_MM, |mm| mm.min(MAX_STEREO_STANDOFF_MM)),
            );
            gate.max_final_standoff_mm.get_or_insert(limit_mm);
            gate.max_height_approach_frac
                .get_or_insert(MAX_HEIGHT_APPROACH_FRAC);
        }
        self
    }
}

const fn default_true() -> bool {
    true
}

/// Default injection times of the E3 false-proposal scenario (s).
pub(super) fn default_false_proposal_times_s() -> Vec<f64> {
    vec![0.9, 1.8, 2.7]
}

/// Complete serializable configuration for one deterministic simulation run.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ScenarioConfig {
    /// Scenario preset identifier.
    pub id: ScenarioId,
    /// Evidence fidelity tier.
    pub fidelity: FidelityTier,
    /// Deterministic RNG seed.
    pub seed: u64,
    /// Simulation step period (seconds).
    pub dt_s: f64,
    /// Total simulated duration (seconds).
    pub duration_s: f64,
    /// Controller mode.
    pub controller: ControllerMode,
    /// Initial camera offset from the nominal/goal start pose in table frame `[dx_mm, dy_mm, dz_mm, dyaw_deg]`.
    pub initial_offset_mm_deg: [f64; 4],
    /// Initial object pose relative to the worktable frame.
    pub initial_object_pose: Pose2D,
    /// Workpiece motion / disturbance profile.
    pub object_motion: ObjectMotion,
    /// Timing / delay / dropout / noise perturbations.
    pub timing: TimingPerturbations,
    /// Unmodeled true hand-eye calibration offset.
    pub calibration_mismatch: CalibrationMismatch,
    /// Actuator limits.
    pub actuator: ActuatorLimits,
    /// PBVS parameters.
    pub pbvs: PbvsConfig,
    /// IBVS parameters.
    pub ibvs: IbvsConfig,
    /// Contour follower parameters.
    pub contour: ContourControlConfig,
    /// Procedural workpiece preset for tier B (synthetic image) runs.
    #[serde(default)]
    pub shape_preset: ShapePreset,
    /// Metric offset applied to extracted contours (mm).
    #[serde(default)]
    pub contour_offset_mm: f32,
    /// Optional `[start_s, end_s]` window where rendered eye-in-hand images are occluded.
    #[serde(default)]
    pub render_occlusion_window: Option<(f64, f64)>,
    /// Tier B rendering appearance and photometric hazard configuration.
    #[serde(default)]
    pub render: RenderConfig,
    /// Optional slow async Tier-3 global relocalization rate (Hz, `0.0` disables).
    #[serde(default)]
    pub global_reloc_fps: f64,
    /// Optional slow Tier-3 relocalization transport/compute delay (s).
    #[serde(default)]
    pub global_reloc_delay_s: f64,
    /// Inject synthetic adversarial false global hypotheses to test geometric gate rejection.
    #[serde(default)]
    pub inject_false_proposals: bool,
    /// Simulation times (s) of the injected false proposals, in increasing order
    /// (used when `inject_false_proposals` is set).
    #[serde(default = "default_false_proposal_times_s")]
    pub false_proposal_times_s: Vec<f64>,
    /// External initial acquisition mode (classical Otsu, coarse mask, or hybrid prior->subpixel).
    #[serde(default)]
    pub external_prior_mode: ExternalPriorMode,
    /// Deliberate unmodeled laser light-sheet calibration mismatch (E5).
    #[serde(default)]
    pub laser_mismatch: LaserCalibrationMismatch,
    /// Pose-reach task and guidance-law selection (G1 scenarios only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pose_reach: Option<PoseReachSpec>,
    /// Object detection, tracking and following task (G7 scenarios only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub object_follow: Option<crate::object_follow::ObjectFollowSpec>,
    /// Optional explicit 3D surface & seam geometry override (E5 laser scenarios).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub surface_3d: Option<Surface3D>,
    /// E5 laser sensor mode, look-ahead/search control, hazards, and panel shift config.
    #[serde(default)]
    pub laser: LaserRunConfig,
    /// Calibrated stereo rig configuration across G1, G2, and G3 (`Mono` default).
    #[serde(default)]
    pub stereo_rig: StereoRigMode,
    /// Deliberate unmodeled stereo extrinsic calibration mismatch (`left_se3_right`).
    #[serde(default)]
    pub stereo_mismatch: StereoCalibrationMismatch,
    /// Physical elevation of the workpiece plane above the worktable `+Z` axis (mm).
    #[serde(default)]
    pub part_elevation_mm: f64,
    /// Physical tilt `[roll_deg, pitch_deg]` of the workpiece plane around table X/Y axes.
    #[serde(default)]
    pub part_tilt_deg: [f64; 2],
    /// When `true` (default), exclude glare-saturated edge tracker stations before refitting (H13).
    #[serde(default = "default_true")]
    pub reject_glare_stations: bool,
    /// Optional user-defined title authored in the Scenario Editor.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub custom_title: Option<String>,
    /// Optional explicit scene layout (primary part + distractors + per-distractor styles),
    /// overriding `shape_preset` when present.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub custom_scene: Option<vg_sim::SceneShapeSpec>,
    /// Height of the camera above the target in the goal of an E0 set-point run (m). Absent: the
    /// stand-off of `contour`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub set_point_height_m: Option<f64>,
    /// Distance from the tip of the cell's tool to the part (mm). Contour and seam runs need it in
    /// a cell with a tool, and no other run has it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_gap_mm: Option<f64>,
    /// How the true tip lies in the tip that the cell states: `[x, y, z, roll, pitch, yaw]` (mm,
    /// deg), along and about the axes of the stated tip: `true = stated * error`. Only for a run
    /// with `tool_gap_mm`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_error_mm_deg: Option<[f64; 6]>,
    /// Pass/fail gate.
    pub gate: AcceptanceGate,
}

impl ScenarioConfig {
    /// Whether a limit of the gate covers the error of the body that the run scores.
    #[must_use]
    pub fn limits_the_scored_error(&self) -> bool {
        let Some(follow) = &self.object_follow else {
            return [
                self.gate.max_cross_track_rms_mm,
                self.gate.max_final_pos_mm,
                self.gate.max_cross_track_before_event_mm,
            ]
            .iter()
            .any(Option::is_some);
        };
        match &follow.static_camera {
            None => follow.gates.max_follow_rms_mm.is_some(),
            Some(camera) if camera.guide => {
                let g = &camera.gates;
                g.max_final_tool_mm.is_some() || g.max_tool_without_joint_error_mm.is_some()
            }
            Some(camera) => camera.gates.max_object_pos_mm.is_some(),
        }
    }

    /// Whether the workpiece of the run is the one of `shape_preset`.
    #[must_use]
    pub fn draws_shape_preset(&self) -> bool {
        self.custom_scene.is_none() && runner_kind(self) == RunnerKind::Image
    }

    /// Whether the part always lies flat on the table, so that a height or a tilt is refused.
    #[must_use]
    pub fn part_lies_flat(&self) -> bool {
        runner_kind(self) == RunnerKind::Analytical
    }

    /// Whether the eye-in-hand camera is occluded or loses its frames in a scheduled window.
    #[must_use]
    pub fn has_outage(&self) -> bool {
        self.render_occlusion_window.is_some() || !self.timing.dropout_windows.is_empty()
    }

    /// What a reader of a planar contour run without the wrist pair has to know about its height.
    pub const HEIGHT_IS_DECLARED: &str = "The height of the tool follows the declared height of \
         the table and is not measured during the run";

    /// Whether [`Self::HEIGHT_IS_DECLARED`] applies.
    #[must_use]
    pub fn height_is_declared(&self) -> bool {
        self.controller.guidance_law().is_none()
            && match runner_kind(self) {
                // Without images a stereo pair is not used.
                RunnerKind::Analytical => true,
                // The ceiling pair measures the height once, before the start.
                RunnerKind::Image => !self.stereo_rig.has_wrist_stereo(),
                RunnerKind::Laser | RunnerKind::PoseReach | RunnerKind::ObjectFollow => false,
            }
    }

    /// Whether the run guides to a pose and follows no contour. Its error is the one to the pose.
    #[must_use]
    pub fn guides_to_pose(&self) -> bool {
        match runner_kind(self) {
            RunnerKind::PoseReach | RunnerKind::ObjectFollow => true,
            RunnerKind::Analytical => self.controller.guidance_law().is_some(),
            // These follow a contour with every controller.
            RunnerKind::Image | RunnerKind::Laser => false,
        }
    }

    /// Construct the canonical default configuration for `id` (its registry preset).
    #[must_use]
    pub fn preset(id: ScenarioId) -> Self {
        let mut cfg = (id.spec().preset)();
        cfg.contour.desired_standoff_m = Some(cfg.contour_standoff_m());
        let laser = &mut cfg.laser.control;
        laser.desired_standoff_m = Some(laser.camera_standoff_m());
        laser.tool_lookahead_m = Some(laser.lookahead_m());
        cfg
    }

    /// Height of the camera above the edge in a contour run without a tool (m).
    #[must_use]
    pub fn contour_standoff_m(&self) -> f64 {
        self.contour
            .desired_standoff_m
            .unwrap_or(DEFAULT_STANDOFF_M)
    }

    /// Height of the camera above the target or the edge at its goal (m).
    pub(crate) fn camera_goal_height_m(&self) -> f64 {
        self.set_point_height_m
            .filter(|_| self.controller.guidance_law().is_some())
            .unwrap_or_else(|| self.contour_standoff_m())
    }

    /// Physical transform from nominal `table` frame into the workpiece's elevated/tilted supporting plane.
    #[must_use]
    pub fn table_se3_part_plane(&self) -> nalgebra::Isometry3<f64> {
        if self.part_elevation_mm == 0.0
            && self.part_tilt_deg[0] == 0.0
            && self.part_tilt_deg[1] == 0.0
        {
            nalgebra::Isometry3::identity()
        } else {
            nalgebra::Isometry3::from_parts(
                nalgebra::Translation3::new(0.0, 0.0, mm_to_m(self.part_elevation_mm)),
                nalgebra::UnitQuaternion::from_euler_angles(
                    self.part_tilt_deg[0].to_radians(),
                    self.part_tilt_deg[1].to_radians(),
                    0.0,
                ),
            )
        }
    }
}
