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
use super::task::Task;
use crate::runner::{RunnerKind, runner_kind};

/// Laser triangulation sensor architecture used in E5 scenarios.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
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

/// How a seam run senses, searches and follows.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct LaserRunConfig {
    /// Which sensors find the seam and check each other.
    #[serde(default)]
    pub sensor_mode: LaserSensorMode,
    /// How the arm searches for the seam and follows it.
    #[serde(default)]
    pub control: Surface3dControlConfig,
    /// Ghost reflection and weld spatter in the laser image.
    #[serde(default)]
    pub hazards: LaserRenderHazards,
    /// Offset of the wrist camera at the start: `du` along the seam, `dv` across it, `dn` along the
    /// normal and `dyaw` about the optical axis (mm, deg). Not used when the overhead view guides
    /// the arm.
    #[serde(default)]
    pub initial_search_offset_mm_deg: [f64; 4],
    /// How far the panel lies off the drawing: `[dx, dy, dyaw]` along and about the axes of its own
    /// surface (mm, deg). The run has to find that out with its sensors.
    #[serde(default)]
    pub panel_pose_offset_mm_deg: [f64; 3],
}

/// Settings of the task `seam`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct SeamSpec {
    /// Kind of seam with the default sizes of that kind. The panel lies in the middle of the table.
    /// `surface_3d` states the sizes and the place instead.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub seam_kind: Option<SeamKind>,
    /// Surface and seam with all their sizes and their place. Absent: those of `seam_kind`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub surface_3d: Option<Surface3D>,
    /// Sensors, control and hazards.
    #[serde(default)]
    pub laser: LaserRunConfig,
    /// Error of the laser plane that the controller does not know.
    #[serde(default)]
    pub laser_mismatch: LaserCalibrationMismatch,
}

/// Settings of the task `planar_contour`.
///
/// It has no `Default`: a contour run starts from [`Self::straight_line`] or from another
/// configuration, and the serde default of a field is only what a file without it means.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PlanarContourSpec {
    /// How the measurements are made: computed points on a straight line (`analytical`) or rendered
    /// images (`synthetic_image`). The other values are refused.
    pub fidelity: FidelityTier,
    /// How the arm is guided: `contour_closed_loop` or `open_loop_baseline`. On images also `pbvs`
    /// and `ibvs`, with which the arm holds at the start.
    pub controller: ControllerMode,
    /// Offset of the camera or the tool from the start of the line: `[x, y, z, yaw]` along and about
    /// the axes of the part (mm, deg). Only with fidelity `analytical`.
    pub initial_offset_mm_deg: [f64; 4],
    /// Pose of the part on the table at the start (m, rad).
    pub initial_object_pose: Pose2D,
    /// Settings of the controller.
    pub contour: ContourControlConfig,
    /// Workpiece of a run on rendered images.
    #[serde(default)]
    pub shape_preset: ShapePreset,
    /// Distance of the planned path from the contour that is found at the start (mm). Positive: to
    /// the left of the travel, seen from above. The arm goes clockwise around a closed part, so
    /// that is outside the part, and a negative value is inside. `desired_lateral_offset_mm` of
    /// `contour` is the distance that the arm holds, so give both the same value.
    #[serde(default)]
    pub contour_offset_mm: f32,
    /// Rate of the slow search in the overhead image that finds the workpiece again (Hz, 0 = off).
    #[serde(default)]
    pub global_reloc_fps: f64,
    /// Delay of the results of the slow search in the overhead image, see `global_reloc_fps` (s).
    #[serde(default)]
    pub global_reloc_delay_s: f64,
    /// Feed in wrong results of the slow search in the overhead image, which the run has to reject.
    #[serde(default)]
    pub inject_false_proposals: bool,
    /// Times of the wrong results of `inject_false_proposals`, in increasing order (s).
    #[serde(default = "default_false_proposal_times_s")]
    pub false_proposal_times_s: Vec<f64>,
    /// How the path is found in the overhead image at the start of a run on images. With overhead
    /// stereo only `straight_line` is used.
    #[serde(default)]
    pub external_prior_mode: ExternalPriorMode,
    /// Height of the plane of the workpiece above the table (mm). Only with fidelity
    /// `synthetic_image`.
    #[serde(default)]
    pub part_elevation_mm: f64,
    /// Tilt `[roll, pitch]` of the plane of the workpiece about the X and Y axes of the table
    /// (deg). Only with fidelity `synthetic_image`.
    #[serde(default)]
    pub part_tilt_deg: [f64; 2],
    /// Leave out the edge points that lie in saturated glare. On by default.
    #[serde(default = "default_true")]
    pub reject_glare_stations: bool,
    /// Workpiece and distractors of a run on images. It replaces `shape_preset`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub custom_scene: Option<vg_sim::SceneShapeSpec>,
    /// Distance from the tip of the cell's tool to the part (mm). A run in a cell with a tool needs
    /// it, and every other run refuses it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_gap_mm: Option<f64>,
    /// How the true tip lies in the tip that the cell states: `[x, y, z, roll, pitch, yaw]` (mm,
    /// deg), along and about the axes of the stated tip: `true = stated * error`. Only for a run
    /// with `tool_gap_mm`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_error_mm_deg: Option<[f64; 6]>,
}

/// Start offset of the analytical runs: `[x, y, z, yaw]` (mm, deg).
const START_OFFSET_MM_DEG: [f64; 4] = [35.0, -25.0, 40.0, 12.0];

impl PlanarContourSpec {
    /// The analytical run along a straight line that the other contour runs are derived from.
    #[must_use]
    pub fn straight_line() -> Self {
        Self {
            fidelity: FidelityTier::Analytical,
            controller: ControllerMode::ContourClosedLoop,
            initial_offset_mm_deg: START_OFFSET_MM_DEG,
            initial_object_pose: Pose2D::identity(),
            contour: ContourControlConfig {
                desired_standoff_m: Some(DEFAULT_STANDOFF_M),
                ..ContourControlConfig::default()
            },
            shape_preset: ShapePreset::StraightEdge,
            contour_offset_mm: 0.0,
            global_reloc_fps: 0.0,
            global_reloc_delay_s: 0.08,
            inject_false_proposals: false,
            false_proposal_times_s: default_false_proposal_times_s(),
            external_prior_mode: ExternalPriorMode::default(),
            part_elevation_mm: 0.0,
            part_tilt_deg: [0.0; 2],
            reject_glare_stations: true,
            custom_scene: None,
            tool_gap_mm: None,
            tool_error_mm_deg: None,
        }
    }

    /// Height of the camera above the edge in a run without a tool (m).
    #[must_use]
    pub fn standoff_m(&self) -> f64 {
        self.contour
            .desired_standoff_m
            .unwrap_or(DEFAULT_STANDOFF_M)
    }

    /// Whether the controller steers by what the wrist camera sees.
    #[must_use]
    pub fn is_closed_loop(&self) -> bool {
        self.controller == ControllerMode::ContourClosedLoop
    }

    /// Whether the path starts as a straight line that is found in the overhead image.
    #[must_use]
    pub const fn traces_a_line(&self) -> bool {
        matches!(
            self.external_prior_mode,
            ExternalPriorMode::StraightLine { .. }
        )
    }
}

/// How the camera is guided in a run of the task `set_point`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum SetPointController {
    /// Position-based visual servoing: by the pose that the points give.
    #[default]
    Pbvs,
    /// Image-based visual servoing: by the points in the image.
    Ibvs,
}

/// Settings of the task `set_point`.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct SetPointSpec {
    /// How the camera is guided.
    pub controller: SetPointController,
    /// Offset of the camera from its goal at the start: `[x, y, z, yaw]` along and about the axes
    /// of the part (mm, deg).
    pub initial_offset_mm_deg: [f64; 4],
    /// Pose of the target points on the table at the start (m, rad).
    pub initial_object_pose: Pose2D,
    /// Height of the camera above the target in the goal (m).
    pub height_m: f64,
    /// Settings of position-based visual servoing.
    pub pbvs: PbvsConfig,
    /// Settings of image-based visual servoing.
    pub ibvs: IbvsConfig,
}

impl Default for SetPointSpec {
    fn default() -> Self {
        Self {
            controller: SetPointController::default(),
            initial_offset_mm_deg: START_OFFSET_MM_DEG,
            initial_object_pose: Pose2D::identity(),
            height_m: DEFAULT_STANDOFF_M,
            pbvs: PbvsConfig::default(),
            ibvs: IbvsConfig::default(),
        }
    }
}

/// Procedural workpiece shape preset for tier B (synthetic image) experiments.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum ShapePreset {
    /// Rounded bar with long straight edges.
    StraightEdge,
    /// Rounded rectangular plate.
    Plate,
    /// Non-convex kidney shape.
    #[default]
    Kidney,
    /// Concave L-bracket.
    BracketL,
    /// Plate with internal circular hole.
    PlateWithHole,
    /// Rounded plate of another size and aspect ratio.
    PlateVariant,
}

/// The kinds of seam, with the words of `surface_3d.kind`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum SeamKind {
    /// A V-groove in a tilted plane.
    TiltedPlaneSeam,
    /// A V-groove along a cylinder.
    CylindricalFilletSeam,
    /// The step between two overlapping sheets.
    LapJointSeam,
    /// The inner corner between two plates.
    FilletCornerSeam,
    /// A wavy V-groove whose width and depth change along the seam.
    CurvedVariableGapSeam,
}

impl SeamKind {
    /// The kind of `surface`.
    #[must_use]
    pub const fn of(surface: &Surface3D) -> Self {
        match surface {
            Surface3D::TiltedPlaneSeam { .. } => Self::TiltedPlaneSeam,
            Surface3D::CylindricalFilletSeam { .. } => Self::CylindricalFilletSeam,
            Surface3D::LapJointSeam { .. } => Self::LapJointSeam,
            Surface3D::FilletCornerSeam { .. } => Self::FilletCornerSeam,
            Surface3D::CurvedVariableGapSeam { .. } => Self::CurvedVariableGapSeam,
        }
    }
}

/// Strategy for acquiring the initial contour prior from external images (E2/E6).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "mode", rename_all = "snake_case")]
pub enum ExternalPriorMode {
    /// Threshold the image, take the contour of the part and refine it on the image edges. The
    /// overhead image then has the default look, not that of `render`.
    #[default]
    Otsu,
    /// Use a simulated coarse contour (the true one, disturbed) without refinement.
    ///
    /// The ablation baseline.
    CoarseMaskOnly,
    /// Refine a simulated coarse contour (the true one, disturbed) on the image edges. No learned
    /// model is involved.
    ///
    /// The prior stands in for a coarse segmenter and is refined by a deterministic two-pass
    /// `EdgeTracker`.
    HybridSubpixelFromPrior,
    /// Read a coarse contour from a file and refine it on the image edges.
    ///
    /// A `PriorProposal` in JSON. The bundled files under `assets/priors/` hold the same simulated
    /// prior, not model output.
    FrozenJsonPrior {
        /// Path of the file: absolute, or relative to the working directory or the data folder of the
        /// program.
        path: String,
    },
    /// Take the coarse contour of this configuration and refine it on the image edges.
    ///
    /// For example from an offline learned model or a live sidecar.
    InlinePrior {
        /// Coarse pixel-space boundary proposal.
        proposal: vg_perception::PriorProposal,
    },
    /// Find the longest straight line instead of a contour. The arm traces the middle 76 % of it.
    ///
    /// Also with an overhead stereo pair, whose images are then not used.
    StraightLine {
        /// Give the overhead image the look of `render`. Off: it has the default look, as with
        /// `otsu`.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        use_render: bool,
    },
}

/// How a contour run is guided. A run request has the same words for a set point.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum ControllerMode {
    /// Position-based visual servoing to a point target. A contour run on images has no such target,
    /// so its arm holds at the start.
    Pbvs,
    /// Image-based visual servoing to a point target. A contour run on images has no such target, so
    /// its arm holds at the start.
    Ibvs,
    /// Closed-loop planar contour following.
    ContourClosedLoop,
    /// Open-loop path execution baseline (ignores live eye-in-hand feedback).
    OpenLoopBaseline,
}

impl ControllerMode {
    /// The controller of the task `set_point` with this word, `None` for those of a contour.
    #[must_use]
    pub const fn to_set_point(self) -> Option<SetPointController> {
        match self {
            Self::Pbvs => Some(SetPointController::Pbvs),
            Self::Ibvs => Some(SetPointController::Ibvs),
            Self::ContourClosedLoop | Self::OpenLoopBaseline => None,
        }
    }
}

impl From<SetPointController> for ControllerMode {
    fn from(controller: SetPointController) -> Self {
        match controller {
            SetPointController::Pbvs => Self::Pbvs,
            SetPointController::Ibvs => Self::Ibvs,
        }
    }
}

impl From<SetPointController> for GuidanceLawKind {
    fn from(controller: SetPointController) -> Self {
        match controller {
            SetPointController::Pbvs => Self::Pbvs,
            SetPointController::Ibvs => Self::Ibvs,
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
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct AcceptanceGate {
    /// Maximum acceptable cross-track RMS (mm).
    pub max_cross_track_rms_mm: Option<f64>,
    /// Largest position error at the end of the run (mm).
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
    /// Maximum acceptable stand-off RMS (mm). Absent in a contour run with a stereo rig: the limit
    /// of the cross-track error, at most 1 mm.
    ///
    /// See [`ScenarioConfig::with_stereo_height_limit`].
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
    /// The controller has to stop, for this reason and no other. When the scenario takes the
    /// observation away, the stop also has to come in time. Without it, a run in which the
    /// controller stops fails.
    ///
    /// The event is [`ScenarioConfig::stop_events`].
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
    /// Maximum cross-track RMS over the last 0.3 s before the scenario takes the observation away
    /// (mm). A run that has to stop is judged up to that event.
    ///
    /// The time is [`BEFORE_EVENT_S`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_cross_track_before_event_mm: Option<f64>,
    /// Maximum yaw RMS over the last 0.3 s before the scenario takes the observation away (deg).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_yaw_before_event_deg: Option<f64>,
    /// Minimum fraction of the task path covered by the end of the run, so that a controller
    /// that stands still cannot pass on a small tracking error.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_progress_frac: Option<f64>,
    /// Minimum share of steps with a usable observation (%). A replay without this limit gets 85 %.
    ///
    /// The default is [`crate::MIN_REPLAY_COVERAGE_PCT`].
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

pub(super) const fn default_true() -> bool {
    true
}

/// Default injection times of the E3 false-proposal scenario (s).
pub(super) fn default_false_proposal_times_s() -> Vec<f64> {
    vec![0.9, 1.8, 2.7]
}

/// The names that [`ScenarioConfig::cell`] can have, so that a form offers them.
#[cfg(feature = "schema")]
fn cell_names(_: &mut schemars::SchemaGenerator) -> schemars::Schema {
    let name = |name| serde_json::json!({ "type": "string", "const": name });
    let names: Vec<_> = vg_sim::Cell::built_in_names().map(name).collect();
    schemars::json_schema!({ "anyOf": [{ "oneOf": names }, { "type": "null" }] })
}

/// Complete serializable configuration for one deterministic simulation run.
///
/// It is read by `read.rs`, also from the files of older versions. The `default` of a field here
/// states what that does with a setting that is left out.
#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct ScenarioConfig {
    /// The scenario that this configuration comes from. Its changes are listed against it. What the
    /// run does follows from the other settings, and `custom_title` is the name.
    pub id: ScenarioId,
    /// Name of the cell that the scenario is made for, one of the cells that are part of the
    /// program. Without it the scenario is made for the bench. A cell that the user chooses for the
    /// run takes the place of this one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "cell_names"))]
    pub cell: Option<String>,
    /// What the run does, with the settings that only this task has.
    pub task: Task,
    /// Deterministic RNG seed.
    pub seed: u64,
    /// Simulation step period (seconds).
    pub dt_s: f64,
    /// Total simulated duration (seconds).
    pub duration_s: f64,
    /// Motion of the part in the frame of the table; in a laser run along the axes of the panel.
    pub object_motion: ObjectMotion,
    /// Timing / delay / dropout / noise perturbations.
    pub timing: TimingPerturbations,
    /// Errors of the camera calibration that the controller does not know.
    pub calibration_mismatch: CalibrationMismatch,
    /// Limits and errors of the arm.
    pub actuator: ActuatorLimits,
    /// Time `[start, end]` in which the image that measures the part is hidden (s). In a pose-reach
    /// run with overhead stereo only a part of the image is. Runs without images ignore it; they
    /// have `dropout_windows`.
    #[serde(default)]
    pub render_occlusion_window: Option<(f64, f64)>,
    /// Look of the rendered images. Laser runs use only `noise_std_dn`. Object-follow runs ignore
    /// textures, glare, the hidden rectangle and motion blur.
    #[serde(default)]
    pub render: RenderConfig,
    /// Which cameras are stereo pairs. Only for runs on images, not for object-follow runs. A laser
    /// run uses only the overhead pair, and only when the overhead view guides the arm.
    #[serde(default)]
    pub stereo_rig: StereoRigMode,
    /// Errors of the stereo calibration that the controller does not know.
    #[serde(default)]
    pub stereo_mismatch: StereoCalibrationMismatch,
    /// The name of a scenario of your own, shown wherever its run is named. It is one line of at most
    /// 80 characters. Without it, a run has the name of the scenario that it comes from.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub custom_title: Option<String>,
    /// Limits that the run has to meet. A limit on something that the run does not measure fails
    /// it.
    pub gate: AcceptanceGate,
}

impl ScenarioConfig {
    /// Whether a limit of the gate covers the error of the body that the run scores.
    #[must_use]
    pub fn limits_the_scored_error(&self) -> bool {
        let Some(follow) = self.object_follow() else {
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
        runner_kind(self) == RunnerKind::Image
            && self.planar().is_some_and(|run| run.custom_scene.is_none())
    }

    /// Whether the run uses the height and the tilt of the plane under the part, see
    /// [`Self::part_plane`].
    #[must_use]
    pub fn uses_part_plane(&self) -> bool {
        match runner_kind(self) {
            RunnerKind::Image | RunnerKind::PoseReach => true,
            RunnerKind::Analytical | RunnerKind::Laser | RunnerKind::ObjectFollow => false,
        }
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
        let Some(run) = self.planar() else {
            return false;
        };
        // A run that never moves has no height to follow. Without images a stereo pair is not used,
        // and the ceiling pair measures the height once, before the start.
        run.controller.to_set_point().is_none()
            && !(run.fidelity == FidelityTier::SyntheticImage && self.stereo_rig.has_wrist_stereo())
    }

    /// Whether the run guides to a pose and follows no contour. Its error is the one to the pose.
    #[must_use]
    pub fn guides_to_pose(&self) -> bool {
        match self.task {
            Task::PoseReach(_) | Task::PartFollowing(_) | Task::SetPoint(_) => true,
            Task::PlanarContour(_) | Task::Seam(_) => false,
        }
    }

    /// Construct the canonical default configuration for `id` (its registry preset).
    #[must_use]
    pub fn preset(id: ScenarioId) -> Self {
        let mut cfg = (id.spec().preset)();
        if let Some(run) = cfg.planar_mut() {
            run.contour.desired_standoff_m = Some(run.standoff_m());
        }
        if let Some(seam) = cfg.seam_mut() {
            let control = &mut seam.laser.control;
            control.desired_standoff_m = Some(control.camera_standoff_m());
            control.tool_lookahead_m = Some(control.lookahead_m());
        }
        cfg
    }

    /// Physical transform from nominal `table` frame into the workpiece's elevated/tilted supporting plane.
    #[must_use]
    pub fn table_se3_part_plane(&self) -> nalgebra::Isometry3<f64> {
        let (elevation_mm, tilt_deg) = self.part_plane();
        if elevation_mm == 0.0 && tilt_deg == [0.0; 2] {
            nalgebra::Isometry3::identity()
        } else {
            nalgebra::Isometry3::from_parts(
                nalgebra::Translation3::new(0.0, 0.0, mm_to_m(elevation_mm)),
                nalgebra::UnitQuaternion::from_euler_angles(
                    tilt_deg[0].to_radians(),
                    tilt_deg[1].to_radians(),
                    0.0,
                ),
            )
        }
    }
}
