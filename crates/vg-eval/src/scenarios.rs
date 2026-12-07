//! Built-in scenario catalog and serializable experiment configurations.

use crate::pose_reach::{PoseReachSpec, PoseTolerance, StartPoseBox};
use serde::{Deserialize, Serialize};
use vg_control::{
    ContourControlConfig, GuidanceLawKind, IbvsConfig, PbvsConfig, Surface3dControlConfig,
    UncertaintyPolicy,
};
use vg_core::frames::mm_to_m;
use vg_core::{FidelityTier, Pose2D, StereoRigMode};
use vg_sim::{
    ActuatorLimits, BurstDropModel, CalibrationMismatch, GlareSpot, LaserCalibrationMismatch,
    LaserRenderHazards, ObjectMotion, PhotometricConfig, PhotometricLightRig,
    PhotometricMaterialPreset, PhotometricPolarization, PipelineLatencyModel, RenderConfig,
    Shading, StereoCalibrationMismatch, Surface3D, TimingPerturbations,
};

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
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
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
    /// Initial wrist search offset in local Darboux frame `[du_mm, dv_mm, dn_mm, dyaw_deg]`.
    #[serde(default)]
    pub initial_search_offset_mm_deg: [f64; 4],
    /// Rigid base panel shift relative to table nominal origin `[dx_mm, dy_mm, dyaw_deg]`.
    #[serde(default)]
    pub panel_pose_offset_mm_deg: [f64; 3],
}

impl Default for LaserRunConfig {
    fn default() -> Self {
        Self {
            sensor_mode: LaserSensorMode::default(),
            control: Surface3dControlConfig::default(),
            hazards: LaserRenderHazards::default(),
            initial_search_offset_mm_deg: [0.0; 4],
            panel_pose_offset_mm_deg: [0.0; 3],
        }
    }
}

/// Distinguishes flagship research experiments from engineering/regression suite presets.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ScenarioCategory {
    /// Primary research / demonstration experiment.
    #[default]
    Experiment,
    /// Sanity, baseline, or engineering regression suite preset.
    RegressionSuite,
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

/// Built-in benchmark scenario identifiers.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ScenarioId {
    /// E0: 6-DOF PBVS convergence from initial offset against a fixed 4-point target.
    E0PbvsConverge,
    /// E0: 6-DOF IBVS convergence from initial offset against a fixed 4-point target.
    E0IbvsConverge,
    /// E0: Planar straight-line following under step disturbance (closed-loop vs open-loop).
    E0LineFollowDisturbance,
    /// E0: Calibration mismatch study (3 mm lateral, 1.5 deg yaw unmodeled hand-eye offset).
    E0CalibrationMismatch,
    /// E0: Prolonged observation loss triggering `Hold` then latched `Stopped`.
    E0LostObservationStop,
    /// E1: External camera synthetic (tier B) image -> LSD line localization -> open-loop robot execution.
    E1ExternalLineOpenLoop,
    /// E2: Unknown planar contour extraction suite (Kidney, BracketL, PlateWithHole, Distractor).
    E2UnknownContourSuite,
    /// E2: Textured ablation comparing a simulated coarse prior vs the subpixel-refined contour.
    E2HybridTexturedAblation,
    /// E3: Dynamic moving/rotating workpiece tracked with timestamp-aware EKF delay compensation.
    E3DynamicConstantVelocity,
    /// E3: Oscillating workpiece under variable latency jitter tracked with EKF.
    E3DynamicSinusoidal,
    /// E3: Temporary occlusion + part jump recovered via slow async `ShapeMatcher` + geometric gate.
    E3MultirateOcclusionRecovery,
    /// E3: Injects deliberately false global relocalization proposals to test geometric rejection.
    E3FalseProposalRejection,
    /// E4: Central milestone — eye-in-hand contour following under synthetic (tier B) images & disturbance.
    E4EyeInHandContourFollow,
    /// E4: Open-loop baseline under identical setup & disturbance for comparison.
    E4OpenLoopBaseline,
    /// E4: Eye-in-hand camera pixel occlusion triggering safe `Hold` -> `Stopped`.
    E4OcclusionHoldStop,
    /// E4 harsh baseline: low contrast, surface texture, and saturated glare spots.
    E4HarshPhotometric,
    /// E4: Physically rendered brushed-steel contour under unpolarized coaxial ring light,
    /// Conductor Fresnel specular glare, thin-lens DoF, EMVA 1288 sensor noise, and UR5e arm occlusion/shadows (`F24`/`F16`).
    E4PhotometricMetallicGlare,
    /// E4: Same physical brushed-steel coaxial ring light cell with cross-polarized emitter/analyzer
    /// suppressing Conductor Fresnel glare (`F24`/`F16`).
    E4PhotometricCrossPolarized,
    /// E4 harsh baseline: servo lag, command delay, staged latency, and Markov burst loss.
    E4ServoLagBurstLoss,
    /// E4 uncertainty ablation: glare & low contrast controlled with CovarianceAware policy.
    E4UncertaintyAblation,
    /// E5: Calibrated 3D laser-stripe surface & V-groove seam following on a tilted 3D plane.
    E5TiltedPlaneLaser,
    /// E5: Calibrated 3D laser-stripe seam following over a curved cylindrical panel (zero normal flips).
    E5CurvedSurfaceSeam,
    /// E5: Unmodeled laser-plane calibration mismatch (1.5 deg tilt, 2.2 mm offset) quantifying degradation.
    E5LaserCalibMismatch,
    /// E5: Grazing ray-sheet incidence rejected explicitly by `LaserProfileReject::GrazingRay` -> `Stopped`.
    E5GrazingRayGuard,
    /// E5: Lap joint (step edge) laser triangulation with trailing tool look-ahead offset.
    E5LapJointLaser,
    /// E5: Two-plate fillet corner T-joint laser triangulation with bisector normal & look-ahead.
    E5FilletCornerLaser,
    /// E5: S-curved variable-gap V-groove with adaptive welding feed speed from groove area.
    E5VariableGapAdaptiveSpeed,
    /// E5: Wrist-only blind raster search off-seam -> lock-on -> 6-DOF seam tracking.
    E5BlindSearchAndLock,
    /// E5: Overhead camera + wrist laser coarse-to-fine lock-on on an out-of-FOV shifted panel.
    E5OverheadGuidedLaserLock,
    /// E5: Cross-sensor calibration watchdog comparing wrist 3D stripe against overhead view.
    E5CrossSensorCalibWatchdog,
    /// E5 regression (F15): Moving panel with specular ghost reflection and weld spatter blobs.
    E5SpatterAndMovingSeam,
    /// E4: Planar contour following with active 2-DOF camera tilt (<=15 deg cone) to avoid
    /// directional specular glare. Built from the E4 planar preset; it is not a laser/3D run.
    /// Accepts the legacy ID `e5_active_glare_avoidance` on input.
    #[serde(alias = "e5_active_glare_avoidance")]
    E4ActiveGlareAvoidance,
    /// E6: Prior-guided acquisition of a moved (translated/rotated) plate from a simulated
    /// truth-perturbed coarse prior, then closed-loop offset-path following. There is no teach
    /// phase. Accepts the legacy ID `e6_teach_repeat_rigid` on input.
    #[serde(alias = "e6_teach_repeat_rigid")]
    E6PriorGuidedAcquisitionMoved,
    /// E6: Prior-guided acquisition of a scaled plate variant from a frozen simulated coarse
    /// prior file, then closed-loop offset-path following. There is no teach phase.
    /// Accepts the legacy ID `e6_teach_repeat_variant` on input.
    #[serde(alias = "e6_teach_repeat_variant")]
    E6PriorGuidedAcquisitionScaled,
    /// G1: pose reach relative to a detected part, tier A reference (exact projected model
    /// points with pixel noise). The guidance law is a run parameter.
    G1PoseReachReference,
    /// G1: pose reach, tier B nominal (part pose measured from rendered images).
    G1PoseReachNominal,
    /// G1: pose reach, tier B with an unmodelled hand-eye calibration error.
    G1PoseReachCalibMismatch,
    /// G1: pose reach, tier B with staged measurement latency.
    G1PoseReachLatency,
    /// G1: pose reach, tier A stress case with a wide start box (large rotation about the
    /// optical axis, large stand-off and lateral offsets) to expose each law's basin.
    G1PoseReachWideStart,
}

impl ScenarioId {
    /// Canonical string slug for CLI and APIs.
    #[must_use]
    pub const fn slug(self) -> &'static str {
        match self {
            Self::E0PbvsConverge => "e0_pbvs_converge",
            Self::E0IbvsConverge => "e0_ibvs_converge",
            Self::E0LineFollowDisturbance => "e0_line_follow_disturbance",
            Self::E0CalibrationMismatch => "e0_calibration_mismatch",
            Self::E0LostObservationStop => "e0_lost_observation_stop",
            Self::E1ExternalLineOpenLoop => "e1_external_line_open_loop",
            Self::E2UnknownContourSuite => "e2_unknown_contour_suite",
            Self::E2HybridTexturedAblation => "e2_hybrid_textured_ablation",
            Self::E3DynamicConstantVelocity => "e3_dynamic_constant_velocity",
            Self::E3DynamicSinusoidal => "e3_dynamic_sinusoidal",
            Self::E3MultirateOcclusionRecovery => "e3_multirate_occlusion_recovery",
            Self::E3FalseProposalRejection => "e3_false_proposal_rejection",
            Self::E4EyeInHandContourFollow => "e4_eye_in_hand_contour_follow",
            Self::E4OpenLoopBaseline => "e4_open_loop_baseline",
            Self::E4OcclusionHoldStop => "e4_occlusion_hold_stop",
            Self::E4HarshPhotometric => "e4_harsh_photometric",
            Self::E4PhotometricMetallicGlare => "e4_photometric_metallic_glare",
            Self::E4PhotometricCrossPolarized => "e4_photometric_cross_polarized",
            Self::E4ServoLagBurstLoss => "e4_servo_lag_burst_loss",
            Self::E4UncertaintyAblation => "e4_uncertainty_ablation",
            Self::E5TiltedPlaneLaser => "e5_tilted_plane_laser",
            Self::E5CurvedSurfaceSeam => "e5_curved_surface_seam",
            Self::E5LaserCalibMismatch => "e5_laser_calib_mismatch",
            Self::E5GrazingRayGuard => "e5_grazing_ray_guard",
            Self::E5LapJointLaser => "e5_lap_joint_laser",
            Self::E5FilletCornerLaser => "e5_fillet_corner_laser",
            Self::E5VariableGapAdaptiveSpeed => "e5_variable_gap_adaptive_speed",
            Self::E5BlindSearchAndLock => "e5_blind_search_and_lock",
            Self::E5OverheadGuidedLaserLock => "e5_overhead_guided_laser_lock",
            Self::E5CrossSensorCalibWatchdog => "e5_cross_sensor_calib_watchdog",
            Self::E5SpatterAndMovingSeam => "e5_spatter_and_moving_seam",
            Self::E4ActiveGlareAvoidance => "e4_active_glare_avoidance",
            Self::E6PriorGuidedAcquisitionMoved => "e6_prior_guided_acquisition_moved",
            Self::E6PriorGuidedAcquisitionScaled => "e6_prior_guided_acquisition_scaled",
            Self::G1PoseReachReference => "g1_pose_reach_reference",
            Self::G1PoseReachNominal => "g1_pose_reach_nominal",
            Self::G1PoseReachCalibMismatch => "g1_pose_reach_calib_mismatch",
            Self::G1PoseReachLatency => "g1_pose_reach_latency",
            Self::G1PoseReachWideStart => "g1_pose_reach_wide_start",
        }
    }

    /// Legacy slugs still accepted on input (CLI, HTTP API, JSON) and the canonical slug
    /// each one maps to. [`Self::slug`] never returns a legacy slug.
    pub const LEGACY_SLUGS: [(&'static str, &'static str); 3] = [
        ("e5_active_glare_avoidance", "e4_active_glare_avoidance"),
        ("e6_teach_repeat_rigid", "e6_prior_guided_acquisition_moved"),
        (
            "e6_teach_repeat_variant",
            "e6_prior_guided_acquisition_scaled",
        ),
    ];

    /// Parse a scenario slug; legacy slugs in [`Self::LEGACY_SLUGS`] are accepted as aliases.
    #[must_use]
    pub fn from_slug(s: &str) -> Option<Self> {
        match s {
            "e0_pbvs_converge" => Some(Self::E0PbvsConverge),
            "e0_ibvs_converge" => Some(Self::E0IbvsConverge),
            "e0_line_follow_disturbance" => Some(Self::E0LineFollowDisturbance),
            "e0_calibration_mismatch" => Some(Self::E0CalibrationMismatch),
            "e0_lost_observation_stop" => Some(Self::E0LostObservationStop),
            "e1_external_line_open_loop" => Some(Self::E1ExternalLineOpenLoop),
            "e2_unknown_contour_suite" => Some(Self::E2UnknownContourSuite),
            "e2_hybrid_textured_ablation" => Some(Self::E2HybridTexturedAblation),
            "e3_dynamic_constant_velocity" => Some(Self::E3DynamicConstantVelocity),
            "e3_dynamic_sinusoidal" => Some(Self::E3DynamicSinusoidal),
            "e3_multirate_occlusion_recovery" => Some(Self::E3MultirateOcclusionRecovery),
            "e3_false_proposal_rejection" => Some(Self::E3FalseProposalRejection),
            "e4_eye_in_hand_contour_follow" => Some(Self::E4EyeInHandContourFollow),
            "e4_open_loop_baseline" => Some(Self::E4OpenLoopBaseline),
            "e4_occlusion_hold_stop" => Some(Self::E4OcclusionHoldStop),
            "e4_harsh_photometric" => Some(Self::E4HarshPhotometric),
            "e4_photometric_metallic_glare" => Some(Self::E4PhotometricMetallicGlare),
            "e4_photometric_cross_polarized" => Some(Self::E4PhotometricCrossPolarized),
            "e4_servo_lag_burst_loss" => Some(Self::E4ServoLagBurstLoss),
            "e4_uncertainty_ablation" => Some(Self::E4UncertaintyAblation),
            "e5_tilted_plane_laser" => Some(Self::E5TiltedPlaneLaser),
            "e5_curved_surface_seam" => Some(Self::E5CurvedSurfaceSeam),
            "e5_laser_calib_mismatch" => Some(Self::E5LaserCalibMismatch),
            "e5_grazing_ray_guard" => Some(Self::E5GrazingRayGuard),
            "e5_lap_joint_laser" => Some(Self::E5LapJointLaser),
            "e5_fillet_corner_laser" => Some(Self::E5FilletCornerLaser),
            "e5_variable_gap_adaptive_speed" => Some(Self::E5VariableGapAdaptiveSpeed),
            "e5_blind_search_and_lock" => Some(Self::E5BlindSearchAndLock),
            "e5_overhead_guided_laser_lock" => Some(Self::E5OverheadGuidedLaserLock),
            "e5_cross_sensor_calib_watchdog" => Some(Self::E5CrossSensorCalibWatchdog),
            "e5_spatter_and_moving_seam" => Some(Self::E5SpatterAndMovingSeam),
            "e4_active_glare_avoidance" | "e5_active_glare_avoidance" => {
                Some(Self::E4ActiveGlareAvoidance)
            }
            "e6_prior_guided_acquisition_moved" | "e6_teach_repeat_rigid" => {
                Some(Self::E6PriorGuidedAcquisitionMoved)
            }
            "e6_prior_guided_acquisition_scaled" | "e6_teach_repeat_variant" => {
                Some(Self::E6PriorGuidedAcquisitionScaled)
            }
            "g1_pose_reach_reference" => Some(Self::G1PoseReachReference),
            "g1_pose_reach_nominal" => Some(Self::G1PoseReachNominal),
            "g1_pose_reach_calib_mismatch" => Some(Self::G1PoseReachCalibMismatch),
            "g1_pose_reach_latency" => Some(Self::G1PoseReachLatency),
            "g1_pose_reach_wide_start" => Some(Self::G1PoseReachWideStart),
            _ => None,
        }
    }

    /// Whether this is a pose-reach (G1) scenario, run by `crate::pose_reach`.
    #[must_use]
    pub const fn is_pose_reach(self) -> bool {
        matches!(
            self,
            Self::G1PoseReachReference
                | Self::G1PoseReachNominal
                | Self::G1PoseReachCalibMismatch
                | Self::G1PoseReachLatency
                | Self::G1PoseReachWideStart
        )
    }

    /// Whether this scenario executes the E5 3D calibrated laser-stripe runner.
    #[must_use]
    pub const fn is_e5_laser(self) -> bool {
        matches!(
            self,
            Self::E5TiltedPlaneLaser
                | Self::E5CurvedSurfaceSeam
                | Self::E5LaserCalibMismatch
                | Self::E5GrazingRayGuard
                | Self::E5LapJointLaser
                | Self::E5FilletCornerLaser
                | Self::E5VariableGapAdaptiveSpeed
                | Self::E5BlindSearchAndLock
                | Self::E5OverheadGuidedLaserLock
                | Self::E5CrossSensorCalibWatchdog
                | Self::E5SpatterAndMovingSeam
        )
    }
}

/// Visual controller mode selected for a run.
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

/// Human-readable metadata for scenario listing.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ScenarioDescriptor {
    /// Scenario ID.
    pub id: ScenarioId,
    /// CLI/API slug.
    pub slug: String,
    /// Display title.
    pub title: String,
    /// Short summary.
    pub description: String,
    /// Evidence fidelity tier.
    pub fidelity: FidelityTier,
    /// Default controller mode.
    pub default_controller: ControllerMode,
    /// Whether this preset belongs to primary experiments or the engineering regression suite.
    #[serde(default)]
    pub category: ScenarioCategory,
    /// Experiment family (`"E0"` … `"E6"`, `"G1"`).
    #[serde(default)]
    pub experiment: String,
    /// What the experiment family studies, in a few words (for grouping in a picker).
    #[serde(default)]
    pub experiment_title: String,
    /// Short facets for filtering and at-a-glance reading: the sensor, open or closed loop,
    /// and notable conditions (moving part, safe stop, guidance law choice).
    #[serde(default)]
    pub tags: Vec<String>,
    /// Plain-language statement of what the robot is trying to achieve and why it is hard.
    #[serde(default)]
    pub goal: String,
    /// Human-readable pass criteria generated from the preset [`AcceptanceGate`].
    #[serde(default)]
    pub success_criteria: Vec<String>,
    /// Ordered processing chain the scenario actually runs.
    #[serde(default)]
    pub pipeline: Vec<PipelineStage>,
    /// One sentence describing how observations are produced.
    #[serde(default)]
    pub fidelity_note: String,
    /// Guidance laws this scenario can be run with (empty unless it is a pose-reach scenario).
    #[serde(default)]
    pub guidance_laws: Vec<GuidanceLawInfo>,
    /// Law used when a run request names none (pose-reach scenarios only).
    #[serde(default)]
    pub default_guidance_law: Option<GuidanceLawKind>,
    /// Declared final-pose tolerance (pose-reach scenarios only).
    #[serde(default)]
    pub pose_tolerance: Option<PoseTolerance>,
}

/// A guidance law a pose-reach scenario supports, for display.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct GuidanceLawInfo {
    /// Identifier accepted as `guidance_law` in run requests.
    pub id: GuidanceLawKind,
    /// Short display name.
    pub label: String,
    /// One-sentence description.
    pub description: String,
    /// Whether the estimator switch changes this law's behaviour.
    pub supports_estimator: bool,
}

/// Display metadata of every guidance law, in comparison order.
#[must_use]
pub fn guidance_law_catalog() -> Vec<GuidanceLawInfo> {
    GuidanceLawKind::ALL
        .into_iter()
        .map(|k| GuidanceLawInfo {
            id: k,
            label: k.label().to_owned(),
            description: k.description().to_owned(),
            supports_estimator: k.supports_estimator(),
        })
        .collect()
}

/// Position of a [`PipelineStage`] in the camera-to-robot processing chain.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PipelineStageKind {
    /// Image / feature acquisition.
    Camera,
    /// Measurement extraction from the acquired data.
    Perception,
    /// State estimation between perception and control.
    Estimator,
    /// Motion command computation.
    Controller,
    /// Actuator / robot model executing the command.
    Robot,
}

/// One stage of the processing chain a scenario runs.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PipelineStage {
    /// Stage position in the chain.
    pub stage: PipelineStageKind,
    /// Short display name.
    pub label: String,
    /// One-sentence description of what this stage does in this scenario.
    pub detail: String,
}

/// A scheduled perturbation of a run on the simulation time axis.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ScenarioEvent {
    /// Machine-readable kind (`"disturbance"`, `"dropout"`, `"motion"`).
    pub kind: String,
    /// Human-readable description.
    pub label: String,
    /// Start time (s).
    pub t_start_s: f64,
    /// End time (s) for windows; `None` for instantaneous events.
    pub t_end_s: Option<f64>,
}

/// Acceptance criteria evaluated by `vg-eval` at the end of a run.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct AcceptanceGate {
    /// Maximum acceptable cross-track RMS (mm).
    pub max_cross_track_rms_mm: Option<f64>,
    /// Maximum acceptable final position error (mm) for setpoint tasks.
    pub max_final_pos_mm: Option<f64>,
    /// Maximum acceptable yaw / normal orientation RMS (deg).
    pub max_yaw_rms_deg: Option<f64>,
    /// Maximum acceptable stand-off RMS (mm) for 3D laser surface following.
    #[serde(default)]
    pub max_standoff_rms_mm: Option<f64>,
    /// Require the controller to enter `Stopped` before the run ends (loss-safety test).
    pub expect_stopped: bool,
}

impl Default for AcceptanceGate {
    fn default() -> Self {
        Self {
            max_cross_track_rms_mm: Some(2.5),
            max_final_pos_mm: None,
            max_yaw_rms_deg: Some(3.0),
            max_standoff_rms_mm: None,
            expect_stopped: false,
        }
    }
}

const fn default_true() -> bool {
    true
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
    /// External initial acquisition mode (classical Otsu, coarse mask, or hybrid prior->subpixel).
    #[serde(default)]
    pub external_prior_mode: ExternalPriorMode,
    /// Deliberate unmodeled laser light-sheet calibration mismatch (E5).
    #[serde(default)]
    pub laser_mismatch: LaserCalibrationMismatch,
    /// Pose-reach task and guidance-law selection (G1 scenarios only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pose_reach: Option<PoseReachSpec>,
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
    /// Pass/fail gate.
    pub gate: AcceptanceGate,
}

impl ScenarioConfig {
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

    /// Construct the canonical default configuration for `id`.
    #[must_use]
    pub fn preset(id: ScenarioId) -> Self {
        let base_e0 = |id, seed, duration_s, controller, gate| Self {
            id,
            fidelity: FidelityTier::Analytical,
            seed,
            dt_s: 0.01,
            duration_s,
            controller,
            initial_offset_mm_deg: [35.0, -25.0, 40.0, 12.0],
            initial_object_pose: Pose2D::identity(),
            object_motion: ObjectMotion::Static,
            timing: TimingPerturbations::default(),
            calibration_mismatch: CalibrationMismatch::default(),
            actuator: ActuatorLimits::default(),
            pbvs: PbvsConfig::default(),
            ibvs: IbvsConfig::default(),
            contour: ContourControlConfig::default(),
            shape_preset: ShapePreset::StraightEdge,
            contour_offset_mm: 0.0,
            render_occlusion_window: None,
            render: RenderConfig::default(),
            global_reloc_fps: 0.0,
            global_reloc_delay_s: 0.08,
            inject_false_proposals: false,
            external_prior_mode: ExternalPriorMode::default(),
            laser_mismatch: LaserCalibrationMismatch::default(),
            pose_reach: None,
            surface_3d: None,
            laser: LaserRunConfig::default(),
            stereo_rig: StereoRigMode::default(),
            stereo_mismatch: StereoCalibrationMismatch::default(),
            part_elevation_mm: 0.0,
            part_tilt_deg: [0.0, 0.0],
            reject_glare_stations: true,
            custom_title: None,
            custom_scene: None,
            gate,
        };
        let base_g1 = |id, seed, fidelity| {
            let spec = PoseReachSpec::default();
            Self {
                fidelity,
                initial_offset_mm_deg: [0.0; 4],
                shape_preset: ShapePreset::BracketL,
                gate: AcceptanceGate {
                    max_cross_track_rms_mm: None,
                    max_final_pos_mm: Some(spec.tolerance.pos_mm),
                    max_yaw_rms_deg: None,
                    max_standoff_rms_mm: None,
                    expect_stopped: false,
                },
                pose_reach: Some(spec),
                // Same gain as PBVS and the hybrid law; light damping so that the weakly
                // observable tilt/translation direction is not slowed down.
                ibvs: IbvsConfig {
                    gain: 2.5,
                    interaction_damping: 0.005,
                    ..IbvsConfig::default()
                },
                ..base_e0(
                    id,
                    seed,
                    5.0,
                    ControllerMode::Pbvs,
                    AcceptanceGate::default(),
                )
            }
        };

        match id {
            ScenarioId::E0PbvsConverge => base_e0(
                id,
                101,
                3.0,
                ControllerMode::Pbvs,
                AcceptanceGate {
                    max_cross_track_rms_mm: None,
                    max_final_pos_mm: Some(0.5),
                    max_yaw_rms_deg: None,
                    max_standoff_rms_mm: None,
                    expect_stopped: false,
                },
            ),
            ScenarioId::E0IbvsConverge => base_e0(
                id,
                102,
                4.2,
                ControllerMode::Ibvs,
                AcceptanceGate {
                    max_cross_track_rms_mm: None,
                    max_final_pos_mm: Some(0.8),
                    max_yaw_rms_deg: None,
                    max_standoff_rms_mm: None,
                    expect_stopped: false,
                },
            ),
            ScenarioId::E0LineFollowDisturbance => Self {
                initial_offset_mm_deg: [-80.0, 4.0, 0.0, 2.0],
                object_motion: ObjectMotion::StepShift {
                    at_s: 1.4,
                    delta_x_mm: 0.0,
                    delta_y_mm: 6.0,
                    delta_yaw_deg: 2.5,
                },
                timing: TimingPerturbations {
                    delay_s: 0.02,
                    ..TimingPerturbations::default()
                },
                ..base_e0(
                    id,
                    103,
                    3.6,
                    ControllerMode::ContourClosedLoop,
                    AcceptanceGate {
                        max_cross_track_rms_mm: Some(1.6),
                        max_final_pos_mm: None,
                        max_yaw_rms_deg: Some(1.5),
                        max_standoff_rms_mm: None,
                        expect_stopped: false,
                    },
                )
            },
            ScenarioId::E0CalibrationMismatch => Self {
                initial_offset_mm_deg: [-70.0, 0.0, 0.0, 0.0],
                calibration_mismatch: CalibrationMismatch {
                    eih_dx_mm: 0.0,
                    eih_dy_mm: 3.0,
                    eih_dz_mm: 0.0,
                    eih_dyaw_deg: 1.5,
                },
                ..base_e0(
                    id,
                    104,
                    3.0,
                    ControllerMode::ContourClosedLoop,
                    AcceptanceGate {
                        max_cross_track_rms_mm: Some(5.0),
                        max_final_pos_mm: None,
                        max_yaw_rms_deg: Some(3.0),
                        max_standoff_rms_mm: None,
                        expect_stopped: false,
                    },
                )
            },
            ScenarioId::E0LostObservationStop => Self {
                initial_offset_mm_deg: [-60.0, 0.0, 0.0, 0.0],
                timing: TimingPerturbations {
                    dropout_windows: vec![(0.8, 2.5)],
                    ..TimingPerturbations::default()
                },
                ..base_e0(
                    id,
                    105,
                    2.5,
                    ControllerMode::ContourClosedLoop,
                    AcceptanceGate {
                        max_cross_track_rms_mm: None,
                        max_final_pos_mm: None,
                        max_yaw_rms_deg: None,
                        max_standoff_rms_mm: None,
                        expect_stopped: true,
                    },
                )
            },
            ScenarioId::E1ExternalLineOpenLoop => Self {
                fidelity: FidelityTier::SyntheticImage,
                initial_offset_mm_deg: [0.0; 4],
                initial_object_pose: Pose2D::from_mm_deg(10.0, -14.0, 16.0),
                shape_preset: ShapePreset::StraightEdge,
                ..base_e0(
                    id,
                    201,
                    2.8,
                    ControllerMode::OpenLoopBaseline,
                    AcceptanceGate {
                        max_cross_track_rms_mm: Some(0.5),
                        max_final_pos_mm: None,
                        max_yaw_rms_deg: Some(1.5),
                        max_standoff_rms_mm: None,
                        expect_stopped: false,
                    },
                )
            },
            ScenarioId::E2UnknownContourSuite => {
                let mut base = base_e0(
                    id,
                    202,
                    1.0,
                    ControllerMode::OpenLoopBaseline,
                    AcceptanceGate {
                        max_cross_track_rms_mm: Some(1.0),
                        max_final_pos_mm: None,
                        max_yaw_rms_deg: Some(4.0),
                        max_standoff_rms_mm: None,
                        expect_stopped: false,
                    },
                );
                base.fidelity = FidelityTier::SyntheticImage;
                base.initial_offset_mm_deg = [0.0; 4];
                base.initial_object_pose = Pose2D::from_mm_deg(8.0, -6.0, 14.0);
                base.shape_preset = ShapePreset::Kidney;
                base.contour_offset_mm = -3.0;
                base.contour = ContourControlConfig {
                    nominal_speed_m_s: 0.04,
                    desired_lateral_offset_mm: -3.0,
                    gain_lateral: 5.0,
                    gain_yaw: 6.5,
                    curvature_slowdown_mm: 35.0,
                    ..ContourControlConfig::default()
                };
                base
            }
            ScenarioId::E2HybridTexturedAblation => {
                let mut base = Self::preset(ScenarioId::E4EyeInHandContourFollow);
                base.id = id;
                base.seed = 203;
                base.duration_s = 3.2;
                base.controller = ControllerMode::OpenLoopBaseline;
                base.object_motion = ObjectMotion::Static;
                base.initial_object_pose = Pose2D::from_mm_deg(8.0, -6.0, 14.0);
                base.contour_offset_mm = 0.0;
                base.external_prior_mode = ExternalPriorMode::HybridSubpixelFromPrior;
                base.render = RenderConfig {
                    bg_dn: 62.0,
                    fg_dn: 162.0,
                    edge_sigma_mm: 0.34,
                    grad_x_dn_per_m: 15.0,
                    noise_std_dn: 6.5,
                    occlusion_rect_px: None,
                    fg_texture_amp_dn: 14.0,
                    bg_texture_amp_dn: 22.0,
                    texture_freq_per_mm: 0.24,
                    glare_spots: Vec::new(),
                    motion_blur_samples: 1,
                    shading: Shading::Lit,
                    photometric: Default::default(),
                };
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(0.55),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(3.0),
                    max_standoff_rms_mm: None,
                    expect_stopped: false,
                };
                base
            }
            ScenarioId::E3DynamicConstantVelocity => {
                let mut base = Self::preset(ScenarioId::E4EyeInHandContourFollow);
                base.id = id;
                base.seed = 301;
                base.object_motion = ObjectMotion::ConstantVelocity {
                    vx_mm_s: 8.0,
                    vy_mm_s: -5.0,
                    omega_deg_s: 1.5,
                };
                base.timing = TimingPerturbations {
                    camera_fps: 25.0,
                    delay_s: 0.04,
                    ..TimingPerturbations::default()
                };
                base.contour.use_delay_filter = true;
                base.contour.nominal_speed_m_s = 0.038;
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(1.2),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(3.0),
                    max_standoff_rms_mm: None,
                    expect_stopped: false,
                };
                base
            }
            ScenarioId::E3DynamicSinusoidal => {
                let mut base = Self::preset(ScenarioId::E4EyeInHandContourFollow);
                base.id = id;
                base.seed = 302;
                base.object_motion = ObjectMotion::Sinusoidal {
                    amp_y_mm: 6.5,
                    freq_hz: 0.35,
                    start_s: 0.4,
                };
                base.timing = TimingPerturbations {
                    camera_fps: 25.0,
                    delay_s: 0.035,
                    jitter_s: 0.008,
                    ..TimingPerturbations::default()
                };
                base.contour.use_delay_filter = true;
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(1.5),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(3.2),
                    max_standoff_rms_mm: None,
                    expect_stopped: false,
                };
                base
            }
            ScenarioId::E3MultirateOcclusionRecovery => {
                let mut base = Self::preset(ScenarioId::E4EyeInHandContourFollow);
                base.id = id;
                base.seed = 303;
                base.duration_s = 4.0;
                base.object_motion = ObjectMotion::StepShift {
                    at_s: 1.05,
                    delta_x_mm: 14.0,
                    delta_y_mm: 16.0,
                    delta_yaw_deg: 12.0,
                };
                base.render_occlusion_window = Some((0.85, 1.35));
                base.global_reloc_fps = 4.0;
                base.global_reloc_delay_s = 0.08;
                base.contour.use_delay_filter = true;
                base.contour.safety.max_dropout_s = 1.2;
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(7.5),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(6.0),
                    max_standoff_rms_mm: None,
                    expect_stopped: false,
                };
                base
            }
            ScenarioId::E3FalseProposalRejection => {
                let mut base = Self::preset(ScenarioId::E4EyeInHandContourFollow);
                base.id = id;
                base.seed = 304;
                base.global_reloc_fps = 3.0;
                base.global_reloc_delay_s = 0.08;
                base.inject_false_proposals = true;
                base.contour.use_delay_filter = true;
                base
            }
            ScenarioId::E4EyeInHandContourFollow => Self {
                fidelity: FidelityTier::SyntheticImage,
                initial_offset_mm_deg: [0.0; 4],
                initial_object_pose: Pose2D::from_mm_deg(6.0, -5.0, 12.0),
                object_motion: ObjectMotion::StepShift {
                    at_s: 2.0,
                    delta_x_mm: 0.0,
                    delta_y_mm: 4.5,
                    delta_yaw_deg: 2.0,
                },
                timing: TimingPerturbations {
                    camera_fps: 20.0,
                    delay_s: 0.015,
                    ..TimingPerturbations::default()
                },
                shape_preset: ShapePreset::Kidney,
                contour: ContourControlConfig {
                    nominal_speed_m_s: 0.04,
                    gain_lateral: 5.0,
                    gain_yaw: 6.5,
                    curvature_slowdown_mm: 35.0,
                    ..ContourControlConfig::default()
                },
                ..base_e0(
                    id,
                    401,
                    4.5,
                    ControllerMode::ContourClosedLoop,
                    AcceptanceGate {
                        max_cross_track_rms_mm: Some(1.0),
                        max_final_pos_mm: None,
                        // 3.0 until ADR 0012: the flat model averaged 2.96 deg over 10 seeds (max 2.98),
                        // the lit model 3.05 deg. The gate sat on the measured value, not above it.
                        max_yaw_rms_deg: Some(3.5),
                        max_standoff_rms_mm: None,
                        expect_stopped: false,
                    },
                )
            },
            ScenarioId::E4OpenLoopBaseline => Self {
                id,
                controller: ControllerMode::OpenLoopBaseline,
                gate: AcceptanceGate {
                    max_cross_track_rms_mm: None,
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: None,
                    max_standoff_rms_mm: None,
                    expect_stopped: false,
                },
                ..Self::preset(ScenarioId::E4EyeInHandContourFollow)
            },
            ScenarioId::E4OcclusionHoldStop => Self {
                id,
                seed: 403,
                duration_s: 2.5,
                object_motion: ObjectMotion::Static,
                render_occlusion_window: Some((0.8, 2.5)),
                gate: AcceptanceGate {
                    max_cross_track_rms_mm: None,
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: None,
                    max_standoff_rms_mm: None,
                    expect_stopped: true,
                },
                ..Self::preset(ScenarioId::E4EyeInHandContourFollow)
            },
            ScenarioId::E4HarshPhotometric => Self {
                id,
                seed: 404,
                render: RenderConfig {
                    bg_dn: 78.0,
                    fg_dn: 136.0,
                    edge_sigma_mm: 0.34,
                    grad_x_dn_per_m: 35.0,
                    noise_std_dn: 4.5,
                    occlusion_rect_px: None,
                    fg_texture_amp_dn: 9.0,
                    bg_texture_amp_dn: 7.0,
                    texture_freq_per_mm: 0.18,
                    glare_spots: vec![
                        GlareSpot {
                            center_obj_mm: [28.0, 18.0],
                            radius_mm: 10.0,
                            peak_dn: 215.0,
                            specular_lobe_rad: None,
                        },
                        GlareSpot {
                            center_obj_mm: [-22.0, -14.0],
                            radius_mm: 8.5,
                            peak_dn: 205.0,
                            specular_lobe_rad: None,
                        },
                    ],
                    motion_blur_samples: 3,
                    shading: Shading::Lit,
                    photometric: Default::default(),
                },
                ..Self::preset(ScenarioId::E4EyeInHandContourFollow)
            },
            ScenarioId::E4PhotometricMetallicGlare => Self {
                id,
                seed: 407,
                render: RenderConfig {
                    shading: Shading::Photometric,
                    photometric: PhotometricConfig {
                        part_material: PhotometricMaterialPreset::BrushedSteel,
                        table_material: PhotometricMaterialPreset::AnodizedDark,
                        light_rig: PhotometricLightRig::CoaxialRing,
                        polarization: PhotometricPolarization::Unpolarized,
                        total_optical_power_w: 0.85,
                        ..PhotometricConfig::default()
                    },
                    ..RenderConfig::default()
                },
                gate: AcceptanceGate {
                    max_cross_track_rms_mm: None,
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: None,
                    max_standoff_rms_mm: None,
                    expect_stopped: false,
                },
                ..Self::preset(ScenarioId::E4EyeInHandContourFollow)
            },
            ScenarioId::E4PhotometricCrossPolarized => Self {
                id,
                seed: 408,
                render: RenderConfig {
                    shading: Shading::Photometric,
                    photometric: PhotometricConfig {
                        part_material: PhotometricMaterialPreset::BrushedSteel,
                        table_material: PhotometricMaterialPreset::AnodizedDark,
                        light_rig: PhotometricLightRig::CoaxialRing,
                        polarization: PhotometricPolarization::CrossPolarized,
                        total_optical_power_w: 0.85,
                        ..PhotometricConfig::default()
                    },
                    ..RenderConfig::default()
                },
                gate: AcceptanceGate {
                    max_cross_track_rms_mm: Some(0.55),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(4.0),
                    max_standoff_rms_mm: None,
                    expect_stopped: false,
                },
                ..Self::preset(ScenarioId::E4EyeInHandContourFollow)
            },
            ScenarioId::E4ServoLagBurstLoss => Self {
                id,
                seed: 405,
                actuator: ActuatorLimits {
                    tau_servo_s: 0.035,
                    command_delay_steps: 2,
                    repeatability_std_rad: 1.5e-4,
                    joint_bias_rad: vec![0.0; 6],
                    ..ActuatorLimits::default()
                },
                timing: TimingPerturbations {
                    camera_fps: 20.0,
                    delay_s: 0.0,
                    jitter_s: 0.0,
                    dropout_windows: Vec::new(),
                    random_dropout_prob: 0.0,
                    pixel_noise_std_px: 0.15,
                    pipeline_latency: Some(PipelineLatencyModel {
                        exposure_s: 0.008,
                        readout_transfer_s: 0.004,
                        inference_mean_s: 0.018,
                        inference_jitter_s: 0.004,
                        transport_s: 0.003,
                    }),
                    burst_drop: Some(BurstDropModel {
                        enter_drop_prob: 0.08,
                        recover_prob: 0.50,
                    }),
                    clock_offset_s: 0.0,
                    clock_drift_ppm: 0.0,
                },
                ..Self::preset(ScenarioId::E4EyeInHandContourFollow)
            },
            ScenarioId::E4UncertaintyAblation => {
                let mut base = Self::preset(ScenarioId::E4EyeInHandContourFollow);
                base.id = id;
                base.seed = 406;
                base.object_motion = ObjectMotion::Static;
                base.contour.uncertainty_policy = UncertaintyPolicy::CovarianceAware;
                base.contour.prior_sigma_lat_mm = 0.9;
                base.contour.uncertainty_slowdown_per_mm = 1.2;
                base.render = RenderConfig {
                    bg_dn: 80.0,
                    fg_dn: 130.0,
                    edge_sigma_mm: 0.34,
                    grad_x_dn_per_m: 30.0,
                    noise_std_dn: 8.5,
                    occlusion_rect_px: None,
                    fg_texture_amp_dn: 9.0,
                    bg_texture_amp_dn: 7.0,
                    texture_freq_per_mm: 0.18,
                    glare_spots: vec![
                        GlareSpot {
                            center_obj_mm: [34.0, 35.0],
                            radius_mm: 7.5,
                            peak_dn: 235.0,
                            specular_lobe_rad: None,
                        },
                        GlareSpot {
                            center_obj_mm: [44.0, 5.0],
                            radius_mm: 7.5,
                            peak_dn: 235.0,
                            specular_lobe_rad: None,
                        },
                    ],
                    motion_blur_samples: 3,
                    shading: Shading::Lit,
                    photometric: Default::default(),
                };
                base
            }
            ScenarioId::E5TiltedPlaneLaser => {
                let mut base = Self::preset(ScenarioId::E4EyeInHandContourFollow);
                base.id = id;
                base.seed = 501;
                base.duration_s = 3.2;
                base.object_motion = ObjectMotion::Static;
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(0.60),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(2.5),
                    max_standoff_rms_mm: Some(0.60),
                    expect_stopped: false,
                };
                base
            }
            ScenarioId::E5CurvedSurfaceSeam => {
                let mut base = Self::preset(ScenarioId::E5TiltedPlaneLaser);
                base.id = id;
                base.seed = 502;
                base.duration_s = 3.5;
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(1.0),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(3.5),
                    max_standoff_rms_mm: Some(1.0),
                    expect_stopped: false,
                };
                base
            }
            ScenarioId::E5LaserCalibMismatch => {
                let mut base = Self::preset(ScenarioId::E5TiltedPlaneLaser);
                base.id = id;
                base.seed = 503;
                base.laser_mismatch = LaserCalibrationMismatch {
                    normal_tilt_deg: 1.5,
                    offset_mm: 2.2,
                    force_grazing_incidence: false,
                };
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(6.0),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(6.0),
                    max_standoff_rms_mm: Some(1.0),
                    expect_stopped: false,
                };
                base
            }
            ScenarioId::E5GrazingRayGuard => {
                let mut base = Self::preset(ScenarioId::E5TiltedPlaneLaser);
                base.id = id;
                base.seed = 504;
                base.duration_s = 2.5;
                base.laser_mismatch = LaserCalibrationMismatch {
                    force_grazing_incidence: true,
                    ..LaserCalibrationMismatch::default()
                };
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: None,
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: None,
                    max_standoff_rms_mm: None,
                    expect_stopped: true,
                };
                base
            }
            ScenarioId::E5LapJointLaser => {
                let mut base = Self::preset(ScenarioId::E5TiltedPlaneLaser);
                base.id = id;
                base.seed = 506;
                base.duration_s = 3.4;
                base.laser.control.tool_lookahead_m = 0.025;
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(0.75),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(2.5),
                    max_standoff_rms_mm: Some(0.75),
                    expect_stopped: false,
                };
                base
            }
            ScenarioId::E5FilletCornerLaser => {
                let mut base = Self::preset(ScenarioId::E5TiltedPlaneLaser);
                base.id = id;
                base.seed = 507;
                base.duration_s = 3.4;
                base.laser.control.tool_lookahead_m = 0.025;
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(0.85),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(3.0),
                    max_standoff_rms_mm: Some(0.85),
                    expect_stopped: false,
                };
                base
            }
            ScenarioId::E5VariableGapAdaptiveSpeed => {
                let mut base = Self::preset(ScenarioId::E5TiltedPlaneLaser);
                base.id = id;
                base.seed = 508;
                base.duration_s = 4.2;
                base.laser.control.tool_lookahead_m = 0.018;
                base.laser.control.adaptive_speed_enabled = true;
                base.laser.control.nominal_groove_area_mm2 = 28.0;
                base.laser.control.min_speed_m_s = 0.014;
                base.laser.control.max_speed_m_s = 0.055;
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(1.60),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(4.5),
                    max_standoff_rms_mm: Some(0.95),
                    expect_stopped: false,
                };
                base
            }
            ScenarioId::E5BlindSearchAndLock => {
                let mut base = Self::preset(ScenarioId::E5TiltedPlaneLaser);
                base.id = id;
                base.seed = 509;
                base.duration_s = 5.4;
                base.laser.sensor_mode = LaserSensorMode::WristOnly;
                base.laser.initial_search_offset_mm_deg = [0.0, 92.0, 10.0, 6.0];
                base.laser.control.search_enabled = true;
                base.laser.control.search_sweep_amp_m = 0.105;
                base.laser.control.search_sweep_speed_m_s = 0.12;
                base.laser.control.search_timeout_s = 4.2;
                base.laser.control.lock_frames_required = 3;
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(0.80),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(3.0),
                    max_standoff_rms_mm: Some(0.80),
                    expect_stopped: false,
                };
                base
            }
            ScenarioId::E5OverheadGuidedLaserLock => {
                let mut base = Self::preset(ScenarioId::E5TiltedPlaneLaser);
                base.id = id;
                base.seed = 510;
                base.duration_s = 4.5;
                base.laser.sensor_mode = LaserSensorMode::OverheadGuided;
                base.laser.panel_pose_offset_mm_deg = [50.0, -78.0, 8.0];
                base.laser.control.search_enabled = true;
                base.laser.control.search_sweep_amp_m = 0.050;
                base.laser.control.search_sweep_speed_m_s = 0.095;
                base.laser.control.search_timeout_s = 3.8;
                base.laser.control.lock_frames_required = 3;
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(0.90),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(3.5),
                    max_standoff_rms_mm: Some(0.90),
                    expect_stopped: false,
                };
                base
            }
            ScenarioId::E5CrossSensorCalibWatchdog => {
                let mut base = Self::preset(ScenarioId::E5LaserCalibMismatch);
                base.id = id;
                base.seed = 511;
                base.duration_s = 2.8;
                base.laser.sensor_mode = LaserSensorMode::OverheadWatchdog;
                base.laser.control.watchdog_max_residual_px = 3.0;
                base.laser.control.watchdog_fault_frames = 3;
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: None,
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: None,
                    max_standoff_rms_mm: None,
                    expect_stopped: true,
                };
                base
            }
            ScenarioId::E5SpatterAndMovingSeam => {
                let mut base = Self::preset(ScenarioId::E5TiltedPlaneLaser);
                base.id = id;
                base.seed = 512;
                base.duration_s = 3.6;
                base.object_motion = ObjectMotion::ConstantVelocity {
                    vx_mm_s: 0.0,
                    vy_mm_s: 5.0,
                    omega_deg_s: 1.2,
                };
                base.laser.hazards = LaserRenderHazards {
                    ghost_reflection_strength: 0.55,
                    ghost_offset_px: 18.0,
                    spatter_blob_count: 6,
                    spatter_peak_dn: 230.0,
                };
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(1.65),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(3.5),
                    max_standoff_rms_mm: Some(1.0),
                    expect_stopped: false,
                };
                base
            }
            ScenarioId::E4ActiveGlareAvoidance => {
                let mut base = Self::preset(ScenarioId::E4EyeInHandContourFollow);
                base.id = id;
                base.seed = 505;
                base.duration_s = 3.8;
                base.object_motion = ObjectMotion::Static;
                base.contour.uncertainty_policy = UncertaintyPolicy::CovarianceAware;
                base.contour.prior_sigma_lat_mm = 0.6;
                base.contour.active_view.enabled = true;
                base.render = RenderConfig {
                    bg_dn: 90.0,
                    fg_dn: 150.0,
                    edge_sigma_mm: 0.34,
                    grad_x_dn_per_m: 25.0,
                    noise_std_dn: 5.0,
                    occlusion_rect_px: None,
                    fg_texture_amp_dn: 6.0,
                    bg_texture_amp_dn: 5.0,
                    texture_freq_per_mm: 0.18,
                    glare_spots: vec![
                        GlareSpot {
                            center_obj_mm: [6.0, 56.0],
                            radius_mm: 8.0,
                            peak_dn: 220.0,
                            specular_lobe_rad: Some(0.055),
                        },
                        GlareSpot {
                            center_obj_mm: [30.0, 40.0],
                            radius_mm: 15.0,
                            peak_dn: 360.0,
                            specular_lobe_rad: Some(0.055),
                        },
                        GlareSpot {
                            center_obj_mm: [44.5, 8.0],
                            radius_mm: 15.0,
                            peak_dn: 360.0,
                            specular_lobe_rad: Some(0.055),
                        },
                    ],
                    motion_blur_samples: 2,
                    shading: Shading::Lit,
                    photometric: Default::default(),
                };
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(0.90),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(10.0),
                    max_standoff_rms_mm: None,
                    expect_stopped: false,
                };
                base
            }
            ScenarioId::E6PriorGuidedAcquisitionMoved => {
                let mut base = Self::preset(ScenarioId::E4EyeInHandContourFollow);
                base.id = id;
                base.seed = 601;
                base.duration_s = 3.5;
                base.shape_preset = ShapePreset::Plate;
                base.initial_object_pose = Pose2D::from_mm_deg(18.0, -12.0, 14.0);
                base.object_motion = ObjectMotion::Static;
                base.contour_offset_mm = -2.5;
                base.contour.desired_lateral_offset_mm = -2.5;
                base.external_prior_mode = ExternalPriorMode::HybridSubpixelFromPrior;
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(0.55),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(4.0),
                    max_standoff_rms_mm: None,
                    expect_stopped: false,
                };
                base
            }
            ScenarioId::E6PriorGuidedAcquisitionScaled => {
                let mut base = Self::preset(ScenarioId::E4EyeInHandContourFollow);
                base.id = id;
                base.seed = 602;
                base.duration_s = 3.5;
                base.shape_preset = ShapePreset::PlateVariant;
                base.initial_object_pose = Pose2D::from_mm_deg(-6.0, 8.0, -9.0);
                base.object_motion = ObjectMotion::Static;
                base.contour_offset_mm = -2.5;
                base.contour.desired_lateral_offset_mm = -2.5;
                base.external_prior_mode = ExternalPriorMode::FrozenJsonPrior {
                    path: "assets/priors/e6_variant_prior.json".to_owned(),
                };
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(0.60),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(4.0),
                    max_standoff_rms_mm: None,
                    expect_stopped: false,
                };
                base
            }
            ScenarioId::G1PoseReachReference => base_g1(id, 701, FidelityTier::Analytical),
            ScenarioId::G1PoseReachNominal => base_g1(id, 702, FidelityTier::SyntheticImage),
            ScenarioId::G1PoseReachCalibMismatch => Self {
                calibration_mismatch: CalibrationMismatch {
                    eih_dx_mm: 2.0,
                    eih_dy_mm: -1.5,
                    eih_dz_mm: 3.0,
                    eih_dyaw_deg: 1.0,
                },
                ..base_g1(id, 703, FidelityTier::SyntheticImage)
            },
            ScenarioId::G1PoseReachLatency => Self {
                timing: TimingPerturbations {
                    pipeline_latency: Some(PipelineLatencyModel {
                        exposure_s: 0.004,
                        readout_transfer_s: 0.008,
                        inference_mean_s: 0.100,
                        inference_jitter_s: 0.020,
                        transport_s: 0.008,
                    }),
                    ..TimingPerturbations::default()
                },
                ..base_g1(id, 704, FidelityTier::SyntheticImage)
            },
            ScenarioId::G1PoseReachWideStart => {
                let mut cfg = base_g1(id, 705, FidelityTier::Analytical);
                cfg.duration_s = 8.0;
                if let Some(pr) = cfg.pose_reach.as_mut() {
                    pr.start_box = StartPoseBox {
                        xy_mm: 60.0,
                        z_mm: [-40.0, 120.0],
                        yaw_deg: 170.0,
                        tilt_deg: 12.0,
                    };
                }
                cfg
            }
        }
    }
}

/// Hand-written identity fields of one catalog entry; everything else in a
/// [`ScenarioDescriptor`] is derived from the scenario's preset configuration.
struct ScenarioHeader {
    id: ScenarioId,
    slug: String,
    title: String,
    description: String,
    fidelity: FidelityTier,
    default_controller: ControllerMode,
}

fn scenario_headers() -> Vec<ScenarioHeader> {
    vec![
        ScenarioHeader {
            id: ScenarioId::E0PbvsConverge,
            slug: ScenarioId::E0PbvsConverge.slug().to_owned(),
            title: "E0: PBVS Setpoint Convergence".to_owned(),
            description: "6-DOF Position-Based Visual Servoing from [35, -25, 40] mm, 12 deg offset onto a fixed planar 4-point target.".to_owned(),
            fidelity: FidelityTier::Analytical,
            default_controller: ControllerMode::Pbvs,
        },
        ScenarioHeader {
            id: ScenarioId::E0IbvsConverge,
            slug: ScenarioId::E0IbvsConverge.slug().to_owned(),
            title: "E0: IBVS Setpoint Convergence".to_owned(),
            description: "6-DOF Image-Based Visual Servoing using backprojected normalized rays and the 2N×6 interaction matrix.".to_owned(),
            fidelity: FidelityTier::Analytical,
            default_controller: ControllerMode::Ibvs,
        },
        ScenarioHeader {
            id: ScenarioId::E0LineFollowDisturbance,
            slug: ScenarioId::E0LineFollowDisturbance.slug().to_owned(),
            title: "E0: Line Following + Step Disturbance".to_owned(),
            description: "Tangential straight-edge following with 20 ms delay and a mid-run 6 mm / 2.5 deg workpiece step shift.".to_owned(),
            fidelity: FidelityTier::Analytical,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E0CalibrationMismatch,
            slug: ScenarioId::E0CalibrationMismatch.slug().to_owned(),
            title: "E0: Hand-Eye Calibration Mismatch".to_owned(),
            description: "Line following when true eye-in-hand camera differs from AssumedCalibration by 3 mm lateral and 1.5 deg yaw.".to_owned(),
            fidelity: FidelityTier::Analytical,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E0LostObservationStop,
            slug: ScenarioId::E0LostObservationStop.slug().to_owned(),
            title: "E0: Observation Loss Safety Hold -> Stop".to_owned(),
            description: "Verifies zero-velocity Hold followed by latched Stopped when camera frames drop out past max_dropout_s.".to_owned(),
            fidelity: FidelityTier::Analytical,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E1ExternalLineOpenLoop,
            slug: ScenarioId::E1ExternalLineOpenLoop.slug().to_owned(),
            title: "E1: External Line Guidance".to_owned(),
            description: "Synthetic (tier B) external camera image -> LsdDetector (LSD-like gradient line detector) -> calibrated pixel_to_plane path -> open-loop UR5e execution.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::OpenLoopBaseline,
        },
        ScenarioHeader {
            id: ScenarioId::E2UnknownContourSuite,
            slug: ScenarioId::E2UnknownContourSuite.slug().to_owned(),
            title: "E2: Unknown Planar Contour Suite".to_owned(),
            description: "Otsu + boundaries_of_mask + two-pass EdgeTracker + Curve::offset across Kidney, BracketL, PlateWithHole, and distractors.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::OpenLoopBaseline,
        },
        ScenarioHeader {
            id: ScenarioId::E2HybridTexturedAblation,
            slug: ScenarioId::E2HybridTexturedAblation.slug().to_owned(),
            title: "E2: Coarse-Prior-to-Subpixel Ablation".to_owned(),
            description: "Textured Kidney contour initialized from a simulated coarse region prior (perturbed ground truth) and locked onto subpixel edges via two-pass EdgeTracker; traced open-loop.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::OpenLoopBaseline,
        },
        ScenarioHeader {
            id: ScenarioId::E3DynamicConstantVelocity,
            slug: ScenarioId::E3DynamicConstantVelocity.slug().to_owned(),
            title: "E3: Dynamic Object Constant-Velocity Filter".to_owned(),
            description: "Moving/rotating Kidney (8, -5 mm/s, 1.5 deg/s) with 40 ms camera delay tracked via timestamp-aware linear edge Kalman filter.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E3DynamicSinusoidal,
            slug: ScenarioId::E3DynamicSinusoidal.slug().to_owned(),
            title: "E3: Dynamic Object Sinusoidal Jitter Filter".to_owned(),
            description: "Sinusoidally oscillating Kidney contour under 35 ms + 8 ms jitter compensated by linear edge filter velocity feedforward.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E3MultirateOcclusionRecovery,
            slug: ScenarioId::E3MultirateOcclusionRecovery.slug().to_owned(),
            title: "E3: Multirate Occlusion & ShapeMatcher Recovery".to_owned(),
            description: "0.5 s eye-in-hand occlusion + 21 mm / 12 deg part jump recovered via 4 Hz ShapeMatcher relocalization gated on live EdgeTracker pixels.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E3FalseProposalRejection,
            slug: ScenarioId::E3FalseProposalRejection.slug().to_owned(),
            title: "E3: False Global Proposal Rejection".to_owned(),
            description: "Injects adversarial global hypotheses into the slow relocalization queue to verify zero false recoveries.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E4EyeInHandContourFollow,
            slug: ScenarioId::E4EyeInHandContourFollow.slug().to_owned(),
            title: "E4: Eye-in-Hand Contour Following (Milestone)".to_owned(),
            description: "External acquisition of unseen Kidney contour + live 20 Hz eye-in-hand EdgeTracker closed-loop tracking under step disturbance.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E4OpenLoopBaseline,
            slug: ScenarioId::E4OpenLoopBaseline.slug().to_owned(),
            title: "E4: Open-Loop Contour Baseline".to_owned(),
            description: "Uncompensated open-loop reference baseline under identical initial acquisition and mid-run disturbance as E4 (no tracking gate).".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::OpenLoopBaseline,
        },
        ScenarioHeader {
            id: ScenarioId::E4OcclusionHoldStop,
            slug: ScenarioId::E4OcclusionHoldStop.slug().to_owned(),
            title: "E4: Image Occlusion Hold -> Stop".to_owned(),
            description: "Occludes rendered eye-in-hand camera frames mid-contour to verify EdgeTracker loss reporting and safe latched stop.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E4HarshPhotometric,
            slug: ScenarioId::E4HarshPhotometric.slug().to_owned(),
            title: "E4: Harsh Photometric Stress Baseline".to_owned(),
            description: "Low-contrast textured Kidney under localized saturated glare spots and exposure motion blur.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E4PhotometricMetallicGlare,
            slug: ScenarioId::E4PhotometricMetallicGlare.slug().to_owned(),
            title: "E4: Photometric Metallic Glare (Coaxial Unpolarized)".to_owned(),
            description: "Brushed-steel workpiece under unpolarized coaxial ring LED illumination with Conductor Fresnel glare, DoF, EMVA 1288 noise, and UR5e arm shadows (calib-light-physics).".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E4PhotometricCrossPolarized,
            slug: ScenarioId::E4PhotometricCrossPolarized.slug().to_owned(),
            title: "E4: Photometric Cross-Polarized Recovery".to_owned(),
            description: "Same physical brushed-steel coaxial ring cell with cross-polarized source/analyzer suppressing Conductor Fresnel specular glare.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E4ServoLagBurstLoss,
            slug: ScenarioId::E4ServoLagBurstLoss.slug().to_owned(),
            title: "E4: Servo Lag & Burst Loss Baseline".to_owned(),
            description: "Staged pipeline latency, Markov burst frame drops, 35 ms servo lag, and 2-step command delay.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E4UncertaintyAblation,
            slug: ScenarioId::E4UncertaintyAblation.slug().to_owned(),
            title: "E4: Covariance-Aware Glare Control".to_owned(),
            description: "Boundary glare saturation filtering + propagated TaskCovariance2D controlling speed, gain, and Mahalanobis gating.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E4ActiveGlareAvoidance,
            slug: ScenarioId::E4ActiveGlareAvoidance.slug().to_owned(),
            title: "E4: Active Viewpoint Glare Avoidance".to_owned(),
            description: "Modulates redundant camera pitch/roll inside a <=15 deg incidence cone to dodge directional specular glare lobes.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E5TiltedPlaneLaser,
            slug: ScenarioId::E5TiltedPlaneLaser.slug().to_owned(),
            title: "E5: Tilted Plane Laser-Seam Following".to_owned(),
            description: "Calibrated 20 Hz laser-stripe triangulation over a 9/-10 deg tilted V-groove plane with 6-DOF Darboux surface tracking.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E5CurvedSurfaceSeam,
            slug: ScenarioId::E5CurvedSurfaceSeam.slug().to_owned(),
            title: "E5: Curved Cylindrical Surface Seam".to_owned(),
            description: "3D laser-stripe surface tracking over a R=280 mm curved arch panel with 8 deg roll and sign-continuous normal estimation.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E5LaserCalibMismatch,
            slug: ScenarioId::E5LaserCalibMismatch.slug().to_owned(),
            title: "E5: Laser Plane Calibration Mismatch".to_owned(),
            description: "Quantifies observable 3D standoff/cross-track degradation under unmodeled 1.5 deg / 2.2 mm laser-sheet error.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E5GrazingRayGuard,
            slug: ScenarioId::E5GrazingRayGuard.slug().to_owned(),
            title: "E5: Grazing-Ray Conditioning Guard".to_owned(),
            description: "Rejects near-parallel ray/sheet samples via LaserProfileReject::GrazingRay and cleanly latches Hold -> Stopped.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E5LapJointLaser,
            slug: ScenarioId::E5LapJointLaser.slug().to_owned(),
            title: "E5: Lap Joint Step-Edge Tracking".to_owned(),
            description: "Detects a 4 mm overlapping sheet step root with demeaned plateau slopes and guides a trailing torch 25 mm behind the laser scan.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E5FilletCornerLaser,
            slug: ScenarioId::E5FilletCornerLaser.slug().to_owned(),
            title: "E5: T-Joint Fillet Corner Tracking".to_owned(),
            description: "Fits intersecting plates by two-line hinge regression to locate the fillet crease, orient along the angle bisector, and guide a trailing torch.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E5VariableGapAdaptiveSpeed,
            slug: ScenarioId::E5VariableGapAdaptiveSpeed.slug().to_owned(),
            title: "E5: S-Curve Variable-Gap Adaptive Speed".to_owned(),
            description: "Tracks a sinuous variable-depth groove while regulating feed speed inversely with measured groove cross-sectional area.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E5BlindSearchAndLock,
            slug: ScenarioId::E5BlindSearchAndLock.slug().to_owned(),
            title: "E5: Wrist-Only Blind Search & Lock".to_owned(),
            description: "Starts off-seam without seeing the groove, sweeps laterally with wrist laser alone until locked on, then tracks sub-millimetre.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E5OverheadGuidedLaserLock,
            slug: ScenarioId::E5OverheadGuidedLaserLock.slug().to_owned(),
            title: "E5: Overhead Camera + Wrist Laser Lock".to_owned(),
            description: "Localizes an out-of-wrist-FOV shifted panel from the overhead camera, executes coarse approach, locks onto the 3D seam, and tracks.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E5CrossSensorCalibWatchdog,
            slug: ScenarioId::E5CrossSensorCalibWatchdog.slug().to_owned(),
            title: "E5: Cross-Sensor Calibration Watchdog".to_owned(),
            description: "Detects unmodeled laser calibration drift by comparing wrist-triangulated 3D stripe points against the overhead image and stops safely.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E5SpatterAndMovingSeam,
            slug: ScenarioId::E5SpatterAndMovingSeam.slug().to_owned(),
            title: "E5: Spatter, Ghost Glare & Moving Seam".to_owned(),
            description: "Tracks a drifting, rotating tilted V-groove under specular ghost reflection and spatter blobs via 3D median filtering (F15).".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E6PriorGuidedAcquisitionMoved,
            slug: ScenarioId::E6PriorGuidedAcquisitionMoved.slug().to_owned(),
            title: "E6: Prior-Guided Acquisition (Moved Part)".to_owned(),
            description: "Acquires a plate moved by +18/-12 mm, +14 deg from a simulated coarse prior (perturbed ground truth) + subpixel EdgeTracker, then follows a -2.5 mm offset path closed-loop. No teach phase.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::E6PriorGuidedAcquisitionScaled,
            slug: ScenarioId::E6PriorGuidedAcquisitionScaled.slug().to_owned(),
            title: "E6: Prior-Guided Acquisition (Scaled Part)".to_owned(),
            description: "Acquires a scaled plate variant from a frozen simulated coarse prior file (perturbed ground truth) + subpixel EdgeTracker, then follows a -2.5 mm offset path closed-loop. No teach phase.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioHeader {
            id: ScenarioId::G1PoseReachReference,
            slug: ScenarioId::G1PoseReachReference.slug().to_owned(),
            title: "G1: Pose Reach — Analytical Reference".to_owned(),
            description: "Reach a camera pose relative to an L-bracket from a random imperfect start, with exact projected model points (0.15 px noise). Guidance law selectable: look-then-move, PBVS, IBVS, hybrid 2.5D.".to_owned(),
            fidelity: FidelityTier::Analytical,
            default_controller: ControllerMode::Pbvs,
        },
        ScenarioHeader {
            id: ScenarioId::G1PoseReachNominal,
            slug: ScenarioId::G1PoseReachNominal.slug().to_owned(),
            title: "G1: Pose Reach — Detected Part".to_owned(),
            description: "Same task with the part pose measured from rendered wrist-camera images by contour registration to the nominal outline. Guidance law selectable.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::Pbvs,
        },
        ScenarioHeader {
            id: ScenarioId::G1PoseReachCalibMismatch,
            slug: ScenarioId::G1PoseReachCalibMismatch.slug().to_owned(),
            title: "G1: Pose Reach — Hand-Eye Mismatch".to_owned(),
            description: "Detected-part pose reach when the camera is really mounted [2, -1.5, 3] mm and 1 deg away from the assumed hand-eye transform. Guidance law selectable.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::Pbvs,
        },
        ScenarioHeader {
            id: ScenarioId::G1PoseReachWideStart,
            slug: ScenarioId::G1PoseReachWideStart.slug().to_owned(),
            title: "G1: Pose Reach — Wide Start Box".to_owned(),
            description: "Analytical stress case: start up to 170 deg rotated about the optical axis, 60 mm off laterally, -40 to +120 mm in stand-off and 12 deg tilted, conditioned on the part being in view. Exposes each law's convergence basin.".to_owned(),
            fidelity: FidelityTier::Analytical,
            default_controller: ControllerMode::Pbvs,
        },
        ScenarioHeader {
            id: ScenarioId::G1PoseReachLatency,
            slug: ScenarioId::G1PoseReachLatency.slug().to_owned(),
            title: "G1: Pose Reach — Measurement Latency".to_owned(),
            description: "Detected-part pose reach with about 118 ms ± 20 ms between exposure and the measurement reaching the controller. Guidance law selectable, with or without the target pose filter.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::Pbvs,
        },
    ]
}

/// List all built-in scenarios with descriptions, goals, pass criteria and pipeline metadata.
#[must_use]
pub fn list_scenarios() -> Vec<ScenarioDescriptor> {
    scenario_headers()
        .into_iter()
        .map(|h| {
            let cfg = ScenarioConfig::preset(h.id);
            ScenarioDescriptor {
                experiment: h.id.experiment().to_owned(),
                experiment_title: h.id.experiment_title().to_owned(),
                tags: tags_for(&cfg),
                goal: scenario_goal(h.id).to_owned(),
                success_criteria: success_criteria_for(&cfg),
                pipeline: pipeline_for(&cfg),
                fidelity_note: fidelity_note_for(&cfg).to_owned(),
                guidance_laws: if cfg.pose_reach.is_some() {
                    guidance_law_catalog()
                } else {
                    Vec::new()
                },
                default_guidance_law: cfg.pose_reach.as_ref().map(|p| p.law),
                pose_tolerance: cfg.pose_reach.as_ref().map(|p| p.tolerance),
                id: h.id,
                slug: h.slug,
                title: h.title,
                description: h.description,
                fidelity: h.fidelity,
                default_controller: h.default_controller,
                category: h.id.category(),
            }
        })
        .collect()
}

/// Format a quantity with at most two decimals, keeping at least one (`1.0`, `0.55`).
fn fmt_num(v: f64) -> String {
    let s = format!("{v:.2}");
    match s.strip_suffix('0') {
        Some(trimmed) => trimmed.to_owned(),
        None => s,
    }
}

/// Short facets of a configuration, derived from what its runner actually does.
fn tags_for(cfg: &ScenarioConfig) -> Vec<String> {
    let mut tags = Vec::new();
    // Same rule as the pipeline's camera stage: the image runner uses the wrist camera only
    // for closed-loop contour following; otherwise one external image drives an open-loop path.
    // Pose reach has its own runner, always servoing on the wrist camera.
    let pose_reach = cfg.pose_reach.is_some();
    let wrist = pose_reach || cfg.controller == ControllerMode::ContourClosedLoop;
    tags.push(
        match cfg.runner_kind() {
            RunnerKind::Laser => match cfg.laser.sensor_mode {
                LaserSensorMode::WristOnly => "laser stripe",
                LaserSensorMode::OverheadGuided | LaserSensorMode::OverheadWatchdog => {
                    "overhead + laser"
                }
            },
            RunnerKind::Image if wrist => "wrist camera",
            RunnerKind::Image => "external camera",
            RunnerKind::Analytical => "no image",
        }
        .to_owned(),
    );
    let open = (cfg.runner_kind() == RunnerKind::Image && !wrist)
        || cfg.controller == ControllerMode::OpenLoopBaseline;
    tags.push(if open { "open loop" } else { "closed loop" }.to_owned());
    if pose_reach {
        tags.push("choose guidance law".to_owned());
    }
    if cfg.object_motion != ObjectMotion::Static {
        tags.push("moving part".to_owned());
    }
    if cfg.gate.expect_stopped {
        tags.push("safe stop".to_owned());
    }
    tags
}

impl ScenarioId {
    /// What the experiment family studies, in a few words.
    #[must_use]
    pub const fn experiment_title(self) -> &'static str {
        match self.experiment().as_bytes() {
            b"E0" => "Guidance laws on an analytical model",
            b"E1" => "External camera, then an open-loop path",
            b"E2" => "Finding an unknown contour",
            b"E3" => "Moving parts, latency and recovery",
            b"E4" => "Wrist camera following a contour",
            b"E5" => "Laser stripe following a seam",
            b"E6" => "Acquisition guided by a part prior",
            _ => "Reaching a pose from a detected part",
        }
    }

    /// Experiment family label (`"E0"` … `"E6"`, `"G1"`).
    #[must_use]
    pub const fn experiment(self) -> &'static str {
        match self {
            Self::E0PbvsConverge
            | Self::E0IbvsConverge
            | Self::E0LineFollowDisturbance
            | Self::E0CalibrationMismatch
            | Self::E0LostObservationStop => "E0",
            Self::E1ExternalLineOpenLoop => "E1",
            Self::E2UnknownContourSuite | Self::E2HybridTexturedAblation => "E2",
            Self::E3DynamicConstantVelocity
            | Self::E3DynamicSinusoidal
            | Self::E3MultirateOcclusionRecovery
            | Self::E3FalseProposalRejection => "E3",
            Self::E4EyeInHandContourFollow
            | Self::E4OpenLoopBaseline
            | Self::E4OcclusionHoldStop
            | Self::E4HarshPhotometric
            | Self::E4PhotometricMetallicGlare
            | Self::E4PhotometricCrossPolarized
            | Self::E4ServoLagBurstLoss
            | Self::E4UncertaintyAblation
            | Self::E4ActiveGlareAvoidance => "E4",
            Self::E5TiltedPlaneLaser
            | Self::E5CurvedSurfaceSeam
            | Self::E5LaserCalibMismatch
            | Self::E5GrazingRayGuard
            | Self::E5LapJointLaser
            | Self::E5FilletCornerLaser
            | Self::E5VariableGapAdaptiveSpeed
            | Self::E5BlindSearchAndLock
            | Self::E5OverheadGuidedLaserLock
            | Self::E5CrossSensorCalibWatchdog
            | Self::E5SpatterAndMovingSeam => "E5",
            Self::E6PriorGuidedAcquisitionMoved | Self::E6PriorGuidedAcquisitionScaled => "E6",
            Self::G1PoseReachReference
            | Self::G1PoseReachNominal
            | Self::G1PoseReachCalibMismatch
            | Self::G1PoseReachLatency
            | Self::G1PoseReachWideStart => "G1",
        }
    }

    /// Classify this preset into flagship research experiments vs. regression/sanity suite.
    #[must_use]
    pub const fn category(self) -> ScenarioCategory {
        match self {
            Self::E0PbvsConverge
            | Self::E0IbvsConverge
            | Self::E0LineFollowDisturbance
            | Self::E0CalibrationMismatch
            | Self::E0LostObservationStop
            | Self::E1ExternalLineOpenLoop
            | Self::E2UnknownContourSuite
            | Self::E2HybridTexturedAblation
            | Self::E4OpenLoopBaseline
            | Self::E4OcclusionHoldStop
            | Self::E4PhotometricMetallicGlare
            | Self::E4UncertaintyAblation
            | Self::E5GrazingRayGuard
            | Self::E5SpatterAndMovingSeam
            | Self::G1PoseReachReference => ScenarioCategory::RegressionSuite,
            Self::E3DynamicConstantVelocity
            | Self::E3DynamicSinusoidal
            | Self::E3MultirateOcclusionRecovery
            | Self::E3FalseProposalRejection
            | Self::E4EyeInHandContourFollow
            | Self::E4HarshPhotometric
            | Self::E4PhotometricCrossPolarized
            | Self::E4ServoLagBurstLoss
            | Self::E4ActiveGlareAvoidance
            | Self::E5TiltedPlaneLaser
            | Self::E5CurvedSurfaceSeam
            | Self::E5LaserCalibMismatch
            | Self::E5LapJointLaser
            | Self::E5FilletCornerLaser
            | Self::E5VariableGapAdaptiveSpeed
            | Self::E5BlindSearchAndLock
            | Self::E5OverheadGuidedLaserLock
            | Self::E5CrossSensorCalibWatchdog
            | Self::E6PriorGuidedAcquisitionMoved
            | Self::E6PriorGuidedAcquisitionScaled
            | Self::G1PoseReachNominal
            | Self::G1PoseReachCalibMismatch
            | Self::G1PoseReachLatency
            | Self::G1PoseReachWideStart => ScenarioCategory::Experiment,
        }
    }
}

impl AcceptanceGate {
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
        if let Some(v) = self.max_final_pos_mm {
            out.push(format!("Final position error ≤ {} mm", fmt_num(v)));
        }
        if let Some(v) = self.max_yaw_rms_deg {
            out.push(format!("Orientation RMS ≤ {}°", fmt_num(v)));
        }
        if self.expect_stopped {
            out.push("Controller latches a safe stop before the run ends".to_owned());
        }
        out
    }
}

/// Which headless runner executes a configuration (mirrors `run_scenario` dispatch).
#[derive(Clone, Copy, PartialEq, Eq)]
enum RunnerKind {
    Analytical,
    Image,
    Laser,
}

impl ScenarioConfig {
    /// Validate configuration bounds and interval consistency before running or previewing.
    pub fn validate(&self) -> Result<(), Vec<String>> {
        let mut errors = Vec::new();
        if !self.dt_s.is_finite() || !(0.001..=0.1).contains(&self.dt_s) {
            errors.push("dt_s must be finite and within [0.001, 0.1] s".to_owned());
        }
        if !self.duration_s.is_finite() || !(0.2..=30.0).contains(&self.duration_s) {
            errors.push("duration_s must be finite and within [0.2, 30.0] s".to_owned());
        }
        if !self.initial_offset_mm_deg.iter().all(|v| v.is_finite()) {
            errors.push("initial_offset_mm_deg entries must be finite".to_owned());
        }
        if !self.timing.camera_fps.is_finite() || !(0.5..=200.0).contains(&self.timing.camera_fps) {
            errors.push("timing.camera_fps must be finite and within [0.5, 200.0] Hz".to_owned());
        }
        if !self.timing.delay_s.is_finite() || self.timing.delay_s < 0.0 {
            errors.push("timing.delay_s must be finite and >= 0".to_owned());
        }
        if !self.timing.jitter_s.is_finite() || self.timing.jitter_s < 0.0 {
            errors.push("timing.jitter_s must be finite and >= 0".to_owned());
        }
        if !self.timing.pixel_noise_std_px.is_finite() || self.timing.pixel_noise_std_px < 0.0 {
            errors.push("timing.pixel_noise_std_px must be finite and >= 0".to_owned());
        }
        if !self.timing.random_dropout_prob.is_finite()
            || !(0.0..=1.0).contains(&self.timing.random_dropout_prob)
        {
            errors.push("timing.random_dropout_prob must be within [0.0, 1.0]".to_owned());
        }
        if let Some((start_s, end_s)) = self.render_occlusion_window
            && (!start_s.is_finite() || !end_s.is_finite() || start_s < 0.0 || end_s <= start_s)
        {
            errors.push("render_occlusion_window must satisfy 0 <= start_s < end_s".to_owned());
        }
        for (i, (start_s, end_s)) in self.timing.dropout_windows.iter().enumerate() {
            if !start_s.is_finite() || !end_s.is_finite() || *start_s < 0.0 || *end_s <= *start_s {
                errors.push(format!(
                    "timing.dropout_windows[{i}] must satisfy 0 <= start_s < end_s"
                ));
            }
        }
        if !self.actuator.velocity_scale.is_finite()
            || !(0.01..=2.0).contains(&self.actuator.velocity_scale)
        {
            errors.push("actuator.velocity_scale must be within [0.01, 2.0]".to_owned());
        }
        if !self.actuator.accel_scale.is_finite()
            || !(0.01..=2.0).contains(&self.actuator.accel_scale)
        {
            errors.push("actuator.accel_scale must be within [0.01, 2.0]".to_owned());
        }
        if !self.contour.desired_standoff_m.is_finite()
            || !(0.10..=1.0).contains(&self.contour.desired_standoff_m)
        {
            errors.push("contour.desired_standoff_m must be within [0.10, 1.0] m".to_owned());
        }
        if !self.part_elevation_mm.is_finite()
            || !(-150.0..=150.0).contains(&self.part_elevation_mm)
        {
            errors.push("part_elevation_mm must be finite and within [-150, 150] mm".to_owned());
        }
        if !self
            .part_tilt_deg
            .iter()
            .all(|v| v.is_finite() && v.abs() <= 35.0)
        {
            errors.push("part_tilt_deg angles must be finite and within [-35, 35] deg".to_owned());
        }
        if let Some(surf) = &self.surface_3d {
            match surf {
                Surface3D::TiltedPlaneSeam {
                    origin_world_m,
                    tilt_x_deg,
                    tilt_y_deg,
                    seam_half_length_m,
                    groove_depth_m,
                    groove_half_width_m,
                } => {
                    if !origin_world_m.iter().all(|v| v.is_finite()) {
                        errors.push("surface_3d.origin_world_m must be finite".to_owned());
                    }
                    if !tilt_x_deg.is_finite() || tilt_x_deg.abs() > 45.0 {
                        errors.push("surface_3d.tilt_x_deg must be within [-45, 45]".to_owned());
                    }
                    if !tilt_y_deg.is_finite() || tilt_y_deg.abs() > 45.0 {
                        errors.push("surface_3d.tilt_y_deg must be within [-45, 45]".to_owned());
                    }
                    if !seam_half_length_m.is_finite() || *seam_half_length_m <= 0.01 {
                        errors.push("surface_3d.seam_half_length_m must be > 0.01 m".to_owned());
                    }
                    if !groove_depth_m.is_finite() || !(0.0..=0.03).contains(groove_depth_m) {
                        errors.push("surface_3d.groove_depth_m must be in [0, 0.03] m".to_owned());
                    }
                    if !groove_half_width_m.is_finite()
                        || !(0.0005..=0.05).contains(groove_half_width_m)
                    {
                        errors.push(
                            "surface_3d.groove_half_width_m must be in [0.0005, 0.05] m".to_owned(),
                        );
                    }
                }
                Surface3D::CylindricalFilletSeam {
                    origin_world_m,
                    radius_m,
                    roll_deg,
                    seam_half_length_m,
                    groove_depth_m,
                    groove_half_width_m,
                } => {
                    if !origin_world_m.iter().all(|v| v.is_finite()) {
                        errors.push("surface_3d.origin_world_m must be finite".to_owned());
                    }
                    if !radius_m.is_finite() || !(0.05..=5.0).contains(radius_m) {
                        errors.push("surface_3d.radius_m must be in [0.05, 5.0] m".to_owned());
                    }
                    if !roll_deg.is_finite() || roll_deg.abs() > 45.0 {
                        errors.push("surface_3d.roll_deg must be within [-45, 45]".to_owned());
                    }
                    if !seam_half_length_m.is_finite() || *seam_half_length_m <= 0.01 {
                        errors.push("surface_3d.seam_half_length_m must be > 0.01 m".to_owned());
                    }
                    if !groove_depth_m.is_finite() || !(0.0..=0.03).contains(groove_depth_m) {
                        errors.push("surface_3d.groove_depth_m must be in [0, 0.03] m".to_owned());
                    }
                    if !groove_half_width_m.is_finite()
                        || !(0.0005..=0.05).contains(groove_half_width_m)
                    {
                        errors.push(
                            "surface_3d.groove_half_width_m must be in [0.0005, 0.05] m".to_owned(),
                        );
                    }
                }
                Surface3D::LapJointSeam {
                    origin_world_m,
                    tilt_x_deg,
                    tilt_y_deg,
                    seam_half_length_m,
                    step_height_m,
                } => {
                    if !origin_world_m.iter().all(|v| v.is_finite()) {
                        errors.push("surface_3d.origin_world_m must be finite".to_owned());
                    }
                    if !tilt_x_deg.is_finite() || tilt_x_deg.abs() > 45.0 {
                        errors.push("surface_3d.tilt_x_deg must be within [-45, 45]".to_owned());
                    }
                    if !tilt_y_deg.is_finite() || tilt_y_deg.abs() > 45.0 {
                        errors.push("surface_3d.tilt_y_deg must be within [-45, 45]".to_owned());
                    }
                    if !seam_half_length_m.is_finite() || *seam_half_length_m <= 0.01 {
                        errors.push("surface_3d.seam_half_length_m must be > 0.01 m".to_owned());
                    }
                    if !step_height_m.is_finite() || !(0.001..=0.025).contains(step_height_m) {
                        errors.push(
                            "surface_3d.step_height_m must be in [0.001, 0.025] m".to_owned(),
                        );
                    }
                }
                Surface3D::FilletCornerSeam {
                    origin_world_m,
                    tilt_x_deg,
                    tilt_y_deg,
                    seam_half_length_m,
                    dihedral_deg,
                } => {
                    if !origin_world_m.iter().all(|v| v.is_finite()) {
                        errors.push("surface_3d.origin_world_m must be finite".to_owned());
                    }
                    if !tilt_x_deg.is_finite() || tilt_x_deg.abs() > 45.0 {
                        errors.push("surface_3d.tilt_x_deg must be within [-45, 45]".to_owned());
                    }
                    if !tilt_y_deg.is_finite() || tilt_y_deg.abs() > 45.0 {
                        errors.push("surface_3d.tilt_y_deg must be within [-45, 45]".to_owned());
                    }
                    if !seam_half_length_m.is_finite() || *seam_half_length_m <= 0.01 {
                        errors.push("surface_3d.seam_half_length_m must be > 0.01 m".to_owned());
                    }
                    if !dihedral_deg.is_finite() || !(85.0..=155.0).contains(dihedral_deg) {
                        errors.push("surface_3d.dihedral_deg must be in [85, 155]".to_owned());
                    }
                }
                Surface3D::CurvedVariableGapSeam {
                    origin_world_m,
                    tilt_x_deg,
                    tilt_y_deg,
                    seam_half_length_m,
                    lateral_amp_m,
                    lateral_wavelength_m,
                    groove_depth_min_m,
                    groove_depth_max_m,
                    groove_half_width_min_m,
                    groove_half_width_max_m,
                } => {
                    if !origin_world_m.iter().all(|v| v.is_finite()) {
                        errors.push("surface_3d.origin_world_m must be finite".to_owned());
                    }
                    if !tilt_x_deg.is_finite() || tilt_x_deg.abs() > 45.0 {
                        errors.push("surface_3d.tilt_x_deg must be within [-45, 45]".to_owned());
                    }
                    if !tilt_y_deg.is_finite() || tilt_y_deg.abs() > 45.0 {
                        errors.push("surface_3d.tilt_y_deg must be within [-45, 45]".to_owned());
                    }
                    if !seam_half_length_m.is_finite() || *seam_half_length_m <= 0.01 {
                        errors.push("surface_3d.seam_half_length_m must be > 0.01 m".to_owned());
                    }
                    if !lateral_amp_m.is_finite() || lateral_amp_m.abs() > 0.04 {
                        errors
                            .push("surface_3d.lateral_amp_m must be in [-0.04, 0.04] m".to_owned());
                    }
                    if !lateral_wavelength_m.is_finite() || *lateral_wavelength_m < 0.03 {
                        errors.push("surface_3d.lateral_wavelength_m must be >= 0.03 m".to_owned());
                    }
                    if !groove_depth_min_m.is_finite()
                        || !groove_depth_max_m.is_finite()
                        || *groove_depth_min_m < 0.0005
                        || *groove_depth_max_m < *groove_depth_min_m
                    {
                        errors.push("surface_3d.groove_depth_{min,max}_m invalid".to_owned());
                    }
                    if !groove_half_width_min_m.is_finite()
                        || !groove_half_width_max_m.is_finite()
                        || *groove_half_width_min_m < 0.001
                        || *groove_half_width_max_m < *groove_half_width_min_m
                    {
                        errors.push("surface_3d.groove_half_width_{min,max}_m invalid".to_owned());
                    }
                }
            }
        }
        if !self.laser.control.tool_lookahead_m.is_finite()
            || !(0.0..=0.08).contains(&self.laser.control.tool_lookahead_m)
        {
            errors.push("laser.control.tool_lookahead_m must be in [0.0, 0.08] m".to_owned());
        }
        if !self.laser.hazards.ghost_reflection_strength.is_finite()
            || !(0.0..=1.0).contains(&self.laser.hazards.ghost_reflection_strength)
        {
            errors.push("laser.hazards.ghost_reflection_strength must be in [0.0, 1.0]".to_owned());
        }
        for (name, val) in [
            (
                "gate.max_cross_track_rms_mm",
                self.gate.max_cross_track_rms_mm,
            ),
            ("gate.max_final_pos_mm", self.gate.max_final_pos_mm),
            ("gate.max_yaw_rms_deg", self.gate.max_yaw_rms_deg),
            ("gate.max_standoff_rms_mm", self.gate.max_standoff_rms_mm),
        ] {
            if let Some(v) = val
                && (!v.is_finite() || v <= 0.0)
            {
                errors.push(format!("{name} must be finite and > 0"));
            }
        }
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors)
        }
    }

    fn runner_kind(&self) -> RunnerKind {
        if self.id.is_e5_laser() {
            RunnerKind::Laser
        } else if self.fidelity == FidelityTier::SyntheticImage {
            RunnerKind::Image
        } else {
            RunnerKind::Analytical
        }
    }

    /// Scheduled perturbations of this run on the simulation time axis, derived from
    /// the configuration fields the selected runner actually applies.
    #[must_use]
    pub fn scheduled_events(&self) -> Vec<ScenarioEvent> {
        let kind = self.runner_kind();
        let end_s = self.duration_s;
        let mut events = Vec::new();

        match self.object_motion {
            ObjectMotion::Static => {}
            ObjectMotion::StepShift {
                at_s,
                delta_x_mm,
                delta_y_mm,
                delta_yaw_deg,
            } => {
                let mut parts = Vec::new();
                if delta_x_mm.abs() > 1e-9 {
                    parts.push(format!("{} mm in X", fmt_num(delta_x_mm)));
                }
                if delta_y_mm.abs() > 1e-9 {
                    parts.push(format!("{} mm in Y", fmt_num(delta_y_mm)));
                }
                if delta_yaw_deg.abs() > 1e-9 {
                    parts.push(format!("{}° yaw", fmt_num(delta_yaw_deg)));
                }
                if at_s <= end_s {
                    events.push(ScenarioEvent {
                        kind: "disturbance".to_owned(),
                        label: format!("Workpiece jumps by {}", parts.join(", ")),
                        t_start_s: at_s,
                        t_end_s: None,
                    });
                }
            }
            ObjectMotion::ConstantVelocity {
                vx_mm_s,
                vy_mm_s,
                omega_deg_s,
            } => events.push(ScenarioEvent {
                kind: "motion".to_owned(),
                label: format!(
                    "Workpiece drifts at ({}, {}) mm/s and rotates at {}°/s",
                    fmt_num(vx_mm_s),
                    fmt_num(vy_mm_s),
                    fmt_num(omega_deg_s)
                ),
                t_start_s: 0.0,
                t_end_s: Some(end_s),
            }),
            ObjectMotion::Sinusoidal {
                amp_y_mm,
                freq_hz,
                start_s,
            } => {
                if start_s <= end_s {
                    events.push(ScenarioEvent {
                        kind: "motion".to_owned(),
                        label: format!(
                            "Workpiece oscillates ±{} mm in Y at {} Hz",
                            fmt_num(amp_y_mm),
                            fmt_num(freq_hz)
                        ),
                        t_start_s: start_s,
                        t_end_s: Some(end_s),
                    });
                }
            }
        }

        // Frame-drop windows are applied by the observation queue of every runner
        // whenever the eye-in-hand camera is in the loop.
        let eih_in_loop = match kind {
            RunnerKind::Laser => true,
            RunnerKind::Image => self.controller == ControllerMode::ContourClosedLoop,
            RunnerKind::Analytical => self.controller != ControllerMode::OpenLoopBaseline,
        };
        if eih_in_loop {
            for &(start_s, stop_s) in &self.timing.dropout_windows {
                if start_s <= end_s {
                    events.push(ScenarioEvent {
                        kind: "dropout".to_owned(),
                        label: "Camera frames dropped".to_owned(),
                        t_start_s: start_s,
                        t_end_s: Some(stop_s.min(end_s)),
                    });
                }
            }
            if matches!(kind, RunnerKind::Image | RunnerKind::Laser)
                && let Some((start_s, stop_s)) = self.render_occlusion_window
                && start_s <= end_s
            {
                events.push(ScenarioEvent {
                    kind: "dropout".to_owned(),
                    label: "Eye-in-hand image fully occluded".to_owned(),
                    t_start_s: start_s,
                    t_end_s: Some(stop_s.min(end_s)),
                });
            }
        }

        events.sort_by(|a, b| a.t_start_s.total_cmp(&b.t_start_s));
        events
    }
}

fn success_criteria_for(cfg: &ScenarioConfig) -> Vec<String> {
    let mut out = cfg.gate.describe();
    // Extra pass conditions enforced by the runners on top of the generic gate.
    if cfg.runner_kind() == RunnerKind::Laser && !cfg.gate.expect_stopped {
        if let Some(item) = out.iter_mut().find(|s| s.starts_with("Orientation RMS")) {
            *item = item.replace("Orientation RMS", "Normal error RMS");
        }
        out.push("Estimated surface normal never flips sign".to_owned());
    }
    if cfg.inject_false_proposals {
        out.push("No injected false relocalization proposal is accepted".to_owned());
    }
    if let Some(pr) = &cfg.pose_reach {
        out.push(format!(
            "Final orientation error ≤ {}°",
            fmt_num(pr.tolerance.rot_deg)
        ));
        out.push("The part stays measurable: no latched safe stop".to_owned());
    }
    if cfg.id == ScenarioId::E2UnknownContourSuite {
        out.push("Contour-extraction benchmark passes on every test shape".to_owned());
    }
    if out.is_empty() {
        out.push("No acceptance gate configured".to_owned());
    }
    out
}

fn fidelity_note_for(cfg: &ScenarioConfig) -> &'static str {
    match cfg.runner_kind() {
        RunnerKind::Analytical => {
            "Tier A, analytical: no image is rendered; observations are exact feature projections through the true camera with added pixel noise."
        }
        RunnerKind::Image => {
            "Tier B, synthetic image: grayscale camera images are produced by a fast rasteriser that shades the simulated cell analytically (overhead panel light, textured table, 3 mm brushed part with soft shadow and specular highlight) and processed by the classical perception operators. Not physically rendered, not real images; the robot arm is not in the image."
        }
        RunnerKind::Laser => {
            "Tier B, synthetic image: a rasterised laser-line image of the simulated 3D surface is processed by the stripe-triangulation operators. Not physically rendered, not real images."
        }
    }
}

/// Capture-to-controller latency phrase, or an empty string when there is none.
fn latency_phrase(t: &TimingPerturbations) -> String {
    if let Some(p) = t.pipeline_latency {
        let mean_ms =
            (p.exposure_s + p.readout_transfer_s + p.inference_mean_s + p.transport_s) * 1e3;
        format!(
            ", staged latency ≈ {} ms ± {} ms",
            fmt_num(mean_ms),
            fmt_num(p.inference_jitter_s * 1e3)
        )
    } else if t.delay_s > 0.0 || t.jitter_s > 0.0 {
        let jitter = if t.jitter_s > 0.0 {
            format!(" ± {} ms", fmt_num(t.jitter_s * 1e3))
        } else {
            String::new()
        };
        format!(", {} ms delay{jitter}", fmt_num(t.delay_s * 1e3))
    } else {
        String::new()
    }
}

fn robot_stage(cfg: &ScenarioConfig) -> PipelineStage {
    let a = &cfg.actuator;
    let mut detail = format!(
        "Joint-velocity commands are integrated kinematically with limits at {}% of rated velocity and {}% of rated acceleration",
        fmt_num(a.velocity_scale * 100.0),
        fmt_num(a.accel_scale * 100.0)
    );
    if a.tau_servo_s > 0.0 {
        detail.push_str(&format!(
            ", {} ms first-order servo lag",
            fmt_num(a.tau_servo_s * 1e3)
        ));
    }
    if a.command_delay_steps > 0 {
        detail.push_str(&format!(", {}-step command delay", a.command_delay_steps));
    }
    if a.repeatability_std_rad > 0.0 {
        detail.push_str(", random joint repeatability jitter");
    }
    detail.push_str("; no dynamics or contact are simulated.");
    PipelineStage {
        stage: PipelineStageKind::Robot,
        label: "UR5e kinematic model".to_owned(),
        detail,
    }
}

fn ekf_stage() -> PipelineStage {
    PipelineStage {
        stage: PipelineStageKind::Estimator,
        label: "Timestamp-aware edge Kalman filter".to_owned(),
        detail: "A linear 2-state constant-velocity Kalman filter on workpiece normal velocity and yaw rate compensates capture-to-arrival delay and supplies velocity feedforward.".to_owned(),
    }
}

fn contour_controller_stage(cfg: &ScenarioConfig) -> PipelineStage {
    let c = &cfg.contour;
    let mut detail = format!(
        "Moves along the contour at up to {} mm/s with lateral, yaw and stand-off feedback from the latest edge observation",
        fmt_num(c.nominal_speed_m_s * 1e3)
    );
    if c.uncertainty_policy != UncertaintyPolicy::Nominal {
        detail.push_str("; slows down and gates measurements using their propagated covariance");
    }
    if c.active_view.enabled {
        detail.push_str(&format!(
            "; tilts the camera by up to {}° to steer away from glare",
            fmt_num(c.active_view.max_tilt_rad.to_degrees())
        ));
    }
    detail.push_str("; holds, then latches a stop, if observations are lost.");
    PipelineStage {
        stage: PipelineStageKind::Controller,
        label: "Closed-loop contour follower".to_owned(),
        detail,
    }
}

fn open_loop_controller_stage() -> PipelineStage {
    PipelineStage {
        stage: PipelineStageKind::Controller,
        label: "Open-loop path executor".to_owned(),
        detail: "Follows the path planned once at the start; no live camera feedback is used."
            .to_owned(),
    }
}

/// Ordered processing chain executed by the runner selected for `cfg`.
fn pipeline_for(cfg: &ScenarioConfig) -> Vec<PipelineStage> {
    let fps = fmt_num(cfg.timing.camera_fps);
    let latency = latency_phrase(&cfg.timing);
    let stage = |stage, label: &str, detail: String| PipelineStage {
        stage,
        label: label.to_owned(),
        detail,
    };
    if cfg.pose_reach.is_some() {
        let mut out = Vec::new();
        if cfg.fidelity == FidelityTier::SyntheticImage {
            out.push(stage(
                PipelineStageKind::Camera,
                "Eye-in-hand camera (rendered)",
                format!(
                    "A grayscale image of the L-bracket is rendered at {fps} Hz from the true camera pose with {} DN sensor noise{latency}.",
                    fmt_num(cfg.render.noise_std_dn)
                ),
            ));
            out.push(stage(
                PipelineStageKind::Perception,
                "Part pose by contour registration",
                "Otsu threshold and sub-pixel edge tracking give the part contour; it is lifted onto the assumed table plane and registered to the nominal outline (multi-start ICP), giving the planar part pose and the image positions of six model points.".to_owned(),
            ));
        } else {
            out.push(stage(
                PipelineStageKind::Camera,
                "Eye-in-hand camera (analytical)",
                format!(
                    "No image is rendered: six model points of the part are projected through the true camera at {fps} Hz with {} px Gaussian pixel noise{latency}.",
                    fmt_num(cfg.timing.pixel_noise_std_px)
                ),
            ));
        }
        out.push(stage(
            PipelineStageKind::Estimator,
            "Target pose filter (optional)",
            "When enabled, filters the measured part pose assuming a static part and re-projects the model points into the current camera, compensating the measurement delay. Not used by look-then-move.".to_owned(),
        ));
        out.push(stage(
            PipelineStageKind::Controller,
            "Guidance law (run parameter)",
            "Look-then-move, PBVS, IBVS or hybrid 2.5D drives the camera to the goal pose relative to the part, using only the observation and the assumed calibration.".to_owned(),
        ));
        out.push(robot_stage(cfg));
        return out;
    }
    let mut out = Vec::new();

    match cfg.runner_kind() {
        RunnerKind::Analytical => {
            let setpoint = matches!(cfg.controller, ControllerMode::Pbvs | ControllerMode::Ibvs);
            let features = if setpoint {
                "the four target points"
            } else {
                "points on the straight edge"
            };
            out.push(stage(
                PipelineStageKind::Camera,
                "Eye-in-hand camera (analytical)",
                format!(
                    "No image is rendered: {features} are projected through the true camera at {fps} Hz with {} px Gaussian pixel noise{latency}.",
                    fmt_num(cfg.timing.pixel_noise_std_px)
                ),
            ));
            match cfg.controller {
                ControllerMode::Pbvs => out.push(stage(
                    PipelineStageKind::Controller,
                    "PBVS (position-based visual servo)",
                    "Reconstructs the planar target pose from the observed points using the assumed calibration and drives the camera to the goal pose relative to it.".to_owned(),
                )),
                ControllerMode::Ibvs => out.push(stage(
                    PipelineStageKind::Controller,
                    "IBVS (image-based visual servo)",
                    "Drives the four observed image points toward their goal pixel positions through the image interaction matrix.".to_owned(),
                )),
                ControllerMode::ContourClosedLoop => {
                    out.push(stage(
                        PipelineStageKind::Perception,
                        "Line fit on back-projected points",
                        "The noisy edge pixels are back-projected onto the assumed table plane and a line is fitted; no image operator runs.".to_owned(),
                    ));
                    if cfg.contour.use_delay_filter {
                        out.push(ekf_stage());
                    }
                    out.push(contour_controller_stage(cfg));
                }
                ControllerMode::OpenLoopBaseline => out.push(open_loop_controller_stage()),
            }
        }
        RunnerKind::Image => {
            let closed_loop = cfg.controller == ControllerMode::ContourClosedLoop;
            if closed_loop {
                let mut detail = format!(
                    "One rendered external overhead image for initial acquisition, then rendered eye-in-hand images at {fps} Hz{latency}."
                );
                if cfg.global_reloc_fps > 0.0 {
                    detail.push_str(&format!(
                        " The external view is re-rendered at {} Hz for relocalization.",
                        fmt_num(cfg.global_reloc_fps)
                    ));
                }
                out.push(stage(
                    PipelineStageKind::Camera,
                    "External + eye-in-hand cameras (synthetic images)",
                    detail,
                ));
            } else {
                out.push(stage(
                    PipelineStageKind::Camera,
                    "External camera (synthetic image)",
                    "One rendered external overhead image at the start; the eye-in-hand camera is not used.".to_owned(),
                ));
            }

            if cfg.id == ScenarioId::E1ExternalLineOpenLoop {
                out.push(stage(
                    PipelineStageKind::Perception,
                    "LSD-like line detector",
                    "Finds the dominant straight segment in the external image and lifts its endpoints onto the table plane with the assumed calibration.".to_owned(),
                ));
            } else {
                let acquisition = match &cfg.external_prior_mode {
                    ExternalPriorMode::Otsu => {
                        "Otsu threshold, mask boundary tracing and two-pass subpixel EdgeTracker on the external image".to_owned()
                    }
                    ExternalPriorMode::CoarseMaskOnly => {
                        "a simulated coarse prior polygon (perturbed ground truth) lifted to the table without refinement".to_owned()
                    }
                    ExternalPriorMode::HybridSubpixelFromPrior => {
                        "a simulated coarse prior polygon (perturbed ground truth standing in for a coarse segmenter; no learned model) refined by two-pass subpixel EdgeTracker".to_owned()
                    }
                    ExternalPriorMode::FrozenJsonPrior { .. } => {
                        "a frozen simulated coarse prior polygon loaded from a JSON file, refined by two-pass subpixel EdgeTracker".to_owned()
                    }
                    ExternalPriorMode::InlinePrior { proposal } => {
                        format!(
                            "an inline coarse prior from `{}` ({}) refined by two-pass subpixel EdgeTracker",
                            proposal.provider, proposal.model_version
                        )
                    }
                };
                if closed_loop {
                    let mut detail = format!(
                        "Acquisition: {acquisition}. Live: a local EdgeTracker measures the edge near the expected contour position in every eye-in-hand frame, falling back to local re-registration against the previous frame if the edge is lost"
                    );
                    if cfg.reject_glare_stations {
                        detail.push_str(" and rejection of glare-saturated stations");
                    }
                    if cfg.global_reloc_fps > 0.0 {
                        detail.push_str(
                            "; ShapeMatcher relocalization proposals from the external view are accepted only after verification against the live image",
                        );
                    }
                    detail.push('.');
                    out.push(stage(
                        PipelineStageKind::Perception,
                        "Contour acquisition + local edge tracking",
                        detail,
                    ));
                } else {
                    out.push(stage(
                        PipelineStageKind::Perception,
                        "One-shot contour acquisition",
                        format!("Acquisition: {acquisition}."),
                    ));
                }
            }

            if closed_loop {
                if cfg.contour.use_delay_filter {
                    out.push(ekf_stage());
                }
                out.push(contour_controller_stage(cfg));
            } else {
                out.push(open_loop_controller_stage());
            }
        }
        RunnerKind::Laser => {
            if cfg.laser.sensor_mode != LaserSensorMode::WristOnly {
                let role = if cfg.laser.sensor_mode == LaserSensorMode::OverheadGuided {
                    "overhead camera localizes the shifted panel at startup; "
                } else {
                    "overhead camera monitors live laser stripe reprojection; "
                };
                out.push(stage(
                    PipelineStageKind::Camera,
                    "External + wrist laser line (synthetic images)",
                    format!(
                        "{role}a laser-stripe image is rendered at {fps} Hz by intersecting the true laser plane with the 3D surface{latency}."
                    ),
                ));
            } else {
                out.push(stage(
                    PipelineStageKind::Camera,
                    "Eye-in-hand camera + laser line (synthetic stripe image)",
                    format!(
                        "A laser-stripe image is rendered at {fps} Hz by intersecting the true laser plane with the 3D surface{latency}."
                    ),
                ));
            }
            out.push(stage(
                PipelineStageKind::Perception,
                "Laser stripe triangulation + seam detection",
                "Extracts the subpixel stripe, rejects grazing rays and 3D spatter outliers, fits V-groove/lap/fillet geometry, and estimates the Darboux frame.".to_owned(),
            ));
            out.push(stage(
                PipelineStageKind::Controller,
                "6-DOF surface/seam follower",
                "Executes optional overhead approach or blind raster search until lock-on, then follows the 3D seam at target stand-off with trailing tool look-ahead and adaptive speed.".to_owned(),
            ));
        }
    }

    out.push(robot_stage(cfg));
    out
}

/// Plain-language goal of each scenario: what the robot must do and why it is hard.
const fn scenario_goal(id: ScenarioId) -> &'static str {
    match id {
        ScenarioId::E0PbvsConverge => {
            "Move the camera from a deliberately offset start pose to a fixed pose above a four-point target by reconstructing the target's pose. The pose comes from noisy pixel measurements interpreted through the assumed calibration, so the final sub-millimetre position must be reached without ever seeing ground truth."
        }
        ScenarioId::E0IbvsConverge => {
            "Reach the same goal view of a four-point target by steering the observed image points to their goal pixels instead of reconstructing a pose. All six camera axes are coupled through the image, so convergence from a large offset is slower and less direct than with PBVS."
        }
        ScenarioId::E0LineFollowDisturbance => {
            "Travel along a straight edge while staying centred on it and aligned with it. Midway the workpiece suddenly shifts and rotates, and measurements arrive with a delay, so the robot must re-converge on the moved edge while still moving."
        }
        ScenarioId::E0CalibrationMismatch => {
            "Follow a straight edge when the camera is really mounted a few millimetres and degrees away from where the controller believes it is. The controller cannot see this error, so the experiment shows how much tracking bias an uncorrected hand-eye calibration error causes."
        }
        ScenarioId::E0LostObservationStop => {
            "Follow a straight edge until the camera stops delivering frames, then stop safely. The robot must not keep moving on stale information: it has to hold and then latch a stop once the outage lasts too long."
        }
        ScenarioId::E1ExternalLineOpenLoop => {
            "Locate a straight workpiece edge once in an overhead camera image and trace it with the robot without any further feedback. All accuracy has to come from that single measurement and the calibration, because nothing corrects errors during the motion."
        }
        ScenarioId::E2UnknownContourSuite => {
            "Extract the outline of a workpiece whose shape is not known in advance from a single overhead image and trace it open-loop. The outline is non-convex and must be measured to sub-pixel accuracy from the image alone; the run also scores the same extraction on a set of other test shapes."
        }
        ScenarioId::E2HybridTexturedAblation => {
            "Extract a workpiece outline in a textured, noisy overhead image where plain thresholding is unreliable, then trace it open-loop. A simulated coarse prior only roughly marks the part; classical sub-pixel edge refinement has to turn that rough region into an accurate path."
        }
        ScenarioId::E3DynamicConstantVelocity => {
            "Follow the outline of a workpiece that drifts and rotates steadily while the robot is tracing it. Camera measurements arrive tens of milliseconds late, so the robot must predict where the edge is now rather than where it was when the image was taken."
        }
        ScenarioId::E3DynamicSinusoidal => {
            "Follow the outline of a workpiece that oscillates sideways while measurements arrive late and with timing jitter. The robot has to track a target that keeps reversing direction using observations whose age varies from frame to frame."
        }
        ScenarioId::E3MultirateOcclusionRecovery => {
            "Keep following a contour through a short camera occlusion during which the workpiece jumps to a new position. When the view returns the edge is no longer where it was expected, so the robot must relocalize using a slower global search and verify it against the live image before trusting it."
        }
        ScenarioId::E3FalseProposalRejection => {
            "Keep following a contour while deliberately wrong relocalization proposals are injected into the slow global-search channel. The robot must check every proposal against what the eye-in-hand camera actually sees and reject the false ones instead of jumping to a wrong position."
        }
        ScenarioId::E4EyeInHandContourFollow => {
            "Find the outline of a previously unseen workpiece from an overhead image, then trace it with the camera on the robot's wrist correcting the path live. Midway the workpiece is shifted and rotated, so the initial plan becomes wrong and only live feedback can keep the tool on the contour."
        }
        ScenarioId::E4OpenLoopBaseline => {
            "Trace the same contour under the same mid-run workpiece shift without live camera feedback. This is an uncompensated reference baseline with no tracking gate, showing the error that remains when executing only the initial plan."
        }
        ScenarioId::E4OcclusionHoldStop => {
            "Trace a contour until the wrist camera's view becomes completely blocked, then stop safely. The tracker has to report that it lost the edge, and the controller must hold and latch a stop rather than continue blind."
        }
        ScenarioId::E4HarshPhotometric => {
            "Trace a contour, including a mid-run workpiece shift, under poor imaging conditions: low contrast, surface texture, saturated glare spots and motion blur. The edge is much harder to measure reliably, so tracking must stay accurate with degraded measurements."
        }
        ScenarioId::E4PhotometricMetallicGlare => {
            "Trace a brushed-steel contour under unpolarized coaxial ring illumination rendered by the shared calib-light-physics SI radiometry, Conductor GGX Fresnel BRDF, DoF, EMVA 1288 sensor noise, and UR5e arm shadows/occlusion."
        }
        ScenarioId::E4PhotometricCrossPolarized => {
            "Repeat the identical brushed-steel coaxial ring workcell with linear cross-polarization on the emitters and camera analyzer to suppress Conductor Fresnel glare and restore accurate contour tracking."
        }
        ScenarioId::E4ServoLagBurstLoss => {
            "Trace a contour, including a mid-run workpiece shift, with a sluggish, delayed robot and a camera pipeline that adds latency and drops frames in bursts. Commands act late and measurements arrive late or not at all, which makes the feedback loop harder to keep stable and accurate."
        }
        ScenarioId::E4UncertaintyAblation => {
            "Trace a contour whose edge is partly washed out by glare and heavy image noise. The controller uses the estimated measurement uncertainty to slow down and to discount doubtful measurements instead of trusting every reading equally."
        }
        ScenarioId::E5TiltedPlaneLaser => {
            "Follow a V-groove seam on a tilted plane using a laser line and the wrist camera, keeping a fixed distance and looking straight onto the surface. The surface orientation is not given: it has to be estimated from the triangulated laser profiles while moving in all six axes."
        }
        ScenarioId::E5CurvedSurfaceSeam => {
            "Follow a seam across a curved, rolled panel with the laser line, keeping distance and orientation to the surface. The surface normal changes continuously along the path, so the robot must keep re-estimating it without the estimate flipping direction."
        }
        ScenarioId::E5LaserCalibMismatch => {
            "Follow a seam with the laser line when the laser plane is really tilted and offset relative to its assumed calibration. The controller cannot see this error, so the experiment measures how much 3D tracking accuracy degrades."
        }
        ScenarioId::E5GrazingRayGuard => {
            "Detect that the laser sheet meets the camera rays at a near-grazing angle, where triangulation is ill-conditioned, and stop safely. The perception stage must reject the unreliable samples explicitly so the robot holds and stops instead of following bad 3D data."
        }
        ScenarioId::E5LapJointLaser => {
            "Locate and track the root edge of an overlapping 4 mm lap joint in 6 DOF while buffering look-ahead scans so a physical torch trailing 25 mm behind the laser follows the true step corner."
        }
        ScenarioId::E5FilletCornerLaser => {
            "Follow a 100° intersecting two-plate fillet corner by regressing both flanks to find the crease and bisector normal, orienting the trailing torch along the corner."
        }
        ScenarioId::E5VariableGapAdaptiveSpeed => {
            "Track an S-curved V-groove whose gap width and depth vary smoothly along the seam, slowing down over wider grooves and speeding up where the groove narrows while trailing the torch 25 mm behind the laser."
        }
        ScenarioId::E5BlindSearchAndLock => {
            "Start off-seam with wrist laser triangulation only (no groove in initial view), sweep laterally across the panel until locking onto the V-groove, and then track sub-millimetre."
        }
        ScenarioId::E5OverheadGuidedLaserLock => {
            "Use the overhead external camera to locate a shifted, rotated panel whose seam starts outside the wrist FOV, guide coarse approach onto the seam, and hand over to closed-loop 3D laser tracking."
        }
        ScenarioId::E5CrossSensorCalibWatchdog => {
            "Detect an unmodeled laser-plane calibration error that degrades stand-off accuracy by projecting the wrist-triangulated 3D stripe into the overhead view and halting when the cross-sensor residual breaches tolerance."
        }
        ScenarioId::E5SpatterAndMovingSeam => {
            "Track a drifting, rotating tilted V-groove seam under specular ghost stripe reflections and bright spatter blobs using 3D spatial median outlier filtering."
        }
        ScenarioId::E4ActiveGlareAvoidance => {
            "Trace a flat contour where direction-dependent specular glare washes out parts of the edge. The robot may tilt its camera within a small cone to change the viewing angle and move the glare away from the edge while still following the contour."
        }
        ScenarioId::E6PriorGuidedAcquisitionMoved => {
            "Trace a path at a fixed offset from the outline of a plate that has been moved and rotated to a new position. There is no separate teach run here: a simulated coarse prior roughly marks the part, sub-pixel edge refinement recovers its outline, and live wrist-camera feedback keeps the tool on the offset path."
        }
        ScenarioId::G1PoseReachReference => {
            "Bring the wrist camera to a fixed pose above an L-shaped part whose position and rotation on the table are not known in advance, starting from a displaced and tilted pose. Here the part's model points are observed exactly (with pixel noise), so the run isolates the guidance law itself; four laws can be compared on the identical start."
        }
        ScenarioId::G1PoseReachNominal => {
            "Detect an L-shaped part in the wrist-camera image, measure where it lies, and bring the camera to a fixed pose relative to it from an imperfect start. The part pose is never given: it comes from the image contour registered to the part's nominal outline, so detection error and control error both end up in the final pose."
        }
        ScenarioId::G1PoseReachCalibMismatch => {
            "Reach the pose relative to the detected part when the camera is mounted a few millimetres and one degree away from where the controller believes it is. Laws that close the loop in the image are expected to tolerate this; a single look followed by blind motion cannot, and the experiment measures by how much each law misses."
        }
        ScenarioId::G1PoseReachWideStart => {
            "Reach the pose relative to the part from a much worse start: rotated by up to half a turn about the viewing direction, far off to the side, too close or too far, and tilted. Large rotations and offsets are where guidance laws differ most: the part can leave the image on the way, joint limits can saturate, and image-based control takes detours."
        }
        ScenarioId::G1PoseReachLatency => {
            "Reach the pose relative to the detected part when every measurement is about 120 ms old by the time the controller sees it. The camera keeps moving during that time, so stale image features mislead the controller; the target pose filter predicts them to the present, and the experiment shows what that buys for each law."
        }
        ScenarioId::E6PriorGuidedAcquisitionScaled => {
            "Trace a path at a fixed offset from the outline of a plate variant with different size and proportions. There is no separate teach run here: a frozen simulated coarse prior loaded from a file roughly marks the part, and sub-pixel edge refinement plus live wrist-camera feedback must adapt the path to the actual outline."
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_scenario_has_a_family_title_and_sensor_and_loop_tags() {
        let all = list_scenarios();
        for d in &all {
            assert!(!d.experiment_title.is_empty(), "{}", d.slug);
            assert!(d.tags.len() >= 2, "{}: {:?}", d.slug, d.tags);
            assert!(
                d.tags[1] == "open loop" || d.tags[1] == "closed loop",
                "{}",
                d.slug
            );
        }
        let tags = |slug: &str| all.iter().find(|d| d.slug == slug).unwrap().tags.clone();
        assert_eq!(
            tags("e1_external_line_open_loop")[..2],
            ["external camera", "open loop"]
        );
        assert_eq!(
            tags("e4_eye_in_hand_contour_follow")[..2],
            ["wrist camera", "closed loop"]
        );
        assert_eq!(
            tags("e2_unknown_contour_suite")[..2],
            ["external camera", "open loop"]
        );
        assert_eq!(tags("e5_tilted_plane_laser")[0], "laser stripe");
        assert_eq!(
            tags("g1_pose_reach_nominal")[..2],
            ["wrist camera", "closed loop"]
        );
        assert_eq!(tags("g1_pose_reach_reference")[0], "no image");
        assert!(tags("e0_lost_observation_stop").contains(&"safe stop".to_owned()));
    }

    #[test]
    fn canonical_slugs_round_trip_and_match_serde_names() {
        for d in list_scenarios() {
            assert_eq!(d.slug, d.id.slug());
            assert_eq!(ScenarioId::from_slug(&d.slug), Some(d.id));
            let json = serde_json::to_string(&d.id).unwrap();
            assert_eq!(json, format!("\"{}\"", d.slug));
            assert!(
                d.slug.starts_with(&d.experiment.to_lowercase()),
                "{}: experiment {} does not match slug",
                d.slug,
                d.experiment
            );
        }
    }

    #[test]
    fn legacy_slugs_are_accepted_on_input_and_never_emitted() {
        for (legacy, canonical) in ScenarioId::LEGACY_SLUGS {
            let id = ScenarioId::from_slug(legacy).expect("legacy slug parses");
            assert_eq!(id.slug(), canonical);
            let from_json: ScenarioId = serde_json::from_str(&format!("\"{legacy}\"")).unwrap();
            assert_eq!(from_json, id);
            assert_eq!(
                serde_json::to_string(&id).unwrap(),
                format!("\"{canonical}\"")
            );
            // A saved ScenarioConfig carrying the legacy ID still deserialises.
            let mut cfg = serde_json::to_value(ScenarioConfig::preset(id)).unwrap();
            cfg["id"] = serde_json::Value::String(legacy.to_owned());
            let parsed: ScenarioConfig = serde_json::from_value(cfg).unwrap();
            assert_eq!(parsed.id, id);
        }
    }

    #[test]
    fn advertised_metadata_matches_the_preset_that_runs() {
        for d in list_scenarios() {
            let cfg = ScenarioConfig::preset(d.id);
            assert_eq!(
                d.default_controller, cfg.controller,
                "{}: advertised default controller differs from the preset",
                d.slug
            );
            assert_eq!(d.fidelity, cfg.fidelity, "{}: fidelity", d.slug);
        }
    }

    #[test]
    fn active_glare_scenario_is_a_planar_e4_run_not_a_laser_run() {
        let id = ScenarioId::E4ActiveGlareAvoidance;
        assert_eq!(id.experiment(), "E4");
        assert!(!id.is_e5_laser());
    }

    #[test]
    fn false_proposal_scenario_advertises_its_zero_false_recovery_criterion() {
        let d = list_scenarios()
            .into_iter()
            .find(|d| d.id == ScenarioId::E3FalseProposalRejection)
            .unwrap();
        assert!(
            d.success_criteria
                .iter()
                .any(|c| c.contains("false relocalization"))
        );
    }

    #[test]
    fn all_presets_pass_validation_and_category_partitions() {
        let all = list_scenarios();
        let mut n_exp = 0usize;
        let mut n_suite = 0usize;
        for d in &all {
            let cfg = ScenarioConfig::preset(d.id);
            assert!(
                cfg.validate().is_ok(),
                "{}: preset failed validation",
                d.slug
            );
            match d.category {
                ScenarioCategory::Experiment => n_exp += 1,
                ScenarioCategory::RegressionSuite => n_suite += 1,
            }
        }
        assert!(n_exp > 0 && n_suite > 0);
        assert_eq!(
            ScenarioId::E5TiltedPlaneLaser.category(),
            ScenarioCategory::Experiment
        );
        assert_eq!(
            ScenarioId::E5GrazingRayGuard.category(),
            ScenarioCategory::RegressionSuite
        );
        assert_eq!(
            ScenarioId::E0PbvsConverge.category(),
            ScenarioCategory::RegressionSuite
        );
    }

    #[test]
    fn validation_rejects_bad_intervals_bounds_and_surface() {
        let mut bad = ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser);
        bad.dt_s = -0.01;
        bad.render_occlusion_window = Some((1.5, 1.0));
        bad.surface_3d = Some(Surface3D::CylindricalFilletSeam {
            origin_world_m: [0.5, 0.0, 0.02],
            radius_m: 0.005,
            roll_deg: 5.0,
            seam_half_length_m: 0.1,
            groove_depth_m: 0.003,
            groove_half_width_m: 0.005,
        });
        let errs = bad.validate().expect_err("expected validation errors");
        assert!(errs.iter().any(|e| e.contains("dt_s")));
        assert!(errs.iter().any(|e| e.contains("render_occlusion_window")));
        assert!(errs.iter().any(|e| e.contains("radius_m")));
    }

    #[test]
    fn custom_surface_3d_round_trips_in_scenario_config() {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser);
        cfg.custom_title = Some("Custom steep bevel".to_owned());
        cfg.surface_3d = Some(Surface3D::TiltedPlaneSeam {
            origin_world_m: [0.52, -0.02, 0.02],
            tilt_x_deg: 14.0,
            tilt_y_deg: -6.0,
            seam_half_length_m: 0.12,
            groove_depth_m: 0.004,
            groove_half_width_m: 0.006,
        });
        let json = serde_json::to_string(&cfg).unwrap();
        let back: ScenarioConfig = serde_json::from_str(&json).unwrap();
        assert_eq!(back.surface_3d, cfg.surface_3d);
        assert_eq!(back.custom_title.as_deref(), Some("Custom steep bevel"));
        assert!(back.validate().is_ok());
    }
}
