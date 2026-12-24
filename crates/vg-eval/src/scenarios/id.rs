//! Scenario identifiers, slugs, experiment families and categories.
//!
//! Everything per scenario (slug, family, category, texts, preset) is looked up in the one
//! registry table [`super::SCENARIOS`]; this module only names the identifiers.

use serde::{Deserialize, Serialize};

use super::registry::{SCENARIOS, ScenarioSpec};

/// Where a preset is used: shown in the Studio, or run only by the regression set.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ScenarioCategory {
    /// Practical guidance demonstration listed in the Studio.
    #[default]
    #[serde(alias = "experiment")]
    Showcase,
    /// Baseline, gate, ablation or stress preset run by `vg-cli regress`; hidden from the Studio.
    #[serde(alias = "regression_suite")]
    Regression,
}

/// Experiment family a scenario belongs to (`E0` … `E6`, `G1`, `G7`, `G8`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ScenarioFamily {
    /// Guidance laws on an analytical model.
    E0,
    /// External camera, then an open-loop path.
    E1,
    /// Finding an unknown contour.
    E2,
    /// Moving parts, latency and recovery.
    E3,
    /// Wrist camera following a contour.
    E4,
    /// Laser stripe following a seam (run by the E5 laser runner).
    E5,
    /// Acquisition guided by a part prior.
    E6,
    /// Reaching a pose from a detected part (run by the pose-reach runner).
    G1,
    /// Following a moving 3D workpiece (run by the object-follow runner).
    G7,
    /// A static camera guides the tool to a 3D part (run by the object-follow runner).
    G8,
}

impl ScenarioFamily {
    /// Family label (`"E0"` … `"E6"`, `"G1"`, `"G7"`).
    #[must_use]
    pub const fn code(self) -> &'static str {
        match self {
            Self::E0 => "E0",
            Self::E1 => "E1",
            Self::E2 => "E2",
            Self::E3 => "E3",
            Self::E4 => "E4",
            Self::E5 => "E5",
            Self::E6 => "E6",
            Self::G1 => "G1",
            Self::G7 => "G7",
            Self::G8 => "G8",
        }
    }

    /// What the family studies, in a few words (for grouping in a picker).
    #[must_use]
    pub const fn title(self) -> &'static str {
        match self {
            Self::E0 => "Guidance laws on an analytical model",
            Self::E1 => "External camera, then an open-loop path",
            Self::E2 => "Finding an unknown contour",
            Self::E3 => "Moving parts, latency and recovery",
            Self::E4 => "Wrist camera following a contour",
            Self::E5 => "Laser stripe following a seam",
            Self::E6 => "Acquisition guided by a part prior",
            Self::G1 => "Reaching a pose from a detected part",
            Self::G7 => "Following a moving 3D workpiece",
            Self::G8 => "A static camera guides the tool to a 3D part",
        }
    }
}

/// Built-in benchmark scenario identifiers.
///
/// Adding a scenario: a variant here, one [`ScenarioSpec`] entry in [`SCENARIOS`] and its
/// preset constructor under `scenarios/presets/`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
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
    /// Conductor Fresnel specular glare, thin-lens DoF, EMVA 1288 sensor noise, and robot arm occlusion/shadows (`F24`/`F16`).
    E4PhotometricMetallicGlare,
    /// E4: Same physical brushed-steel coaxial ring light cell with cross-polarized emitter/analyzer
    /// suppressing Conductor Fresnel glare (`F24`/`F16`).
    E4PhotometricCrossPolarized,
    /// E4 harsh baseline: servo lag, command delay, staged latency, and Markov burst loss.
    E4ServoLagBurstLoss,
    /// E4: Fixed-view planar contour following under directional specular glare lobes
    /// (`T1` glare covariance calibration and stereo-glare baseline). Accepts the removed
    /// active-view IDs `e4_active_glare_avoidance` / `e5_active_glare_avoidance` on input.
    #[serde(
        alias = "e4_active_glare_avoidance",
        alias = "e5_active_glare_avoidance"
    )]
    E4SpecularGlare,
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
    /// G7: follow the dome fixture on a conveyor with turntable, wobble and heave.
    G7DomeConveyorWobble,
    /// G7: follow the bead snowflake on a tilting turntable (near-6-fold symmetry).
    G7SnowflakeTurntableTilt,
    /// G7: lose the dome behind an occluder, hold, and re-acquire it.
    G7OcclusionReacquire,
    /// G7: stress case, fast conveyor and turntable.
    G7DomeFastMotion,
    /// G7: cluttered table, target anywhere in the survey region; classical region-wide search.
    G7ClutterClassical,
    /// G7: the same cluttered scene, simulated proposals narrow the search.
    G7ClutterProposals,
    /// G7: follow the turned housing, a mesh-derived model (occluding contours, render mesh).
    G7HousingTurntable,
    /// G7: the same cluttered scene, frozen proposals of a real model (SAM 2.1 instances,
    /// DINOv3 one-shot identity) narrow the search.
    G7ClutterLearned,
    /// G7: the turned housing as machined aluminium in the photometric mesh renderer
    /// (specular highlights, panel shadows, EMVA 1288 sensor); twin of `G7HousingTurntable`.
    G7HousingTurntablePhotometric,
    /// G8: a static ceiling camera measures the turned housing's pose; the robot stays parked.
    G8StaticMeasure,
    /// G8: the static camera guides a tool frame to a goal above the part.
    G8StaticGuide,
    /// G8: the robot holds a plate that hides the part as it arrives; the filter coasts.
    G8StaticGuideOccluded,
    /// G8: as `G8StaticGuideOccluded` with a deliberate eye-to-hand calibration error.
    G8StaticGuideCalibError,
    /// G8: as `G8StaticGuideOccluded` with a hidden joint bias and repeatability, so the
    /// predicted robot (encoder joints) differs from the drawn one (true joints).
    G8StaticGuideJointError,
}

impl ScenarioId {
    /// Legacy slugs still accepted on input (CLI, HTTP API, JSON) and the canonical slug
    /// each one maps to. [`Self::slug`] never returns a legacy slug.
    pub const LEGACY_SLUGS: [(&'static str, &'static str); 4] = [
        ("e4_active_glare_avoidance", "e4_specular_glare"),
        ("e5_active_glare_avoidance", "e4_specular_glare"),
        ("e6_teach_repeat_rigid", "e6_prior_guided_acquisition_moved"),
        (
            "e6_teach_repeat_variant",
            "e6_prior_guided_acquisition_scaled",
        ),
    ];

    /// The registry entry of this scenario.
    ///
    /// # Panics
    ///
    /// If the variant has no entry in [`SCENARIOS`] (a registry test guards this).
    #[must_use]
    pub const fn spec(self) -> &'static ScenarioSpec {
        let mut i = 0;
        while i < SCENARIOS.len() {
            if SCENARIOS[i].id as u8 == self as u8 {
                return &SCENARIOS[i];
            }
            i += 1;
        }
        panic!("scenario id missing from the SCENARIOS registry")
    }

    /// Every built-in scenario, in catalog order.
    pub fn all() -> impl Iterator<Item = Self> {
        SCENARIOS.iter().map(|spec| spec.id)
    }

    /// Canonical string slug for CLI and APIs.
    #[must_use]
    pub const fn slug(self) -> &'static str {
        self.spec().slug
    }

    /// Parse a scenario slug; legacy slugs in [`Self::LEGACY_SLUGS`] are accepted as aliases.
    #[must_use]
    pub fn from_slug(s: &str) -> Option<Self> {
        let canonical = Self::LEGACY_SLUGS
            .iter()
            .find(|(legacy, _)| *legacy == s)
            .map_or(s, |(_, canonical)| canonical);
        SCENARIOS
            .iter()
            .find(|spec| spec.slug == canonical)
            .map(|spec| spec.id)
    }

    /// Experiment family.
    #[must_use]
    pub const fn family(self) -> ScenarioFamily {
        self.spec().family
    }

    /// Whether this is a pose-reach (G1) scenario, run by `crate::pose_reach`.
    #[must_use]
    pub const fn is_pose_reach(self) -> bool {
        matches!(self.family(), ScenarioFamily::G1)
    }

    /// Whether this scenario executes the E5 3D calibrated laser-stripe runner.
    #[must_use]
    pub const fn is_e5_laser(self) -> bool {
        matches!(self.family(), ScenarioFamily::E5)
    }

    /// What the experiment family studies, in a few words.
    #[must_use]
    pub const fn experiment_title(self) -> &'static str {
        self.family().title()
    }

    /// Experiment family label (`"E0"` … `"E6"`, `"G1"`).
    #[must_use]
    pub const fn experiment(self) -> &'static str {
        self.family().code()
    }

    /// Whether the preset is a Studio showcase or a regression-set member.
    #[must_use]
    pub const fn category(self) -> ScenarioCategory {
        self.spec().category
    }
}
