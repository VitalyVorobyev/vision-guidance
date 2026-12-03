//! Built-in scenario catalog and serializable experiment configurations.

use serde::{Deserialize, Serialize};
use vg_control::{ContourControlConfig, IbvsConfig, PbvsConfig};
use vg_core::{FidelityTier, Pose2D};
use vg_sim::{ActuatorLimits, CalibrationMismatch, ObjectMotion, TimingPerturbations};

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
        }
    }

    /// Parse scenario slug.
    #[must_use]
    pub fn from_slug(s: &str) -> Option<Self> {
        match s {
            "e0_pbvs_converge" => Some(Self::E0PbvsConverge),
            "e0_ibvs_converge" => Some(Self::E0IbvsConverge),
            "e0_line_follow_disturbance" => Some(Self::E0LineFollowDisturbance),
            "e0_calibration_mismatch" => Some(Self::E0CalibrationMismatch),
            "e0_lost_observation_stop" => Some(Self::E0LostObservationStop),
            _ => None,
        }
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
}

/// Acceptance criteria evaluated by `vg-eval` at the end of a run.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct AcceptanceGate {
    /// Maximum acceptable cross-track RMS (mm).
    pub max_cross_track_rms_mm: Option<f64>,
    /// Maximum acceptable final position error (mm) for setpoint tasks.
    pub max_final_pos_mm: Option<f64>,
    /// Maximum acceptable yaw RMS (deg).
    pub max_yaw_rms_deg: Option<f64>,
    /// Require the controller to enter `Stopped` before the run ends (loss-safety test).
    pub expect_stopped: bool,
}

impl Default for AcceptanceGate {
    fn default() -> Self {
        Self {
            max_cross_track_rms_mm: Some(2.5),
            max_final_pos_mm: None,
            max_yaw_rms_deg: Some(3.0),
            expect_stopped: false,
        }
    }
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
    /// Pass/fail gate.
    pub gate: AcceptanceGate,
}

impl ScenarioConfig {
    /// Construct the canonical default configuration for `id`.
    #[must_use]
    pub fn preset(id: ScenarioId) -> Self {
        match id {
            ScenarioId::E0PbvsConverge => Self {
                id,
                fidelity: FidelityTier::Analytical,
                seed: 101,
                dt_s: 0.01,
                duration_s: 3.0,
                controller: ControllerMode::Pbvs,
                initial_offset_mm_deg: [35.0, -25.0, 40.0, 12.0],
                initial_object_pose: Pose2D::identity(),
                object_motion: ObjectMotion::Static,
                timing: TimingPerturbations::default(),
                calibration_mismatch: CalibrationMismatch::default(),
                actuator: ActuatorLimits::default(),
                pbvs: PbvsConfig::default(),
                ibvs: IbvsConfig::default(),
                contour: ContourControlConfig::default(),
                gate: AcceptanceGate {
                    max_cross_track_rms_mm: None,
                    max_final_pos_mm: Some(0.5),
                    max_yaw_rms_deg: None,
                    expect_stopped: false,
                },
            },
            ScenarioId::E0IbvsConverge => Self {
                id,
                fidelity: FidelityTier::Analytical,
                seed: 102,
                dt_s: 0.01,
                duration_s: 4.2,
                controller: ControllerMode::Ibvs,
                initial_offset_mm_deg: [35.0, -25.0, 40.0, 12.0],
                initial_object_pose: Pose2D::identity(),
                object_motion: ObjectMotion::Static,
                timing: TimingPerturbations::default(),
                calibration_mismatch: CalibrationMismatch::default(),
                actuator: ActuatorLimits::default(),
                pbvs: PbvsConfig::default(),
                ibvs: IbvsConfig::default(),
                contour: ContourControlConfig::default(),
                gate: AcceptanceGate {
                    max_cross_track_rms_mm: None,
                    max_final_pos_mm: Some(0.8),
                    max_yaw_rms_deg: None,
                    expect_stopped: false,
                },
            },
            ScenarioId::E0LineFollowDisturbance => Self {
                id,
                fidelity: FidelityTier::Analytical,
                seed: 103,
                dt_s: 0.01,
                duration_s: 3.6,
                controller: ControllerMode::ContourClosedLoop,
                initial_offset_mm_deg: [-80.0, 4.0, 0.0, 2.0],
                initial_object_pose: Pose2D::identity(),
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
                calibration_mismatch: CalibrationMismatch::default(),
                actuator: ActuatorLimits::default(),
                pbvs: PbvsConfig::default(),
                ibvs: IbvsConfig::default(),
                contour: ContourControlConfig::default(),
                gate: AcceptanceGate {
                    max_cross_track_rms_mm: Some(1.6),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(1.5),
                    expect_stopped: false,
                },
            },
            ScenarioId::E0CalibrationMismatch => Self {
                id,
                fidelity: FidelityTier::Analytical,
                seed: 104,
                dt_s: 0.01,
                duration_s: 3.0,
                controller: ControllerMode::ContourClosedLoop,
                initial_offset_mm_deg: [-70.0, 0.0, 0.0, 0.0],
                initial_object_pose: Pose2D::identity(),
                object_motion: ObjectMotion::Static,
                timing: TimingPerturbations::default(),
                calibration_mismatch: CalibrationMismatch {
                    eih_dx_mm: 0.0,
                    eih_dy_mm: 3.0,
                    eih_dz_mm: 0.0,
                    eih_dyaw_deg: 1.5,
                },
                actuator: ActuatorLimits::default(),
                pbvs: PbvsConfig::default(),
                ibvs: IbvsConfig::default(),
                contour: ContourControlConfig::default(),
                gate: AcceptanceGate {
                    // Calibration mismatch creates a measurable bias (~3 mm); report cleanly without failing.
                    max_cross_track_rms_mm: Some(5.0),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(3.0),
                    expect_stopped: false,
                },
            },
            ScenarioId::E0LostObservationStop => Self {
                id,
                fidelity: FidelityTier::Analytical,
                seed: 105,
                dt_s: 0.01,
                duration_s: 2.5,
                controller: ControllerMode::ContourClosedLoop,
                initial_offset_mm_deg: [-60.0, 0.0, 0.0, 0.0],
                initial_object_pose: Pose2D::identity(),
                object_motion: ObjectMotion::Static,
                timing: TimingPerturbations {
                    dropout_windows: vec![(0.8, 2.5)],
                    ..TimingPerturbations::default()
                },
                calibration_mismatch: CalibrationMismatch::default(),
                actuator: ActuatorLimits::default(),
                pbvs: PbvsConfig::default(),
                ibvs: IbvsConfig::default(),
                contour: ContourControlConfig::default(),
                gate: AcceptanceGate {
                    max_cross_track_rms_mm: None,
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: None,
                    expect_stopped: true,
                },
            },
        }
    }
}

/// List all built-in scenarios with descriptions.
#[must_use]
pub fn list_scenarios() -> Vec<ScenarioDescriptor> {
    vec![
        ScenarioDescriptor {
            id: ScenarioId::E0PbvsConverge,
            slug: ScenarioId::E0PbvsConverge.slug().to_owned(),
            title: "E0: PBVS Setpoint Convergence".to_owned(),
            description: "6-DOF Position-Based Visual Servoing from [35, -25, 40] mm, 12 deg offset onto a fixed planar 4-point target.".to_owned(),
            fidelity: FidelityTier::Analytical,
            default_controller: ControllerMode::Pbvs,
        },
        ScenarioDescriptor {
            id: ScenarioId::E0IbvsConverge,
            slug: ScenarioId::E0IbvsConverge.slug().to_owned(),
            title: "E0: IBVS Setpoint Convergence".to_owned(),
            description: "6-DOF Image-Based Visual Servoing using backprojected normalized rays and the 2N×6 interaction matrix.".to_owned(),
            fidelity: FidelityTier::Analytical,
            default_controller: ControllerMode::Ibvs,
        },
        ScenarioDescriptor {
            id: ScenarioId::E0LineFollowDisturbance,
            slug: ScenarioId::E0LineFollowDisturbance.slug().to_owned(),
            title: "E0: Line Following + Step Disturbance".to_owned(),
            description: "Tangential straight-edge following with 20 ms delay and a mid-run 6 mm / 2.5 deg workpiece step shift.".to_owned(),
            fidelity: FidelityTier::Analytical,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioDescriptor {
            id: ScenarioId::E0CalibrationMismatch,
            slug: ScenarioId::E0CalibrationMismatch.slug().to_owned(),
            title: "E0: Hand-Eye Calibration Mismatch".to_owned(),
            description: "Line following when true eye-in-hand camera differs from AssumedCalibration by 3 mm lateral and 1.5 deg yaw.".to_owned(),
            fidelity: FidelityTier::Analytical,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioDescriptor {
            id: ScenarioId::E0LostObservationStop,
            slug: ScenarioId::E0LostObservationStop.slug().to_owned(),
            title: "E0: Observation Loss Safety Hold -> Stop".to_owned(),
            description: "Verifies zero-velocity Hold followed by latched Stopped when camera frames drop out past max_dropout_s.".to_owned(),
            fidelity: FidelityTier::Analytical,
            default_controller: ControllerMode::ContourClosedLoop,
        },
    ]
}
