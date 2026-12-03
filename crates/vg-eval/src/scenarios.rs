//! Built-in scenario catalog and serializable experiment configurations.

use serde::{Deserialize, Serialize};
use vg_control::{ContourControlConfig, IbvsConfig, PbvsConfig, UncertaintyPolicy};
use vg_core::{FidelityTier, Pose2D};
use vg_sim::{
    ActuatorLimits, BurstDropModel, CalibrationMismatch, GlareSpot, LaserCalibrationMismatch,
    ObjectMotion, PipelineLatencyModel, RenderConfig, TimingPerturbations,
};

/// Procedural workpiece shape preset for Mode B image experiments.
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
    /// Scaled/aspect-ratio plate variant for E6 teach-and-repeat transfer.
    PlateVariant,
}

/// Strategy for acquiring the initial contour prior from external images (E2/E6).
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case")]
pub enum ExternalPriorMode {
    /// Classical Otsu thresholding + connected components + EdgeTracker refinement.
    #[default]
    Otsu,
    /// Unrefined coarse semantic prior mask lifted directly to table (ablation baseline).
    CoarseMaskOnly,
    /// Exchangeable coarse neural-style prior refined by deterministic two-pass `EdgeTracker`.
    HybridSubpixelFromPrior,
    /// Replay an offline frozen `PriorProposal` JSON file refined by two-pass `EdgeTracker`.
    FrozenJsonPrior {
        /// Path relative to workspace root or absolute path to JSON fixture.
        path: String,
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
    /// E1: External camera Mode B image -> LSD line localization -> open-loop robot execution.
    E1ExternalLineOpenLoop,
    /// E2: Unknown planar contour extraction suite (Kidney, BracketL, PlateWithHole, Distractor).
    E2UnknownContourSuite,
    /// E2: Textured hybrid ablation comparing coarse semantic prior vs subpixel-refined contour.
    E2HybridTexturedAblation,
    /// E3: Dynamic moving/rotating workpiece tracked with timestamp-aware EKF delay compensation.
    E3DynamicConstantVelocity,
    /// E3: Oscillating workpiece under variable latency jitter tracked with EKF.
    E3DynamicSinusoidal,
    /// E3: Temporary occlusion + part jump recovered via slow async `ShapeMatcher` + geometric gate.
    E3MultirateOcclusionRecovery,
    /// E3: Injects deliberately false global relocalization proposals to test geometric rejection.
    E3FalseProposalRejection,
    /// E4: Central milestone — eye-in-hand contour following under Mode B images & disturbance.
    E4EyeInHandContourFollow,
    /// E4: Open-loop baseline under identical setup & disturbance for comparison.
    E4OpenLoopBaseline,
    /// E4: Eye-in-hand camera pixel occlusion triggering safe `Hold` -> `Stopped`.
    E4OcclusionHoldStop,
    /// E4 harsh baseline: low contrast, surface texture, and saturated glare spots.
    E4HarshPhotometric,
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
    /// E5: Active 2-DOF optical viewpoint tilt within <=15 deg cone avoiding directional specular glare.
    E5ActiveGlareAvoidance,
    /// E6: Teach-and-repeat transfer to a rigidly translated/rotated workpiece via hybrid prior.
    E6TeachRepeatRigid,
    /// E6: Teach-and-repeat transfer to a scaled/aspect-ratio variant via frozen prior + EdgeTracker.
    E6TeachRepeatVariant,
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
            Self::E4ServoLagBurstLoss => "e4_servo_lag_burst_loss",
            Self::E4UncertaintyAblation => "e4_uncertainty_ablation",
            Self::E5TiltedPlaneLaser => "e5_tilted_plane_laser",
            Self::E5CurvedSurfaceSeam => "e5_curved_surface_seam",
            Self::E5LaserCalibMismatch => "e5_laser_calib_mismatch",
            Self::E5GrazingRayGuard => "e5_grazing_ray_guard",
            Self::E5ActiveGlareAvoidance => "e5_active_glare_avoidance",
            Self::E6TeachRepeatRigid => "e6_teach_repeat_rigid",
            Self::E6TeachRepeatVariant => "e6_teach_repeat_variant",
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
            "e4_servo_lag_burst_loss" => Some(Self::E4ServoLagBurstLoss),
            "e4_uncertainty_ablation" => Some(Self::E4UncertaintyAblation),
            "e5_tilted_plane_laser" => Some(Self::E5TiltedPlaneLaser),
            "e5_curved_surface_seam" => Some(Self::E5CurvedSurfaceSeam),
            "e5_laser_calib_mismatch" => Some(Self::E5LaserCalibMismatch),
            "e5_grazing_ray_guard" => Some(Self::E5GrazingRayGuard),
            "e5_active_glare_avoidance" => Some(Self::E5ActiveGlareAvoidance),
            "e6_teach_repeat_rigid" => Some(Self::E6TeachRepeatRigid),
            "e6_teach_repeat_variant" => Some(Self::E6TeachRepeatVariant),
            _ => None,
        }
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
    /// Procedural workpiece preset for Mode B image runs.
    #[serde(default)]
    pub shape_preset: ShapePreset,
    /// Metric offset applied to extracted contours (mm).
    #[serde(default)]
    pub contour_offset_mm: f32,
    /// Optional `[start_s, end_s]` window where rendered eye-in-hand images are occluded.
    #[serde(default)]
    pub render_occlusion_window: Option<(f64, f64)>,
    /// Mode B rendering appearance and photometric hazard configuration.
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
    /// Pass/fail gate.
    pub gate: AcceptanceGate,
}

impl ScenarioConfig {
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
            gate,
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
                        expect_stopped: false,
                    },
                )
            },
            ScenarioId::E2UnknownContourSuite => Self {
                fidelity: FidelityTier::SyntheticImage,
                initial_offset_mm_deg: [0.0; 4],
                initial_object_pose: Pose2D::from_mm_deg(8.0, -6.0, 14.0),
                shape_preset: ShapePreset::Kidney,
                contour_offset_mm: -3.0,
                ..base_e0(
                    id,
                    202,
                    1.0,
                    ControllerMode::OpenLoopBaseline,
                    AcceptanceGate {
                        max_cross_track_rms_mm: Some(1.0),
                        max_final_pos_mm: None,
                        max_yaw_rms_deg: Some(4.0),
                        expect_stopped: false,
                    },
                )
            },
            ScenarioId::E2HybridTexturedAblation => {
                let mut base = Self::preset(ScenarioId::E4EyeInHandContourFollow);
                base.id = id;
                base.seed = 203;
                base.duration_s = 3.2;
                base.controller = ControllerMode::OpenLoopBaseline;
                base.object_motion = ObjectMotion::Static;
                base.initial_object_pose = Pose2D::from_mm_deg(8.0, -6.0, 14.0);
                base.contour_offset_mm = -3.0;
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
                };
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(0.55),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(3.0),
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
                base.contour.use_ekf_delay_comp = true;
                base.contour.nominal_speed_m_s = 0.038;
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(1.2),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(3.0),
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
                base.contour.use_ekf_delay_comp = true;
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(1.5),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(3.2),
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
                    delta_x_mm: 3.5,
                    delta_y_mm: 7.5,
                    delta_yaw_deg: 2.5,
                };
                base.render_occlusion_window = Some((0.85, 1.35));
                base.global_reloc_fps = 4.0;
                base.global_reloc_delay_s = 0.08;
                base.contour.use_ekf_delay_comp = true;
                base.contour.safety.max_dropout_s = 1.2;
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(2.5),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(4.0),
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
                base.contour.use_ekf_delay_comp = true;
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
                        max_yaw_rms_deg: Some(3.0),
                        expect_stopped: false,
                    },
                )
            },
            ScenarioId::E4OpenLoopBaseline => Self {
                id,
                controller: ControllerMode::OpenLoopBaseline,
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
                    expect_stopped: true,
                };
                base
            }
            ScenarioId::E5ActiveGlareAvoidance => {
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
                };
                base.gate = AcceptanceGate {
                    max_cross_track_rms_mm: Some(0.90),
                    max_final_pos_mm: None,
                    max_yaw_rms_deg: Some(10.0),
                    expect_stopped: false,
                };
                base
            }
            ScenarioId::E6TeachRepeatRigid => {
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
                    expect_stopped: false,
                };
                base
            }
            ScenarioId::E6TeachRepeatVariant => {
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
                    expect_stopped: false,
                };
                base
            }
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
        ScenarioDescriptor {
            id: ScenarioId::E1ExternalLineOpenLoop,
            slug: ScenarioId::E1ExternalLineOpenLoop.slug().to_owned(),
            title: "E1: External LSD Line Guidance".to_owned(),
            description: "Mode B external camera image -> LsdDetector -> calibrated pixel_to_plane path -> open-loop UR5e execution.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::OpenLoopBaseline,
        },
        ScenarioDescriptor {
            id: ScenarioId::E2UnknownContourSuite,
            slug: ScenarioId::E2UnknownContourSuite.slug().to_owned(),
            title: "E2: Unknown Planar Contour Suite".to_owned(),
            description: "Otsu + boundaries_of_mask + two-pass EdgeTracker + Curve::offset across Kidney, BracketL, PlateWithHole, and distractors.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::OpenLoopBaseline,
        },
        ScenarioDescriptor {
            id: ScenarioId::E2HybridTexturedAblation,
            slug: ScenarioId::E2HybridTexturedAblation.slug().to_owned(),
            title: "E2: Hybrid Semantic-to-Subpixel Ablation".to_owned(),
            description: "Textured Kidney contour initialized from a noisy coarse region prior and locked onto subpixel edges via two-pass EdgeTracker.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioDescriptor {
            id: ScenarioId::E3DynamicConstantVelocity,
            slug: ScenarioId::E3DynamicConstantVelocity.slug().to_owned(),
            title: "E3: Dynamic Object Constant-Velocity EKF".to_owned(),
            description: "Moving/rotating Kidney (8, -5 mm/s, 1.5 deg/s) with 40 ms camera delay tracked via timestamp-aware Darboux EKF.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioDescriptor {
            id: ScenarioId::E3DynamicSinusoidal,
            slug: ScenarioId::E3DynamicSinusoidal.slug().to_owned(),
            title: "E3: Dynamic Object Sinusoidal Jitter EKF".to_owned(),
            description: "Sinusoidally oscillating Kidney contour under 35 ms + 8 ms jitter compensated by EKF velocity feedforward.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioDescriptor {
            id: ScenarioId::E3MultirateOcclusionRecovery,
            slug: ScenarioId::E3MultirateOcclusionRecovery.slug().to_owned(),
            title: "E3: Multirate Occlusion & ShapeMatcher Recovery".to_owned(),
            description: "0.5 s eye-in-hand occlusion + 8 mm part shift recovered via 4 Hz ShapeMatcher relocalization gated on native EdgeTracker pixels.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioDescriptor {
            id: ScenarioId::E3FalseProposalRejection,
            slug: ScenarioId::E3FalseProposalRejection.slug().to_owned(),
            title: "E3: False Global Proposal Rejection".to_owned(),
            description: "Injects adversarial global hypotheses into the slow relocalization queue to verify zero false recoveries.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioDescriptor {
            id: ScenarioId::E4EyeInHandContourFollow,
            slug: ScenarioId::E4EyeInHandContourFollow.slug().to_owned(),
            title: "E4: Eye-in-Hand Contour Following (Milestone)".to_owned(),
            description: "External acquisition of unseen Kidney contour + live 20 Hz eye-in-hand EdgeTracker closed-loop tracking under step disturbance.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioDescriptor {
            id: ScenarioId::E4OpenLoopBaseline,
            slug: ScenarioId::E4OpenLoopBaseline.slug().to_owned(),
            title: "E4: Open-Loop Contour Baseline".to_owned(),
            description: "Identical external acquisition and mid-run disturbance as E4 without live eye-in-hand visual feedback.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::OpenLoopBaseline,
        },
        ScenarioDescriptor {
            id: ScenarioId::E4OcclusionHoldStop,
            slug: ScenarioId::E4OcclusionHoldStop.slug().to_owned(),
            title: "E4: Image Occlusion Hold -> Stop".to_owned(),
            description: "Occludes rendered eye-in-hand camera frames mid-contour to verify EdgeTracker loss reporting and safe latched stop.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioDescriptor {
            id: ScenarioId::E4HarshPhotometric,
            slug: ScenarioId::E4HarshPhotometric.slug().to_owned(),
            title: "E4: Harsh Photometric Stress Baseline".to_owned(),
            description: "Low-contrast textured Kidney under localized saturated glare spots and exposure motion blur.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioDescriptor {
            id: ScenarioId::E4ServoLagBurstLoss,
            slug: ScenarioId::E4ServoLagBurstLoss.slug().to_owned(),
            title: "E4: Servo Lag & Burst Loss Baseline".to_owned(),
            description: "Staged pipeline latency, Markov burst frame drops, 35 ms servo lag, and 2-step command delay.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioDescriptor {
            id: ScenarioId::E4UncertaintyAblation,
            slug: ScenarioId::E4UncertaintyAblation.slug().to_owned(),
            title: "E4: Covariance-Aware Glare Control".to_owned(),
            description: "Boundary glare saturation filtering + propagated TaskCovariance2D controlling speed, gain, and Mahalanobis gating.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioDescriptor {
            id: ScenarioId::E5TiltedPlaneLaser,
            slug: ScenarioId::E5TiltedPlaneLaser.slug().to_owned(),
            title: "E5: Tilted Plane Laser-Seam Following".to_owned(),
            description: "Calibrated 20 Hz laser-stripe triangulation over a 9/-10 deg tilted V-groove plane with 6-DOF Darboux surface tracking.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioDescriptor {
            id: ScenarioId::E5CurvedSurfaceSeam,
            slug: ScenarioId::E5CurvedSurfaceSeam.slug().to_owned(),
            title: "E5: Curved Cylindrical Surface Seam".to_owned(),
            description: "3D laser-stripe surface tracking over a R=280 mm curved arch panel with 8 deg roll and sign-continuous normal estimation.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioDescriptor {
            id: ScenarioId::E5LaserCalibMismatch,
            slug: ScenarioId::E5LaserCalibMismatch.slug().to_owned(),
            title: "E5: Laser Plane Calibration Mismatch".to_owned(),
            description: "Quantifies observable 3D standoff/cross-track degradation under unmodeled 1.5 deg / 2.2 mm laser-sheet error.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioDescriptor {
            id: ScenarioId::E5GrazingRayGuard,
            slug: ScenarioId::E5GrazingRayGuard.slug().to_owned(),
            title: "E5: Grazing-Ray Conditioning Guard".to_owned(),
            description: "Rejects near-parallel ray/sheet samples via LaserProfileReject::GrazingRay and cleanly latches Hold -> Stopped.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioDescriptor {
            id: ScenarioId::E5ActiveGlareAvoidance,
            slug: ScenarioId::E5ActiveGlareAvoidance.slug().to_owned(),
            title: "E5: Active Optical Viewpoint Glare Avoidance".to_owned(),
            description: "Modulates redundant camera pitch/roll inside a <=15 deg incidence cone to dodge directional specular glare lobes.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioDescriptor {
            id: ScenarioId::E6TeachRepeatRigid,
            slug: ScenarioId::E6TeachRepeatRigid.slug().to_owned(),
            title: "E6: Teach-and-Repeat (Rigid Shift)".to_owned(),
            description: "Transfers taught metric offset path onto a +18/-12 mm, +14 deg shifted plate via semantic prior + subpixel EdgeTracker.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
        ScenarioDescriptor {
            id: ScenarioId::E6TeachRepeatVariant,
            slug: ScenarioId::E6TeachRepeatVariant.slug().to_owned(),
            title: "E6: Teach-and-Repeat (Scaled Variant)".to_owned(),
            description: "Transfers taught metric offset path onto a 135x90 mm variant plate via frozen JSON prior + subpixel EdgeTracker.".to_owned(),
            fidelity: FidelityTier::SyntheticImage,
            default_controller: ControllerMode::ContourClosedLoop,
        },
    ]
}
