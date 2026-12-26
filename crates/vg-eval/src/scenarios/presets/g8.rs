//! G8: a static (eye-to-hand) camera measures a 3D part on the table and guides the robot's
//! tool to a pose relative to it (run by `crate::object_follow` with
//! `ObjectFollowSpec::static_camera`, ADR 0018). Tier B: mesh renders of the simplified CAD
//! model, the robot arm and a held plate at 1920 × 1200 from a camera 0.85 m from the part.

use vg_control::{ObjectFollowConfig, Se3FilterConfig};
use vg_core::{FidelityTier, Pose2D, WorkpieceAssetId};
use vg_sim::{Motion6Dof, ObjectMotion, PlatformSpec};

use super::base;
use crate::object_follow::{ObjectFollowGates, ObjectFollowSpec};
use crate::scenarios::{AcceptanceGate, ControllerMode, ScenarioConfig, ScenarioId, Task};
use crate::static_camera::{HeldToolSpec, PoseMmDeg, StaticCameraSpec, StaticGates};

/// Height of the part's underside above the table's work plane (mm): a 12 mm fixture plate
/// on 5 mm feet (the tabletop is 3 mm below the work plane, ADR 0012).
pub const G8_SUPPORT_MM: f64 = 14.0;
/// Static camera rate (Hz).
pub const G8_CAMERA_FPS: f64 = 15.0;
/// Clearance of the controlled tool frame above the top of the turned housing (mm).
const HOUSING_TOP_MM: f64 = 70.0;

/// Follower tuning for a static part: no feedforward, a near-static filter, and coasting as
/// long as the run (the part does not move while the robot hides it).
fn static_follow() -> ObjectFollowConfig {
    let d = ObjectFollowConfig::default();
    ObjectFollowConfig {
        gain_pos: 1.5,
        gain_rot: 1.5,
        feedforward: false,
        max_coast_s: 60.0,
        max_dropout_s: 60.0,
        filter: Se3FilterConfig {
            accel_psd: 1e-5_f64.powi(2),
            ang_accel_psd: 1e-4_f64.powi(2),
            init_vel_sigma_m_s: 2e-4,
            init_ang_vel_sigma_rad_s: 2e-3,
            extra_pos_sigma_m: 0.0,
            extra_rot_sigma_rad: 0.0,
            ..Se3FilterConfig::default()
        },
        fov: vg_control::FovGovernorConfig {
            enabled: false,
            ..d.fov
        },
        ..d
    }
}

/// The G8 base: the turned housing on its fixture plate, static, seen by the default static
/// camera; `camera` fills in the tool and gates.
fn base_g8(id: ScenarioId, seed: u64, duration_s: f64, camera: StaticCameraSpec) -> ScenarioConfig {
    let spec = ObjectFollowSpec {
        asset: WorkpieceAssetId::TurnedHousing.into(),
        platform: PlatformSpec {
            half_x_mm: 110.0,
            half_y_mm: 110.0,
            thickness_mm: 12.0,
            albedo: 0.15,
        },
        follow: static_follow(),
        steady_after_lock_s: 0.5,
        gates: ObjectFollowGates {
            max_lock_time_s: Some(1.0),
            ..ObjectFollowGates::default()
        },
        static_camera: Some(camera),
        ..ObjectFollowSpec::default()
    };
    let mut cfg = ScenarioConfig {
        fidelity: FidelityTier::SyntheticImage,
        initial_offset_mm_deg: [0.0; 4],
        initial_object_pose: Pose2D::from_mm_deg(18.0, -12.0, 35.0),
        object_motion: ObjectMotion::Rigid6Dof(Motion6Dof {
            base_height_mm: G8_SUPPORT_MM,
            ..Motion6Dof::default()
        }),
        gate: AcceptanceGate::NONE,
        task: Task::PartFollowing,
        object_follow: Some(spec),
        ..base(
            id,
            seed,
            duration_s,
            ControllerMode::Pbvs,
            AcceptanceGate::NONE,
        )
    };
    cfg.timing.camera_fps = G8_CAMERA_FPS;
    cfg
}

/// A 200 × 160 × 6 mm calibration plate on the flange; the controlled frame is the centre
/// of its face, 30 mm above the housing's top.
fn plate_camera(gates: StaticGates) -> StaticCameraSpec {
    StaticCameraSpec {
        held_tool: Some(HeldToolSpec::default()),
        tool0_se3_tool: PoseMmDeg {
            xyz_mm: [0.0, 0.0, 6.0],
            rpy_deg: [0.0; 3],
        },
        object_se3_tool: PoseMmDeg {
            xyz_mm: [0.0, 0.0, HOUSING_TOP_MM + 30.0],
            rpy_deg: [180.0, 0.0, 0.0],
        },
        gates,
        ..StaticCameraSpec::default()
    }
}

pub(crate) fn static_measure() -> ScenarioConfig {
    base_g8(
        ScenarioId::G8StaticMeasure,
        881,
        3.0,
        StaticCameraSpec {
            guide: false,
            gates: StaticGates {
                max_object_pos_mm: Some(1.0),
                max_object_rot_deg: Some(0.5),
                ..StaticGates::default()
            },
            ..StaticCameraSpec::default()
        },
    )
}

pub(crate) fn static_guide() -> ScenarioConfig {
    base_g8(
        ScenarioId::G8StaticGuide,
        882,
        8.0,
        StaticCameraSpec {
            // A 100 mm tool on the flange; its tip stops 40 mm above the housing's top.
            tool0_se3_tool: PoseMmDeg {
                xyz_mm: [0.0, 0.0, 100.0],
                rpy_deg: [0.0; 3],
            },
            object_se3_tool: PoseMmDeg {
                xyz_mm: [0.0, 0.0, HOUSING_TOP_MM + 40.0],
                rpy_deg: [180.0, 0.0, 0.0],
            },
            gates: StaticGates {
                max_object_pos_mm: Some(1.0),
                max_object_rot_deg: Some(0.5),
                max_final_tool_mm: Some(1.5),
                max_final_tool_deg: Some(0.5),
                ..StaticGates::default()
            },
            ..StaticCameraSpec::default()
        },
    )
}

pub(crate) fn static_guide_occluded() -> ScenarioConfig {
    base_g8(
        ScenarioId::G8StaticGuideOccluded,
        883,
        8.0,
        plate_camera(StaticGates {
            max_object_pos_mm: Some(1.0),
            max_object_rot_deg: Some(0.5),
            max_final_tool_mm: Some(1.5),
            max_final_tool_deg: Some(0.5),
            require_hidden_at_end: true,
            ..StaticGates::default()
        }),
    )
}

/// Hidden per-joint encoder bias of `g8_static_guide_joint_error` (rad): 5 mrad on every
/// joint, alternating signs.
pub const G8_JOINT_BIAS_RAD: [f64; 6] = [5e-3, -5e-3, 5e-3, -5e-3, 5e-3, -5e-3];
/// Per-step joint repeatability jitter of `g8_static_guide_joint_error` (rad, 1σ).
pub const G8_JOINT_REPEATABILITY_RAD: f64 = 2e-4;

/// The occluded guide with a hidden joint bias and repeatability: the occluders predicted
/// from the encoder angles are not where the robot is drawn (ADR 0018 amendment). The mask
/// is gated through the measured pose and the true hidden-at-end. The static camera does not see
/// the tool, so the final tool error is judged without the effect of the bias, with the limits of
/// the occluded guide, and reported in full.
pub(crate) fn static_guide_joint_error() -> ScenarioConfig {
    let mut cfg = base_g8(
        ScenarioId::G8StaticGuideJointError,
        885,
        8.0,
        plate_camera(StaticGates {
            max_object_pos_mm: Some(1.0),
            max_object_rot_deg: Some(0.5),
            max_tool_without_joint_error_mm: Some(1.5),
            max_tool_without_joint_error_deg: Some(0.5),
            require_hidden_at_end: true,
            ..StaticGates::default()
        }),
    );
    cfg.actuator.joint_bias_rad = G8_JOINT_BIAS_RAD.to_vec();
    cfg.actuator.repeatability_std_rad = G8_JOINT_REPEATABILITY_RAD;
    cfg
}

/// The occluded guide with the static camera 0.9 mm and 0.05° off its calibration (true vs
/// assumed), 1 to 2σ per axis of the declared calibration uncertainty. The error passes straight into
/// the tool pose: 0.05° at 0.85 m is 0.7 mm.
pub(crate) fn static_guide_calib_error() -> ScenarioConfig {
    let mut cfg = base_g8(
        ScenarioId::G8StaticGuideCalibError,
        884,
        8.0,
        plate_camera(StaticGates {
            max_final_tool_mm: Some(1.5),
            require_hidden_at_end: true,
            ..StaticGates::default()
        }),
    );
    if let Some(sc) = cfg
        .object_follow
        .as_mut()
        .and_then(|s| s.static_camera.as_mut())
    {
        sc.ext_mismatch_mm = [0.6, -0.5, 0.5];
        sc.ext_mismatch_deg = [0.03, -0.03, 0.02];
    }
    cfg
}
