//! Preset constructors, one module per experiment family. Each constructor is named by a
//! [`super::ScenarioSpec`] entry in the registry and returns that scenario's canonical
//! configuration (with its own `id`).

pub(super) mod e0;
pub(super) mod e1;
pub(super) mod e2;
pub(super) mod e3;
pub(super) mod e4;
pub(super) mod e5;
pub(super) mod e6;
pub(super) mod g1;
pub(super) mod g7;
pub(super) mod g8;

use vg_control::{ContourControlConfig, IbvsConfig, PbvsConfig};
use vg_core::{FidelityTier, Pose2D, StereoRigMode};
use vg_sim::{
    ActuatorLimits, CalibrationMismatch, LaserCalibrationMismatch, ObjectMotion, RenderConfig,
    StereoCalibrationMismatch, TimingPerturbations,
};

use super::config::{
    AcceptanceGate, ControllerMode, ExternalPriorMode, LaserRunConfig, ScenarioConfig, ShapePreset,
    Task, default_false_proposal_times_s,
};
use super::id::ScenarioId;

/// Progress floor of the wrist-camera contour presets, which cover 23 to 30 % of the contour in
/// their run time. It is there to fail a run that stands still, not one that is a little slow.
const MIN_CONTOUR_PROGRESS: f64 = 0.15;

/// The analytical (tier A) base every preset family starts from: a straight edge, static
/// part, default timing, actuator and control parameters, and a `[35, -25, 40] mm, 12 deg`
/// start offset.
fn base(
    id: ScenarioId,
    seed: u64,
    duration_s: f64,
    controller: ControllerMode,
    gate: AcceptanceGate,
) -> ScenarioConfig {
    ScenarioConfig {
        id,
        task: if controller.guidance_law().is_some() {
            Task::SetPoint
        } else {
            Task::PlanarContour
        },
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
        false_proposal_times_s: default_false_proposal_times_s(),
        external_prior_mode: ExternalPriorMode::default(),
        laser_mismatch: LaserCalibrationMismatch::default(),
        pose_reach: None,
        object_follow: None,
        seam_kind: None,
        surface_3d: None,
        laser: LaserRunConfig::default(),
        stereo_rig: StereoRigMode::default(),
        stereo_mismatch: StereoCalibrationMismatch::default(),
        part_elevation_mm: 0.0,
        part_tilt_deg: [0.0, 0.0],
        reject_glare_stations: true,
        custom_title: None,
        custom_scene: None,
        set_point_height_m: None,
        tool_gap_mm: None,
        tool_error_mm_deg: None,
        gate,
    }
}
