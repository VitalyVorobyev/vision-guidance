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

use vg_core::StereoRigMode;
use vg_sim::{
    ActuatorLimits, CalibrationMismatch, ObjectMotion, RenderConfig, StereoCalibrationMismatch,
    TimingPerturbations,
};

use super::config::{AcceptanceGate, PlanarContourSpec, ScenarioConfig};
use super::id::ScenarioId;
use super::task::Task;

/// Progress floor of the wrist-camera contour presets, which cover 23 to 30 % of the contour in
/// their run time. It is there to fail a run that stands still, not one that is a little slow.
const MIN_CONTOUR_PROGRESS: f64 = 0.15;

/// The base every preset family starts from: a static part, default timing, actuator and images.
fn base(
    id: ScenarioId,
    seed: u64,
    duration_s: f64,
    task: Task,
    gate: AcceptanceGate,
) -> ScenarioConfig {
    ScenarioConfig {
        id,
        cell: None,
        task,
        seed,
        dt_s: 0.01,
        duration_s,
        object_motion: ObjectMotion::Static,
        timing: TimingPerturbations::default(),
        calibration_mismatch: CalibrationMismatch::default(),
        actuator: ActuatorLimits::default(),
        render_occlusion_window: None,
        render: RenderConfig::default(),
        stereo_rig: StereoRigMode::default(),
        stereo_mismatch: StereoCalibrationMismatch::default(),
        custom_title: None,
        gate,
    }
}

/// The settings of the task in a preset that is derived from a contour preset.
fn planar(cfg: &mut ScenarioConfig) -> &mut PlanarContourSpec {
    cfg.planar_mut()
        .expect("the preset is made from a contour preset")
}
