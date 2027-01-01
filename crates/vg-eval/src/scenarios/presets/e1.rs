//! E1: external camera, then an open-loop path.

use vg_control::ContourControlConfig;
use vg_core::{FidelityTier, Pose2D};
use vg_runtime::LINE_PATH_SHARE;

use super::base;
use crate::image_runner::STRAIGHT_EDGE_HALF_LENGTH_MM;
use crate::scenarios::{
    AcceptanceGate, ControllerMode, ExternalPriorMode, PlanarContourSpec, ScenarioConfig,
    ScenarioId, ShapePreset, Task,
};

/// Time to drive the whole path at the nominal speed, rounded up to 0.1 s: 167.2 mm at 45 mm/s
/// take 3.72 s.
fn path_duration_s() -> f64 {
    let path_mm = 2.0 * STRAIGHT_EDGE_HALF_LENGTH_MM * LINE_PATH_SHARE;
    let speed_mm_s = 1e3 * ContourControlConfig::default().nominal_speed_m_s;
    (10.0 * path_mm / speed_mm_s).ceil() / 10.0
}

pub(crate) fn external_line_open_loop() -> ScenarioConfig {
    let task = PlanarContourSpec {
        fidelity: FidelityTier::SyntheticImage,
        controller: ControllerMode::OpenLoopBaseline,
        initial_offset_mm_deg: [0.0; 4],
        initial_object_pose: Pose2D::from_mm_deg(10.0, -14.0, 16.0),
        shape_preset: ShapePreset::StraightEdge,
        external_prior_mode: ExternalPriorMode::StraightLine { use_render: false },
        ..PlanarContourSpec::straight_line()
    };
    base(
        ScenarioId::E1ExternalLineOpenLoop,
        201,
        path_duration_s(),
        Task::PlanarContour(Box::new(task)),
        AcceptanceGate {
            max_cross_track_rms_mm: Some(0.5),
            max_yaw_rms_deg: Some(1.5),
            max_tilt_rms_deg: Some(1.5),
            min_progress_frac: Some(0.8),
            ..AcceptanceGate::NONE
        },
    )
}
