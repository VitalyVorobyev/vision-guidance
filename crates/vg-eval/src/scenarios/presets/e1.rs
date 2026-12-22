//! E1: external camera, then an open-loop path.

use vg_core::{FidelityTier, Pose2D};

use super::base;
use crate::scenarios::{AcceptanceGate, ControllerMode, ScenarioConfig, ScenarioId, ShapePreset};

pub(crate) fn external_line_open_loop() -> ScenarioConfig {
    ScenarioConfig {
        fidelity: FidelityTier::SyntheticImage,
        initial_offset_mm_deg: [0.0; 4],
        initial_object_pose: Pose2D::from_mm_deg(10.0, -14.0, 16.0),
        shape_preset: ShapePreset::StraightEdge,
        ..base(
            ScenarioId::E1ExternalLineOpenLoop,
            201,
            2.8,
            ControllerMode::OpenLoopBaseline,
            AcceptanceGate {
                max_cross_track_rms_mm: Some(0.5),
                max_yaw_rms_deg: Some(1.5),
                min_progress_frac: Some(0.8),
                ..AcceptanceGate::NONE
            },
        )
    }
}
