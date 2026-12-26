//! E0: guidance laws on the analytical (tier A) model.

use vg_core::StopCause;
use vg_sim::{CalibrationMismatch, ObjectMotion, TimingPerturbations};

use super::base;
use crate::scenarios::{
    AcceptanceGate, PlanarContourSpec, ScenarioConfig, ScenarioId, SetPointController,
    SetPointSpec, Task,
};

/// A run to the set point with this controller.
fn set_point(controller: SetPointController) -> Task {
    Task::SetPoint(Box::new(SetPointSpec {
        controller,
        ..SetPointSpec::default()
    }))
}

/// A run along the straight line that starts with this offset.
fn line(initial_offset_mm_deg: [f64; 4]) -> Task {
    Task::PlanarContour(Box::new(PlanarContourSpec {
        initial_offset_mm_deg,
        ..PlanarContourSpec::straight_line()
    }))
}

pub(crate) fn pbvs_converge() -> ScenarioConfig {
    base(
        ScenarioId::E0PbvsConverge,
        101,
        3.0,
        set_point(SetPointController::Pbvs),
        AcceptanceGate {
            max_final_pos_mm: Some(0.5),
            ..AcceptanceGate::NONE
        },
    )
}

pub(crate) fn ibvs_converge() -> ScenarioConfig {
    base(
        ScenarioId::E0IbvsConverge,
        102,
        4.2,
        set_point(SetPointController::Ibvs),
        AcceptanceGate {
            max_final_pos_mm: Some(0.8),
            ..AcceptanceGate::NONE
        },
    )
}

pub(crate) fn line_follow_disturbance() -> ScenarioConfig {
    ScenarioConfig {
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
        ..base(
            ScenarioId::E0LineFollowDisturbance,
            103,
            3.6,
            line([-80.0, 4.0, 0.0, 2.0]),
            AcceptanceGate {
                max_cross_track_rms_mm: Some(1.6),
                max_yaw_rms_deg: Some(1.5),
                max_tilt_rms_deg: Some(1.5),
                min_progress_frac: Some(0.8),
                ..AcceptanceGate::NONE
            },
        )
    }
}

pub(crate) fn calibration_mismatch() -> ScenarioConfig {
    ScenarioConfig {
        calibration_mismatch: CalibrationMismatch {
            eih_dx_mm: 0.0,
            eih_dy_mm: 3.0,
            eih_dz_mm: 0.0,
            eih_dyaw_deg: 1.5,
            ..CalibrationMismatch::default()
        },
        ..base(
            ScenarioId::E0CalibrationMismatch,
            104,
            3.0,
            line([-70.0, 0.0, 0.0, 0.0]),
            AcceptanceGate {
                max_cross_track_rms_mm: Some(5.0),
                max_yaw_rms_deg: Some(3.0),
                max_tilt_rms_deg: Some(3.0),
                min_progress_frac: Some(0.8),
                ..AcceptanceGate::NONE
            },
        )
    }
}

pub(crate) fn lost_observation_stop() -> ScenarioConfig {
    ScenarioConfig {
        timing: TimingPerturbations {
            dropout_windows: vec![(0.8, 2.5)],
            ..TimingPerturbations::default()
        },
        ..base(
            ScenarioId::E0LostObservationStop,
            105,
            2.5,
            line([-60.0, 0.0, 0.0, 0.0]),
            AcceptanceGate {
                expect_stopped: Some(StopCause::ObservationLost),
                // As `line_follow_disturbance`, the same task without the event.
                max_cross_track_before_event_mm: Some(1.6),
                max_yaw_before_event_deg: Some(1.5),
                max_tilt_rms_deg: Some(1.5),
                // At 45 mm/s the tool covers 36 mm of the 160 mm line until the frames are lost,
                // a share of 0.225. The start and small corrections may cost a tenth of it.
                min_progress_frac: Some(0.2),
                ..AcceptanceGate::NONE
            },
        )
    }
}
