//! E3: moving parts, latency and recovery (all derived from the E4 milestone preset).

use vg_sim::{ObjectMotion, TimingPerturbations};

use super::{MIN_CONTOUR_PROGRESS, e4, planar};
use crate::scenarios::{AcceptanceGate, ScenarioConfig, ScenarioId};

pub(crate) fn dynamic_constant_velocity() -> ScenarioConfig {
    let mut cfg = e4::eye_in_hand_contour_follow();
    cfg.id = ScenarioId::E3DynamicConstantVelocity;
    cfg.seed = 301;
    cfg.object_motion = ObjectMotion::ConstantVelocity {
        vx_mm_s: 8.0,
        vy_mm_s: -5.0,
        omega_deg_s: 1.5,
    };
    cfg.timing = TimingPerturbations {
        camera_fps: 25.0,
        delay_s: 0.04,
        ..TimingPerturbations::default()
    };
    planar(&mut cfg).contour.use_delay_filter = true;
    planar(&mut cfg).contour.nominal_speed_m_s = 0.038;
    cfg.gate = AcceptanceGate {
        max_cross_track_rms_mm: Some(1.2),
        max_yaw_rms_deg: Some(3.0),
        max_tilt_rms_deg: Some(3.0),
        min_progress_frac: Some(MIN_CONTOUR_PROGRESS),
        ..AcceptanceGate::NONE
    };
    cfg
}

pub(crate) fn dynamic_sinusoidal() -> ScenarioConfig {
    let mut cfg = e4::eye_in_hand_contour_follow();
    cfg.id = ScenarioId::E3DynamicSinusoidal;
    cfg.seed = 302;
    cfg.object_motion = ObjectMotion::Sinusoidal {
        amp_y_mm: 6.5,
        freq_hz: 0.35,
        start_s: 0.4,
    };
    cfg.timing = TimingPerturbations {
        camera_fps: 25.0,
        delay_s: 0.035,
        jitter_s: 0.008,
        ..TimingPerturbations::default()
    };
    planar(&mut cfg).contour.use_delay_filter = true;
    cfg.gate = AcceptanceGate {
        max_cross_track_rms_mm: Some(1.5),
        max_yaw_rms_deg: Some(3.2),
        max_tilt_rms_deg: Some(3.2),
        min_progress_frac: Some(MIN_CONTOUR_PROGRESS),
        ..AcceptanceGate::NONE
    };
    cfg
}

pub(crate) fn multirate_occlusion_recovery() -> ScenarioConfig {
    let mut cfg = e4::eye_in_hand_contour_follow();
    cfg.id = ScenarioId::E3MultirateOcclusionRecovery;
    cfg.seed = 303;
    cfg.duration_s = 4.0;
    cfg.object_motion = ObjectMotion::StepShift {
        at_s: 1.05,
        delta_x_mm: 14.0,
        delta_y_mm: 16.0,
        delta_yaw_deg: 12.0,
    };
    cfg.render_occlusion_window = Some((0.85, 1.35));
    planar(&mut cfg).global_reloc_fps = 4.0;
    planar(&mut cfg).global_reloc_delay_s = 0.08;
    planar(&mut cfg).contour.use_delay_filter = true;
    planar(&mut cfg).contour.safety.max_dropout_s = 1.2;
    cfg.gate = AcceptanceGate {
        max_cross_track_rms_mm: Some(7.5),
        max_yaw_rms_deg: Some(6.0),
        max_tilt_rms_deg: Some(3.5),
        min_progress_frac: Some(MIN_CONTOUR_PROGRESS),
        ..AcceptanceGate::NONE
    };
    cfg
}

pub(crate) fn false_proposal_rejection() -> ScenarioConfig {
    let mut cfg = e4::eye_in_hand_contour_follow();
    cfg.id = ScenarioId::E3FalseProposalRejection;
    cfg.seed = 304;
    planar(&mut cfg).global_reloc_fps = 3.0;
    planar(&mut cfg).global_reloc_delay_s = 0.08;
    planar(&mut cfg).inject_false_proposals = true;
    planar(&mut cfg).contour.use_delay_filter = true;
    cfg
}
