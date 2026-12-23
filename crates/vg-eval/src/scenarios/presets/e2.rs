//! E2: finding an unknown contour.

use vg_control::ContourControlConfig;
use vg_core::{FidelityTier, Pose2D};
use vg_sim::{ObjectMotion, RenderConfig, Shading};

use super::{base, e4};
use crate::scenarios::{
    AcceptanceGate, ControllerMode, ExternalPriorMode, ScenarioConfig, ScenarioId, ShapePreset,
};

pub(crate) fn unknown_contour_suite() -> ScenarioConfig {
    let mut cfg = base(
        ScenarioId::E2UnknownContourSuite,
        202,
        1.0,
        ControllerMode::OpenLoopBaseline,
        AcceptanceGate {
            max_cross_track_rms_mm: Some(1.0),
            max_yaw_rms_deg: Some(4.0),
            max_tilt_rms_deg: Some(3.5),
            ..AcceptanceGate::NONE
        },
    );
    cfg.fidelity = FidelityTier::SyntheticImage;
    cfg.initial_offset_mm_deg = [0.0; 4];
    cfg.initial_object_pose = Pose2D::from_mm_deg(8.0, -6.0, 14.0);
    cfg.shape_preset = ShapePreset::Kidney;
    cfg.contour_offset_mm = -3.0;
    cfg.contour = ContourControlConfig {
        nominal_speed_m_s: 0.04,
        desired_lateral_offset_mm: -3.0,
        gain_lateral: 5.0,
        gain_yaw: 6.5,
        curvature_slowdown_mm: 35.0,
        ..ContourControlConfig::default()
    };
    cfg
}

pub(crate) fn hybrid_textured_ablation() -> ScenarioConfig {
    let mut cfg = e4::eye_in_hand_contour_follow();
    cfg.id = ScenarioId::E2HybridTexturedAblation;
    cfg.seed = 203;
    cfg.duration_s = 3.2;
    cfg.controller = ControllerMode::OpenLoopBaseline;
    cfg.object_motion = ObjectMotion::Static;
    cfg.initial_object_pose = Pose2D::from_mm_deg(8.0, -6.0, 14.0);
    cfg.contour_offset_mm = 0.0;
    cfg.external_prior_mode = ExternalPriorMode::HybridSubpixelFromPrior;
    cfg.render = RenderConfig {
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
        shading: Shading::Lit,
        photometric: Default::default(),
        lit_lens_psf: false,
    };
    cfg.gate = AcceptanceGate {
        max_cross_track_rms_mm: Some(0.55),
        max_yaw_rms_deg: Some(3.0),
        max_tilt_rms_deg: Some(3.0),
        ..AcceptanceGate::NONE
    };
    cfg
}
