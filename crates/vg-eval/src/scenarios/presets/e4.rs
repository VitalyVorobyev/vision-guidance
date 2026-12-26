//! E4: wrist camera following a contour. [`eye_in_hand_contour_follow`] is the milestone
//! preset that E2 (ablation), E3, E5 and E6 derive from.

use vg_control::ContourControlConfig;
use vg_core::{FidelityTier, Pose2D, StopCause};
use vg_sim::{
    ActuatorLimits, BurstDropModel, GlareSpot, ObjectMotion, PhotometricConfig,
    PhotometricLightRig, PhotometricMaterialPreset, PhotometricPolarization, PipelineLatencyModel,
    RenderConfig, Shading, TimingPerturbations,
};

use super::{MIN_CONTOUR_PROGRESS, base, planar};
use crate::scenarios::{
    AcceptanceGate, ControllerMode, PlanarContourSpec, ScenarioConfig, ScenarioId, ShapePreset,
    Task,
};

pub(crate) fn eye_in_hand_contour_follow() -> ScenarioConfig {
    let task = PlanarContourSpec {
        fidelity: FidelityTier::SyntheticImage,
        initial_offset_mm_deg: [0.0; 4],
        initial_object_pose: Pose2D::from_mm_deg(6.0, -5.0, 12.0),
        shape_preset: ShapePreset::Kidney,
        contour: ContourControlConfig {
            nominal_speed_m_s: 0.04,
            gain_lateral: 5.0,
            gain_yaw: 6.5,
            curvature_slowdown_mm: 35.0,
            ..ContourControlConfig::default()
        },
        ..PlanarContourSpec::straight_line()
    };
    ScenarioConfig {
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
        ..base(
            ScenarioId::E4EyeInHandContourFollow,
            401,
            4.5,
            Task::PlanarContour(Box::new(task)),
            AcceptanceGate {
                max_cross_track_rms_mm: Some(1.0),
                // 3.0 until ADR 0012: the flat model averaged 2.96 deg over 10 seeds (max 2.98),
                // the lit model 3.05 deg. The gate sat on the measured value, not above it.
                max_yaw_rms_deg: Some(3.5),
                max_tilt_rms_deg: Some(3.5),
                min_progress_frac: Some(MIN_CONTOUR_PROGRESS),
                ..AcceptanceGate::NONE
            },
        )
    }
}

pub(crate) fn open_loop_baseline() -> ScenarioConfig {
    let mut cfg = ScenarioConfig {
        id: ScenarioId::E4OpenLoopBaseline,
        gate: AcceptanceGate::NONE,
        ..eye_in_hand_contour_follow()
    };
    planar(&mut cfg).controller = ControllerMode::OpenLoopBaseline;
    cfg
}

pub(crate) fn occlusion_hold_stop() -> ScenarioConfig {
    ScenarioConfig {
        id: ScenarioId::E4OcclusionHoldStop,
        seed: 403,
        duration_s: 2.5,
        object_motion: ObjectMotion::Static,
        render_occlusion_window: Some((0.8, 2.5)),
        gate: AcceptanceGate {
            expect_stopped: Some(StopCause::ObservationLost),
            // As `eye_in_hand_contour_follow`, the same task without the event.
            max_cross_track_before_event_mm: Some(1.0),
            max_yaw_before_event_deg: Some(3.5),
            max_tilt_rms_deg: Some(3.5),
            // The run has to lose an edge that it followed. In the 0.8 s before the view is
            // blocked the tool covers 0.052 of the contour; this is about half of it, 10 mm.
            min_progress_frac: Some(0.025),
            ..AcceptanceGate::NONE
        },
        ..eye_in_hand_contour_follow()
    }
}

pub(crate) fn harsh_photometric() -> ScenarioConfig {
    ScenarioConfig {
        id: ScenarioId::E4HarshPhotometric,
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
            shading: Shading::Lit,
            photometric: Default::default(),
            lit_lens_psf: false,
        },
        ..eye_in_hand_contour_follow()
    }
}

/// Brushed-steel part on an anodized table under a coaxial ring light (`F24` / `F16`).
fn coaxial_steel_render(polarization: PhotometricPolarization) -> RenderConfig {
    RenderConfig {
        shading: Shading::Photometric,
        photometric: PhotometricConfig {
            part_material: PhotometricMaterialPreset::BrushedSteel,
            table_material: PhotometricMaterialPreset::AnodizedDark,
            light_rig: PhotometricLightRig::CoaxialRing,
            polarization,
            total_optical_power_w: 0.85,
            ..PhotometricConfig::default()
        },
        ..RenderConfig::default()
    }
}

pub(crate) fn photometric_metallic_glare() -> ScenarioConfig {
    ScenarioConfig {
        id: ScenarioId::E4PhotometricMetallicGlare,
        seed: 407,
        render: coaxial_steel_render(PhotometricPolarization::Unpolarized),
        // The glare hides the edge from the first frame on: the run never tracks, and what it
        // can show is that the controller stops instead of following a false edge.
        gate: AcceptanceGate {
            expect_stopped: Some(StopCause::ObservationLost),
            view_lost_from_start: true,
            ..AcceptanceGate::NONE
        },
        ..eye_in_hand_contour_follow()
    }
}

pub(crate) fn photometric_cross_polarized() -> ScenarioConfig {
    ScenarioConfig {
        id: ScenarioId::E4PhotometricCrossPolarized,
        seed: 408,
        render: coaxial_steel_render(PhotometricPolarization::CrossPolarized),
        gate: AcceptanceGate {
            max_cross_track_rms_mm: Some(0.55),
            max_yaw_rms_deg: Some(4.0),
            max_tilt_rms_deg: Some(3.5),
            min_progress_frac: Some(MIN_CONTOUR_PROGRESS),
            ..AcceptanceGate::NONE
        },
        ..eye_in_hand_contour_follow()
    }
}

pub(crate) fn specular_glare() -> ScenarioConfig {
    let lobe = |center_obj_mm, radius_mm, peak_dn| GlareSpot {
        center_obj_mm,
        radius_mm,
        peak_dn,
        specular_lobe_rad: Some(0.055),
    };
    let mut cfg = eye_in_hand_contour_follow();
    cfg.id = ScenarioId::E4SpecularGlare;
    cfg.seed = 505;
    cfg.duration_s = 3.8;
    cfg.object_motion = ObjectMotion::Static;
    cfg.render = RenderConfig {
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
            lobe([6.0, 56.0], 8.0, 220.0),
            lobe([30.0, 40.0], 15.0, 360.0),
            lobe([44.5, 8.0], 15.0, 360.0),
        ],
        motion_blur_samples: 2,
        shading: Shading::Lit,
        photometric: Default::default(),
        lit_lens_psf: false,
    };
    cfg.gate = AcceptanceGate {
        max_cross_track_rms_mm: Some(0.90),
        max_yaw_rms_deg: Some(10.0),
        max_tilt_rms_deg: Some(3.5),
        min_progress_frac: Some(MIN_CONTOUR_PROGRESS),
        ..AcceptanceGate::NONE
    };
    cfg
}

pub(crate) fn servo_lag_burst_loss() -> ScenarioConfig {
    ScenarioConfig {
        id: ScenarioId::E4ServoLagBurstLoss,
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
            clock_offset_s: 0.0,
            clock_drift_ppm: 0.0,
        },
        ..eye_in_hand_contour_follow()
    }
}
