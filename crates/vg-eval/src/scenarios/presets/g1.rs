//! G1: reaching a pose relative to a detected part (run by `crate::pose_reach`). The
//! guidance law is a field of the spec, not a scenario.

use vg_control::IbvsConfig;
use vg_core::FidelityTier;
use vg_sim::{CalibrationMismatch, PipelineLatencyModel, TimingPerturbations};

use super::base;
use crate::pose_reach::{PoseReachSpec, StartPoseBox};
use crate::scenarios::{
    AcceptanceGate, ControllerMode, ScenarioConfig, ScenarioId, ShapePreset, Task,
};

/// The pose-reach base: an L-bracket, the default task and a final-position gate.
fn base_g1(id: ScenarioId, seed: u64, fidelity: FidelityTier) -> ScenarioConfig {
    let spec = PoseReachSpec {
        // Same gain as PBVS and the hybrid law; light damping so that the weakly
        // observable tilt/translation direction is not slowed down.
        ibvs: IbvsConfig {
            gain: 2.5,
            interaction_damping: 0.005,
            ..IbvsConfig::default()
        },
        ..PoseReachSpec::default()
    };
    ScenarioConfig {
        fidelity,
        initial_offset_mm_deg: [0.0; 4],
        shape_preset: ShapePreset::BracketL,
        gate: AcceptanceGate {
            max_final_pos_mm: Some(spec.tolerance.pos_mm),
            ..AcceptanceGate::NONE
        },
        task: Task::PoseReach(Box::new(spec)),
        ..base(
            id,
            seed,
            5.0,
            ControllerMode::Pbvs,
            AcceptanceGate::default(),
        )
    }
}

pub(crate) fn pose_reach_reference() -> ScenarioConfig {
    base_g1(
        ScenarioId::G1PoseReachReference,
        701,
        FidelityTier::Analytical,
    )
}

pub(crate) fn pose_reach_nominal() -> ScenarioConfig {
    base_g1(
        ScenarioId::G1PoseReachNominal,
        702,
        FidelityTier::SyntheticImage,
    )
}

pub(crate) fn pose_reach_calib_mismatch() -> ScenarioConfig {
    ScenarioConfig {
        calibration_mismatch: CalibrationMismatch {
            eih_dx_mm: 2.0,
            eih_dy_mm: -1.5,
            eih_dz_mm: 3.0,
            eih_dyaw_deg: 1.0,
            ..CalibrationMismatch::default()
        },
        ..base_g1(
            ScenarioId::G1PoseReachCalibMismatch,
            703,
            FidelityTier::SyntheticImage,
        )
    }
}

pub(crate) fn pose_reach_latency() -> ScenarioConfig {
    ScenarioConfig {
        timing: TimingPerturbations {
            pipeline_latency: Some(PipelineLatencyModel {
                exposure_s: 0.004,
                readout_transfer_s: 0.008,
                inference_mean_s: 0.100,
                inference_jitter_s: 0.020,
                transport_s: 0.008,
            }),
            ..TimingPerturbations::default()
        },
        ..base_g1(
            ScenarioId::G1PoseReachLatency,
            704,
            FidelityTier::SyntheticImage,
        )
    }
}

pub(crate) fn pose_reach_wide_start() -> ScenarioConfig {
    let mut cfg = base_g1(
        ScenarioId::G1PoseReachWideStart,
        705,
        FidelityTier::Analytical,
    );
    cfg.duration_s = 8.0;
    if let Some(pr) = cfg.pose_reach_mut() {
        pr.start_box = StartPoseBox {
            xy_mm: 60.0,
            z_mm: [-40.0, 120.0],
            yaw_deg: 170.0,
            tilt_deg: 12.0,
        };
    }
    cfg
}
