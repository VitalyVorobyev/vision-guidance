//! G7: detecting, tracking and following a moving 3D workpiece (run by
//! `crate::object_follow`). Tier B: mesh renders of the simplified CAD model at 640 × 480.

use vg_core::{FidelityTier, Pose2D, WorkpieceAssetId};
use vg_sim::{
    Motion6Dof, ObjectMotion, PhotometricConfig, PhotometricMaterialPreset, PlatformSpec, Shading,
};

use super::base;
use crate::object_follow::{FollowGoal, FollowOccluder, ObjectFollowGates, ObjectFollowSpec};
use crate::object_scene::{DistractorSpec, ProposalSource, SceneSpec, SimulatedProposals};
use crate::scenarios::{AcceptanceGate, ControllerMode, ScenarioConfig, ScenarioId, Task};

/// The object-follow base: tier B, 30 fps wrist camera, no planar gate (the G7 gates are in
/// the spec).
fn base_g7(
    id: ScenarioId,
    seed: u64,
    duration_s: f64,
    initial_mm_deg: [f64; 3],
    motion: Motion6Dof,
    spec: ObjectFollowSpec,
) -> ScenarioConfig {
    let mut cfg = ScenarioConfig {
        fidelity: FidelityTier::SyntheticImage,
        initial_offset_mm_deg: [0.0; 4],
        initial_object_pose: Pose2D::from_mm_deg(
            initial_mm_deg[0],
            initial_mm_deg[1],
            initial_mm_deg[2],
        ),
        object_motion: ObjectMotion::Rigid6Dof(motion),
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
    cfg.timing.camera_fps = 30.0;
    cfg
}

pub(crate) fn dome_conveyor_wobble() -> ScenarioConfig {
    base_g7(
        ScenarioId::G7DomeConveyorWobble,
        771,
        10.0,
        [-60.0, 10.0, 20.0],
        Motion6Dof {
            conveyor_vx_mm_s: 15.0,
            turntable_deg_s: 6.0,
            wobble_roll_deg: 4.0,
            wobble_pitch_deg: 4.0,
            heave_amp_mm: 3.0,
            ..Motion6Dof::default()
        },
        ObjectFollowSpec {
            asset: WorkpieceAssetId::DomeFixture.into(),
            gates: ObjectFollowGates {
                max_lock_time_s: Some(0.5),
                max_follow_rms_mm: Some(1.0),
                max_follow_rms_deg: Some(0.6),
                max_follow_p95_mm: Some(2.0),
                max_follow_p95_deg: Some(1.0),
                max_est_rms_mm: Some(0.8),
                max_est_rms_deg: Some(0.4),
                max_lost_frame_frac: Some(0.02),
                max_symmetry_flips: Some(0),
                forbid_stop: true,
                max_fov_exit_steps: Some(0),
                ..ObjectFollowGates::default()
            },
            ..ObjectFollowSpec::default()
        },
    )
}

pub(crate) fn snowflake_turntable_tilt() -> ScenarioConfig {
    base_g7(
        ScenarioId::G7SnowflakeTurntableTilt,
        772,
        10.0,
        [0.0, 0.0, 35.0],
        Motion6Dof {
            turntable_deg_s: 20.0,
            wobble_roll_deg: 8.0,
            wobble_pitch_deg: 8.0,
            ..Motion6Dof::default()
        },
        ObjectFollowSpec {
            asset: WorkpieceAssetId::BeadSnowflake.into(),
            gates: ObjectFollowGates {
                max_lock_time_s: Some(0.5),
                max_follow_rms_mm: Some(1.5),
                max_follow_rms_deg: Some(1.2),
                max_est_rms_mm: Some(1.0),
                max_est_rms_deg: Some(1.0),
                max_lost_frame_frac: Some(0.02),
                max_symmetry_flips: Some(0),
                forbid_stop: true,
                max_fov_exit_steps: Some(0),
                ..ObjectFollowGates::default()
            },
            ..ObjectFollowSpec::default()
        },
    )
}

pub(crate) fn occlusion_reacquire() -> ScenarioConfig {
    base_g7(
        ScenarioId::G7OcclusionReacquire,
        773,
        8.0,
        [-40.0, 0.0, -15.0],
        Motion6Dof {
            conveyor_vx_mm_s: 15.0,
            turntable_deg_s: 6.0,
            wobble_roll_deg: 3.0,
            wobble_pitch_deg: 3.0,
            ..Motion6Dof::default()
        },
        ObjectFollowSpec {
            asset: WorkpieceAssetId::DomeFixture.into(),
            occluder: Some(FollowOccluder {
                start_s: 4.0,
                end_s: 4.6,
                rect_frac: [0.0, 0.0, 0.6, 1.0],
                dn: 20,
            }),
            gates: ObjectFollowGates {
                max_lock_time_s: Some(0.5),
                max_follow_rms_mm: Some(1.0),
                max_follow_rms_deg: Some(0.6),
                max_reacquire_s: Some(0.5),
                max_symmetry_flips: Some(0),
                forbid_stop: true,
                ..ObjectFollowGates::default()
            },
            ..ObjectFollowSpec::default()
        },
    )
}

pub(crate) fn dome_fast_motion() -> ScenarioConfig {
    base_g7(
        ScenarioId::G7DomeFastMotion,
        774,
        4.0,
        [-110.0, 0.0, 0.0],
        Motion6Dof {
            conveyor_vx_mm_s: 60.0,
            turntable_deg_s: 30.0,
            wobble_roll_deg: 4.0,
            wobble_pitch_deg: 4.0,
            ..Motion6Dof::default()
        },
        ObjectFollowSpec {
            asset: WorkpieceAssetId::DomeFixture.into(),
            steady_after_lock_s: 2.0,
            gates: ObjectFollowGates {
                max_lock_time_s: Some(0.5),
                max_follow_rms_mm: Some(2.0),
                max_follow_rms_deg: Some(1.0),
                max_symmetry_flips: Some(0),
                max_fov_exit_steps: Some(0),
                ..ObjectFollowGates::default()
            },
            ..ObjectFollowSpec::default()
        },
    )
}

/// The cluttered scene of the G7 scene-understanding presets (ADR 0017). The dome lies
/// somewhere in a 160 × 90 mm region (where the 0.55 m survey frame sees the whole part). The
/// static distractors, each on a carrier plate like the target's: a dome with a brighter finish
/// (the same geometry, so a lookalike the CAD edges cannot tell apart, and with stronger
/// edges; drawn inside the survey view when it fits), a 0.85-scale dome (a size variant) and a
/// bead snowflake.
fn clutter_scene(proposals: ProposalSource) -> SceneSpec {
    SceneSpec {
        distractors: vec![
            DistractorSpec {
                asset: WorkpieceAssetId::DomeFixture.into(),
                albedo_scale: 1.5,
                region_half_mm: Some([150.0, 105.0]),
                ..DistractorSpec::default()
            },
            DistractorSpec {
                asset: WorkpieceAssetId::DomeFixture.into(),
                scale: 0.85,
                ..DistractorSpec::default()
            },
            DistractorSpec {
                asset: WorkpieceAssetId::BeadSnowflake.into(),
                ..DistractorSpec::default()
            },
        ],
        proposals,
        ..SceneSpec::default()
    }
}

/// A fixture plate that vibrates in place (wobble and heave, no travel), so the clutter can
/// lie close around it.
fn clutter(id: ScenarioId, proposals: ProposalSource) -> ScenarioConfig {
    base_g7(
        id,
        776,
        5.0,
        [0.0, 0.0, 0.0],
        Motion6Dof {
            wobble_roll_deg: 3.0,
            wobble_pitch_deg: 3.0,
            heave_amp_mm: 2.0,
            ..Motion6Dof::default()
        },
        ObjectFollowSpec {
            asset: WorkpieceAssetId::DomeFixture.into(),
            platform: PlatformSpec {
                half_x_mm: 64.0,
                half_y_mm: 64.0,
                ..PlatformSpec::default()
            },
            steady_after_lock_s: 3.0,
            scene: Some(clutter_scene(proposals)),
            gates: ObjectFollowGates {
                max_lock_time_s: Some(1.0),
                max_follow_rms_mm: Some(1.5),
                max_follow_rms_deg: Some(1.0),
                max_symmetry_flips: Some(0),
                forbid_stop: true,
                ..ObjectFollowGates::default()
            },
            ..ObjectFollowSpec::default()
        },
    )
}

/// A mesh-derived model (the imported turned housing, about 160 mm across and 70 mm tall).
/// The part is twice the size of the dome: a larger, darker platform (the part is light grey)
/// and a 0.45 m stand-off keep it, with margin, inside the 640 × 480 wrist image.
pub(crate) fn housing_turntable() -> ScenarioConfig {
    base_g7(
        ScenarioId::G7HousingTurntable,
        775,
        10.0,
        [-30.0, 0.0, 30.0],
        Motion6Dof {
            conveyor_vx_mm_s: 10.0,
            turntable_deg_s: 10.0,
            wobble_roll_deg: 4.0,
            wobble_pitch_deg: 4.0,
            ..Motion6Dof::default()
        },
        ObjectFollowSpec {
            asset: WorkpieceAssetId::TurnedHousing.into(),
            platform: PlatformSpec {
                half_x_mm: 120.0,
                half_y_mm: 120.0,
                thickness_mm: 12.0,
                albedo: 0.15,
            },
            goal: FollowGoal {
                standoff_m: 0.45,
                ..FollowGoal::default()
            },
            gates: ObjectFollowGates {
                max_lock_time_s: Some(0.5),
                max_follow_rms_mm: Some(1.0),
                max_follow_rms_deg: Some(0.6),
                max_est_rms_mm: Some(0.8),
                max_est_rms_deg: Some(0.4),
                max_lost_frame_frac: Some(0.02),
                max_symmetry_flips: Some(0),
                forbid_stop: true,
                max_fov_exit_steps: Some(0),
                ..ObjectFollowGates::default()
            },
            ..ObjectFollowSpec::default()
        },
    )
}

/// The housing showcase rendered photometrically: machined aluminium under the overhead
/// panel (the photometric default rig), the lens focused at the 0.45 m stand-off. The
/// exposure is set for the part, as on a real metal part: at 0.4 ms the flat faces that
/// mirror the panel stay below full well on the first frame (the 2 ms photometric default
/// clips about 12 % of it). The table is matte ceramic (about 14 grey levels at 0.4 ms, the
/// default dark anodised one about 3, the part about 48). The table is visible only outside
/// the 240 × 240 mm platform, which keeps it out of the detector's window and the
/// tracker's edge samples: with the dark table every logged number is identical
/// (2026-12-10). It stays ceramic so the frame shows a lit room instead of a black one.
/// Everything else, seed included, is the lit twin's, so the two run as a paired comparison.
pub(crate) fn housing_turntable_photometric() -> ScenarioConfig {
    let mut cfg = housing_turntable();
    cfg.id = ScenarioId::G7HousingTurntablePhotometric;
    cfg.render.shading = Shading::Photometric;
    cfg.render.photometric = PhotometricConfig {
        object_material: Some(PhotometricMaterialPreset::MachinedAluminum),
        table_material: PhotometricMaterialPreset::CeramicMatte,
        exposure_ms: 0.4,
        focus_distance_m: 0.45,
        ..PhotometricConfig::default()
    };
    cfg
}

pub(crate) fn clutter_classical() -> ScenarioConfig {
    clutter(ScenarioId::G7ClutterClassical, ProposalSource::None)
}

/// Frozen proposals of the learned showcase: `vg-ml-export-g7` (SAM 2.1 Hiera tiny instances,
/// DINOv3 ViT-S/16 one-shot identity against the teach image, CPU float32) on this preset's
/// survey frame. See `docs/research/g7-scene-identity-study.md`.
pub const LEARNED_PROPOSALS_PATH: &str = "assets/proposals/g7_clutter_learned.json";

/// The cluttered scene with the frozen learned proposals. The proposer's measured CPU time is
/// part of the modelled latency (about 1.5 s), so the lock-on gate is 2.5 s and the run one
/// second longer than the other clutter presets.
pub(crate) fn clutter_learned() -> ScenarioConfig {
    let mut cfg = clutter(
        ScenarioId::G7ClutterLearned,
        ProposalSource::Frozen {
            path: LEARNED_PROPOSALS_PATH.to_owned(),
            latency_s: None,
        },
    );
    cfg.duration_s = 6.0;
    if let Some(spec) = cfg.object_follow.as_mut() {
        spec.gates.max_lock_time_s = Some(2.5);
        // The survey result arrives about 1.6 s after its capture: older than the default
        // 1 s dropout limit, which would stop the controller on arrival.
        spec.follow.max_dropout_s = 2.5;
    }
    cfg
}

pub(crate) fn clutter_proposals() -> ScenarioConfig {
    clutter(
        ScenarioId::G7ClutterProposals,
        ProposalSource::Simulated(SimulatedProposals::default()),
    )
}
