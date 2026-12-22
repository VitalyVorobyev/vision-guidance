//! G7 with the timing and robot errors of a real cell (`F43`). Settings, seeds and gates were
//! fixed before the first run: `docs/research/honest-robustness-preregistration.md`.

use anyhow::Result;
use vg_core::{DeterministicRng, Pose2D};
use vg_eval::{ScenarioConfig, ScenarioId};

use crate::scene_draw::{RobotErrorLevel, apply_pipeline_latency, apply_servo_lag};
use crate::studies::{
    StudyConfig, StudyReport, TrialAgg, eval_trial, pair_arms, pair_arms_by, summarize_arm,
};

/// One condition of the study.
struct Arm {
    label: &'static str,
    latency: bool,
    servo_lag: bool,
    robot: Option<RobotErrorLevel>,
    feedforward: bool,
}

const IDEAL: Arm = Arm {
    label: "ideal",
    latency: false,
    servo_lag: false,
    robot: None,
    feedforward: true,
};

const ARMS: [Arm; 8] = [
    IDEAL,
    Arm {
        label: "latency",
        latency: true,
        ..IDEAL
    },
    Arm {
        label: "servo_lag",
        servo_lag: true,
        ..IDEAL
    },
    Arm {
        label: "robot_kuka",
        robot: Some(RobotErrorLevel::KUKA),
        ..IDEAL
    },
    Arm {
        label: "robot_ds8",
        robot: Some(RobotErrorLevel::DS8),
        ..IDEAL
    },
    Arm {
        label: "all_kuka",
        latency: true,
        servo_lag: true,
        robot: Some(RobotErrorLevel::KUKA),
        ..IDEAL
    },
    Arm {
        label: "all_ds8",
        latency: true,
        servo_lag: true,
        robot: Some(RobotErrorLevel::DS8),
        ..IDEAL
    },
    Arm {
        label: "all_ds8_feedback_only",
        latency: true,
        servo_lag: true,
        robot: Some(RobotErrorLevel::DS8),
        feedforward: false,
    },
];

/// The configuration of one trial: the preset with a hidden placement (±20 mm, ±30° around the
/// station the run is told) and the arm's errors.
fn trial_config(id: ScenarioId, seed: u64, arm: &Arm) -> ScenarioConfig {
    let mut rng = DeterministicRng::new(seed).fork(0x6700_57D7);
    let mut c = ScenarioConfig {
        seed,
        ..ScenarioConfig::preset(id)
    };
    let p0 = c.initial_object_pose;
    c.initial_object_pose = Pose2D {
        x_m: p0.x_m + rng.uniform_range(-0.020, 0.020),
        y_m: p0.y_m + rng.uniform_range(-0.020, 0.020),
        yaw_rad: p0.yaw_rad + rng.uniform_range(-30.0, 30.0).to_radians(),
    };
    if let Some(of) = c.object_follow.as_mut() {
        of.station = Some(p0);
        of.follow.feedforward = arm.feedforward;
    }
    if arm.latency {
        apply_pipeline_latency(&mut c);
    }
    if arm.servo_lag {
        apply_servo_lag(&mut c);
    }
    if let Some(level) = arm.robot {
        level.draw(&mut c);
    }
    c
}

/// Run every arm on the dome and the housing.
pub(crate) fn run(cfg: &StudyConfig) -> Result<StudyReport> {
    let mut arms = Vec::new();
    let mut comparisons = Vec::new();
    for id in [
        ScenarioId::G7DomeConveyorWobble,
        ScenarioId::G7HousingTurntable,
    ] {
        let part = match id {
            ScenarioId::G7HousingTurntable => "housing",
            _ => "dome",
        };
        let trials: Vec<Vec<TrialAgg>> = ARMS
            .iter()
            .map(|arm| {
                (0..cfg.seeds.max(1))
                    .map(|k| {
                        let seed = cfg.base_seed + (k as u64) * cfg.seed_stride;
                        let mut c = trial_config(id, seed, arm);
                        c.render.shading = cfg.shading;
                        eval_trial(&c)
                    })
                    .collect::<Result<Vec<_>>>()
            })
            .collect::<Result<_>>()?;
        for (arm, t) in ARMS.iter().zip(&trials) {
            arms.push(summarize_arm(format!("{part}:{}", arm.label), t));
        }
        for (arm, t) in ARMS.iter().zip(&trials).skip(1).take(6) {
            comparisons.push(pair_arms(
                format!("{part} follow RMS: {} vs ideal", arm.label),
                &trials[0],
                t,
            ));
            comparisons.push(pair_arms_by(
                format!("{part} estimate RMS: {} vs ideal", arm.label),
                &trials[0],
                t,
                "mm",
                TrialAgg::estimate_mm,
            ));
        }
        comparisons.push(pair_arms(
            format!("{part} follow RMS: all_ds8 vs all_ds8_feedback_only"),
            &trials[7],
            &trials[6],
        ));
    }
    Ok(StudyReport {
        config: *cfg,
        arms,
        comparisons,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn arms_of_one_seed_share_the_placement_and_the_robot_error() {
        let id = ScenarioId::G7DomeConveyorWobble;
        let c: Vec<ScenarioConfig> = ARMS.iter().map(|a| trial_config(id, 9, a)).collect();
        let station = ScenarioConfig::preset(id).initial_object_pose;
        for (arm, c) in ARMS.iter().zip(&c) {
            c.validate().expect("valid");
            assert_eq!(
                c.initial_object_pose,
                trial_config(id, 9, &IDEAL).initial_object_pose
            );
            assert_ne!(c.initial_object_pose, station);
            let of = c.object_follow.as_ref().unwrap();
            assert_eq!(of.station, Some(station));
            assert_eq!(of.follow.feedforward, arm.feedforward);
            assert_eq!(c.timing.pipeline_latency.is_some(), arm.latency);
            assert_eq!(c.actuator.tau_servo_s > 0.0, arm.servo_lag);
            assert_eq!(c.calibration_mismatch.eih_dx_mm != 0.0, arm.robot.is_some());
        }
        assert_eq!(c[4].calibration_mismatch, c[6].calibration_mismatch);
        assert_eq!(c[6].actuator.joint_bias_rad, c[7].actuator.joint_bias_rad);
    }
}
