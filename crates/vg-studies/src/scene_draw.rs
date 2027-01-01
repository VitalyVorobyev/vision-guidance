//! Scenes and robot errors drawn per seed, so that a study samples parts, places and motions
//! and not only image noise (`H42`), and G7 robot errors of the size measured on real arms
//! (`F43`).
//!
//! Every draw uses its own random stream derived from the trial's seed. Two arms with the same
//! seed therefore get the same scene, and the run's own noise does not depend on the draw.

use nalgebra::Vector3;
use serde::{Deserialize, Serialize};
use vg_core::{DeterministicRng, Pose2D};
use vg_eval::{ScenarioConfig, scene_shape_for_config};
use vg_sim::{
    ActuatorLimits, CalibrationMismatch, GlareSpot, ObjectMotion, PipelineLatencyModel,
    PlanarShape, SceneShapeSpec,
};

/// Stream salt of [`draw_planar_scene`].
const SCENE_SALT: u64 = 0x5CE2_0001;
/// Stream salt of [`RobotErrorLevel::draw`].
const ROBOT_SALT: u64 = 0x5CE2_0002;
/// Stream salt of [`place_beside_station`].
const PLACEMENT_SALT: u64 = 0x6700_57D7;

/// Where the scenes of a contour study come from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SceneSampling {
    /// The preset's one scene in every trial; only the noise differs. The studies published
    /// before 2026-12-22, and any report without this field.
    #[default]
    Fixed,
    /// A new part, pose, motion and glare placement per seed ([`draw_planar_scene`]).
    PerSeed,
}

/// Replace the part, its pose, its motion and its glare lobes with a draw for `cfg.seed`:
///
/// - part: kidney, plate or L-bracket (equal odds), each with drawn dimensions;
/// - pose: ±15 mm and ±30° around the preset's;
/// - constant velocity: 4–12 mm/s in any direction, ±3°/s;
/// - sinusoid: amplitude 3–9 mm, 0.2–0.5 Hz, starting within the first second;
/// - glare: twice as many lobes as the preset has, one in each equal stretch of the whole
///   contour, within 4 mm of the edge, 8–15 mm wide, 220–360 grey levels. The preset's lobes
///   all lie on the part of the contour that is travelled, about half of it.
pub fn draw_planar_scene(cfg: &mut ScenarioConfig) {
    let mut rng = DeterministicRng::new(cfg.seed).fork(SCENE_SALT);
    let mut u = |lo: f64, hi: f64| rng.uniform_range(lo, hi);
    let kind = u(0.0, 3.0);
    let shape = if kind < 1.0 {
        PlanarShape::Kidney {
            radius_mm: u(38.0, 52.0),
            half_width_mm: u(13.0, 19.0),
            half_angle_rad: u(1.3, 1.8),
        }
    } else if kind < 2.0 {
        PlanarShape::Plate {
            width_mm: u(95.0, 140.0),
            height_mm: u(60.0, 90.0),
            corner_radius_mm: u(8.0, 28.0),
        }
    } else {
        PlanarShape::BracketL {
            outer_w_mm: u(95.0, 125.0),
            outer_h_mm: u(80.0, 105.0),
            arm_mm: u(26.0, 38.0),
            fillet_mm: u(3.0, 10.0),
        }
    };
    if let Some(run) = cfg.planar_mut() {
        let p0 = run.initial_object_pose;
        run.initial_object_pose = Pose2D {
            x_m: p0.x_m + u(-0.015, 0.015),
            y_m: p0.y_m + u(-0.015, 0.015),
            yaw_rad: p0.yaw_rad + u(-30.0, 30.0).to_radians(),
        };
    }
    match &mut cfg.object_motion {
        ObjectMotion::ConstantVelocity {
            vx_mm_s,
            vy_mm_s,
            omega_deg_s,
        } => {
            let (speed, heading) = (u(4.0, 12.0), u(0.0, std::f64::consts::TAU));
            *vx_mm_s = speed * heading.cos();
            *vy_mm_s = speed * heading.sin();
            *omega_deg_s = u(-3.0, 3.0);
        }
        ObjectMotion::Sinusoidal {
            amp_y_mm,
            freq_hz,
            start_s,
        } => {
            *amp_y_mm = u(3.0, 9.0);
            *freq_hz = u(0.2, 0.5);
            *start_s = u(0.0, 1.0);
        }
        _ => {}
    }
    if !cfg.render.glare_spots.is_empty() {
        let lobe_rad = cfg.render.glare_spots[0].specular_lobe_rad;
        let n = 2 * cfg.render.glare_spots.len();
        let boundary = shape.sample_true_boundary_mm(720);
        cfg.render.glare_spots = (0..n)
            .map(|i| {
                let at = (i as f64 + u(0.0, 1.0)) / n as f64;
                let p = boundary[((at * boundary.len() as f64) as usize).min(boundary.len() - 1)];
                GlareSpot {
                    center_obj_mm: [p[0] + u(-4.0, 4.0), p[1] + u(-4.0, 4.0)],
                    radius_mm: u(8.0, 15.0),
                    peak_dn: u(220.0, 360.0),
                    specular_lobe_rad: lobe_rad,
                }
            })
            .collect();
    }
    if let Some(run) = cfg.planar_mut() {
        run.custom_scene = Some(SceneShapeSpec {
            primary: shape,
            ..scene_shape_for_config(run)
        });
    }
}

/// Move the part of an object-follow scenario within ±20 mm and ±30° of its preset place. The
/// run is told only the preset place, its station.
pub(crate) fn place_beside_station(cfg: &mut ScenarioConfig) {
    let mut rng = DeterministicRng::new(cfg.seed).fork(PLACEMENT_SALT);
    if let Some(of) = cfg.object_follow_mut() {
        let station = of.initial_object_pose;
        of.initial_object_pose = Pose2D {
            x_m: station.x_m + rng.uniform_range(-0.020, 0.020),
            y_m: station.y_m + rng.uniform_range(-0.020, 0.020),
            yaw_rad: station.yaw_rad + rng.uniform_range(-30.0, 30.0).to_radians(),
        };
        of.station = Some(station);
    }
}

/// Size of a robot arm's unknown error, one sigma per axis. The sizes come from two real arms
/// (`docs/dev/results/real-robot.md`).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RobotErrorLevel {
    /// Constant error of each joint angle (mrad).
    pub joint_mrad: f64,
    /// Hand-eye translation error (mm).
    pub hand_eye_mm: f64,
    /// Hand-eye rotation error (mrad).
    pub hand_eye_mrad: f64,
}

impl RobotErrorLevel {
    /// `kuka_1`: the arm's stated 0.80 mrad per axis (six joints of 0.57 mrad), and the
    /// hand-eye uncertainty of its calibration (0.56 mm, 0.51 mrad).
    pub const KUKA: Self = Self {
        joint_mrad: 0.57,
        hand_eye_mm: 0.56,
        hand_eye_mrad: 0.51,
    };
    /// DS8 (Denso): the arm's stated 1.70 mrad per axis (six joints of 1.20 mrad) and 2.2 mm.
    /// The joints of the simulated arm explain only about 0.7 mm of that, so the rest (2.1 mm)
    /// is put into the hand-eye translation. The hand-eye rotation is `KUKA`'s scaled by the
    /// ratio of the arms' angular errors: an assumption, because DS8's own hand-eye covariance
    /// is inflated.
    pub const DS8: Self = Self {
        joint_mrad: 1.20,
        hand_eye_mm: 2.1,
        hand_eye_mrad: 1.08,
    };

    /// Draw this trial's error into `cfg`: constant joint offsets and a hand-eye error that the
    /// controller does not know.
    ///
    /// # Panics
    /// If `cfg` names a cell that the program does not have. No preset does.
    pub fn draw(&self, cfg: &mut ScenarioConfig) {
        let cell = cfg.own_cell().expect("the cell of a preset");
        let joints = cell.robot().dof();
        let mut rng = DeterministicRng::new(cfg.seed).fork(ROBOT_SALT);
        let mut n = |sigma: f64| rng.normal(0.0, sigma);
        cfg.actuator.joint_bias_rad = (0..joints).map(|_| n(self.joint_mrad * 1e-3)).collect();
        let t = Vector3::from_fn(|_, _| n(self.hand_eye_mm));
        let r = Vector3::from_fn(|_, _| n(self.hand_eye_mrad * 1e-3)).map(f64::to_degrees);
        cfg.calibration_mismatch = CalibrationMismatch {
            eih_dx_mm: t.x,
            eih_dy_mm: t.y,
            eih_dz_mm: t.z,
            eih_dyaw_deg: r.z,
            eih_dtilt_deg: [r.x, r.y],
            ..cfg.calibration_mismatch
        };
    }
}

/// Time from exposure to command of `e4_servo_lag_burst_loss`: 33 ± 4 ms.
pub fn apply_pipeline_latency(cfg: &mut ScenarioConfig) {
    cfg.timing.delay_s = 0.0;
    cfg.timing.jitter_s = 0.0;
    cfg.timing.pipeline_latency = Some(PipelineLatencyModel {
        exposure_s: 0.008,
        readout_transfer_s: 0.004,
        inference_mean_s: 0.018,
        inference_jitter_s: 0.004,
        transport_s: 0.003,
    });
}

/// Servo lag of `e4_servo_lag_burst_loss`: 35 ms time constant, two control steps of command
/// delay and 0.15 mrad of joint noise.
pub fn apply_servo_lag(cfg: &mut ScenarioConfig) {
    cfg.actuator = ActuatorLimits {
        tau_servo_s: 0.035,
        command_delay_steps: 2,
        repeatability_std_rad: 1.5e-4,
        ..cfg.actuator.clone()
    };
}

#[cfg(test)]
mod tests {
    use super::*;
    use vg_eval::{ScenarioId, scenario_workcell};

    fn preset(id: ScenarioId, seed: u64) -> ScenarioConfig {
        ScenarioConfig {
            seed,
            ..ScenarioConfig::preset(id)
        }
    }

    #[test]
    fn a_seed_fixes_the_scene_and_different_seeds_differ() {
        for id in [
            ScenarioId::E3DynamicConstantVelocity,
            ScenarioId::E3DynamicSinusoidal,
            ScenarioId::E4SpecularGlare,
        ] {
            let draw = |seed| {
                let mut c = preset(id, seed);
                draw_planar_scene(&mut c);
                c
            };
            let text = |seed| serde_json::to_string(&draw(seed)).unwrap();
            assert_eq!(text(1), text(1));
            let (a, b) = (draw(1), draw(2));
            let (one, other) = (a.planar().unwrap(), b.planar().unwrap());
            assert_ne!(one.custom_scene, other.custom_scene);
            assert_ne!(one.initial_object_pose, other.initial_object_pose);
            if id != ScenarioId::E4SpecularGlare {
                assert_ne!(a.object_motion, b.object_motion);
            }
        }
    }

    #[test]
    fn all_three_parts_are_drawn_and_every_scene_is_valid() {
        let mut kinds = [0_usize; 3];
        for seed in 0..120 {
            let mut c = preset(ScenarioId::E4SpecularGlare, seed);
            draw_planar_scene(&mut c);
            c.validate().expect("valid");
            let shape = c
                .planar()
                .unwrap()
                .custom_scene
                .as_ref()
                .unwrap()
                .primary
                .clone();
            kinds[match shape {
                PlanarShape::Kidney { .. } => 0,
                PlanarShape::Plate { .. } => 1,
                PlanarShape::BracketL { .. } => 2,
                _ => panic!("unexpected part"),
            }] += 1;
            assert_eq!(c.render.glare_spots.len(), 6);
            for g in &c.render.glare_spots {
                assert!(shape.sdf_mm(g.center_obj_mm).abs() < 6.0);
            }
        }
        assert!(kinds.iter().all(|k| *k > 25), "{kinds:?}");
    }

    /// The drawn joint errors tilt the simulated flange as much as the real arm's stated error,
    /// and the assumed calibration does not know about any of it.
    #[test]
    fn robot_errors_have_the_size_of_the_real_arms() {
        for (level, rot_mrad, pos_mm) in [
            (RobotErrorLevel::KUKA, 0.80, 0.41),
            (RobotErrorLevel::DS8, 1.70, 2.20),
        ] {
            let (mut rot2, mut pos2) = (0.0, 0.0);
            const N: u64 = 400;
            for seed in 0..N {
                let mut c = preset(ScenarioId::G7DomeConveyorWobble, seed);
                level.draw(&mut c);
                c.validate().expect("valid");
                let cell = scenario_workcell(c.own_cell().unwrap(), &c).unwrap();
                let q = cell.home_q();
                let true_q: Vec<f64> = q
                    .iter()
                    .zip(&c.actuator.joint_bias_rad)
                    .map(|(a, b)| a + b)
                    .collect();
                let assumed = cell.assumed_calibration().inner();
                let truth = cell.true_calibration().inner();
                assert_ne!(
                    assumed.wrist_camera().unwrap().parent_se3_camera,
                    truth.wrist_camera().unwrap().parent_se3_camera
                );
                // The flange, through the assumed hand-eye on both sides.
                let d = cell.assumed_world_se3_cam_eih(q).inverse()
                    * cell.assumed_world_se3_cam_eih(&true_q);
                rot2 += d.rotation.scaled_axis().norm_squared() / 3.0;
                pos2 += d.translation.vector.norm_squared() / 3.0;
            }
            let rot = (rot2 / N as f64).sqrt() * 1e3;
            let joints = (pos2 / N as f64).sqrt() * 1e3;
            println!("{level:?}: {rot:.2} mrad, {joints:.2} mm from the joints");
            assert!((rot / rot_mrad - 1.0).abs() < 0.1, "{rot} mrad");
            if level == RobotErrorLevel::DS8 {
                let total = joints.hypot(level.hand_eye_mm);
                assert!((total / pos_mm - 1.0).abs() < 0.1, "{total} mm");
            } else {
                assert!(
                    joints < 1.5 * pos_mm && joints > 0.5 * pos_mm,
                    "{joints} mm"
                );
            }
        }
    }
}
