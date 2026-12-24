//! Adaptive damped-least-squares Jacobian velocity resolution and twist adjoints.

use etendue_kinematics::{ActiveJoint, RobotModel};
use nalgebra::{Isometry3, Matrix6, Vector3, Vector6};
use serde::{Deserialize, Serialize};
use vg_core::{ControllerStatus, RobotCommand};

use crate::error::{ControlError, Result};

/// Tuning parameters for [`DlsVelocityResolver`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct DlsConfig {
    /// Damping `λ` of the joint velocities away from singular poses (`J·Jᵀ + λ²·I`). The Jacobian
    /// mixes metres and radians, so it has no single unit.
    pub lambda_min: f64,
    /// Damping that is added to `lambda_min` at a singular pose (same unit). It falls with the
    /// manipulability `w` as `exp(-(w / manipulability_threshold)²)`.
    pub lambda_max: f64,
    /// Manipulability `√det(J·Jᵀ)` below which the arm counts as near a singular pose and reports
    /// `SingularityGuard`. The Jacobian mixes metres and radians, so it has no single unit.
    pub manipulability_threshold: f64,
    /// Fraction of the joint speed limits of the robot that a command may use.
    pub velocity_scale: f64,
    /// Largest speed of the flange of the robot (m/s).
    pub max_linear_speed_m_s: f64,
    /// Largest turning speed of the flange of the robot (rad/s).
    pub max_angular_speed_rad_s: f64,
}

impl Default for DlsConfig {
    fn default() -> Self {
        Self {
            lambda_min: 1e-3,
            lambda_max: 0.08,
            manipulability_threshold: 0.015,
            velocity_scale: 0.5,
            max_linear_speed_m_s: 0.25,
            max_angular_speed_rad_s: 1.6,
        }
    }
}

impl DlsConfig {
    /// Damping factor `lambda(w) = lambda_min + lambda_max * exp(-(w / w0)^2)` used by
    /// [`DlsVelocityResolver::resolve`] at manipulability `w` (`w0` is
    /// `manipulability_threshold`).
    #[must_use]
    pub fn damping(&self, manipulability: f64) -> f64 {
        let ratio = manipulability / self.manipulability_threshold.max(1e-9);
        self.lambda_min + self.lambda_max * (-ratio * ratio).exp()
    }
}

/// Convert a camera-frame spatial twist `[v_cam; omega_cam]` (m/s, rad/s)
/// into a TCP spatial twist `[v_tcp_base; omega_tcp_base]` expressed in the
/// **robot base frame**, matching `RobotModel::tcp_jacobian`.
#[must_use]
pub fn camera_twist_to_tcp_base_twist(
    base_se3_tool0: &Isometry3<f64>,
    assumed_tool0_se3_cam: &Isometry3<f64>,
    twist_cam: &[f64; 6],
) -> [f64; 6] {
    let v_cam_c = Vector3::new(twist_cam[0], twist_cam[1], twist_cam[2]);
    let w_cam_c = Vector3::new(twist_cam[3], twist_cam[4], twist_cam[5]);

    let r_b_t = base_se3_tool0.rotation;
    let r_b_c = r_b_t * assumed_tool0_se3_cam.rotation;
    let r_tcp_to_cam_b = r_b_t * assumed_tool0_se3_cam.translation.vector;

    let w_b = r_b_c * w_cam_c;
    let v_cam_b = r_b_c * v_cam_c;
    // Rigid-body kinematics: v_cam = v_tcp + w x r_tcp_to_cam => v_tcp = v_cam - w x r_tcp_to_cam
    let v_tcp_b = v_cam_b - w_b.cross(&r_tcp_to_cam_b);

    [v_tcp_b.x, v_tcp_b.y, v_tcp_b.z, w_b.x, w_b.y, w_b.z]
}

/// Share of the rated joint acceleration (robot manifest) that a command may ask for. The rest is
/// left to the arm's own controller. It is the same share as [`DlsConfig::velocity_scale`] uses.
const JOINT_ACCELERATION_SHARE: f64 = 0.5;

/// Rated acceleration of every joint (rad/s²) from the robot manifest. A joint without a positive
/// one is refused, because no limit could be derived for it.
pub(crate) fn rated_accelerations(model: &RobotModel) -> Result<Vec<f64>> {
    model
        .active_joints()
        .iter()
        .map(rated_acceleration)
        .collect()
}

fn rated_acceleration(joint: &ActiveJoint) -> Result<f64> {
    let a = joint.max_acceleration;
    if a.is_finite() && a > 0.0 {
        Ok(a)
    } else {
        Err(ControlError::InvalidInput(format!(
            "the robot file gives `max_acceleration` = {a} for joint `{}`; the seam follower needs \
             the rated value in rad/s²",
            joint.name
        )))
    }
}

/// Bring `joint_vel` (rad/s) so close to the command before it, `last`, that every joint can follow
/// within `dt_s`. `feed` is the part of `joint_vel` that moves the tool along its path.
///
/// The feed gives way first, because a slower tool stays on its path. If that is not enough, all
/// joints get the same share of their change. The motion of the tool is then a mix of the last and
/// the new one, and a point that both leave on its path stays there. Joints that speed up each in
/// its own time move that point away.
///
/// Not for a command to stop or to hold. `accelerations` come from [`rated_accelerations`].
pub(crate) fn limit_joint_change(
    accelerations: &[f64],
    last: &[f64],
    joint_vel: &mut [f64],
    feed: &[f64],
    dt_s: f64,
) {
    let most: Vec<f64> = accelerations
        .iter()
        .map(|rated| rated * JOINT_ACCELERATION_SHARE * dt_s.max(0.0))
        .collect();
    // A command without a feed is limited too.
    let feed = || feed.iter().copied().chain(std::iter::repeat(0.0));
    // The least part of the feed that has to go, and the largest that may.
    let (mut least, mut largest) = (0.0_f64, 1.0_f64);
    for (((now, last), feed), most) in joint_vel.iter().zip(last).zip(feed()).zip(&most) {
        let change = now - last;
        if feed.abs() > 1e-9 {
            let (a, b) = ((change - most) / feed, (change + most) / feed);
            least = least.max(a.min(b));
            largest = largest.min(a.max(b));
        } else if change.abs() > *most {
            largest = f64::NEG_INFINITY;
        }
    }
    if least <= largest {
        for (now, feed) in joint_vel.iter_mut().zip(feed()) {
            *now -= feed * least;
        }
        return;
    }
    let share = joint_vel
        .iter()
        .zip(last)
        .zip(&most)
        .map(|((now, last), most)| most / (now - last).abs().max(*most).max(f64::MIN_POSITIVE))
        .fold(1.0, f64::min);
    for (now, last) in joint_vel.iter_mut().zip(last) {
        *now = last + (*now - last) * share;
    }
}

/// Append `text` to the reasons collected so far.
fn add_reason(reason: &mut Option<String>, text: &str) {
    *reason = Some(match reason.take() {
        Some(r) => format!("{r}; {text}"),
        None => text.to_owned(),
    });
}

/// Resolves Cartesian TCP twists into bounded joint velocities via damped least squares.
#[derive(Clone, Debug)]
pub struct DlsVelocityResolver {
    cfg: DlsConfig,
}

impl DlsVelocityResolver {
    /// Create a new resolver.
    #[must_use]
    pub const fn new(cfg: DlsConfig) -> Self {
        Self { cfg }
    }

    /// Resolve `tcp_twist_base` `[vx, vy, vz, wx, wy, wz]` into a [`RobotCommand`]
    /// at joint configuration `q`.
    ///
    /// A twist above the Cartesian speed limits, or joint velocities above theirs, are scaled
    /// down as a whole. `Tracking` then becomes `LimitSaturated`; every other status stays, since it
    /// names a phase. The limit is added to the reason in both cases.
    ///
    /// A non-finite twist, joint position or solution gives a zero `Hold` command: the speed
    /// clamps below compare with `>`, which a NaN would pass. So does a singular system, which
    /// only a configuration without damping can produce.
    #[must_use]
    pub fn resolve(
        &self,
        model: &RobotModel,
        q: &[f64],
        tcp_twist_base: [f64; 6],
        nominal_status: ControllerStatus,
        reason: Option<String>,
    ) -> RobotCommand {
        if !tcp_twist_base.iter().chain(q).all(|v| v.is_finite()) {
            return Self::zero_command(
                model.dof(),
                ControllerStatus::Hold,
                "non-finite twist or joint position",
            );
        }
        let mut twist = tcp_twist_base;
        let mut status = nominal_status;
        let mut out_reason = reason;

        // Clamp Cartesian twist norm while preserving direction.
        let v_norm = (twist[0].powi(2) + twist[1].powi(2) + twist[2].powi(2)).sqrt();
        let w_norm = (twist[3].powi(2) + twist[4].powi(2) + twist[5].powi(2)).sqrt();
        let v_scale = if v_norm > self.cfg.max_linear_speed_m_s && v_norm > 1e-12 {
            self.cfg.max_linear_speed_m_s / v_norm
        } else {
            1.0
        };
        let w_scale = if w_norm > self.cfg.max_angular_speed_rad_s && w_norm > 1e-12 {
            self.cfg.max_angular_speed_rad_s / w_norm
        } else {
            1.0
        };
        let cart_scale = v_scale.min(w_scale);
        if cart_scale < 1.0 {
            for val in &mut twist {
                *val *= cart_scale;
            }
            if status.is_following() {
                status = ControllerStatus::LimitSaturated;
            }
            add_reason(&mut out_reason, "Cartesian speed limit saturated");
        }

        let (_, jac) = model.tcp_jacobian(q);
        let manip = model.manipulability(q);
        let lambda = self.cfg.damping(manip);
        if manip < self.cfg.manipulability_threshold && nominal_status.is_following() {
            status = ControllerStatus::SingularityGuard;
            add_reason(&mut out_reason, &format!("low manipulability {manip:.5}"));
        }

        let jjt = &jac * jac.transpose();
        let damped = jjt + Matrix6::identity() * (lambda * lambda);
        let twist_vec = Vector6::from_row_slice(&twist);
        let Some(solved) = damped.lu().solve(&twist_vec).map(|y| jac.transpose() * y) else {
            return Self::zero_command(
                model.dof(),
                ControllerStatus::Hold,
                "joint velocity system is singular",
            );
        };

        let mut q_dot: Vec<f64> = solved.iter().copied().collect();
        if !q_dot.iter().all(|v| v.is_finite()) {
            return Self::zero_command(
                model.dof(),
                ControllerStatus::Hold,
                "non-finite joint velocity",
            );
        }
        // Proportionally scale joint velocities so the slowest-ratio joint hits v_lim without skewing Cartesian path.
        let mut joint_scale = 1.0_f64;
        for (v, j) in q_dot.iter().zip(model.active_joints()) {
            let lim = j.max_velocity * self.cfg.velocity_scale;
            if v.abs() > lim && v.abs() > 1e-12 {
                joint_scale = joint_scale.min(lim / v.abs());
            }
        }
        if joint_scale < 1.0 {
            for v in &mut q_dot {
                *v *= joint_scale;
            }
            if status.is_following() {
                status = ControllerStatus::LimitSaturated;
            }
            add_reason(&mut out_reason, "joint velocity limit saturated");
        }

        RobotCommand {
            joint_vel_rad_s: q_dot,
            tcp_twist_base: twist,
            status,
            reason: out_reason,
            stop_cause: None,
        }
    }

    /// Emit a zero-velocity command with the provided status and reason. A stop comes from
    /// [`crate::Halt`], which knows its cause.
    #[must_use]
    pub fn zero_command(
        dof: usize,
        status: ControllerStatus,
        reason: impl Into<String>,
    ) -> RobotCommand {
        RobotCommand {
            joint_vel_rad_s: vec![0.0; dof],
            tcp_twist_base: [0.0; 6],
            status,
            reason: Some(reason.into()),
            stop_cause: None,
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use std::f64::consts::FRAC_PI_2;

    use approx::assert_relative_eq;
    use etendue_kinematics::RobotModel;
    use etendue_scene::RobotManifest;
    use nalgebra::Translation3;

    use super::*;

    pub(crate) fn ur5e_model() -> RobotModel {
        let urdf = include_str!("../../../assets/robots/ur5e/robot.urdf");
        let manifest: RobotManifest =
            serde_json::from_str(include_str!("../../../assets/robots/ur5e/robot.json")).unwrap();
        RobotModel::from_urdf_str(urdf, &manifest).unwrap()
    }

    /// The UR5e with other accelerations (rad/s²) for its first joints.
    fn ur5e_with(accelerations: &[f64]) -> RobotModel {
        let mut manifest: RobotManifest =
            serde_json::from_str(include_str!("../../../assets/robots/ur5e/robot.json")).unwrap();
        for (joint, a) in manifest.joints.iter_mut().zip(accelerations) {
            joint.max_acceleration = *a;
        }
        let urdf = include_str!("../../../assets/robots/ur5e/robot.urdf");
        RobotModel::from_urdf_str(urdf, &manifest).unwrap()
    }

    #[test]
    fn all_joints_get_the_same_share_of_their_change() {
        let last = [0.1, 0.0, -0.2, 0.0, 0.0, 0.0];
        let wanted = [0.1, 0.5, -0.3, 0.05, 0.0, -0.25];
        // The file states 5 rad/s² for every joint. Half of it for 10 ms is 0.025 rad/s, 0.05 of the
        // change of joint 2. With 40 rad/s² for joints 1 to 5, joint 6 decides: 0.1 of its change.
        for (accelerations, share) in [(&[][..], 0.05), (&[40.0; 5], 0.1)] {
            let model = ur5e_with(accelerations);
            let mut limited = wanted;
            limit_joint_change(
                &rated_accelerations(&model).unwrap(),
                &last,
                &mut limited,
                &[0.0; 6],
                0.01,
            );
            for ((l, w), last) in limited.iter().zip(wanted).zip(last) {
                assert_relative_eq!(l - last, share * (w - last), epsilon = 1e-12);
            }
            // A change that every joint can follow is not touched.
            let slow = [0.11, 0.01, -0.21, 0.0, 0.0, 0.02];
            let mut kept = slow;
            limit_joint_change(
                &rated_accelerations(&model).unwrap(),
                &last,
                &mut kept,
                &[0.0; 6],
                0.01,
            );
            for (k, s) in kept.iter().zip(slow) {
                assert_relative_eq!(*k, s, epsilon = 1e-12);
            }
        }
    }

    #[test]
    fn the_feed_gives_way_before_the_correction() {
        let model = ur5e_model();
        // From standstill: a feed that needs 0.09 rad/s of joint 3, and a correction by joint 1.
        let feed = [0.0, -0.03, 0.09, 0.0, 0.0, 0.0];
        let mut limited = [0.02, -0.03, 0.09, 0.0, 0.0, 0.0];
        limit_joint_change(
            &rated_accelerations(&model).unwrap(),
            &[0.0; 6],
            &mut limited,
            &feed,
            0.01,
        );
        assert_relative_eq!(limited[0], 0.02, epsilon = 1e-12);
        assert_relative_eq!(limited[2], 0.025, epsilon = 1e-12);
        assert_relative_eq!(limited[1], -0.025 / 3.0, epsilon = 1e-12);
    }

    #[test]
    fn a_joint_without_an_acceleration_is_refused() {
        let mut manifest: RobotManifest =
            serde_json::from_str(include_str!("../../../assets/robots/ur5e/robot.json")).unwrap();
        let mut joint = ur5e_model().active_joints()[2].clone();
        for a in [0.0, -5.0, f64::NAN, f64::INFINITY] {
            // Loading the file refuses it already, before any motion.
            manifest.joints[2].max_acceleration = a;
            let urdf = include_str!("../../../assets/robots/ur5e/robot.urdf");
            let refused = RobotModel::from_urdf_str(urdf, &manifest).unwrap_err();
            assert!(
                format!("{refused:?}").contains("joints[2].max_acceleration"),
                "{refused:?}"
            );
            // The follower does not rely on it.
            joint.max_acceleration = a;
            let refused = rated_acceleration(&joint).unwrap_err().to_string();
            assert!(
                refused.contains("`elbow_joint`") && refused.contains("`max_acceleration`"),
                "{refused}"
            );
        }
    }

    #[test]
    fn camera_twist_adjoint_matches_finite_difference_fk() {
        let model = ur5e_model();
        let q = [0.1, -FRAC_PI_2, FRAC_PI_2, -FRAC_PI_2, -FRAC_PI_2, 0.2];
        let tool0_se3_cam = Isometry3::from_parts(
            Translation3::new(0.015, -0.01, 0.04),
            nalgebra::UnitQuaternion::from_euler_angles(0.05, -0.03, 0.25),
        );
        let twist_cam = [0.04, -0.03, 0.02, 0.15, -0.10, 0.20];

        let base_se3_tool0 = model.tcp_pose(&q);
        let tcp_twist = camera_twist_to_tcp_base_twist(&base_se3_tool0, &tool0_se3_cam, &twist_cam);

        let resolver = DlsVelocityResolver::new(DlsConfig {
            lambda_min: 1e-8,
            lambda_max: 0.0,
            ..Default::default()
        });
        let cmd = resolver.resolve(&model, &q, tcp_twist, ControllerStatus::Tracking, None);

        let dt = 1e-5;
        let q_next: Vec<f64> = q
            .iter()
            .zip(&cmd.joint_vel_rad_s)
            .map(|(qi, qdi)| qi + qdi * dt)
            .collect();

        let cam_before = base_se3_tool0 * tool0_se3_cam;
        let cam_after = model.tcp_pose(&q_next) * tool0_se3_cam;

        let dp_world = (cam_after.translation.vector - cam_before.translation.vector) / dt;
        let dp_cam_fd = cam_before.rotation.inverse() * dp_world;
        let dr_cam_fd = (cam_before.rotation.inverse() * cam_after.rotation).scaled_axis() / dt;

        assert_relative_eq!(dp_cam_fd.x, twist_cam[0], epsilon = 1e-4);
        assert_relative_eq!(dp_cam_fd.y, twist_cam[1], epsilon = 1e-4);
        assert_relative_eq!(dp_cam_fd.z, twist_cam[2], epsilon = 1e-4);
        assert_relative_eq!(dr_cam_fd.x, twist_cam[3], epsilon = 1e-4);
        assert_relative_eq!(dr_cam_fd.y, twist_cam[4], epsilon = 1e-4);
        assert_relative_eq!(dr_cam_fd.z, twist_cam[5], epsilon = 1e-4);
    }

    #[test]
    fn non_finite_twist_or_joints_give_a_zero_hold_command() {
        let model = ur5e_model();
        let q = [0.1, -FRAC_PI_2, FRAC_PI_2, -FRAC_PI_2, -FRAC_PI_2, 0.2];
        let resolver = DlsVelocityResolver::new(DlsConfig::default());
        let ok = [0.01, 0.0, 0.0, 0.0, 0.0, 0.0];
        for bad in [f64::NAN, f64::INFINITY] {
            let mut twist = ok;
            twist[4] = bad;
            let mut q_bad = q;
            q_bad[2] = bad;
            for cmd in [
                resolver.resolve(&model, &q, twist, ControllerStatus::Tracking, None),
                resolver.resolve(&model, &q_bad, ok, ControllerStatus::Tracking, None),
            ] {
                assert_eq!(cmd.status, ControllerStatus::Hold);
                assert!(cmd.joint_vel_rad_s.iter().all(|v| *v == 0.0));
                assert!(cmd.tcp_twist_base.iter().all(|v| *v == 0.0));
                assert!(cmd.reason.unwrap().contains("non-finite"));
            }
        }
    }

    #[test]
    fn a_cartesian_speed_clamp_is_reported() {
        let model = ur5e_model();
        let q = [0.1, -FRAC_PI_2, FRAC_PI_2, -FRAC_PI_2, -FRAC_PI_2, 0.2];
        let resolver = DlsVelocityResolver::new(DlsConfig::default());
        // The default limit is 0.25 m/s; no joint limit is reached here.
        let fast = [0.4, 0.0, 0.0, 0.0, 0.0, 0.0];
        let cmd = resolver.resolve(&model, &q, fast, ControllerStatus::Tracking, None);
        assert_eq!(cmd.status, ControllerStatus::LimitSaturated);
        assert!(cmd.reason.unwrap().contains("Cartesian"));
        // 2 rad/s passes the 1.6 rad/s limit and, once clamped, still a joint limit.
        let turning = [0.0, 0.0, 0.0, 0.0, 0.0, 2.0];
        let cmd = resolver.resolve(&model, &q, turning, ControllerStatus::Tracking, None);
        assert_eq!(cmd.status, ControllerStatus::LimitSaturated);
        assert!(cmd.reason.unwrap().contains("joint"));
        let slow = [0.2, 0.0, 0.0, 0.0, 0.0, 0.0];
        let cmd = resolver.resolve(&model, &q, slow, ControllerStatus::Tracking, None);
        assert_eq!(cmd.status, ControllerStatus::Tracking);
    }

    /// One revolute joint about the base Z axis, with the tool 0.5 m away along X.
    fn one_joint_model() -> RobotModel {
        let urdf = r#"<robot name="one">
            <link name="base"/><link name="tool0"/>
            <joint name="j1" type="revolute">
                <parent link="base"/><child link="arm"/><axis xyz="0 0 1"/>
                <limit lower="-3" upper="3" effort="1" velocity="3"/>
            </joint>
            <link name="arm"/>
            <joint name="flange" type="fixed">
                <parent link="arm"/><child link="tool0"/><origin xyz="0.5 0 0"/>
            </joint>
        </robot>"#;
        let mut manifest: serde_json::Value =
            serde_json::from_str(include_str!("../../../assets/robots/ur5e/robot.json")).unwrap();
        let mut joint = manifest["joints"][0].clone();
        joint["name"] = "j1".into();
        joint["lower"] = (-3.0).into();
        joint["upper"] = 3.0.into();
        joint["max_velocity"] = 3.0.into();
        manifest["joints"] = serde_json::json!([joint]);
        let manifest: RobotManifest = serde_json::from_value(manifest).unwrap();
        RobotModel::from_urdf_str(urdf, &manifest).unwrap()
    }

    #[test]
    fn an_unsolvable_system_holds() {
        // One joint spans one of six directions, and without damping `J Jt` is singular.
        let model = one_joint_model();
        let resolver = DlsVelocityResolver::new(DlsConfig {
            lambda_min: 0.0,
            lambda_max: 0.0,
            ..DlsConfig::default()
        });
        let twist = [0.0, 0.05, 0.0, 0.0, 0.0, 0.1];
        let cmd = resolver.resolve(&model, &[0.0], twist, ControllerStatus::Tracking, None);
        assert_eq!(cmd.status, ControllerStatus::Hold, "{:?}", cmd.reason);
        assert!(cmd.reason.unwrap().contains("singular"));
        assert_eq!(cmd.joint_vel_rad_s, vec![0.0]);
    }

    #[test]
    fn limiting_is_reported_in_every_phase() {
        let model = ur5e_model();
        let q = [0.1, -FRAC_PI_2, FRAC_PI_2, -FRAC_PI_2, -FRAC_PI_2, 0.2];
        let resolver = DlsVelocityResolver::new(DlsConfig::default());
        let fast = [0.4, 0.0, 0.0, 0.0, 0.0, 0.0];
        let turning = [0.0, 0.0, 0.0, 0.0, 0.0, 2.0];
        for status in [ControllerStatus::Searching, ControllerStatus::Approaching] {
            for (twist, limit) in [(fast, "Cartesian"), (turning, "joint")] {
                let cmd = resolver.resolve(&model, &q, twist, status, Some("why".to_owned()));
                assert_eq!(cmd.status, status);
                let reason = cmd.reason.unwrap();
                assert!(reason.contains(limit), "{reason}");
                assert!(reason.starts_with("why; "), "{reason}");
            }
        }
        // A caller that slowed the motion down itself still gets the singularity warning.
        let stretched = [0.1, -FRAC_PI_2, 0.0, 0.0, 0.0, 0.0];
        let slow = [0.01, 0.0, 0.0, 0.0, 0.0, 0.0];
        for nominal in [ControllerStatus::Tracking, ControllerStatus::LimitSaturated] {
            let cmd = resolver.resolve(&model, &stretched, slow, nominal, None);
            assert_eq!(cmd.status, ControllerStatus::SingularityGuard);
        }
    }
}
