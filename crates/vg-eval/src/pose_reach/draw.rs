//! Where the part lies and where the camera starts in the run of a seed.

use anyhow::{Result, bail};
use etendue_kinematics::IkOptions;
use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::mm_to_m;
use vg_core::{CalibrationBridge, DeterministicRng, Pose2D};
use vg_sim::{Workcell, project_target_points_with_calib};

use super::spec::PoseReachSpec;

/// One seeded draw of the task conditions (identical for every law at the same seed).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PoseReachDraw {
    /// True part pose on the table `[x_mm, y_mm, yaw_deg]` at `t = 0`.
    pub part_pose_mm_deg: [f64; 3],
    /// Start offset of the camera from the goal pose in the part frame
    /// `[dx_mm, dy_mm, dz_mm, yaw_deg, tilt_x_deg, tilt_y_deg]`.
    pub start_offset: [f64; 6],
    /// Magnitude of the start position offset (mm).
    pub start_offset_pos_mm: f64,
    /// Magnitude of the start orientation offset (deg).
    pub start_offset_rot_deg: f64,
    /// Number of rejected draws before this one (part not fully in view, or no IK solution).
    pub rejected_draws: usize,
    /// Initial joint configuration (rad).
    pub initial_q: Vec<f64>,
}

impl PoseReachDraw {
    pub(super) fn part_pose(&self) -> Pose2D {
        Pose2D::from_mm_deg(
            self.part_pose_mm_deg[0],
            self.part_pose_mm_deg[1],
            self.part_pose_mm_deg[2],
        )
    }
}

/// Pixel margin every model point must keep from the image border at the start pose.
const START_VIEW_MARGIN_PX: f64 = 12.0;
const MAX_DRAW_ATTEMPTS: usize = 200;

/// Draw the part pose and the start pose for `seed`.
///
/// Draws are rejected (and repeated) until all model points project at least
/// `START_VIEW_MARGIN_PX` inside the true start image and the start pose has an inverse
/// kinematics solution. This conditioning is part of the scenario definition; it uses the
/// simulator's truth and happens before any controller runs.
pub fn sample_draw(spec: &PoseReachSpec, seed: u64, cell: &Workcell) -> Result<PoseReachDraw> {
    let mut rng = DeterministicRng::new(seed).fork(0xD4A3_0001);
    let true_cal = cell.true_calibration().inner();
    let eih = true_cal.wrist_camera()?;
    let cam_model = CalibrationBridge::to_calib_camera(&eih.params)?;
    let features = spec.part.feature_points_m();
    let goal = spec.part_se3_cam_goal();

    for attempt in 0..MAX_DRAW_ATTEMPTS {
        let pb = spec.part_box;
        let part = [
            rng.uniform_range(-pb.x_mm, pb.x_mm),
            rng.uniform_range(-pb.y_mm, pb.y_mm),
            rng.uniform_range(-pb.yaw_deg, pb.yaw_deg),
        ];
        let sb = spec.start_box;
        let off = [
            rng.uniform_range(-sb.xy_mm, sb.xy_mm),
            rng.uniform_range(-sb.xy_mm, sb.xy_mm),
            rng.uniform_range(sb.z_mm[0], sb.z_mm[1]),
            rng.uniform_range(-sb.yaw_deg, sb.yaw_deg),
            rng.uniform_range(-sb.tilt_deg, sb.tilt_deg),
            rng.uniform_range(-sb.tilt_deg, sb.tilt_deg),
        ];
        let part_se3_cam_start = Isometry3::from_parts(
            Translation3::from(
                goal.translation.vector
                    + Vector3::new(mm_to_m(off[0]), mm_to_m(off[1]), mm_to_m(off[2])),
            ),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), off[3].to_radians())
                * goal.rotation
                * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), off[4].to_radians())
                * UnitQuaternion::from_axis_angle(&Vector3::y_axis(), off[5].to_radians()),
        );
        let world_se3_part = true_cal.world_se3_table()?
            * Pose2D::from_mm_deg(part[0], part[1], part[2]).to_isometry();
        let world_se3_cam = world_se3_part * part_se3_cam_start;

        if project_target_points_with_calib(
            &cam_model,
            eih.resolution,
            &world_se3_cam,
            &world_se3_part,
            &features,
            START_VIEW_MARGIN_PX,
        )
        .is_none()
        {
            continue;
        }
        let base_se3_tool0 = world_se3_cam * eih.parent_se3_camera.inverse();
        let Ok(sol) = cell
            .robot()
            .ik(&base_se3_tool0, cell.home_q(), &IkOptions::default())
        else {
            continue;
        };
        let reached = cell.robot().tcp_pose(&sol.q);
        let ik_err = reached.inverse() * base_se3_tool0;
        if ik_err.translation.vector.norm() > 1e-5 || ik_err.rotation.angle() > 1e-4 {
            continue;
        }

        let rot_off = goal.rotation.inverse() * part_se3_cam_start.rotation;
        return Ok(PoseReachDraw {
            part_pose_mm_deg: part,
            start_offset: off,
            start_offset_pos_mm: (off[0] * off[0] + off[1] * off[1] + off[2] * off[2]).sqrt(),
            start_offset_rot_deg: rot_off.angle().to_degrees(),
            rejected_draws: attempt,
            initial_q: sol.q,
        });
    }
    bail!(
        "no start pose with the part fully in view found in {MAX_DRAW_ATTEMPTS} draws (seed {seed})"
    )
}
