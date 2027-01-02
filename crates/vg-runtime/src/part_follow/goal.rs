//! Where the arm has to be relative to the part, and what the arm looks like to a fixed camera.

use etendue_kinematics::RobotModel;
use nalgebra::{Isometry3, Point3, Vector3};
use vg_core::frames::m_to_mm;
use vg_core::{
    AssumedCalibration, CameraProjection, ObjectModel, OccluderBox, OccluderCapsule, Occluders,
};
use vg_perception::{OcclusionMask, PerceptionError};

use crate::error::{Result, RuntimeError};
use crate::settings::check_arm_mask;

/// Largest distance between the part and the goal, and between the flange and the tool (m). A length in
/// millimetres is longer than this.
const MAX_LENGTH_M: f64 = 1.0;
/// How far the goal of a tool may lie below the underside of the part (m), for a tool point that is
/// taught on the surface beside the part.
const MAX_BELOW_PART_M: f64 = 0.01;
/// Share of the length and the width of the part that has to stay in the image of the wrist camera.
/// With the corners of the whole part, a goal that frames the part tightly would be refused.
const IN_VIEW_SHARE: f64 = 0.6;

/// What a [`PartFollowGuide`](crate::PartFollowGuide) brings to the part, and where.
///
/// Poses are those of the second frame in the first one. The frame of the part is that of its
/// [`ObjectModel`]: z up, with the underside of the part on the support.
#[derive(Clone, Debug, PartialEq)]
pub enum PartGoal {
    /// The wrist camera, which watches the part and stays at this pose over it while the part moves.
    Camera {
        /// Pose of the camera in the frame of the part: z along the line of sight, x to the right in the
        /// image.
        part_se3_camera: Isometry3<f64>,
    },
    /// A tool, or a part that the gripper holds, while the fixed camera watches the part that it goes to.
    ///
    /// The camera does not measure the tool. Where that is follows from the joint angles and
    /// `flange_se3_tool`, so an error of the robot, of the mount or of the grip stays in the result
    /// unseen.
    Tool {
        /// Pose of the tool in the flange, the last link of the robot. For a held part: of that part, as
        /// the gripper holds it. The opposite, the flange in the tool, is not recognised as an error. Check
        /// it with [`PartFollowGuide::tool_pose_at`](crate::PartFollowGuide::tool_pose_at) before the arm
        /// moves.
        flange_se3_tool: Isometry3<f64>,
        /// Where the tool has to be, in the frame of the part.
        part_se3_tool: Isometry3<f64>,
        /// The shape of the arm, by which the image is rid of what the arm hides. Without it the edges of
        /// the arm count as edges of the part as soon as they are near it, and pull the measured pose
        /// aside.
        arm: Option<ArmMask>,
    },
}

/// The arm as the fixed camera sees it: a few simple bodies, and by how much they are made larger.
#[derive(Clone, Debug, PartialEq)]
pub struct ArmMask {
    /// The links.
    pub capsules: Vec<LinkCapsule>,
    /// What the gripper holds, or a large tool.
    pub held: Option<HeldBox>,
    /// By how much every body is made larger (m), for the error of the camera pose, of the mount and of
    /// the robot.
    pub margin_m: f64,
    /// By how much it is made larger in the image (px). At least the `search_radius_px` of the tracker as
    /// the perceiver has it, or an edge of the arm beside the mask is taken for one of the part.
    pub margin_px: f64,
    /// Share of the visible edges of the part below which the image does not count as a measurement
    /// (0 to 1).
    pub min_visible_fraction: f64,
}

/// A part of the arm between the origins of two links, with round ends. At the flange it ends without
/// the round end, which would reach into the tool.
#[derive(Clone, Debug, PartialEq)]
pub struct LinkCapsule {
    /// Name of one link.
    pub from_link: String,
    /// Name of the other link.
    pub to_link: String,
    /// Radius (m).
    pub radius_m: f64,
}

/// A box that the arm holds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeldBox {
    /// Half of its size along its own axes (m).
    pub half_extents_m: [f64; 3],
    /// Pose of its centre in the flange.
    pub flange_se3_box: Isometry3<f64>,
}

fn refusal(why: String) -> RuntimeError {
    RuntimeError::InvalidSetting(why)
}

/// Refuse a pose of `what` that is not finite or farther away than any real one.
fn check_pose(what: &str, pose: &Isometry3<f64>, from: &Point3<f64>) -> Result<()> {
    if !pose.to_matrix().iter().all(|v| v.is_finite()) {
        return Err(refusal(format!("{what} is not finite")));
    }
    let length_m = (pose.translation.vector - from.coords).norm();
    if length_m > MAX_LENGTH_M {
        return Err(refusal(format!(
            "{what} is {length_m:.2} m away (limit {MAX_LENGTH_M} m); poses have to be in metres"
        )));
    }
    Ok(())
}

/// Points of the part that the wrist camera must keep in view: the middle, and the corners of the inner
/// part of its outline at half height.
pub(super) fn points_in_view(model: &ObjectModel) -> Vec<Vector3<f64>> {
    let (lo, hi) = model.bounds();
    let c = model.center_obj_m().coords;
    let half = (hi - lo) * 0.5 * IN_VIEW_SHARE;
    vec![
        Vector3::new(c.x - half.x, c.y - half.y, c.z),
        Vector3::new(c.x + half.x, c.y - half.y, c.z),
        Vector3::new(c.x + half.x, c.y + half.y, c.z),
        Vector3::new(c.x - half.x, c.y + half.y, c.z),
        c,
    ]
}

impl PartGoal {
    /// Refuse a goal that no arm can have meant.
    ///
    /// # Errors
    /// [`RuntimeError::MissingRole`] without the camera that watches the part, and
    /// [`RuntimeError::InvalidSetting`] as [`PartFollowGuide::new`](crate::PartFollowGuide::new) has it.
    pub(super) fn check(&self, assumed: &AssumedCalibration, model: &ObjectModel) -> Result<()> {
        let underside_m = model.bounds().0.z;
        let below_mm = |z_m: f64| m_to_mm(underside_m - z_m);
        match self {
            Self::Camera { part_se3_camera } => {
                let camera = assumed.wrist_camera()?;
                check_pose(
                    "the goal of the camera",
                    part_se3_camera,
                    &model.center_obj_m(),
                )?;
                let z_m = part_se3_camera.translation.z;
                if z_m <= underside_m {
                    return Err(refusal(format!(
                        "the goal of the camera is {:.0} mm below the underside of the part",
                        below_mm(z_m)
                    )));
                }
                let lens = CameraProjection::new(camera).map_err(PerceptionError::from)?;
                let camera_se3_part = part_se3_camera.inverse();
                let is_seen = |p: &Vector3<f64>| {
                    let pixel = lens.project(&(camera_se3_part * Point3::from(*p)).coords);
                    pixel.is_some_and(|pixel| lens.inside(pixel, 0.0))
                };
                if !points_in_view(model).iter().all(is_seen) {
                    return Err(refusal(
                        "the camera does not see the middle of the part from its goal".to_owned(),
                    ));
                }
            }
            Self::Tool {
                flange_se3_tool,
                part_se3_tool,
                arm,
            } => {
                assumed.external_camera()?;
                let origin = Point3::origin();
                check_pose("the tool in the flange", flange_se3_tool, &origin)?;
                check_pose("the goal of the tool", part_se3_tool, &origin)?;
                let tool_z_m = part_se3_tool.translation.z;
                if tool_z_m < underside_m - MAX_BELOW_PART_M {
                    return Err(refusal(format!(
                        "the goal of the tool is {:.0} mm below the underside of the part",
                        below_mm(tool_z_m)
                    )));
                }
                let flange_z_m = (part_se3_tool * flange_se3_tool.inverse()).translation.z;
                if flange_z_m <= underside_m {
                    return Err(refusal(format!(
                        "at the goal of the tool the flange would be {:.0} mm below the underside of the \
                         part",
                        below_mm(flange_z_m)
                    )));
                }
                if let Some(arm) = arm {
                    check_arm_mask(arm)?;
                }
            }
        }
        Ok(())
    }
}

/// An [`ArmMask`] whose links are known to be those of the robot.
#[derive(Clone, Debug)]
pub(super) struct Arm {
    mask: ArmMask,
    /// Links of each capsule, as positions in the list of the robot.
    links: Vec<[usize; 2]>,
}

impl Arm {
    /// # Errors
    /// [`RuntimeError::InvalidSetting`] for a link that the robot does not have.
    pub fn new(mask: ArmMask, robot: &RobotModel) -> Result<Self> {
        let link = |name: &str| {
            robot
                .link_index(name)
                .ok_or_else(|| refusal(format!("the robot has no link `{name}` for a capsule")))
        };
        let links = mask
            .capsules
            .iter()
            .map(|c| Ok([link(&c.from_link)?, link(&c.to_link)?]))
            .collect::<Result<_>>()?;
        Ok(Self { mask, links })
    }

    /// The arm with the joint angles `q` (rad) in the frame of a camera.
    pub fn seen_from(
        &self,
        world_se3_camera: &Isometry3<f64>,
        robot: &RobotModel,
        q: &[f64],
    ) -> OcclusionMask {
        let poses = robot.link_poses(q);
        let flange = robot.tcp_link();
        let origin = |link: usize| Point3::from(poses[link].translation.vector);
        let capsules = self.mask.capsules.iter().zip(&self.links);
        let world = Occluders {
            capsules: capsules
                .map(|(capsule, &[from, to])| {
                    let (mut a, mut b) = (origin(from), origin(to));
                    let radius_m = capsule.radius_m;
                    if to == flange {
                        b = without_round_end(a, b, radius_m);
                    } else if from == flange {
                        a = without_round_end(b, a, radius_m);
                    }
                    OccluderCapsule { a, b, radius_m }
                })
                .collect(),
            boxes: self
                .mask
                .held
                .iter()
                .map(|held| OccluderBox {
                    frame_se3_box: poses[flange] * held.flange_se3_box,
                    half_extents_m: held.half_extents_m,
                })
                .collect(),
        };
        OcclusionMask {
            occluders: world.transformed(&world_se3_camera.inverse()),
            margin_m: self.mask.margin_m,
            margin_px: self.mask.margin_px,
            min_visible_fraction: self.mask.min_visible_fraction,
        }
    }
}

/// The end of the axis of a capsule whose round end stops at the flange.
fn without_round_end(far: Point3<f64>, flange: Point3<f64>, radius_m: f64) -> Point3<f64> {
    let axis = flange - far;
    let length_m = axis.norm();
    if length_m > radius_m {
        far + axis * ((length_m - radius_m) / length_m)
    } else {
        flange
    }
}
