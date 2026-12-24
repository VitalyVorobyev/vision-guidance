//! One slow move of the wrist camera to another place after a refused start ([ADR 0016]).
//!
//! The move is not checked for collisions, neither with obstacles nor of the arm with itself.
//!
//! [ADR 0016]: ../../../docs/dev/adr/0016-3d-object-model-tracking-and-following.md

use etendue_kinematics::RobotModel;
use nalgebra::{Isometry3, Point3};
use vg_core::{AssumedCalibration, ControllerStatus, RobotCommand};

use crate::jacobian::{DlsVelocityResolver, camera_twist_to_tcp_base_twist};
use crate::pbvs::cartesian_pose_error_cam;

/// Speed of the camera on the way (m/s): a fifth of the limit of every command.
pub const LOOK_AGAIN_SPEED_M_S: f64 = 0.05;
/// Longest way (m).
pub const LOOK_AGAIN_MAX_WAY_M: f64 = 0.09;
/// The move ends after this time, arrived or not (s).
pub const LOOK_AGAIN_MAX_TIME_S: f64 = 5.0;
/// Refused images in a row that must agree before the robot moves, and within which distance (m)
/// they must see the centre of the part.
const IMAGES: usize = 3;
const IMAGES_AGREE_M: f64 = 0.005;
/// An image counts as taken at rest from this time after the move on (s). It covers the camera
/// clock offsets that time stamps do not show ([`crate::MAX_CAPTURE_LEAD_S`]).
const REST_S: f64 = 0.1;
/// Gains on the remaining way and turn (1/s).
const GAIN: f64 = 4.0;
/// The camera has arrived within these distances (m, rad).
const ARRIVED_M: f64 = 5e-4;
const ARRIVED_RAD: f64 = 2e-3;
/// Largest distance of the planned way from the straight line (m).
const OFF_LINE_M: f64 = 1e-3;
/// Least distance of a joint from its limits on the way (rad).
const JOINT_MARGIN_RAD: f64 = 0.05;
/// Time step in which the way is checked before the move (s).
const CHECK_STEP_S: f64 = 0.01;

/// A place from which the whole part would be in the image, from one refused image.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OtherView {
    /// Where the image sees the centre of the part (assumed world, m).
    pub centre_world_m: Point3<f64>,
    /// Where the camera would stand (assumed world).
    pub world_se3_cam: Isometry3<f64>,
}

/// Why the search in an image named no pose, and what may be done about it.
#[derive(Clone, Debug, PartialEq)]
pub struct RefusedSearch {
    /// When the image was taken, by the clock of the camera (s).
    pub capture_time_s: f64,
    /// The reason in words.
    pub why: String,
    /// The place to look from next, or why there is none. `None`: the robot does not look again
    /// after a refusal of this kind.
    pub other_view: Option<Result<OtherView, String>>,
}

#[derive(Clone, Debug, Default)]
enum Phase {
    /// The latest refused images that agree.
    #[default]
    Collecting,
    /// On the way since `.1` (s).
    Moving(Isometry3<f64>, f64),
    /// The one move is over. Images count from this time on (s).
    Moved(f64),
}

/// The one look from another place: counts refused images, moves once, and says from when on
/// images count again.
#[derive(Clone, Debug, Default)]
pub(crate) struct LookAgain {
    phase: Phase,
    agreeing: Vec<(f64, Point3<f64>)>,
    /// Why the robot stays although the search was refused.
    stays: Option<String>,
    /// The latest image whose way was checked (s). The check is long, so it runs once per image.
    way_checked_s: Option<f64>,
}

impl LookAgain {
    /// Take in the refusal of the latest delivered image, `None` if it was not refused.
    pub(crate) fn note(&mut self, refused: Option<&RefusedSearch>) {
        if !matches!(self.phase, Phase::Collecting) {
            return;
        }
        let Some((image_s, other_view)) =
            refused.and_then(|r| Some((r.capture_time_s, r.other_view.as_ref()?)))
        else {
            self.agreeing.clear();
            self.stays = None;
            return;
        };
        if self.agreeing.last().is_some_and(|(t, _)| *t == image_s) {
            return;
        }
        self.stays = None;
        match other_view {
            Ok(view) => {
                let centre = view.centre_world_m;
                if self
                    .agreeing
                    .iter()
                    .any(|(_, c)| (c - centre).norm() > IMAGES_AGREE_M)
                {
                    self.agreeing.clear();
                }
                self.agreeing.push((image_s, centre));
            }
            Err(why) => {
                self.agreeing.clear();
                self.stays = Some(why.clone());
            }
        }
    }

    /// Why the robot does not look from another place.
    pub(crate) fn stays(&self) -> Option<&str> {
        self.stays.as_deref()
    }

    /// Whether an image taken at `capture_time_s` counts: before the move, or at rest after it.
    pub(crate) fn takes_image(&self, capture_time_s: f64) -> bool {
        match self.phase {
            Phase::Collecting => true,
            Phase::Moving(..) => false,
            Phase::Moved(from_s) => capture_time_s >= from_s,
        }
    }

    /// The command of the move at `t_s`, `None` while the robot stays. `view` is the place that
    /// the latest refused image asks for.
    pub(crate) fn step(
        &mut self,
        t_s: f64,
        model: &RobotModel,
        q: &[f64],
        assumed: &AssumedCalibration,
        resolver: &DlsVelocityResolver,
        view: Option<&OtherView>,
    ) -> Option<RobotCommand> {
        if let Phase::Collecting = self.phase
            && self.agreeing.len() >= IMAGES
            && let Some(view) = view
            && let latest_s = self.agreeing.last().map(|(t, _)| *t)
            && self.way_checked_s != latest_s
        {
            self.way_checked_s = latest_s;
            match check_way(model, q, assumed, resolver, &view.world_se3_cam) {
                Ok(()) => self.phase = Phase::Moving(view.world_se3_cam, t_s),
                Err(why) => self.stays = Some(why.to_owned()),
            }
        }
        let Phase::Moving(goal, since_s) = self.phase else {
            return None;
        };
        let command = (t_s - since_s < LOOK_AGAIN_MAX_TIME_S)
            .then(|| towards(model, q, assumed, resolver, &goal))
            .flatten()
            .filter(|c| c.status == ControllerStatus::Searching);
        if command.is_none() {
            self.phase = Phase::Moved(t_s + REST_S);
        }
        command
    }
}

/// The command from joints `q` straight towards `goal`. `None` once the camera is there.
fn towards(
    model: &RobotModel,
    q: &[f64],
    assumed: &AssumedCalibration,
    resolver: &DlsVelocityResolver,
    goal: &Isometry3<f64>,
) -> Option<RobotCommand> {
    let err = cartesian_pose_error_cam(model, q, assumed, goal);
    if err.p_err.norm() < ARRIVED_M && err.r_err.norm() < ARRIVED_RAD {
        return None;
    }
    let v = (err.p_err * GAIN).cap_magnitude(LOOK_AGAIN_SPEED_M_S);
    let w = err.r_err * GAIN;
    let mut twist = camera_twist_to_tcp_base_twist(
        &err.base_se3_tool0,
        &err.assumed_tool0_se3_cam,
        &[v.x, v.y, v.z, w.x, w.y, w.z],
    );
    let speed = twist[0].hypot(twist[1]).hypot(twist[2]);
    if speed > LOOK_AGAIN_SPEED_M_S {
        twist = twist.map(|x| x * LOOK_AGAIN_SPEED_M_S / speed);
    }
    let reason = Some("looks again from another place".to_owned());
    Some(resolver.resolve(model, q, twist, ControllerStatus::Searching, reason))
}

/// Run the whole move with a robot that does what it is told, and say what is in its way.
fn check_way(
    model: &RobotModel,
    q: &[f64],
    assumed: &AssumedCalibration,
    resolver: &DlsVelocityResolver,
    goal: &Isometry3<f64>,
) -> Result<(), &'static str> {
    let start = cartesian_pose_error_cam(model, q, assumed, goal).assumed_world_se3_cam_now;
    let way = goal.translation.vector - start.translation.vector;
    if way.norm() > LOOK_AGAIN_MAX_WAY_M {
        return Err("the way to the other place is too long");
    }
    let mut q = q.to_vec();
    for _ in 0..(LOOK_AGAIN_MAX_TIME_S / CHECK_STEP_S) as usize {
        let inside = q.iter().zip(model.active_joints()).all(|(q, joint)| {
            (joint.lower + JOINT_MARGIN_RAD..=joint.upper - JOINT_MARGIN_RAD).contains(q)
        });
        if !inside {
            return Err("a joint would come too close to its limit on the way");
        }
        let now = cartesian_pose_error_cam(model, &q, assumed, goal).assumed_world_se3_cam_now;
        let from_start = now.translation.vector - start.translation.vector;
        let along = from_start.dot(&way) / way.norm_squared().max(1e-12);
        if (from_start - way * along).norm() > OFF_LINE_M {
            return Err("the robot cannot reach the other place on a straight way");
        }
        let Some(command) = towards(model, &q, assumed, resolver, goal) else {
            return Ok(());
        };
        for (q, v) in q.iter_mut().zip(&command.joint_vel_rad_s) {
            *q += v * CHECK_STEP_S;
        }
    }
    Err("the robot cannot reach the other place in time")
}
