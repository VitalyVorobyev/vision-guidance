//! Where a seam begins, from an image of the fixed camera, before the arm moves.

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use vg_control::{Surface3dControlConfig, desired_surface_camera_rotation};
use vg_core::frames::m_to_mm;
use vg_core::{AssumedCalibration, OverlaySnapshot2D};
use vg_perception::{
    PerceptionError, localize_surface_from_overhead, localize_surface_from_stereo_overhead,
};
use vision_metrology::Image;

use crate::error::{Result, RuntimeError};
use crate::frame::check_images;

/// Smallest length of a vector that still has a direction.
const MIN_LENGTH: f64 = 1e-6;
/// Longest way to a start (m), more than the reach of an arm with which a camera is guided. A point in
/// millimetres is farther away than this.
const MAX_WAY_M: f64 = 1.0;
/// How far the tip of the tool may come below the surface on the way to a start (m). A camera that is
/// tilted and some millimetres lower than the stand-off turns upright first, and the tip dips by that.
const MAX_DIP_M: f64 = 0.01;
/// Step in which the way is looked at (s). At 0.14 m/s the camera goes 3 mm in it.
const WAY_STEP_S: f64 = 0.02;

/// Where a seam begins and how it lies there, in the world.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SeamStart {
    /// A point on the seam (m).
    pub point_world_m: [f64; 3],
    /// Direction of travel along the seam. Its length does not matter.
    pub tangent_world: [f64; 3],
    /// Normal of the surface, towards the side from which the arm works. Its length does not matter.
    pub normal_world: [f64; 3],
}

impl SeamStart {
    /// Point (m), direction of travel and normal, the last two as unit vectors.
    ///
    /// # Errors
    /// [`RuntimeError::InvalidSetting`] for a number that is not finite, and for directions that are
    /// zero or parallel.
    pub(super) fn checked(&self) -> Result<[Vector3<f64>; 3]> {
        let refuse = |why: &str| RuntimeError::InvalidSetting(format!("start of the seam: {why}"));
        let point = Vector3::from(self.point_world_m);
        let unit = |v: [f64; 3]| Vector3::from(v).try_normalize(MIN_LENGTH);
        let (Some(tangent), Some(normal)) = (unit(self.tangent_world), unit(self.normal_world))
        else {
            return Err(refuse("a direction has no length"));
        };
        if ![point, tangent, normal]
            .iter()
            .flatten()
            .all(|v| v.is_finite())
        {
            return Err(refuse("a number is not finite"));
        }
        if tangent.cross(&normal).norm() < MIN_LENGTH {
            return Err(refuse("the normal points along the seam"));
        }
        Ok([point, tangent, normal])
    }
}

/// The way to a start.
#[derive(Clone, Copy, Debug)]
pub(super) struct Way {
    point: Vector3<f64>,
    normal: Vector3<f64>,
    /// Where the camera goes (world): at the stand-off over the start, ahead of it by the look-ahead.
    pub goal: Isometry3<f64>,
}

impl Way {
    /// # Errors
    /// As [`SeamStart::checked`].
    pub fn new(start: &SeamStart, control: &Surface3dControlConfig) -> Result<Self> {
        let [point, tangent, normal] = start.checked()?;
        let rotation = desired_surface_camera_rotation(tangent, normal);
        // Ahead on the surface, also if the tangent points a little out of it.
        let camera = point + normal * control.camera_standoff_m() + tangent * control.lookahead_m();
        Ok(Self {
            point,
            normal,
            goal: Isometry3::from_parts(Translation3::from(camera), rotation),
        })
    }

    /// Why the camera must not go this way from `world_se3_camera`, if so. The surface counts as the
    /// plane through the start. The camera itself stays above it if it begins and ends there, because it
    /// goes straight. The tip of the tool turns with it and is looked at along the whole way.
    pub fn check(
        &self,
        world_se3_camera: &Isometry3<f64>,
        control: &Surface3dControlConfig,
    ) -> std::result::Result<(), String> {
        let from = world_se3_camera.translation.vector;
        let way_m = (self.goal.translation.vector - from).norm();
        if way_m.is_nan() || way_m > MAX_WAY_M {
            return Err(format!(
                "the start of the seam is {way_m:.2} m away from the camera (limit {MAX_WAY_M} m)"
            ));
        }
        let camera_height_m = (from - self.point).dot(&self.normal);
        if camera_height_m <= 0.0 {
            return Err(format!(
                "the normal at the start of the seam points away from the camera, which is {:.0} mm behind \
                 the surface",
                m_to_mm(-camera_height_m)
            ));
        }
        if (world_se3_camera.rotation * Vector3::z()).dot(&self.normal) >= 0.0 {
            return Err(
                "the camera looks away from the surface at the start of the seam".to_owned(),
            );
        }

        let tip_in_camera = Vector3::new(-control.lookahead_m(), 0.0, control.camera_standoff_m());
        let tip_height_m = |to_go_m: f64, turn: &UnitQuaternion<f64>| {
            let share = if way_m > 0.0 { to_go_m / way_m } else { 0.0 };
            let goal_height_m = (self.goal.translation.vector - self.point).dot(&self.normal);
            let height_m = goal_height_m + (camera_height_m - goal_height_m) * share;
            height_m + (turn * tip_in_camera).dot(&self.normal)
        };
        let begin = world_se3_camera.rotation;
        let turn = (begin.inverse() * self.goal.rotation).scaled_axis();
        let full_rad = turn.norm();
        // A tip that is already below the surface may come up, for example from a low camera.
        let lowest_m = tip_height_m(way_m, &begin).min(0.0) - MAX_DIP_M;
        // The law of the approach: each of the two speeds is proportional to what is left, up to its limit.
        let (mut to_go_m, mut to_turn_rad) = (way_m, full_rad);
        let steps = (control.search_timeout_s / WAY_STEP_S).ceil() as usize;
        for _ in 0..steps {
            to_go_m -= (to_go_m * control.gain_pos).min(control.max_linear_m_s) * WAY_STEP_S;
            to_turn_rad -=
                (to_turn_rad * control.gain_ori).min(control.max_angular_rad_s) * WAY_STEP_S;
            (to_go_m, to_turn_rad) = (to_go_m.max(0.0), to_turn_rad.max(0.0));
            let turned = if full_rad > 0.0 {
                turn * (1.0 - to_turn_rad / full_rad)
            } else {
                turn
            };
            let now = begin * UnitQuaternion::from_scaled_axis(turned);
            let height_m = tip_height_m(to_go_m, &now);
            if height_m < lowest_m {
                return Err(format!(
                    "the tip of the tool would be {:.0} mm under the surface on the way to the start of \
                     the seam",
                    m_to_mm(-height_m)
                ));
            }
        }
        Ok(())
    }
}

/// A panel that was found in an image of the fixed camera, with the seam that is taken to run along its
/// middle. The image does not show the seam itself.
#[derive(Clone, Debug)]
pub struct FoundSeam {
    /// Where to begin: on the long axis of the panel, 25 to 55 mm inside its edge.
    pub start: SeamStart,
    /// The same place at the other end (world, m). The seam may go on behind it, up to the edge.
    pub end_world_m: [f64; 3],
    /// Length of the panel along the seam (m).
    pub panel_length_m: f64,
    /// The image with the outline of the panel and the axis; `None` for a pair.
    pub overlay: Option<OverlaySnapshot2D>,
}

/// Find the panel in `image`, the one of the fixed camera. It has to be the largest bright region, with
/// its seam along its long side. The seam runs towards the +X of the plane of the work.
///
/// One image does not show a height or a tilt: the surface is taken to lie `height_m` above the plane of
/// the work, parallel to it, and that plane has to be level. A wrong height moves the start to the side,
/// so let the guide search for the seam from there.
///
/// # Errors
/// [`RuntimeError::MissingRole`] without a fixed camera or the plane of the work,
/// [`RuntimeError::InvalidSetting`] for a height that is not finite, [`RuntimeError::Frame`] for an image
/// of another size than that of the camera, and [`RuntimeError::Perception`] if no panel is found.
pub fn find_seam(
    image: &Image<u8>,
    assumed: &AssumedCalibration,
    height_m: f64,
) -> Result<FoundSeam> {
    check_images(&[(image, assumed.external_camera()?)], &[])?;
    let world_se3_table = assumed.world_se3_table()?;
    if !height_m.is_finite() {
        let why = format!("the surface cannot be {height_m} m above the plane of the work");
        return Err(RuntimeError::InvalidSetting(why));
    }
    let found = localize_surface_from_overhead(image, assumed, height_m)?.ok_or_else(no_panel)?;
    Ok(FoundSeam {
        start: SeamStart {
            point_world_m: found.start_world_m,
            tangent_world: found.tangent_world,
            normal_world: upward(world_se3_table.rotation * Vector3::z()),
        },
        end_world_m: found.end_world_m,
        panel_length_m: found.panel_length_m,
        overlay: Some(found.overlay),
    })
}

/// As [`find_seam`] in the images of the fixed stereo pair, which also measures height and tilt of the
/// panel.
///
/// # Errors
/// As [`find_seam`], for the stereo pair.
pub fn find_seam_in_pair(
    left: &Image<u8>,
    right: &Image<u8>,
    assumed: &AssumedCalibration,
) -> Result<FoundSeam> {
    let rig = assumed.external_stereo()?;
    check_images(&[(left, &rig.left), (right, &rig.right)], &[])?;
    let found = localize_surface_from_stereo_overhead(
        left,
        right,
        rig,
        &rig.left.parent_se3_camera,
        assumed.world_se3_table()?,
    )?
    .ok_or_else(no_panel)?;
    Ok(FoundSeam {
        start: SeamStart {
            point_world_m: found.start_world_m,
            tangent_world: found.tangent_world,
            normal_world: upward(Vector3::from(found.normal_world).normalize()),
        },
        end_world_m: found.end_world_m,
        panel_length_m: found.panel_length_m,
        overlay: None,
    })
}

fn no_panel() -> PerceptionError {
    PerceptionError::NoValidFeature("no panel in the image of the fixed camera".to_owned())
}

/// `normal`, or its opposite if that looks up.
fn upward(normal: Vector3<f64>) -> [f64; 3] {
    let up = if normal.z < 0.0 { -normal } else { normal };
    [up.x, up.y, up.z]
}
