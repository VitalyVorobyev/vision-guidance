//! Where a seam begins, from an image of the fixed camera, before the arm moves.

use nalgebra::Vector3;
use vg_core::{AssumedCalibration, OverlaySnapshot2D};
use vg_perception::{
    PerceptionError, localize_surface_from_overhead, localize_surface_from_stereo_overhead,
};
use vision_metrology::Image;

use crate::error::{Result, RuntimeError};
use crate::frame::check_images;

/// Smallest length of a vector that still has a direction.
const MIN_LENGTH: f64 = 1e-6;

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
