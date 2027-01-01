//! The path from an image of the fixed camera, before the arm moves.

use nalgebra::{Isometry3, Point3, Vector3};
use vg_core::frames::mm_to_m;
use vg_core::{AssumedCalibration, OverlaySnapshot2D};
use vg_perception::{
    ContourExtractConfig, HybridPriorConfig, PartPoseConfig, PerceptionError, PriorProposal,
    StereoPartPoseConfig, acquire_stereo_contour, extract_contour_from_prior, extract_line_lsd,
    extract_unknown_contour,
};
use vision_metrology::Image;
use vision_metrology::curve::{Curve, OffsetCurve};

use crate::error::Result;

/// Distance between the points of a path along a contour (mm).
const POINT_DISTANCE_MM: f32 = 2.5;
/// Length over which the direction of the path is measured (mm).
const TANGENT_LENGTH_MM: f32 = 6.0;
/// Part of a measured line that the path along it covers: from this fraction of its length, over
/// [`LINE_PATH_SHARE`]. The ends of a measured line are not certain.
const LINE_PATH_START: f64 = 0.12;
/// Length of the path along a straight line, as a share of the measured line.
pub const LINE_PATH_SHARE: f64 = 0.76;
/// Number of steps of the path along a straight line.
const LINE_STEPS: usize = 50;
/// How far the size of a contour seen by a stereo pair may be from the one on the plane of the work, as
/// a share. The part may lie much higher.
const STEREO_MAX_SCALE_DEVIATION: f64 = 0.40;
/// Largest distance of a part from the stereo pair (m).
const STEREO_MAX_DISTANCE_M: f64 = 1.80;

/// A contour that was found in an image of the fixed camera or pair.
#[derive(Clone, Debug)]
pub struct FoundContour {
    /// The outline of the part on `world_se3_plane` (mm).
    pub outline_mm: Curve,
    /// The path at the asked distance from the outline (mm).
    pub offset_mm: Curve,
    /// The plane that both lie on: that of the work, or the one that a stereo pair measured.
    pub world_se3_plane: Isometry3<f64>,
    /// The image with what was found, of the left camera for a pair.
    pub overlay: OverlaySnapshot2D,
}

/// Find the outline of the part in `image`, the one of the fixed camera, and the path `offset_mm`
/// beside it (positive: to the left of the travel). `proposal` says roughly where the outline is;
/// without one, the part has to be the largest bright region.
///
/// # Errors
/// [`RuntimeError::MissingRole`](crate::RuntimeError::MissingRole) without a fixed camera or the plane
/// of the work, and [`RuntimeError::Perception`](crate::RuntimeError::Perception) if no contour is
/// found.
pub fn find_contour(
    image: &Image<u8>,
    assumed: &AssumedCalibration,
    proposal: Option<&PriorProposal>,
    offset_mm: f32,
) -> Result<FoundContour> {
    let world_se3_camera = assumed.external_camera()?.parent_se3_camera;
    let world_se3_plane = *assumed.world_se3_table()?;
    let (outline_mm, offset_mm, overlay) = if let Some(proposal) = proposal {
        let found = extract_contour_from_prior(
            image,
            assumed,
            &world_se3_camera,
            proposal,
            offset_mm,
            &HybridPriorConfig::default(),
        )?;
        (found.refined_table_mm, found.offset_table_mm, found.overlay)
    } else {
        let found = extract_unknown_contour(
            image,
            assumed,
            &world_se3_camera,
            None,
            offset_mm,
            &ContourExtractConfig::default(),
        )?;
        (found.refined_table_mm, found.offset_table_mm, found.overlay)
    };
    Ok(FoundContour {
        outline_mm,
        offset_mm: as_curve(&offset_mm)?,
        world_se3_plane,
        overlay,
    })
}

/// As [`find_contour`] without a proposal, in the images of the fixed stereo pair, which also measures
/// the plane of the outline.
///
/// # Errors
/// As [`find_contour`], for the stereo pair.
pub fn find_contour_in_pair(
    left: &Image<u8>,
    right: &Image<u8>,
    assumed: &AssumedCalibration,
    offset_mm: f32,
) -> Result<FoundContour> {
    let rig = assumed.external_stereo()?;
    let cfg = StereoPartPoseConfig {
        part_pose: PartPoseConfig {
            max_scale_deviation: STEREO_MAX_SCALE_DEVIATION,
            ..PartPoseConfig::default()
        },
        z_max_m: STEREO_MAX_DISTANCE_M,
        pixel_sigma_px: assumed.inner().uncertainty.pixel_noise_floor_px,
        ..StereoPartPoseConfig::default()
    };
    let world_se3_left = &rig.left.parent_se3_camera;
    let found = acquire_stereo_contour(left, right, rig, world_se3_left, offset_mm, &cfg)?;
    Ok(FoundContour {
        outline_mm: found.prior_plane_mm,
        offset_mm: found.offset_plane_mm,
        world_se3_plane: found.world_se3_plane,
        overlay: found.overlay_left,
    })
}

fn as_curve(offset: &OffsetCurve) -> std::result::Result<Curve, PerceptionError> {
    Ok(if offset.closed {
        Curve::closed(offset.points.clone())?
    } else {
        Curve::open(offset.points.clone())?
    })
}

/// The path of the tool or the camera at the start.
#[derive(Clone, Debug)]
#[non_exhaustive]
pub struct PlannedPath {
    /// Points that the guided point passes, at its height above the plane (world, m). Bring it to the
    /// first one before the first command of the guide.
    pub waypoints_world_m: Vec<[f64; 3]>,
    /// Direction of travel at each of them, a unit vector in the XY plane of the world.
    pub tangents_world: Vec<[f64; 2]>,
}

impl PlannedPath {
    /// A path `height_m` above `curve_mm` on `world_se3_plane`: the outline of a [`FoundContour`] or
    /// the curve beside it. Above is the side of the plane that looks up.
    ///
    /// # Errors
    /// [`RuntimeError::Perception`](crate::RuntimeError::Perception) for a curve that is too short.
    pub fn along_contour(
        curve_mm: &Curve,
        world_se3_plane: &Isometry3<f64>,
        height_m: f64,
    ) -> Result<Self> {
        let up = if (world_se3_plane.rotation * Vector3::z()).z >= 0.0 {
            1.0
        } else {
            -1.0
        };
        let points = curve_mm
            .resample(POINT_DISTANCE_MM)
            .map_err(PerceptionError::from)?;
        let frames = points
            .frames(TANGENT_LENGTH_MM)
            .map_err(PerceptionError::from)?;
        let (waypoints_world_m, tangents_world) = points
            .points()
            .iter()
            .zip(&frames.tangents)
            .map(|(p, t)| {
                let [x, y] = [p.x, p.y].map(|mm| mm_to_m(f64::from(mm)));
                let p = world_se3_plane * Point3::new(x, y, up * height_m);
                let t =
                    world_se3_plane.rotation * Vector3::new(f64::from(t.x), f64::from(t.y), 0.0);
                let norm = t.x.hypot(t.y).max(1e-12);
                ([p.x, p.y, p.z], [t.x / norm, t.y / norm])
            })
            .unzip();
        Ok(Self {
            waypoints_world_m,
            tangents_world,
        })
    }

    /// A path `height_m` above the clearest straight line in `image`, the one of the fixed camera. It
    /// stays clear of both ends of the line.
    ///
    /// # Errors
    /// As [`find_contour`].
    pub fn along_line(
        image: &Image<u8>,
        assumed: &AssumedCalibration,
        height_m: f64,
    ) -> Result<Self> {
        let world_se3_plane = *assumed.world_se3_table()?;
        let world_se3_camera = assumed.external_camera()?.parent_se3_camera;
        let line = extract_line_lsd(image, assumed, &world_se3_camera)?;
        let [a, b] = [line.start_world_m, line.end_world_m];
        let (waypoints_world_m, tangents_world) = (0..=LINE_STEPS)
            .map(|i| {
                let u = LINE_PATH_START + LINE_PATH_SHARE * (i as f64 / LINE_STEPS as f64);
                let point = [
                    a[0] + u * (b[0] - a[0]),
                    a[1] + u * (b[1] - a[1]),
                    world_se3_plane.translation.vector.z + height_m,
                ];
                (point, line.tangent_world)
            })
            .unzip();
        Ok(Self {
            waypoints_world_m,
            tangents_world,
        })
    }
}
