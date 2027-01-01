//! Images of a part in, its points in the wrist camera out.

use nalgebra::{Isometry3, Point3};
use vg_control::face_normal_cam;
use vg_core::{
    AssumedCalibration, CalibrationBridge, ObservationStatus, OverlayPoint2D, OverlaySnapshot2D,
    PointSetObservation, StereoRigCalibration,
};
use vg_perception::{
    PartModel, PartPoseConfig, PerceptionError, StereoPartPoseConfig, measure_part_pose,
    measure_stereo_part_pose,
};
use vision_metrology::Image;

use super::update::PoseReachUpdate;
use crate::error::{Result, RuntimeError};
use crate::frame::{WristImages, check_images, check_stamp};
use crate::settings::check_part_search;

/// Accepted difference of the apparent size of the part with a wrist pair, as a fraction. The pair
/// measures the height of the part, so a part that lies higher and looks larger is not refused for it.
const WRIST_PAIR_SCALE: f64 = 0.35;
/// The same for a fixed pair, which sees the part from further away.
const FIXED_PAIR_SCALE: f64 = 0.40;
/// Largest distance at which a fixed pair looks for the part (m). Such a pair hangs above the cell, out
/// of reach of the arm.
const FIXED_PAIR_Z_MAX_M: f64 = 1.80;

/// The images that show the part.
#[derive(Clone, Copy, Debug)]
pub enum PartImages<'a> {
    /// From the wrist. One camera takes the part to lie on the plane of the work of the calibration, a
    /// pair measures where it lies.
    Wrist(WristImages<'a>),
    /// From the fixed stereo pair, taken at the same time. They measure where the part lies, and the
    /// points are given as the wrist camera would see them, also if they are outside its image.
    FixedPair {
        /// Image of the left eye.
        left: &'a Image<u8>,
        /// Image of the right eye.
        right: &'a Image<u8>,
    },
}

/// One exposure: when, where the wrist camera was, and what was seen.
#[derive(Clone, Copy, Debug)]
pub struct PoseReachFrame<'a> {
    /// Middle of the exposure on the clock of the robot states (s).
    pub capture_time_s: f64,
    /// Pose of the wrist camera in the world at that time, from
    /// [`PoseReachGuide::camera_pose_at`](crate::PoseReachGuide::camera_pose_at). It is needed for every
    /// kind of image, because the guide moves this camera.
    pub world_se3_camera: Isometry3<f64>,
    /// What the cameras saw.
    pub images: PartImages<'a>,
}

/// Finds a flat part of known outline in an image. Every image is measured on its own, so a perceiver
/// remembers nothing and can look for the part with each pair in turn: if the wrist pair of an exposure
/// gives no measurement, ask with the fixed pair, and hand over that update.
///
/// It can run on another thread than the guide.
#[derive(Clone, Debug)]
pub struct PoseReachPerceiver {
    assumed: AssumedCalibration,
    part: PartModel,
    cfg: PartPoseConfig,
}

impl PoseReachPerceiver {
    /// A perceiver that looks for `part`. The points of the part that it measures are
    /// [`PartModel::feature_points_m`].
    ///
    /// # Errors
    /// [`RuntimeError::MissingRole`] without a wrist camera, whose view the guide works with.
    /// [`RuntimeError::InvalidSetting`] for a limit of `cfg` that is not a number or outside its range.
    pub fn new(assumed: AssumedCalibration, part: PartModel, cfg: PartPoseConfig) -> Result<Self> {
        assumed.wrist_camera()?;
        check_part_search(&cfg)?;
        Ok(Self { assumed, part, cfg })
    }

    /// Measure the part in `frame`. An image that does not show it gives an update with the status
    /// `Lost` or `OutOfView` and the reason, not an error.
    ///
    /// # Errors
    /// [`RuntimeError::MissingRole`] without the pair that took the images, and without the plane of the
    /// work for a single image. [`RuntimeError::Frame`] for images of a wrong size, and for a time or a
    /// pose that is not finite. [`RuntimeError::Perception`] if the measurement cannot run with the
    /// calibration or the settings, whatever the image shows.
    pub fn perceive(&self, frame: &PoseReachFrame<'_>) -> Result<PoseReachUpdate> {
        check_stamp(frame.capture_time_s)?;
        let assumed = &self.assumed;
        let camera = &frame.world_se3_camera;
        let measured = match frame.images {
            PartImages::Wrist(WristImages::One(image)) => {
                assumed.world_se3_table()?;
                check_images(&[(image, assumed.wrist_camera()?)], &[camera])?;
                self.measure_one(frame, image)
            }
            PartImages::Wrist(WristImages::Pair {
                left,
                right,
                world_se3_eyes,
            }) => {
                let rig = assumed.wrist_stereo()?;
                let [world_se3_left, world_se3_right] = &world_se3_eyes;
                check_images(
                    &[(left, &rig.left), (right, &rig.right)],
                    &[camera, world_se3_left, world_se3_right],
                )?;
                let cfg = self.stereo_config(WRIST_PAIR_SCALE);
                self.measure_pair(frame, [left, right], rig, world_se3_left, &cfg)
            }
            PartImages::FixedPair { left, right } => {
                let rig = assumed.external_stereo()?;
                check_images(&[(left, &rig.left), (right, &rig.right)], &[camera])?;
                let cfg = StereoPartPoseConfig {
                    z_max_m: FIXED_PAIR_Z_MAX_M,
                    ..self.stereo_config(FIXED_PAIR_SCALE)
                };
                let world_se3_left = &rig.left.parent_se3_camera;
                self.measure_pair(frame, [left, right], rig, world_se3_left, &cfg)
            }
        };
        match measured {
            Err(RuntimeError::Perception(why)) if !why.is_wrong_setup() => {
                let status = match why {
                    PerceptionError::OutOfView(_) => ObservationStatus::OutOfView,
                    _ => ObservationStatus::Lost,
                };
                let (t_s, why) = (frame.capture_time_s, why.to_string());
                Ok(PoseReachUpdate::not_measured(t_s, *camera, status, why))
            }
            measured => measured,
        }
    }

    fn stereo_config(&self, max_scale_deviation: f64) -> StereoPartPoseConfig {
        StereoPartPoseConfig {
            part_pose: PartPoseConfig {
                max_scale_deviation,
                ..self.cfg
            },
            pixel_sigma_px: self.assumed.inner().uncertainty.pixel_noise_floor_px,
            ..StereoPartPoseConfig::default()
        }
    }

    /// How good a measurement is, from 0 to 1: the share of the outline that was found, less the
    /// distance between it and the model against the largest one that is accepted.
    fn quality(&self, support: f64, residual_rms_mm: f64) -> f64 {
        (support * (1.0 - residual_rms_mm / self.cfg.max_residual_rms_mm)).clamp(0.0, 1.0)
    }

    fn measure_one(
        &self,
        frame: &PoseReachFrame<'_>,
        image: &Image<u8>,
    ) -> Result<PoseReachUpdate> {
        let camera = frame.world_se3_camera;
        let m = measure_part_pose(image, &self.part, &self.assumed, &camera, &self.cfg)?;
        let quality = self.quality(m.support, m.residual_rms_mm);
        let mut update = PoseReachUpdate::measured(
            frame.capture_time_s,
            camera,
            self.part.feature_points_m.clone(),
            m.feature_pixels,
        );
        update.observation.quality = quality;
        update.overlay = Some(m.overlay);
        Ok(update)
    }

    fn measure_pair(
        &self,
        frame: &PoseReachFrame<'_>,
        [left, right]: [&Image<u8>; 2],
        rig: &StereoRigCalibration,
        world_se3_left: &Isometry3<f64>,
        cfg: &StereoPartPoseConfig,
    ) -> Result<PoseReachUpdate> {
        let m = measure_stereo_part_pose(left, right, &self.part, rig, world_se3_left, cfg)?;
        let (t_s, camera) = (frame.capture_time_s, frame.world_se3_camera);
        let mut update = match self.seen_from_wrist(&camera, &m.world_se3_part)? {
            Some(seen) => {
                let quality = self.quality(m.support_left.min(m.support_right), m.residual_rms_mm);
                let overlay = self.point_overlay(&seen.observed_pixels)?;
                let status = (ObservationStatus::Valid, quality);
                PoseReachUpdate {
                    overlay: Some(overlay),
                    ..PoseReachUpdate::of(t_s, camera, status, Some(seen))
                }
            }
            None => {
                let why = "the part is behind the wrist camera".to_owned();
                PoseReachUpdate::not_measured(t_s, camera, ObservationStatus::OutOfView, why)
            }
        };
        update.stereo = Some(m.diagnostics);
        Ok(update)
    }

    /// The points of the part at `world_se3_part` as the wrist camera at `world_se3_camera` has them:
    /// pixels, distances (m) and the normal of the face. `None` if one does not project.
    fn seen_from_wrist(
        &self,
        world_se3_camera: &Isometry3<f64>,
        world_se3_part: &Isometry3<f64>,
    ) -> Result<Option<PointSetObservation>> {
        let lens = CalibrationBridge::to_calib_camera(&self.assumed.wrist_camera()?.params)
            .map_err(PerceptionError::from)?;
        let cam_se3_part = world_se3_camera.inverse() * world_se3_part;
        let points_m = &self.part.feature_points_m;
        let mut pixels = Vec::with_capacity(points_m.len());
        let mut depths_m = Vec::with_capacity(points_m.len());
        for &[x, y, z] in points_m {
            let p = cam_se3_part * Point3::new(x, y, z);
            let Some(px) = (p.z > 1e-3).then(|| lens.project_point(&p)).flatten() else {
                return Ok(None);
            };
            pixels.push([px.x, px.y]);
            depths_m.push(p.z);
        }
        Ok(Some(PointSetObservation {
            object_points_m: points_m.clone(),
            observed_pixels: pixels,
            goal_pixels: Vec::new(),
            feature_depths_m: Some(depths_m),
            surface_normal_cam: Some(face_normal_cam(&cam_se3_part, points_m)),
        }))
    }

    fn point_overlay(&self, pixels: &[[f64; 2]]) -> Result<OverlaySnapshot2D> {
        let [width, height] = self.assumed.wrist_camera()?.resolution;
        let point = |p: &[f64; 2]| OverlayPoint2D {
            u: p[0] as f32,
            v: p[1] as f32,
            valid: true,
        };
        Ok(OverlaySnapshot2D {
            width,
            height,
            polylines: Vec::new(),
            points: pixels.iter().map(point).collect(),
        })
    }
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{
        CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
    };
    use nalgebra::{Translation3, UnitQuaternion, Vector3};
    use vg_core::{CalibrationSet, CalibrationUncertainty, CameraCalibration};

    use super::*;

    /// A face 0.1 m beside the optical axis at 0.4 m depth whose normal points a little away from the
    /// image plane (n.z = 0.1). The camera sees its front, so the normal is that of the part.
    #[test]
    fn the_normal_of_a_face_seen_at_a_flat_angle_points_to_the_camera() {
        let intrinsics = FxFyCxCy {
            fx: 520.0,
            fy: 520.0,
            cx: 160.0,
            cy: 120.0,
        };
        let camera = CameraCalibration {
            params: CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                intrinsics,
            ),
            resolution: [320, 240],
            parent_se3_camera: Isometry3::identity(),
        };
        let set = CalibrationSet::new("test", CalibrationUncertainty::default())
            .with_wrist_camera(camera);
        let part = PartModel {
            outline_mm: Vec::new(),
            feature_points_m: vec![[-0.02, -0.02, 0.0], [0.02, -0.02, 0.0], [0.0, 0.02, 0.0]],
        };
        let cfg = PartPoseConfig::default();
        let perceiver = PoseReachPerceiver::new(AssumedCalibration::new(set), part, cfg).unwrap();
        let pose = Isometry3::from_parts(
            Translation3::new(0.1, 0.0, 0.4),
            UnitQuaternion::from_axis_angle(&Vector3::y_axis(), -0.1_f64.acos()),
        );
        let seen = perceiver.seen_from_wrist(&Isometry3::identity(), &pose);
        let normal = Vector3::from(seen.unwrap().unwrap().surface_normal_cam.unwrap());
        let agreement = normal.dot(&(pose.rotation * Vector3::z()));
        assert!((agreement - 1.0).abs() < 1e-9, "{agreement}");
    }
}
