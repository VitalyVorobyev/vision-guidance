//! Static-target pose filter with delay compensation for the pose-reach task.
//!
//! The part is assumed stationary on the table. Each usable observation yields a planar
//! part pose in the assumed world frame (associated with the camera pose at exposure time).
//! The filter low-pass filters that pose and, at every control tick, re-projects the part's
//! model points into the **current** assumed camera. A guidance law fed with the output
//! therefore sees features predicted to the present instead of features as old as the
//! measurement latency, at the control rate instead of the camera rate, and keeps a
//! prediction through frame drops shorter than the safety staleness limit.
//!
//! What this is not: it has no motion model for the part (a moving part is tracked only
//! through the low-pass lag), and its prediction relies on the assumed hand-eye transform
//! and robot kinematics for the camera motion since exposure.

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::wrap_angle_rad;
use vg_core::{
    AssumedCalibration, CalibrationBridge, ObservationEnvelope, ObservationStatus,
    PointSetObservation,
};

use crate::error::Result;
use crate::pbvs::estimate_world_se3_object;
use crate::safety::{TimeGuard, not_the_wrist_camera};

/// Unit normal of the face of a part (its local `+Z`) in the camera frame, on the side that the
/// camera sees: against the ray to the face. The sign of its `z` does not tell the side, because
/// beside the optical axis the camera also sees faces whose normal points away from the image plane.
/// The ray goes to the centre of `object_points_m`, points of the face in the frame of the part (m);
/// without points it goes to the origin of the part.
#[must_use]
pub fn face_normal_cam(cam_se3_part: &Isometry3<f64>, object_points_m: &[[f64; 3]]) -> [f64; 3] {
    let sum: Vector3<f64> = object_points_m.iter().map(|p| Vector3::from(*p)).sum();
    let center = Point3::from(sum / object_points_m.len().max(1) as f64);
    let normal = (cam_se3_part.rotation * Vector3::z()).normalize();
    let ray = (cam_se3_part * center).coords;
    if normal.dot(&ray) > 0.0 {
        (-normal).into()
    } else {
        normal.into()
    }
}

/// Tuning parameters for [`TargetPoseFilter`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct TargetFilterConfig {
    /// Weight of a new measurement, from 0.001 to 1 (1 = no smoothing).
    pub alpha: f64,
    /// Position jump (mm) beyond which the filter re-initialises on the new measurement.
    pub reset_pos_mm: f64,
    /// Yaw jump (deg) beyond which the filter re-initialises on the new measurement.
    pub reset_yaw_deg: f64,
}

impl Default for TargetFilterConfig {
    fn default() -> Self {
        Self {
            alpha: 0.5,
            reset_pos_mm: 8.0,
            reset_yaw_deg: 6.0,
        }
    }
}

/// First-order filter of the planar part pose in the assumed table frame, with feature
/// prediction into the current camera (see the module documentation).
#[derive(Clone, Debug)]
pub struct TargetPoseFilter {
    cfg: TargetFilterConfig,
    /// Filtered `[x_m, y_m, yaw_rad]` of the part in the assumed table frame (planar mono fallback).
    state: Option<[f64; 3]>,
    /// Filtered full 6-DOF `world_se3_part` pose (populated when stereo depths are present).
    state_se3: Option<Isometry3<f64>>,
    last_seq: Option<u64>,
    /// Envelope of the last usable measurement (metadata template for predictions).
    last_usable: Option<ObservationEnvelope<PointSetObservation>>,
    time: TimeGuard,
}

impl TargetPoseFilter {
    /// Create an empty filter.
    #[must_use]
    pub const fn new(cfg: TargetFilterConfig) -> Self {
        Self {
            cfg,
            state: None,
            state_se3: None,
            last_seq: None,
            last_usable: None,
            time: TimeGuard::new(),
        }
    }

    /// Whether the output of the last [`Self::step`] comes from an older measurement than `newest`,
    /// the newest observation, because that one was missing or not usable.
    #[must_use]
    pub fn is_predicting(&self, newest: Option<&ObservationEnvelope<PointSetObservation>>) -> bool {
        newest.map(|env| env.seq) != self.last_usable.as_ref().map(|env| env.seq)
    }

    /// Filtered part pose in the assumed world frame, if initialised.
    ///
    /// # Errors
    /// [`crate::ControlError::MissingRole`] without a table, for a pose measured on the table.
    pub fn world_se3_part(&self, assumed: &AssumedCalibration) -> Result<Option<Isometry3<f64>>> {
        if self.state_se3.is_some() {
            return Ok(self.state_se3);
        }
        let Some([x, y, yaw]) = self.state else {
            return Ok(None);
        };
        let table_se3_part = Isometry3::from_parts(
            Translation3::new(x, y, 0.0),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw),
        );
        Ok(Some(assumed.world_se3_table()? * table_se3_part))
    }

    /// Incorporate `latest_obs` (when it is a new usable measurement of the wrist camera, whose
    /// calibration the filter reads pixels with) and return the
    /// observation predicted for the current assumed camera pose.
    ///
    /// A frame stamped further ahead of the control time `t_sim` than
    /// [`crate::MAX_CAPTURE_LEAD_S`] is skipped for good. When `t_sim` goes back or is not finite
    /// the filter starts again.
    ///
    /// The returned envelope keeps the sequence number, capture time, status and quality of
    /// the last usable measurement — so staleness and prolonged loss remain visible to the
    /// law's safety monitor — but its pixels and `assumed_world_se3_camera_at_capture` refer
    /// to `assumed_world_se3_cam_now`. Returns `None` before the first usable measurement or
    /// when a model point does not project into the current view.
    ///
    /// # Errors
    /// [`crate::ControlError::MissingRole`] without a wrist camera, or without a table for an
    /// observation that has no depths.
    pub fn step(
        &mut self,
        t_sim: f64,
        latest_obs: Option<&ObservationEnvelope<PointSetObservation>>,
        assumed: &AssumedCalibration,
        assumed_world_se3_cam_now: &Isometry3<f64>,
    ) -> Result<Option<ObservationEnvelope<PointSetObservation>>> {
        let wrist = assumed.wrist_camera()?;
        if self.time.advance(t_sim).is_some() {
            *self = Self {
                time: self.time.clone(),
                ..Self::new(self.cfg)
            };
            self.time.restart();
            if !t_sim.is_finite() {
                return Ok(None);
            }
            self.time.advance(t_sim);
        }
        if let Some(env) = latest_obs
            && env.status.is_usable()
            && not_the_wrist_camera(env).is_none()
            && let Some(obs) = env.payload.as_ref()
            && self.last_seq != Some(env.seq)
            && self.time.refusal(t_sim, env).is_none()
        {
            if obs.feature_depths_m.is_none() {
                // Before the frame counts as used, so that the error stays until it is solved.
                assumed.world_se3_table()?;
            }
            self.last_seq = Some(env.seq);
            if let Some(world_se3_part) = estimate_world_se3_object(env, obs, assumed)? {
                if obs.feature_depths_m.is_some() {
                    let a = self.cfg.alpha.clamp(1e-3, 1.0);
                    let next_se3 = match self.state_se3 {
                        Some(s) => {
                            let d_pos_mm =
                                (world_se3_part.translation.vector - s.translation.vector).norm()
                                    * 1e3;
                            let d_rot_deg = (s.rotation.inverse() * world_se3_part.rotation)
                                .angle()
                                .to_degrees();
                            if d_pos_mm > self.cfg.reset_pos_mm
                                || d_rot_deg > self.cfg.reset_yaw_deg
                            {
                                world_se3_part
                            } else {
                                let t = s.translation.vector
                                    + (world_se3_part.translation.vector - s.translation.vector)
                                        * a;
                                let r = s.rotation.slerp(&world_se3_part.rotation, a);
                                Isometry3::from_parts(Translation3::from(t), r)
                            }
                        }
                        None => world_se3_part,
                    };
                    self.state_se3 = Some(next_se3);
                    self.state = None;
                } else {
                    let table_se3_part = assumed.world_se3_table()?.inverse() * world_se3_part;
                    let x_axis = table_se3_part.rotation * Vector3::x();
                    let z = [
                        table_se3_part.translation.vector.x,
                        table_se3_part.translation.vector.y,
                        x_axis.y.atan2(x_axis.x),
                    ];
                    self.state = Some(match self.state {
                        Some(s) => {
                            let d_pos_mm = (z[0] - s[0]).hypot(z[1] - s[1]) * 1e3;
                            let d_yaw = wrap_angle_rad(z[2] - s[2]);
                            if d_pos_mm > self.cfg.reset_pos_mm
                                || d_yaw.abs().to_degrees() > self.cfg.reset_yaw_deg
                            {
                                z
                            } else {
                                let a = self.cfg.alpha.clamp(1e-3, 1.0);
                                [
                                    s[0] + a * (z[0] - s[0]),
                                    s[1] + a * (z[1] - s[1]),
                                    wrap_angle_rad(s[2] + a * d_yaw),
                                ]
                            }
                        }
                        None => z,
                    });
                    self.state_se3 = None;
                }
                self.last_usable = Some(env.clone());
            }
        }

        let (Some(template), Some(world_se3_part)) =
            (self.last_usable.as_ref(), self.world_se3_part(assumed)?)
        else {
            return Ok(None);
        };
        let Some(payload) = template.payload.as_ref() else {
            return Ok(None);
        };

        let cam = CalibrationBridge::to_calib_camera(&wrist.params)?;
        let cam_se3_part = assumed_world_se3_cam_now.inverse() * world_se3_part;
        let is_se3 = self.state_se3.is_some();
        let mut pixels = Vec::with_capacity(payload.object_points_m.len());
        let mut depths = Vec::with_capacity(if is_se3 {
            payload.object_points_m.len()
        } else {
            0
        });
        for &[x, y, z] in &payload.object_points_m {
            let p = cam_se3_part * Point3::new(x, y, z);
            if p.z <= 1e-3 {
                return Ok(None);
            }
            let Some(px) = cam.project_point(&p) else {
                return Ok(None);
            };
            pixels.push([px.x, px.y]);
            if is_se3 {
                depths.push(p.z);
            }
        }
        let surface_normal_cam =
            is_se3.then(|| face_normal_cam(&cam_se3_part, &payload.object_points_m));

        Ok(Some(ObservationEnvelope {
            seq: template.seq,
            camera_id: template.camera_id.clone(),
            capture_time_s: template.capture_time_s,
            arrival_time_s: template.arrival_time_s,
            frame_id: template.frame_id.clone(),
            assumed_world_se3_camera_at_capture: *assumed_world_se3_cam_now,
            quality: template.quality,
            status: if template.status == ObservationStatus::Valid {
                ObservationStatus::Valid
            } else {
                ObservationStatus::Delayed
            },
            timings: template.timings,
            payload: Some(PointSetObservation {
                object_points_m: payload.object_points_m.clone(),
                observed_pixels: pixels,
                goal_pixels: payload.goal_pixels.clone(),
                feature_depths_m: if is_se3 { Some(depths) } else { None },
                surface_normal_cam,
            }),
        }))
    }
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{
        CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
    };
    use nalgebra::Rotation3;
    use vg_core::{CalibrationSet, CalibrationUncertainty, CameraCalibration, CameraId};

    use super::*;

    fn assumed() -> AssumedCalibration {
        let cam_cal = CameraCalibration {
            params: CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                FxFyCxCy {
                    fx: 520.0,
                    fy: 520.0,
                    cx: 160.0,
                    cy: 120.0,
                },
            ),
            resolution: [320, 240],
            parent_se3_camera: Isometry3::identity(),
        };
        AssumedCalibration::new(
            CalibrationSet::new("test", CalibrationUncertainty::default())
                .with_wrist_camera(cam_cal)
                .with_table(Isometry3::identity()),
        )
    }

    /// What a stereo pair on the wrist measures of the four corners of `world_se3_part` from
    /// `cam_cap`: pixels and depths (m), no normal.
    fn seen(
        assumed: &AssumedCalibration,
        cam_cap: &Isometry3<f64>,
        world_se3_part: &Isometry3<f64>,
    ) -> ObservationEnvelope<PointSetObservation> {
        let cam_model =
            CalibrationBridge::to_calib_camera(&assumed.wrist_camera().unwrap().params).unwrap();
        let obj_pts = vec![
            [-0.04, -0.03, 0.0],
            [0.04, -0.03, 0.0],
            [0.04, 0.03, 0.0],
            [-0.04, 0.03, 0.0],
        ];
        let cam_se3_part = cam_cap.inverse() * world_se3_part;
        let mut pixels = Vec::new();
        let mut depths = Vec::new();
        for &[x, y, z] in &obj_pts {
            let p = cam_se3_part * Point3::new(x, y, z);
            let px = cam_model.project_point(&p).unwrap();
            pixels.push([px.x, px.y]);
            depths.push(p.z);
        }
        ObservationEnvelope {
            seq: 1,
            camera_id: CameraId::EyeInHand,
            capture_time_s: 0.0,
            arrival_time_s: 0.0,
            frame_id: "eih_left".to_owned(),
            assumed_world_se3_camera_at_capture: *cam_cap,
            quality: 1.0,
            status: ObservationStatus::Valid,
            timings: vg_core::ObservationTimings::default(),
            payload: Some(PointSetObservation {
                object_points_m: obj_pts,
                observed_pixels: pixels.clone(),
                goal_pixels: pixels,
                feature_depths_m: Some(depths),
                surface_normal_cam: None,
            }),
        }
    }

    #[test]
    fn target_pose_filter_preserves_6dof_elevation_and_tilt_with_stereo_depths() {
        let assumed = assumed();
        let cam_cap = Isometry3::from_parts(
            Translation3::new(0.0, 0.0, 0.45),
            Rotation3::from_euler_angles(std::f64::consts::PI, 0.0, 0.0).into(),
        );
        let true_part = Isometry3::from_parts(
            Translation3::new(0.02, -0.01, 0.06),
            Rotation3::from_euler_angles(7.0_f64.to_radians(), -5.0_f64.to_radians(), 0.25).into(),
        );
        let env = seen(&assumed, &cam_cap, &true_part);
        let mut filter = TargetPoseFilter::new(TargetFilterConfig::default());
        let cam_now = Isometry3::from_parts(Translation3::new(0.01, 0.0, 0.42), cam_cap.rotation);
        let pred = filter
            .step(0.0, Some(&env), &assumed, &cam_now)
            .unwrap()
            .unwrap();
        let recovered = filter.world_se3_part(&assumed).unwrap().unwrap();
        assert!((recovered.translation.vector.z - 0.06).abs() < 1e-4);
        assert!((recovered.translation.vector - true_part.translation.vector).norm() < 1e-4);
        assert!((recovered.rotation.inverse() * true_part.rotation).angle() < 1e-4);
        let pred_payload = pred.payload.unwrap();
        assert!(pred_payload.feature_depths_m.is_some());
        let n = pred_payload.surface_normal_cam.unwrap();
        assert!(n[2] < -0.95);
    }

    /// A face 0.1 m beside the optical axis at 0.4 m depth, seen almost along the face. Its normal
    /// points a little away from the image plane (n.z > 0), and the camera still sees its front, up
    /// to n.z = 0.24. So the filtered observation has to give the pose of the part again.
    #[test]
    fn a_face_seen_at_a_flat_angle_beside_the_axis_keeps_its_pose() {
        let assumed = assumed();
        for n_z in [0.017_f64, 0.1, 0.17] {
            // The camera is the world frame. The normal is (-sqrt(1 - n_z^2), 0, n_z).
            let part = Isometry3::from_parts(
                Translation3::new(0.1, 0.0, 0.4),
                UnitQuaternion::from_axis_angle(&Vector3::y_axis(), -n_z.acos()),
            );
            let cam = Isometry3::identity();
            let normal = part.rotation * Vector3::z();
            assert!((normal.z - n_z).abs() < 1e-12 && normal.dot(&part.translation.vector) < 0.0);
            let mut filter = TargetPoseFilter::new(TargetFilterConfig::default());
            let env = seen(&assumed, &cam, &part);
            let out = filter
                .step(0.0, Some(&env), &assumed, &cam)
                .unwrap()
                .unwrap();
            let pose =
                estimate_world_se3_object(&out, out.payload.as_ref().unwrap(), &assumed).unwrap();
            let miss = pose.map(|pose| (pose.inverse() * part).translation.vector.norm());
            assert!(miss.is_some_and(|m| m < 1e-6), "n.z = {n_z}: {miss:?} m");
        }
    }

    /// One number of a frame that is not finite, with and without depths. The frame gives no pose, and
    /// the good frames before and after it do.
    #[test]
    fn a_frame_with_a_number_that_is_not_finite_leaves_the_filter_alone() {
        type Spoil = fn(&mut ObservationEnvelope<PointSetObservation>, f64);
        let spoils: [(&str, Spoil); 4] = [
            ("pixel", |env, x| {
                env.payload.as_mut().unwrap().observed_pixels[1][0] = x;
            }),
            ("point of the part", |env, x| {
                env.payload.as_mut().unwrap().object_points_m[1][0] = x;
            }),
            ("camera position", |env, x| {
                let pose = &mut env.assumed_world_se3_camera_at_capture;
                pose.translation.vector.x = x;
            }),
            ("camera rotation", |env, x| {
                let pose = &mut env.assumed_world_se3_camera_at_capture;
                pose.rotation =
                    UnitQuaternion::new_unchecked(nalgebra::Quaternion::new(x, 1.0, 0.0, 0.0));
            }),
        ];
        let assumed = assumed();
        let cam = Isometry3::from_parts(
            Translation3::new(0.0, 0.0, 0.45),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        );
        let good = seen(&assumed, &cam, &Isometry3::translation(0.02, -0.01, 0.0));
        for with_depths in [true, false] {
            for (what, spoil) in spoils {
                for x in [f64::NAN, f64::INFINITY] {
                    for bad_seq in [0, 1] {
                        let mut filter = TargetPoseFilter::new(TargetFilterConfig::default());
                        for seq in 0..4_u64 {
                            let t = seq as f64 * 0.05;
                            let mut env = ObservationEnvelope {
                                seq,
                                capture_time_s: t,
                                ..good.clone()
                            };
                            if !with_depths {
                                env.payload.as_mut().unwrap().feature_depths_m = None;
                            }
                            if seq == bad_seq {
                                spoil(&mut env, x);
                            }
                            let out = filter.step(t, Some(&env), &assumed, &cam).unwrap();
                            let what = format!(
                                "{what} {x}, depths {with_depths}, frame {seq} of {bad_seq}"
                            );
                            let Some(pose) = filter.world_se3_part(&assumed).unwrap() else {
                                assert!(seq == 0 && bad_seq == 0 && out.is_none(), "{what}");
                                continue;
                            };
                            let miss =
                                (pose.translation.vector - Vector3::new(0.02, -0.01, 0.0)).norm();
                            assert!(miss < 1e-5, "{what}: {miss} m");
                            assert_eq!(filter.is_predicting(Some(&env)), seq == bad_seq, "{what}");
                        }
                    }
                }
            }
        }
    }
}
