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
    #[must_use]
    pub fn world_se3_part(&self, assumed: &AssumedCalibration) -> Option<Isometry3<f64>> {
        self.state_se3.or_else(|| {
            self.state.map(|[x, y, yaw]| {
                assumed.inner().world_se3_table
                    * Isometry3::from_parts(
                        Translation3::new(x, y, 0.0),
                        UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw),
                    )
            })
        })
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
    pub fn step(
        &mut self,
        t_sim: f64,
        latest_obs: Option<&ObservationEnvelope<PointSetObservation>>,
        assumed: &AssumedCalibration,
        assumed_world_se3_cam_now: &Isometry3<f64>,
    ) -> Result<Option<ObservationEnvelope<PointSetObservation>>> {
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
                    let table_se3_part = assumed.inner().world_se3_table.inverse() * world_se3_part;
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
            (self.last_usable.as_ref(), self.world_se3_part(assumed))
        else {
            return Ok(None);
        };
        let Some(payload) = template.payload.as_ref() else {
            return Ok(None);
        };

        let cam = CalibrationBridge::to_calib_camera(&assumed.inner().eye_in_hand.params)?;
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
        let surface_normal_cam = if is_se3 {
            let mut n = (cam_se3_part.rotation * Vector3::z()).normalize();
            if n.z > 0.0 {
                n = -n;
            }
            Some([n.x, n.y, n.z])
        } else {
            None
        };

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

    #[test]
    fn target_pose_filter_preserves_6dof_elevation_and_tilt_with_stereo_depths() {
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
        let assumed = AssumedCalibration::new(CalibrationSet {
            eye_in_hand: cam_cal.clone(),
            external: cam_cal,
            stereo_eih: None,
            stereo_ext: None,
            world_se3_table: Isometry3::identity(),
            uncertainty: CalibrationUncertainty::default(),
            calibration_covariance: None,
            robot_uncertainty: None,
            laser_plane: None,
            version: "test".to_owned(),
        });
        let cam_model =
            CalibrationBridge::to_calib_camera(&assumed.inner().eye_in_hand.params).unwrap();
        let cam_cap = Isometry3::from_parts(
            Translation3::new(0.0, 0.0, 0.45),
            Rotation3::from_euler_angles(std::f64::consts::PI, 0.0, 0.0).into(),
        );
        let obj_pts = vec![
            [-0.04, -0.03, 0.0],
            [0.04, -0.03, 0.0],
            [0.04, 0.03, 0.0],
            [-0.04, 0.03, 0.0],
        ];
        let true_part = Isometry3::from_parts(
            Translation3::new(0.02, -0.01, 0.06),
            Rotation3::from_euler_angles(7.0_f64.to_radians(), -5.0_f64.to_radians(), 0.25).into(),
        );
        let cam_se3_part = cam_cap.inverse() * true_part;
        let mut pixels = Vec::new();
        let mut depths = Vec::new();
        for &[x, y, z] in &obj_pts {
            let p = cam_se3_part * Point3::new(x, y, z);
            let px = cam_model.project_point(&p).unwrap();
            pixels.push([px.x, px.y]);
            depths.push(p.z);
        }
        let env = ObservationEnvelope {
            seq: 1,
            camera_id: CameraId::EyeInHand,
            capture_time_s: 0.0,
            arrival_time_s: 0.0,
            frame_id: "eih_left".to_owned(),
            assumed_world_se3_camera_at_capture: cam_cap,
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
        };

        let mut filter = TargetPoseFilter::new(TargetFilterConfig::default());
        let cam_now = Isometry3::from_parts(Translation3::new(0.01, 0.0, 0.42), cam_cap.rotation);
        let pred = filter
            .step(0.0, Some(&env), &assumed, &cam_now)
            .unwrap()
            .unwrap();
        let recovered = filter.world_se3_part(&assumed).unwrap();
        assert!((recovered.translation.vector.z - 0.06).abs() < 1e-4);
        assert!((recovered.translation.vector - true_part.translation.vector).norm() < 1e-4);
        assert!((recovered.rotation.inverse() * true_part.rotation).angle() < 1e-4);
        let pred_payload = pred.payload.unwrap();
        assert!(pred_payload.feature_depths_m.is_some());
        let n = pred_payload.surface_normal_cam.unwrap();
        assert!(n[2] < -0.95);
    }
}
