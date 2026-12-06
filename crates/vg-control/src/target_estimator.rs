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

/// Tuning parameters for [`TargetPoseFilter`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct TargetFilterConfig {
    /// Blend weight of a new measurement in `(0, 1]` (1 = no smoothing).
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
    /// Filtered `[x_m, y_m, yaw_rad]` of the part in the assumed table frame.
    state: Option<[f64; 3]>,
    last_seq: Option<u64>,
    /// Envelope of the last usable measurement (metadata template for predictions).
    last_usable: Option<ObservationEnvelope<PointSetObservation>>,
}

impl TargetPoseFilter {
    /// Create an empty filter.
    #[must_use]
    pub const fn new(cfg: TargetFilterConfig) -> Self {
        Self {
            cfg,
            state: None,
            last_seq: None,
            last_usable: None,
        }
    }

    /// Filtered part pose in the assumed world frame, if initialised.
    #[must_use]
    pub fn world_se3_part(&self, assumed: &AssumedCalibration) -> Option<Isometry3<f64>> {
        self.state.map(|[x, y, yaw]| {
            assumed.inner().world_se3_table
                * Isometry3::from_parts(
                    Translation3::new(x, y, 0.0),
                    UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw),
                )
        })
    }

    /// Incorporate `latest_obs` (when it is a new usable measurement) and return the
    /// observation predicted for the current assumed camera pose.
    ///
    /// The returned envelope keeps the sequence number, capture time, status and quality of
    /// the last usable measurement — so staleness and prolonged loss remain visible to the
    /// law's safety monitor — but its pixels and `assumed_world_se3_camera_at_capture` refer
    /// to `assumed_world_se3_cam_now`. Returns `None` before the first usable measurement or
    /// when a model point does not project into the current view.
    pub fn step(
        &mut self,
        latest_obs: Option<&ObservationEnvelope<PointSetObservation>>,
        assumed: &AssumedCalibration,
        assumed_world_se3_cam_now: &Isometry3<f64>,
    ) -> Result<Option<ObservationEnvelope<PointSetObservation>>> {
        if let Some(env) = latest_obs
            && env.status.is_usable()
            && let Some(obs) = env.payload.as_ref()
            && self.last_seq != Some(env.seq)
        {
            self.last_seq = Some(env.seq);
            if let Some(world_se3_part) = estimate_world_se3_object(env, obs, assumed)? {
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
        let mut pixels = Vec::with_capacity(payload.object_points_m.len());
        for &[x, y, z] in &payload.object_points_m {
            let p = cam_se3_part * Point3::new(x, y, z);
            if p.z <= 1e-3 {
                return Ok(None);
            }
            let Some(px) = cam.project_point(&p) else {
                return Ok(None);
            };
            pixels.push([px.x, px.y]);
        }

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
                feature_depths_m: payload.feature_depths_m.clone(),
                surface_normal_cam: payload.surface_normal_cam,
            }),
        }))
    }
}
