//! Delayed/lossy observation queue and tier A analytical observation generators.

use std::collections::VecDeque;

use etendue_core::calibration::CameraModel;
use nalgebra::{Isometry3, Point3};
use vg_core::frames::m_to_mm;
use vg_core::{
    AssumedCalibration, CalibrationBridge, CameraId, DeterministicRng, LocalEdgeObservation,
    ObservationEnvelope, ObservationStatus, ObservationTimings, OverlayPoint2D, OverlayPolyline2D,
    OverlaySnapshot2D, PointSetObservation, TaskCovariance2D, TrueCalibration,
};
use vision_metrology::Point2f;
use vision_metrology::fit::{FitConfig, fit_line};
use vision_metrology::metric::{Plane3, pixel_to_plane};

use crate::disturbance::TimingPerturbations;
use crate::error::Result;

/// Buffered queue simulating exposure-time pose capture, latency, jitter, and dropouts.
#[derive(Clone, Debug)]
pub struct ObservationQueue<T> {
    pending: VecDeque<ObservationEnvelope<T>>,
    seq: u64,
    in_burst_drop: bool,
}

impl<T: Clone> Default for ObservationQueue<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: Clone> ObservationQueue<T> {
    /// Create an empty observation queue.
    #[must_use]
    pub fn new() -> Self {
        Self {
            pending: VecDeque::new(),
            seq: 0,
            in_burst_drop: false,
        }
    }

    /// Enqueue a newly captured observation (or a dropped-frame marker) with
    /// deterministic staged delay + jitter + optional Markov burst dropouts.
    #[allow(clippy::too_many_arguments)]
    pub fn push_capture(
        &mut self,
        camera_id: CameraId,
        capture_time_s: f64,
        assumed_world_se3_camera_at_capture: Isometry3<f64>,
        timing: &TimingPerturbations,
        rng: &mut DeterministicRng,
        mut status: ObservationStatus,
        quality: f64,
        payload: Option<T>,
    ) {
        self.seq += 1;
        let in_dropout_window = timing
            .dropout_windows
            .iter()
            .any(|&(start, end)| capture_time_s >= start && capture_time_s <= end);
        let random_drop = rng.bernoulli(timing.random_dropout_prob);
        let burst_drop = if let Some(burst) = timing.burst_drop {
            if self.in_burst_drop {
                if rng.bernoulli(burst.recover_prob) {
                    self.in_burst_drop = false;
                }
            } else if rng.bernoulli(burst.enter_drop_prob) {
                self.in_burst_drop = true;
            }
            self.in_burst_drop
        } else {
            false
        };

        let effective_payload = if in_dropout_window || random_drop || burst_drop {
            status = ObservationStatus::Lost;
            None
        } else {
            payload
        };

        let (timings, delay) = if let Some(pl) = timing.pipeline_latency {
            let inf_jit = if pl.inference_jitter_s > 0.0 {
                rng.uniform_range(-pl.inference_jitter_s, pl.inference_jitter_s)
            } else {
                0.0
            };
            let t = pl.stages(inf_jit);
            let total = t.total_delay_s();
            (t, total)
        } else {
            let jitter = if timing.jitter_s > 0.0 {
                rng.uniform_range(-timing.jitter_s, timing.jitter_s)
            } else {
                0.0
            };
            let delay = (timing.delay_s + jitter).max(0.0);
            (
                ObservationTimings {
                    transport_s: delay,
                    ..ObservationTimings::default()
                },
                delay,
            )
        };

        if status == ObservationStatus::Valid && delay > 1e-4 {
            status = ObservationStatus::Delayed;
        }

        self.pending.push_back(ObservationEnvelope {
            seq: self.seq,
            camera_id,
            capture_time_s,
            arrival_time_s: capture_time_s + delay,
            frame_id: "world".to_owned(),
            assumed_world_se3_camera_at_capture,
            quality: if effective_payload.is_some() {
                quality
            } else {
                0.0
            },
            status,
            timings,
            payload: effective_payload,
        });
    }

    /// Replace the exposure time stamp of the observation queued last. The stamp is what the
    /// camera's clock reports; arrival keeps following the true exposure time.
    pub fn restamp_latest(&mut self, stamp_s: f64) {
        if let Some(env) = self.pending.back_mut() {
            env.capture_time_s = stamp_s;
        }
    }

    /// Pop the oldest observation if it has arrived by `current_time_s`. They arrive in order: one
    /// that is delayed holds back those behind it.
    pub fn pop_ready(&mut self, current_time_s: f64) -> Option<ObservationEnvelope<T>> {
        self.pending
            .pop_front_if(|front| front.arrival_time_s <= current_time_s + 1e-12)
    }

    /// Pop all observations that have arrived by `current_time_s` and return the last one.
    pub fn poll_ready(&mut self, current_time_s: f64) -> Option<ObservationEnvelope<T>> {
        std::iter::from_fn(|| self.pop_ready(current_time_s)).last()
    }
}

/// Project `object_points_m` (object frame) through `camera_model` using
/// `world_se3_camera` and `world_se3_object`, validating `[margin, W - margin]`.
#[must_use]
pub fn project_target_points_with_calib(
    camera_model: &CameraModel,
    resolution: [u32; 2],
    world_se3_camera: &Isometry3<f64>,
    world_se3_object: &Isometry3<f64>,
    object_points_m: &[[f64; 3]],
    margin_px: f64,
) -> Option<Vec<[f64; 2]>> {
    let cam_se3_obj = world_se3_camera.inverse() * world_se3_object;
    let w = f64::from(resolution[0]);
    let h = f64::from(resolution[1]);
    let mut out = Vec::with_capacity(object_points_m.len());
    for &[x, y, z] in object_points_m {
        let p_cam = cam_se3_obj * Point3::new(x, y, z);
        if p_cam.z <= 0.02 {
            return None;
        }
        let px = camera_model.project_point(&p_cam)?;
        if px.x < margin_px || px.x > w - margin_px || px.y < margin_px || px.y > h - margin_px {
            return None;
        }
        out.push([px.x, px.y]);
    }
    Some(out)
}

/// Tier A analytical 4-point observation for PBVS / IBVS (E0).
///
/// Projects true target points using `TrueCalibration` and adds seeded pixel
/// noise, while stamping `assumed_world_se3_camera_at_capture` in the envelope.
#[allow(clippy::too_many_arguments)]
pub fn observe_point_set_mode_a(
    true_cal: &TrueCalibration,
    true_world_se3_cam: &Isometry3<f64>,
    true_world_se3_object: &Isometry3<f64>,
    object_points_m: &[[f64; 3]],
    goal_pixels: &[[f64; 2]],
    pixel_noise_std_px: f64,
    rng: &mut DeterministicRng,
) -> Result<(ObservationStatus, f64, Option<PointSetObservation>)> {
    let cam_spec = true_cal.inner().wrist_camera()?;
    let cam_model = CalibrationBridge::to_calib_camera(&cam_spec.params)?;
    let Some(mut pixels) = project_target_points_with_calib(
        &cam_model,
        cam_spec.resolution,
        true_world_se3_cam,
        true_world_se3_object,
        object_points_m,
        2.0,
    ) else {
        return Ok((ObservationStatus::OutOfView, 0.0, None));
    };

    for px in &mut pixels {
        px[0] += rng.normal(0.0, pixel_noise_std_px);
        px[1] += rng.normal(0.0, pixel_noise_std_px);
    }

    let obs = PointSetObservation {
        object_points_m: object_points_m.to_vec(),
        observed_pixels: pixels,
        goal_pixels: goal_pixels.to_vec(),
        feature_depths_m: None,
        surface_normal_cam: None,
    };
    Ok((ObservationStatus::Valid, 1.0, Some(obs)))
}

/// Tier A analytical local straight-edge observation for E0 line-following.
///
/// Projects points from the true edge (`y = 0` in `true_world_se3_object`) into
/// `cam_eih` using `TrueCalibration`, injects pixel noise, and reconstructs the
/// metric edge strictly using `AssumedCalibration` (`CalibrationBridge`, `pixel_to_plane`
/// and `fit_line`). The points lie around the edge point nearest to `true_point` (world, m), which
/// moves with the arm; the measured one is the nearest to `near`, or to the camera without it.
#[allow(clippy::too_many_arguments)]
pub fn observe_local_edge_mode_a(
    true_cal: &TrueCalibration,
    assumed_cal: &AssumedCalibration,
    true_world_se3_cam: &Isometry3<f64>,
    assumed_world_se3_cam: &Isometry3<f64>,
    true_point: &Point3<f64>,
    near: Option<&Point3<f64>>,
    true_world_se3_object: &Isometry3<f64>,
    pixel_noise_std_px: f64,
    rng: &mut DeterministicRng,
) -> Result<(ObservationStatus, f64, Option<LocalEdgeObservation>)> {
    let true_cam_spec = true_cal.inner().wrist_camera()?;
    let true_cam_model = CalibrationBridge::to_calib_camera(&true_cam_spec.params)?;

    // Project the point onto the true object's X axis (the edge `y = 0, z = 0`).
    let s_center = (true_world_se3_object.inverse() * true_point).x;
    let half_span_m = 0.045;
    let n_samples = 11usize;
    let obj_pts: Vec<[f64; 3]> = (0..n_samples)
        .map(|i| {
            let frac = (i as f64 / (n_samples - 1) as f64) * 2.0 - 1.0;
            [s_center + frac * half_span_m, 0.0, 0.0]
        })
        .collect();

    let Some(mut pixels) = project_target_points_with_calib(
        &true_cam_model,
        true_cam_spec.resolution,
        true_world_se3_cam,
        true_world_se3_object,
        &obj_pts,
        2.0,
    ) else {
        return Ok((ObservationStatus::OutOfView, 0.0, None));
    };

    for px in &mut pixels {
        px[0] += rng.normal(0.0, pixel_noise_std_px);
        px[1] += rng.normal(0.0, pixel_noise_std_px);
    }

    // Reconstruct strictly with AssumedCalibration!
    let assumed_eih = assumed_cal.wrist_camera()?;
    let world_se3_table = assumed_cal.world_se3_table()?;
    let vm_cam = CalibrationBridge::to_vm_camera(&assumed_eih.params)?;
    let vm_pose =
        CalibrationBridge::world_poses_to_vm_pose3(assumed_world_se3_cam, world_se3_table);
    let plane = Plane3::xy();

    let mut table_pts_mm = Vec::with_capacity(pixels.len());
    for &[u, v] in &pixels {
        if let Some(p_mm) =
            pixel_to_plane(&vm_cam, &vm_pose, &plane, Point2f::new(u as f32, v as f32))
        {
            table_pts_mm.push(p_mm);
        }
    }
    if table_pts_mm.len() < 4 {
        return Ok((ObservationStatus::Lost, 0.0, None));
    }

    let line_fit = fit_line(&table_pts_mm, &FitConfig::default())?;
    let line = line_fit.model;

    // Project `near`, or the assumed camera, onto the fitted line (XY on the assumed table).
    let cam_in_table = world_se3_table.inverse() * assumed_world_se3_cam;
    let query = near.map_or(cam_in_table.translation.vector, |near| {
        (world_se3_table.inverse() * near).coords
    });
    let query_mm = Point2f::new(m_to_mm(query.x) as f32, m_to_mm(query.y) as f32);
    let mut dir_table = line.dir;
    let dir_len = dir_table.norm().max(1e-9);
    dir_table /= dir_len;
    let t_proj = (query_mm - line.p).dot(&dir_table);
    let closest_mm = line.p + dir_table * t_proj;
    let closest_m_table = Point3::new(
        vg_core::mm_to_m(f64::from(closest_mm.x)),
        vg_core::mm_to_m(f64::from(closest_mm.y)),
        0.0,
    );
    let closest_world_m = world_se3_table * closest_m_table;

    // Ensure line direction points along +X of the assumed table (forward travel).
    if dir_table.x < 0.0 {
        dir_table = -dir_table;
    }
    let dir_world = world_se3_table.rotation
        * nalgebra::Vector3::new(f64::from(dir_table.x), f64::from(dir_table.y), 0.0);
    let t_norm = (dir_world.x.hypot(dir_world.y)).max(1e-12);
    let tangent_world = [dir_world.x / t_norm, dir_world.y / t_norm];
    let normal_world = [-tangent_world[1], tangent_world[0]];

    let query_world = near.map_or(assumed_world_se3_cam.translation.vector, |near| near.coords);
    let delta_mm = [
        m_to_mm(query_world.x - closest_world_m.x),
        m_to_mm(query_world.y - closest_world_m.y),
    ];
    let lateral_error_mm = delta_mm[0] * normal_world[0] + delta_mm[1] * normal_world[1];

    // Propagate tier A analytical measurement + calibration covariance.
    let mid_px = pixels[pixels.len() / 2];
    let p0 = pixel_to_plane(
        &vm_cam,
        &vm_pose,
        &plane,
        Point2f::new(mid_px[0] as f32, mid_px[1] as f32),
    );
    let px_step = pixel_to_plane(
        &vm_cam,
        &vm_pose,
        &plane,
        Point2f::new(mid_px[0] as f32 + 1.0, mid_px[1] as f32),
    );
    let mm_per_px = match (p0, px_step) {
        (Some(a), Some(b)) => f64::from((b - a).norm()).max(0.1),
        _ => 0.65,
    };
    let p_edge_cam = assumed_world_se3_cam.inverse() * closest_world_m;
    let tan_ray = p_edge_cam.x.hypot(p_edge_cam.y) / p_edge_cam.z.abs().max(0.05);
    let unc = &assumed_cal.inner().uncertainty;
    let sigma_px = f64::from(line_fit.rms).max(unc.pixel_noise_floor_px);
    let n_eff = (table_pts_mm.len() as f64).max(1.0);
    let meas_var_lat = (sigma_px * mm_per_px).powi(2) / n_eff;
    let span_mm = (half_span_m * 2.0 * 1000.0).max(10.0);
    let meas_var_yaw_rad2 = ((sigma_px * mm_per_px) / (span_mm / 12.0_f64.sqrt())).powi(2) / n_eff;
    let rad2_to_deg2 = (180.0 / std::f64::consts::PI).powi(2);
    let meas_var_yaw_deg2 = meas_var_yaw_rad2 * rad2_to_deg2;
    let standoff_mm = m_to_mm(cam_in_table.translation.vector.z).abs();
    let cal_var_lat = unc.eih_pos_sigma_mm.powi(2)
        + (standoff_mm * unc.eih_rot_sigma_deg.to_radians()).powi(2)
        + (unc.table_z_sigma_mm * tan_ray).powi(2);
    let cal_var_yaw_deg2 = unc.eih_rot_sigma_deg.powi(2);
    let covariance = TaskCovariance2D {
        var_lat_mm2: meas_var_lat + cal_var_lat,
        var_yaw_deg2: meas_var_yaw_deg2 + cal_var_yaw_deg2,
        cov_lat_yaw: 0.0,
        measurement_sigma_lat_mm: meas_var_lat.sqrt(),
        calibration_sigma_lat_mm: cal_var_lat.sqrt(),
        measurement_sigma_yaw_deg: meas_var_yaw_deg2.sqrt(),
        calibration_sigma_yaw_deg: cal_var_yaw_deg2.sqrt(),
        saturated_station_frac: 0.0,
    };

    let overlay = OverlaySnapshot2D {
        width: assumed_eih.resolution[0],
        height: assumed_eih.resolution[1],
        polylines: vec![OverlayPolyline2D {
            label: "observed_edge".to_owned(),
            points: pixels.iter().map(|&[u, v]| [u as f32, v as f32]).collect(),
            closed: false,
        }],
        points: pixels
            .iter()
            .map(|&[u, v]| OverlayPoint2D {
                u: u as f32,
                v: v as f32,
                valid: true,
            })
            .collect(),
    };

    Ok((
        ObservationStatus::Valid,
        1.0,
        Some(LocalEdgeObservation {
            edge_point_world_m: [closest_world_m.x, closest_world_m.y, closest_world_m.z],
            tangent_world,
            normal_world,
            lateral_error_mm,
            curvature_inv_mm: 0.0,
            support: table_pts_mm.len() as f64 / n_samples as f64,
            residual_rms_px: f64::from(line_fit.rms),
            covariance: Some(covariance),
            overlay: Some(overlay),
            stereo: None,
        }),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cell::Cell;
    use crate::workcell::Workcell;

    #[test]
    fn observation_queue_respects_delay_and_dropout_windows() {
        let mut q = ObservationQueue::new();
        let mut rng = DeterministicRng::new(9);
        let timing = TimingPerturbations {
            camera_fps: 25.0,
            delay_s: 0.08,
            jitter_s: 0.0,
            dropout_windows: vec![(0.10, 0.20)],
            random_dropout_prob: 0.0,
            pixel_noise_std_px: 0.0,
            pipeline_latency: None,
            burst_drop: None,
            clock_offset_s: 0.0,
            clock_drift_ppm: 0.0,
        };

        q.push_capture(
            CameraId::EyeInHand,
            0.04,
            Isometry3::identity(),
            &timing,
            &mut rng,
            ObservationStatus::Valid,
            1.0,
            Some(42_u32),
        );
        assert!(q.poll_ready(0.10).is_none());
        let env = q.poll_ready(0.12).expect("arrives at 0.04 + 0.08 = 0.12");
        assert_eq!(env.status, ObservationStatus::Delayed);
        assert_eq!(env.payload, Some(42));

        q.push_capture(
            CameraId::EyeInHand,
            0.15,
            Isometry3::identity(),
            &timing,
            &mut rng,
            ObservationStatus::Valid,
            1.0,
            Some(99_u32),
        );
        let dropped = q.poll_ready(0.30).unwrap();
        assert_eq!(dropped.status, ObservationStatus::Lost);
        assert!(dropped.payload.is_none());
    }

    #[test]
    fn mode_a_local_edge_observation_reconstructs_zero_error_when_aligned() {
        let cell = Workcell::nominal(Cell::built_in()).unwrap();
        let poses = cell.resolve_true_poses(cell.home_q());
        let mut rng = DeterministicRng::new(1);
        let (status, _, obs) = observe_local_edge_mode_a(
            cell.true_calibration(),
            cell.assumed_calibration(),
            &poses.world_se3_cam_eih,
            &poses.world_se3_cam_eih,
            &Point3::from(poses.world_se3_tcp.translation.vector),
            None,
            &poses.world_se3_table,
            0.0,
            &mut rng,
        )
        .unwrap();
        assert_eq!(status, ObservationStatus::Valid);
        let obs = obs.unwrap();
        assert!(obs.lateral_error_mm.abs() < 0.05);
        assert!((obs.tangent_world[0] - 1.0).abs() < 1e-3);
    }

    #[test]
    fn burst_drop_and_pipeline_latency_are_deterministic() {
        use crate::disturbance::{BurstDropModel, PipelineLatencyModel};

        let timing = TimingPerturbations {
            camera_fps: 25.0,
            delay_s: 0.0,
            jitter_s: 0.0,
            dropout_windows: vec![],
            random_dropout_prob: 0.0,
            pixel_noise_std_px: 0.0,
            pipeline_latency: Some(PipelineLatencyModel {
                exposure_s: 0.008,
                readout_transfer_s: 0.004,
                inference_mean_s: 0.020,
                inference_jitter_s: 0.005,
                transport_s: 0.002,
            }),
            burst_drop: Some(BurstDropModel {
                enter_drop_prob: 0.25,
                recover_prob: 0.4,
            }),
            clock_offset_s: 0.0,
            clock_drift_ppm: 0.0,
        };

        let run_seq = |seed| {
            let mut q = ObservationQueue::new();
            let mut rng = DeterministicRng::new(seed);
            let mut out = Vec::new();
            for i in 0..20 {
                let t = f64::from(i) * 0.04;
                q.push_capture(
                    CameraId::EyeInHand,
                    t,
                    Isometry3::identity(),
                    &timing,
                    &mut rng,
                    ObservationStatus::Valid,
                    1.0,
                    Some(i),
                );
                out.push(q.poll_ready(t + 0.1).unwrap());
            }
            out
        };

        let a = run_seq(33);
        let b = run_seq(33);
        assert_eq!(a.len(), b.len());
        for (ea, eb) in a.iter().zip(&b) {
            assert_eq!(ea.status, eb.status);
            assert_eq!(ea.arrival_time_s.to_bits(), eb.arrival_time_s.to_bits());
            assert_eq!(
                ea.timings.total_delay_s().to_bits(),
                eb.timings.total_delay_s().to_bits()
            );
            assert!(ea.timings.exposure_s > 0.0);
        }
        assert!(a.iter().any(|e| e.status == ObservationStatus::Lost));
        assert!(a.iter().any(|e| e.status == ObservationStatus::Delayed));
    }
}
