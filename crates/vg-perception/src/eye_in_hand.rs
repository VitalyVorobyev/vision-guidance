//! Eye-in-hand local edge tracking over `vision-metrology::measure::EdgeTracker`
//! using strictly `AssumedCalibration` and exposure-time camera pose.

use nalgebra::{Point3, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::{m_to_mm, mm_to_m};
use vg_core::{
    AssumedCalibration, CalibrationBridge, LocalEdgeObservation, ObservationStatus, OverlayPoint2D,
    OverlayPolyline2D, OverlaySnapshot2D,
};
use vision_metrology::curve::Curve;
use vision_metrology::measure::{
    EdgeCoupling, EdgeExpectation, EdgeSelection, EdgeTrackConfig, EdgeTrackTuning, EdgeTracker,
    PolaritySelect,
};
use vision_metrology::metric::Plane3;
use vision_metrology::{Image, Point2f};

use crate::error::Result;

/// Configuration for online eye-in-hand local edge tracking.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LocalTrackerConfig {
    /// Half-arc length around `hint_s_mm` projected into the eye-in-hand frame (mm).
    pub window_half_len_mm: f64,
    /// Sampling step along the prior arc (mm).
    pub sample_step_mm: f64,
    /// Minimum station support fraction to accept tracking (`[0, 1]`).
    pub min_support: f32,
    /// Maximum allowable caliper residual RMS (px).
    pub max_residual_rms_px: f32,
    /// Search half-width along station normals (px).
    pub max_offset_px: f32,
    /// Image border safety margin (px).
    pub margin_px: f64,
}

impl Default for LocalTrackerConfig {
    fn default() -> Self {
        Self {
            window_half_len_mm: 42.0,
            sample_step_mm: 2.0,
            min_support: 0.50,
            max_residual_rms_px: 2.5,
            max_offset_px: 22.0,
            margin_px: 6.0,
        }
    }
}

/// Output of [`track_local_edge`] including updated arc-length progress `s_mm`.
#[derive(Clone, Debug)]
pub struct LocalTrackOutcome {
    /// Explicit observation validity status.
    pub status: ObservationStatus,
    /// Scalar quality score in `[0.0, 1.0]`.
    pub quality: f64,
    /// Local edge observation when valid; `None` when lost or out of view.
    pub observation: Option<LocalEdgeObservation>,
    /// Updated arc length along `prior_table_mm` (mm).
    pub updated_s_mm: f64,
    /// Pixel overlay snapshot even when lost/out-of-view (for Studio inspection).
    pub overlay: OverlaySnapshot2D,
}

/// Track the local boundary segment visible in an eye-in-hand grayscale `image`
/// around `hint_s_mm` of `prior_table_mm`.
///
/// Uses **only** `assumed` calibration and `assumed_world_se3_cam_at_capture`!
pub fn track_local_edge(
    image: &Image<u8>,
    assumed: &AssumedCalibration,
    assumed_world_se3_cam_at_capture: &nalgebra::Isometry3<f64>,
    prior_table_mm: &Curve,
    hint_s_mm: f64,
    cfg: &LocalTrackerConfig,
) -> Result<LocalTrackOutcome> {
    let w = image.width() as u32;
    let h = image.height() as u32;
    let eih_spec = &assumed.inner().eye_in_hand;
    let calib_cam = CalibrationBridge::to_calib_camera(&eih_spec.params)?;
    let vm_cam = CalibrationBridge::to_vm_camera(&eih_spec.params)?;
    let vm_pose = CalibrationBridge::world_poses_to_vm_pose3(
        assumed_world_se3_cam_at_capture,
        &assumed.inner().world_se3_table,
    );
    let cam_se3_table =
        assumed_world_se3_cam_at_capture.inverse() * assumed.inner().world_se3_table;

    let total_len = f64::from(prior_table_mm.length());
    // In table XY coordinates, positive signed_area means +normal points inward (into the bright part).
    let inward_sign = if prior_table_mm.signed_area().unwrap_or(0.0) >= 0.0 {
        1.0_f32
    } else {
        -1.0_f32
    };
    let n_pts = ((2.0 * cfg.window_half_len_mm) / cfg.sample_step_mm)
        .round()
        .max(8.0) as usize;

    let mut prior_px: Vec<Point2f> = Vec::with_capacity(n_pts);
    let mut prior_inward_px: Vec<Point2f> = Vec::with_capacity(n_pts);

    for i in 0..=n_pts {
        let s_raw = hint_s_mm - cfg.window_half_len_mm
            + (i as f64 / n_pts as f64) * 2.0 * cfg.window_half_len_mm;
        let s_query = if prior_table_mm.is_closed() {
            s_raw.rem_euclid(total_len)
        } else {
            s_raw.clamp(0.0, total_len)
        };
        let Some(cp) = prior_table_mm.at(s_query as f32) else {
            continue;
        };
        let p_table_m = Point3::new(
            mm_to_m(f64::from(cp.point.x)),
            mm_to_m(f64::from(cp.point.y)),
            0.0,
        );
        let p_cam = cam_se3_table * p_table_m;
        if p_cam.z <= 0.02 {
            continue;
        }
        let Some(px) = calib_cam.project_point(&p_cam) else {
            continue;
        };
        if px.x >= cfg.margin_px
            && px.x <= f64::from(w) - cfg.margin_px
            && px.y >= cfg.margin_px
            && px.y <= f64::from(h) - cfg.margin_px
        {
            prior_px.push(Point2f::new(px.x as f32, px.y as f32));
            // Project a point 2 mm into the bright part interior to verify image polarity.
            let p_in_m = Point3::new(
                mm_to_m(f64::from(cp.point.x + 2.0 * inward_sign * cp.normal.x)),
                mm_to_m(f64::from(cp.point.y + 2.0 * inward_sign * cp.normal.y)),
                0.0,
            );
            if let Some(px_in) = calib_cam.project_point(&(cam_se3_table * p_in_m)) {
                prior_inward_px.push(Point2f::new(px_in.x as f32, px_in.y as f32));
            }
        }
    }

    if prior_px.len() < 6 {
        return Ok(LocalTrackOutcome {
            status: ObservationStatus::OutOfView,
            quality: 0.0,
            observation: None,
            updated_s_mm: hint_s_mm,
            overlay: OverlaySnapshot2D {
                width: w,
                height: h,
                polylines: vec![],
                points: vec![],
            },
        });
    }

    let prior_curve_px = Curve::open(prior_px.clone())?;
    // Verify image polarity: check if curve's pixel-space normal points toward `prior_inward_px`.
    let polarity = if prior_inward_px.len() == prior_px.len() {
        let mid_idx = prior_px.len() / 2;
        if let Some(cp_px) = prior_curve_px.at(prior_curve_px.length() * 0.5) {
            let d_in = prior_inward_px[mid_idx] - prior_px[mid_idx];
            if d_in.dot(&cp_px.normal) >= 0.0 {
                PolaritySelect::Rising
            } else {
                PolaritySelect::Falling
            }
        } else {
            PolaritySelect::Rising
        }
    } else {
        PolaritySelect::Rising
    };

    let base_et = EdgeTrackConfig::new(polarity);
    let et_cfg = EdgeTrackConfig {
        max_offset: cfg.max_offset_px,
        expected: Some(EdgeExpectation {
            offset: 0.0,
            width: 14.0,
            weight: 0.35,
        }),
        selection: EdgeSelection::Coupled(EdgeCoupling {
            absent_level: 10.0,
            ..EdgeCoupling::default()
        }),
        tuning: EdgeTrackTuning {
            min_support: cfg.min_support,
            bending_px: 3.0,
            ..base_et.tuning
        },
        ..base_et
    };

    let mut tracker = EdgeTracker::new(et_cfg)?;
    let tracked = tracker.track(image, &prior_curve_px, None)?;

    let station_points: Vec<OverlayPoint2D> = tracked
        .stations
        .iter()
        .map(|st| match st.hit {
            Ok(hit) => OverlayPoint2D {
                u: hit.edge.p.x,
                v: hit.edge.p.y,
                valid: true,
            },
            Err(_) => OverlayPoint2D {
                u: st.point.x,
                v: st.point.y,
                valid: false,
            },
        })
        .collect();

    let mut overlay = OverlaySnapshot2D {
        width: w,
        height: h,
        polylines: vec![OverlayPolyline2D {
            label: "prior_arc".to_owned(),
            points: prior_px.iter().map(|p| [p.x, p.y]).collect(),
            closed: false,
        }],
        points: station_points,
    };

    if tracked.summary.reject.is_some()
        || tracked.summary.support < cfg.min_support
        || tracked.summary.residual_rms > cfg.max_residual_rms_px
    {
        return Ok(LocalTrackOutcome {
            status: ObservationStatus::Lost,
            quality: f64::from(tracked.summary.support),
            observation: None,
            updated_s_mm: hint_s_mm,
            overlay,
        });
    }

    overlay.polylines.push(OverlayPolyline2D {
        label: "tracked_edge".to_owned(),
        points: tracked.curve.points().iter().map(|p| [p.x, p.y]).collect(),
        closed: false,
    });

    // Map tracked pixel curve onto assumed table plane (mm).
    let metric_local = tracked.curve.to_plane(&vm_cam, &vm_pose, &Plane3::xy())?;

    let cam_in_table = assumed.inner().world_se3_table.inverse() * assumed_world_se3_cam_at_capture;
    let cam_xy_mm = Point2f::new(
        m_to_mm(cam_in_table.translation.vector.x) as f32,
        m_to_mm(cam_in_table.translation.vector.y) as f32,
    );
    let nearest = metric_local.nearest(cam_xy_mm, 2.0)?;
    let cp = metric_local.at(nearest.s).unwrap_or_else(|| {
        metric_local
            .at(metric_local.length() * 0.5)
            .expect("non-empty")
    });

    // Curvature estimate via Curve::frames on the local segment.
    let frames = metric_local.frames(6.0)?;
    let mid_frame_idx = frames.curvature.len() / 2;
    let curvature_inv_mm = f64::from(frames.curvature.get(mid_frame_idx).copied().unwrap_or(0.0));

    let edge_world_m = assumed.inner().world_se3_table
        * Point3::new(
            mm_to_m(f64::from(nearest.point.x)),
            mm_to_m(f64::from(nearest.point.y)),
            0.0,
        );
    let t_world3 = assumed.inner().world_se3_table.rotation
        * Vector3::new(f64::from(cp.tangent.x), f64::from(cp.tangent.y), 0.0);
    let t_norm = t_world3.x.hypot(t_world3.y).max(1e-12);
    let tangent_world = [t_world3.x / t_norm, t_world3.y / t_norm];
    let normal_world = [-tangent_world[1], tangent_world[0]];

    let delta_mm = [
        m_to_mm(assumed_world_se3_cam_at_capture.translation.vector.x - edge_world_m.x),
        m_to_mm(assumed_world_se3_cam_at_capture.translation.vector.y - edge_world_m.y),
    ];
    let lateral_error_mm = delta_mm[0] * normal_world[0] + delta_mm[1] * normal_world[1];

    // Advance arc-length hint along the closed/open prior table curve.
    let updated_s_mm = f64::from(prior_table_mm.nearest(nearest.point, 2.0)?.s);

    Ok(LocalTrackOutcome {
        status: ObservationStatus::Valid,
        quality: f64::from(tracked.summary.support),
        observation: Some(LocalEdgeObservation {
            edge_point_world_m: [edge_world_m.x, edge_world_m.y, edge_world_m.z],
            tangent_world,
            normal_world,
            lateral_error_mm,
            curvature_inv_mm,
            support: f64::from(tracked.summary.support),
            residual_rms_px: f64::from(tracked.summary.residual_rms),
            overlay: Some(overlay.clone()),
        }),
        updated_s_mm,
        overlay,
    })
}
