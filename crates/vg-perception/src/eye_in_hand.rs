//! Eye-in-hand local edge tracking over `vision-metrology::measure::EdgeTracker`
//! using strictly `AssumedCalibration` and exposure-time camera pose.

use nalgebra::{Point3, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::{m_to_mm, mm_to_m};
use vg_core::{
    AssumedCalibration, CalibrationBridge, CalibrationUncertainty, CameraCalibration,
    LocalEdgeObservation, ObservationStatus, OverlayPoint2D, OverlayPolyline2D, OverlaySnapshot2D,
    TaskCovariance2D,
};
use vision_metrology::curve::Curve;
use vision_metrology::measure::{
    EdgeCoupling, EdgeExpectation, EdgeSelection, EdgeTrackConfig, EdgeTrackTuning, EdgeTracker,
    PolaritySelect,
};
use vision_metrology::metric::{Plane3, pixel_to_plane};
use vision_metrology::{Image, Point2f};

use crate::error::Result;

const GLARE_SATURATION_DN: u8 = 248;

fn point_has_glare(image: &Image<u8>, u: f32, v: f32) -> bool {
    let w = image.width() as i32;
    let h = image.height() as i32;
    let cx = u.round() as i32;
    let cy = v.round() as i32;
    let data = image.data();
    for dy in -1..=1 {
        let yy = cy + dy;
        if yy < 0 || yy >= h {
            continue;
        }
        let row = yy as usize * image.width();
        for dx in -1..=1 {
            let xx = cx + dx;
            if xx >= 0 && xx < w && data[row + xx as usize] >= GLARE_SATURATION_DN {
                return true;
            }
        }
    }
    false
}

fn is_glare_saturated(image: &Image<u8>, prior_pt: Point2f, hit_pt: Point2f) -> bool {
    for k in 0..=4 {
        let t = k as f32 * 0.25;
        let u = prior_pt.x + t * (hit_pt.x - prior_pt.x);
        let v = prior_pt.y + t * (hit_pt.y - prior_pt.y);
        if point_has_glare(image, u, v) {
            return true;
        }
    }
    false
}

fn default_true() -> bool {
    true
}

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
    /// Exclude specular glare-saturated stations before curve refitting.
    #[serde(default = "default_true")]
    pub reject_glare_stations: bool,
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
            reject_glare_stations: true,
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

/// Intermediate per-camera subpixel edge track output (reused by stereo edge tracking).
pub(crate) struct CameraEdgeTrack {
    pub(crate) outcome: LocalTrackOutcome,
    pub(crate) active_curve_px: Option<Curve>,
    pub(crate) clean_points_px: Vec<Point2f>,
    /// Share of the stations whose edge point lies in glare.
    pub(crate) saturated_station_frac: f64,
    /// Share of the stations in glare, with those where glare leaves no edge point at all.
    pub(crate) glare_station_frac: f64,
}

/// Track the local boundary segment visible in an eye-in-hand grayscale `image`
/// around `hint_s_mm` of `prior_table_mm`.
///
/// `near` is the point (world, m) whose nearest edge point is measured: the tip of the tool, as the
/// robot program knows it. Without it, that is the point that the camera looks at.
///
/// Uses **only** `assumed` calibration and `assumed_world_se3_cam_at_capture`!
///
/// # Errors
/// Among others [`PerceptionError::MissingRole`](crate::PerceptionError::MissingRole) without a
/// wrist camera or a table.
///
/// # Example
/// A wrist camera 350 mm over the table sees an edge that runs along the x axis of the table:
///
/// ```
/// use std::f64::consts::PI;
///
/// use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
/// use vg_core::{AssumedCalibration, CalibrationSet, CalibrationUncertainty, CameraCalibration};
/// use vg_perception::{LocalTrackerConfig, track_local_edge};
/// use vision_metrology::{Image, Point2f, curve::Curve};
/// # use etendue_core::calibration::{
/// #     CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
/// # };
///
/// let camera = CameraCalibration {
///     params: CameraParams::new(
///         ProjectionParams::Pinhole,
///         DistortionParams::None,
///         SensorParams::Identity,
///         FxFyCxCy { fx: 1000.0, fy: 1000.0, cx: 160.0, cy: 120.0 }, // px
///     ),
///     resolution: [320, 240],
///     parent_se3_camera: Isometry3::identity(), // in the robot's tool link
/// };
/// let calibration = AssumedCalibration::new(
///     CalibrationSet::new("bench", CalibrationUncertainty::default())
///         .with_wrist_camera(camera)
///         .with_table(Isometry3::identity()),
/// );
/// let straight_down = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI);
/// let world_se3_camera = Isometry3::from_parts(Translation3::new(0.0, 0.0, 0.35), straight_down);
/// let gray = (0..320 * 240).map(|i| if i / 320 <= 120 { 190 } else { 40 }).collect();
/// let image = Image::from_vec(320, 240, gray)?;
/// // The edge as drawn, in millimetres on the table, and the arc length to look at.
/// let prior = Curve::open(vec![Point2f::new(-60.0, 0.0), Point2f::new(60.0, 0.0)])?;
/// let config = LocalTrackerConfig::default();
///
/// let track =
///     track_local_edge(&image, &calibration, &world_se3_camera, &prior, 60.0, None, &config)?;
/// let edge = track.observation.ok_or("the edge is lost")?;
/// assert!(edge.edge_point_world_m[1].abs() < 0.35e-3); // less than a pixel, in metres
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
pub fn track_local_edge(
    image: &Image<u8>,
    assumed: &AssumedCalibration,
    assumed_world_se3_cam_at_capture: &nalgebra::Isometry3<f64>,
    prior_table_mm: &Curve,
    hint_s_mm: f64,
    near: Option<&Point3<f64>>,
    cfg: &LocalTrackerConfig,
) -> Result<LocalTrackOutcome> {
    Ok(track_edge_on_plane(
        image,
        assumed.wrist_camera()?,
        assumed_world_se3_cam_at_capture,
        assumed.world_se3_table()?,
        &assumed.inner().uncertainty,
        prior_table_mm,
        hint_s_mm,
        near,
        cfg,
    )?
    .outcome)
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn track_edge_on_plane(
    image: &Image<u8>,
    cam_cal: &CameraCalibration,
    assumed_world_se3_cam_at_capture: &nalgebra::Isometry3<f64>,
    world_se3_plane: &nalgebra::Isometry3<f64>,
    uncertainty: &CalibrationUncertainty,
    prior_plane_mm: &Curve,
    hint_s_mm: f64,
    near: Option<&Point3<f64>>,
    cfg: &LocalTrackerConfig,
) -> Result<CameraEdgeTrack> {
    let w = image.width() as u32;
    let h = image.height() as u32;
    let calib_cam = CalibrationBridge::to_calib_camera(&cam_cal.params)?;
    let vm_cam = CalibrationBridge::to_vm_camera(&cam_cal.params)?;
    let vm_pose = CalibrationBridge::world_poses_to_vm_pose3(
        assumed_world_se3_cam_at_capture,
        world_se3_plane,
    );
    let cam_se3_plane = assumed_world_se3_cam_at_capture.inverse() * world_se3_plane;

    let total_len = f64::from(prior_plane_mm.length());
    // In plane XY coordinates, positive signed_area means +normal points inward (into the bright part).
    let inward_sign = if prior_plane_mm.signed_area().unwrap_or(0.0) >= 0.0 {
        1.0_f32
    } else {
        -1.0_f32
    };
    let n_pts = ((2.0 * cfg.window_half_len_mm) / cfg.sample_step_mm)
        .round()
        .max(8.0) as usize;

    let mut prior_px: Vec<Point2f> = Vec::with_capacity(n_pts);
    let mut prior_inward_px: Vec<Point2f> = Vec::with_capacity(n_pts);
    // Points in view before the middle of the window.
    let mut before_middle = 0_usize;

    for i in 0..=n_pts {
        let s_raw = hint_s_mm - cfg.window_half_len_mm
            + (i as f64 / n_pts as f64) * 2.0 * cfg.window_half_len_mm;
        let s_query = if prior_plane_mm.is_closed() {
            s_raw.rem_euclid(total_len)
        } else {
            s_raw.clamp(0.0, total_len)
        };
        let Some(cp) = prior_plane_mm.at(s_query as f32) else {
            continue;
        };
        let p_plane_m = Point3::new(
            mm_to_m(f64::from(cp.point.x)),
            mm_to_m(f64::from(cp.point.y)),
            0.0,
        );
        let p_cam = cam_se3_plane * p_plane_m;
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
            before_middle += usize::from(2 * i < n_pts);
            // Project a point 2 mm into the bright part interior to verify image polarity.
            let p_in_m = Point3::new(
                mm_to_m(f64::from(cp.point.x + 2.0 * inward_sign * cp.normal.x)),
                mm_to_m(f64::from(cp.point.y + 2.0 * inward_sign * cp.normal.y)),
                0.0,
            );
            if let Some(px_in) = calib_cam.project_point(&(cam_se3_plane * p_in_m)) {
                prior_inward_px.push(Point2f::new(px_in.x as f32, px_in.y as f32));
            }
        }
    }

    if prior_px.len() < 6 {
        return Ok(CameraEdgeTrack {
            outcome: LocalTrackOutcome {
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
            },
            active_curve_px: None,
            clean_points_px: Vec::new(),
            saturated_station_frac: 0.0,
            glare_station_frac: 0.0,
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

    let total_stations = tracked.stations.len().max(1);
    let mut clean_pts: Vec<Point2f> = Vec::with_capacity(total_stations);
    let mut all_hit_pts: Vec<Point2f> = Vec::with_capacity(total_stations);
    let mut sat_count = 0usize;
    let mut blind_count = 0usize;
    let station_points: Vec<OverlayPoint2D> = tracked
        .stations
        .iter()
        .map(|st| match st.hit {
            Ok(hit) => {
                all_hit_pts.push(hit.edge.p);
                let glare = is_glare_saturated(image, st.point, hit.edge.p);
                if glare {
                    sat_count += 1;
                    OverlayPoint2D {
                        u: hit.edge.p.x,
                        v: hit.edge.p.y,
                        valid: !cfg.reject_glare_stations,
                    }
                } else {
                    clean_pts.push(hit.edge.p);
                    OverlayPoint2D {
                        u: hit.edge.p.x,
                        v: hit.edge.p.y,
                        valid: true,
                    }
                }
            }
            Err(_) => {
                blind_count += usize::from(point_has_glare(image, st.point.x, st.point.y));
                OverlayPoint2D {
                    u: st.point.x,
                    v: st.point.y,
                    valid: false,
                }
            }
        })
        .collect();

    let saturated_station_frac = sat_count as f64 / total_stations as f64;
    let glare_station_frac = (sat_count + blind_count) as f64 / total_stations as f64;
    let clean_points_px = clean_pts.clone();
    let (used_pts, effective_support) = if cfg.reject_glare_stations {
        let sup = clean_pts.len() as f32 / total_stations as f32;
        (clean_pts, sup)
    } else {
        (all_hit_pts, tracked.summary.support)
    };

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
        || used_pts.len() < 4
        || effective_support < cfg.min_support * 0.7
        || tracked.summary.residual_rms > cfg.max_residual_rms_px
    {
        return Ok(CameraEdgeTrack {
            outcome: LocalTrackOutcome {
                status: ObservationStatus::Lost,
                quality: f64::from(effective_support),
                observation: None,
                updated_s_mm: hint_s_mm,
                overlay,
            },
            active_curve_px: None,
            clean_points_px,
            saturated_station_frac,
            glare_station_frac,
        });
    }

    // Keep `tracked.curve` so continuous bending regularization prevents chord-cutting across glare gaps;
    // glare corruption is still quantified in `saturated_station_frac` & propagated covariance.
    let active_curve_px = tracked.curve.clone();

    overlay.polylines.push(OverlayPolyline2D {
        label: "tracked_edge".to_owned(),
        points: active_curve_px
            .points()
            .iter()
            .map(|p| [p.x, p.y])
            .collect(),
        closed: false,
    });

    // Map tracked pixel curve onto assumed plane (mm).
    let metric_local = active_curve_px.to_plane(&vm_cam, &vm_pose, &Plane3::xy())?;

    let cam_in_plane = world_se3_plane.inverse() * assumed_world_se3_cam_at_capture;
    let cam_z_in_plane = cam_in_plane.rotation * Vector3::z();
    let below_camera = Point2f::new(
        m_to_mm(cam_in_plane.translation.vector.x) as f32,
        m_to_mm(cam_in_plane.translation.vector.y) as f32,
    );
    let focus_xy_mm = if let Some(near) = near {
        let p = world_se3_plane.inverse() * near;
        Point2f::new(m_to_mm(p.x) as f32, m_to_mm(p.y) as f32)
    } else if cam_z_in_plane.z > -0.999998 {
        pixel_to_plane(
            &vm_cam,
            &vm_pose,
            &Plane3::xy(),
            Point2f::new(w as f32 * 0.5, h as f32 * 0.5),
        )
        .unwrap_or(below_camera)
    } else {
        below_camera
    };
    let nearest = metric_local.nearest(focus_xy_mm, 2.0)?;
    let cp = metric_local.at(nearest.s).unwrap_or_else(|| {
        metric_local
            .at(metric_local.length() * 0.5)
            .expect("non-empty")
    });

    // Curvature estimate via Curve::frames on the local segment.
    let frames = metric_local.frames(6.0)?;
    // The middle of the window is where the last image had the edge point. If the image cuts the
    // window on one side, it is not the middle of the visible part.
    let mid_frame_idx = if near.is_some() {
        let n = frames.curvature.len();
        (n * (2 * before_middle + 1) / (2 * prior_px.len())).min(n.saturating_sub(1))
    } else {
        frames.curvature.len() / 2
    };
    let curvature_inv_mm = f64::from(frames.curvature.get(mid_frame_idx).copied().unwrap_or(0.0));

    let edge_world_m = world_se3_plane
        * Point3::new(
            mm_to_m(f64::from(nearest.point.x)),
            mm_to_m(f64::from(nearest.point.y)),
            0.0,
        );
    let t_world3 = world_se3_plane.rotation
        * Vector3::new(f64::from(cp.tangent.x), f64::from(cp.tangent.y), 0.0);
    let t_norm = t_world3.x.hypot(t_world3.y).max(1e-12);
    let tangent_world = [t_world3.x / t_norm, t_world3.y / t_norm];
    let normal_world = [-tangent_world[1], tangent_world[0]];

    let focus_world_m = world_se3_plane
        * Point3::new(
            mm_to_m(f64::from(focus_xy_mm.x)),
            mm_to_m(f64::from(focus_xy_mm.y)),
            0.0,
        );
    let delta_mm = [
        m_to_mm(focus_world_m.x - edge_world_m.x),
        m_to_mm(focus_world_m.y - edge_world_m.y),
    ];
    let lateral_error_mm = delta_mm[0] * normal_world[0] + delta_mm[1] * normal_world[1];

    // Local pixel-to-mm ray-plane Jacobian scale & propagated task covariance.
    let mid_px = active_curve_px.points()[active_curve_px.points().len() / 2];
    let mm_per_px = match (
        pixel_to_plane(&vm_cam, &vm_pose, &Plane3::xy(), mid_px),
        pixel_to_plane(
            &vm_cam,
            &vm_pose,
            &Plane3::xy(),
            Point2f::new(mid_px.x + 1.0, mid_px.y),
        ),
        pixel_to_plane(
            &vm_cam,
            &vm_pose,
            &Plane3::xy(),
            Point2f::new(mid_px.x, mid_px.y + 1.0),
        ),
    ) {
        (Some(p0), Some(px), Some(py)) => {
            0.5 * f64::from((px - p0).norm() + (py - p0).norm()).max(0.1)
        }
        _ => 0.65,
    };

    let p_edge_cam = assumed_world_se3_cam_at_capture.inverse() * edge_world_m;
    let tan_ray =
        p_edge_cam.coords.x.hypot(p_edge_cam.coords.y) / p_edge_cam.coords.z.abs().max(0.05);

    let local_pts = metric_local.points();
    let s_bar_mm = if local_pts.is_empty() {
        0.0
    } else {
        local_pts
            .iter()
            .map(|p| {
                f64::from(
                    (p.x - nearest.point.x) * cp.tangent.x + (p.y - nearest.point.y) * cp.tangent.y,
                )
            })
            .sum::<f64>()
            / local_pts.len() as f64
    };

    let unc = uncertainty;
    let sigma_px = f64::from(tracked.summary.residual_rms).max(unc.pixel_noise_floor_px);
    let n_eff = (used_pts.len() as f64).max(1.0);
    let glare_inflate = 1.0 + 4.0 * saturated_station_frac;
    // Calibrated glare-bloom variance (`T1`): specular skirts systematically pull edge localization
    // by up to ~2.8 px when stations saturate, independent of random residual RMS (zero if sat == 0).
    let glare_bias_var_mm2 = (saturated_station_frac * 2.8 * mm_per_px).powi(2);
    let glare_bias_var_deg2 = (saturated_station_frac * 3.5).powi(2);
    let span_mm = f64::from(metric_local.length()).max(8.0);
    // Include local polyline smoothing / discretization uncertainty on curved contours.
    let curv_tangent_sigma_deg = (curvature_inv_mm.abs() * 12.0).to_degrees().max(0.75);
    let rad2_to_deg2 = (180.0 / std::f64::consts::PI).powi(2);
    let meas_var_yaw_rad2 =
        ((sigma_px * mm_per_px) / (span_mm / 12.0_f64.sqrt())).powi(2) / n_eff * glare_inflate;
    let meas_var_yaw_deg2 = meas_var_yaw_rad2 * rad2_to_deg2
        + curv_tangent_sigma_deg.powi(2) * glare_inflate
        + glare_bias_var_deg2;
    let meas_var_lat_mm2 = ((sigma_px * mm_per_px).powi(2) / n_eff) * glare_inflate
        + s_bar_mm * s_bar_mm * meas_var_yaw_rad2
        + glare_bias_var_mm2;

    let standoff_mm = m_to_mm(cam_in_plane.translation.vector.z).abs();
    let fx_px = f64::from(vm_cam.intrinsics.fx).max(1.0);
    let intr_var_lat_mm2 = (tan_ray * standoff_mm * (unc.focal_sigma_px / fx_px)).powi(2)
        + (unc.principal_sigma_px * mm_per_px).powi(2);
    let cal_var_lat_mm2 = unc.eih_pos_sigma_mm.powi(2)
        + (standoff_mm * unc.eih_rot_sigma_deg.to_radians()).powi(2)
        + (unc.table_z_sigma_mm * tan_ray).powi(2)
        + intr_var_lat_mm2;
    let cal_var_yaw_deg2 = unc.eih_rot_sigma_deg.powi(2);
    let var_lat_mm2 = meas_var_lat_mm2 + cal_var_lat_mm2;
    let var_yaw_deg2 = meas_var_yaw_deg2 + cal_var_yaw_deg2;
    let cov_bound = 0.95 * (var_lat_mm2 * var_yaw_deg2).sqrt();
    let cov_lat_yaw = (-s_bar_mm * meas_var_yaw_rad2 * (180.0 / std::f64::consts::PI))
        .clamp(-cov_bound, cov_bound);

    let covariance = TaskCovariance2D {
        var_lat_mm2,
        var_yaw_deg2,
        cov_lat_yaw,
        measurement_sigma_lat_mm: meas_var_lat_mm2.sqrt(),
        calibration_sigma_lat_mm: cal_var_lat_mm2.sqrt(),
        measurement_sigma_yaw_deg: meas_var_yaw_deg2.sqrt(),
        calibration_sigma_yaw_deg: cal_var_yaw_deg2.sqrt(),
        saturated_station_frac,
    };

    // Project a 2-sigma metric uncertainty circle onto the eye-in-hand camera image for Studio display.
    let radius_2sig_m = mm_to_m(2.0 * var_lat_mm2.sqrt());
    let mut unc_ring_px = Vec::with_capacity(16);
    for k in 0..16 {
        let ang = (k as f64 / 16.0) * std::f64::consts::TAU;
        let p_world = Point3::new(
            edge_world_m.x + radius_2sig_m * ang.cos(),
            edge_world_m.y + radius_2sig_m * ang.sin(),
            edge_world_m.z,
        );
        let p_cam = assumed_world_se3_cam_at_capture.inverse() * p_world;
        if let Some(px) = calib_cam.project_point(&p_cam) {
            unc_ring_px.push([px.x as f32, px.y as f32]);
        }
    }
    if unc_ring_px.len() >= 8 {
        overlay.polylines.push(OverlayPolyline2D {
            label: "uncertainty_2sigma".to_owned(),
            points: unc_ring_px,
            closed: true,
        });
    }

    // Advance arc-length hint along the closed/open prior table curve.
    let updated_s_mm = f64::from(prior_plane_mm.nearest(nearest.point, 2.0)?.s);

    Ok(CameraEdgeTrack {
        outcome: LocalTrackOutcome {
            status: ObservationStatus::Valid,
            quality: f64::from(effective_support) * (1.0 - 0.5 * saturated_station_frac),
            observation: Some(LocalEdgeObservation {
                edge_point_world_m: [edge_world_m.x, edge_world_m.y, edge_world_m.z],
                tangent_world,
                normal_world,
                lateral_error_mm,
                curvature_inv_mm,
                support: f64::from(effective_support),
                residual_rms_px: f64::from(tracked.summary.residual_rms),
                covariance: Some(covariance),
                overlay: Some(overlay.clone()),
                stereo: None,
            }),
            updated_s_mm,
            overlay,
        },
        active_curve_px: Some(active_curve_px),
        clean_points_px,
        saturated_station_frac,
        glare_station_frac,
    })
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{DistortionParams, FxFyCxCy, ProjectionParams, SensorParams};
    use nalgebra::{Isometry3, Translation3, UnitQuaternion};
    use vg_core::{CalibrationSet, CalibrationUncertainty, CameraCalibration};

    use super::*;

    fn test_assumed(table_z_sigma_mm: f64) -> AssumedCalibration {
        let cam_cal = CameraCalibration {
            params: etendue_core::calibration::CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                FxFyCxCy {
                    fx: 1000.0,
                    fy: 1000.0,
                    cx: 160.0,
                    cy: 120.0,
                },
            ),
            resolution: [320, 240],
            parent_se3_camera: Isometry3::identity(),
        };
        AssumedCalibration::new(
            CalibrationSet::new(
                "test",
                CalibrationUncertainty {
                    table_z_sigma_mm,
                    ..CalibrationUncertainty::default()
                },
            )
            .with_wrist_camera(cam_cal)
            .with_table(Isometry3::identity()),
        )
    }

    fn render_step_edge_image(
        cam_pose: &Isometry3<f64>,
        assumed: &AssumedCalibration,
    ) -> Image<u8> {
        let vm_cam =
            CalibrationBridge::to_vm_camera(&assumed.wrist_camera().unwrap().params).unwrap();
        let vm_pose = CalibrationBridge::world_poses_to_vm_pose3(
            cam_pose,
            assumed.world_se3_table().unwrap(),
        );
        let (w, h) = (320usize, 240usize);
        let mut data = vec![40u8; w * h];
        for v in 0..h {
            for u in 0..w {
                if let Some(p_tbl) = pixel_to_plane(
                    &vm_cam,
                    &vm_pose,
                    &Plane3::xy(),
                    Point2f::new(u as f32, v as f32),
                ) {
                    let val = if p_tbl.y >= 0.0 { 190.0 } else { 40.0 };
                    data[v * w + u] = val as u8;
                }
            }
        }
        Image::from_vec(w, h, data).unwrap()
    }

    #[test]
    fn track_covariance_propagates_table_z_cross_term_and_positive_definiteness() {
        let prior = Curve::open(vec![
            Point2f::new(-60.0, 0.0),
            Point2f::new(0.0, 0.0),
            Point2f::new(60.0, 0.0),
        ])
        .unwrap();
        // Camera offset off-axis so `tan_ray > 0` and asymmetric arc around hint_s_mm = 78 mm -> s_bar != 0.
        let cam_pose = Isometry3::from_parts(
            Translation3::new(0.025, 0.015, 0.35),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        );
        let assumed_zero_z = test_assumed(0.0);
        let assumed_with_z = test_assumed(1.5);
        let img = render_step_edge_image(&cam_pose, &assumed_zero_z);
        let cfg = LocalTrackerConfig {
            window_half_len_mm: 24.0,
            ..LocalTrackerConfig::default()
        };

        let out0 =
            track_local_edge(&img, &assumed_zero_z, &cam_pose, &prior, 78.0, None, &cfg).unwrap();
        let outz =
            track_local_edge(&img, &assumed_with_z, &cam_pose, &prior, 78.0, None, &cfg).unwrap();
        let c0 = out0.observation.unwrap().covariance.unwrap();
        let cz = outz.observation.unwrap().covariance.unwrap();

        assert!(
            cz.var_lat_mm2 > c0.var_lat_mm2,
            "table_z_sigma_mm should increase var_lat_mm2 on off-axis ray: {} vs {}",
            cz.var_lat_mm2,
            c0.var_lat_mm2
        );
        assert!(
            cz.cov_lat_yaw.abs() > 1e-9,
            "asymmetric arc centroid should produce nonzero cov_lat_yaw, got {}",
            cz.cov_lat_yaw
        );
        let det = cz.var_lat_mm2 * cz.var_yaw_deg2 - cz.cov_lat_yaw * cz.cov_lat_yaw;
        assert!(
            det > 0.0,
            "2x2 task covariance must be positive definite: det={det}"
        );
        assert!(cz.measurement_sigma_yaw_deg > 0.0);
    }
}
