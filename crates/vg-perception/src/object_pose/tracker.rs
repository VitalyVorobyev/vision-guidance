//! The frame-to-frame edge tracker: visible model edges searched along their image normals,
//! an IRLS Gauss–Newton solve on SE(3), its covariance and the Studio overlay.

use nalgebra::{Isometry3, Matrix6, Translation3, UnitQuaternion, Vector3, Vector6};
use vg_core::{AssumedCalibration, CameraCalibration, DepthRaster, ObjectModel, ObjectTrackState};
use vision_metrology::Image;

use super::covariance::{ModelTolerance, floor_covariance, widen};
use super::edges::{
    Sample, expected_polarity, image_normal, pixel_jacobian, search_normal, visible_samples_masked,
    with_polarity,
};
use super::{Cam, ObjectPoseOverlay, ObjectTrackOutcome, ObjectTrackerConfig, OcclusionMask};
use crate::error::Result;
use crate::util::upper_median_in_place;

fn skew_mul(v: &Vector3<f64>, row: &[f64; 3]) -> [f64; 3] {
    // row · (−[v]×) = (v × row)ᵀ … returned as the coefficients on δθ.
    let r = Vector3::new(row[0], row[1], row[2]);
    let c = v.cross(&r);
    [c.x, c.y, c.z]
}

struct Measured {
    sample: Sample,
    u0: [f64; 2],
    normal: [f64; 2],
    cands: Vec<(f64, f64)>,
}

fn apply_left(t: &Isometry3<f64>, d: &Vector6<f64>) -> Isometry3<f64> {
    let rot = UnitQuaternion::from_scaled_axis(Vector3::new(d[3], d[4], d[5]));
    let trans = rot * t.translation.vector + Vector3::new(d[0], d[1], d[2]);
    Isometry3::from_parts(Translation3::from(trans), rot * t.rotation)
}

/// Least share of the largest eigenvalue of the information matrix that the smallest one must have
/// (no unit). Below it the matrix counts as singular. Rounding leaves about 1e-16 where the image
/// says nothing, and the inverse then has variances of any size and sign; 1e-12 keeps four digits.
/// For a part less than half a metre away it stands for a standard deviation of tens of metres or
/// radians, so a pose that the image fixes, however weakly, is far above it.
const LEAST_INFORMATION_SHARE: f64 = 1e-12;

/// The inverse of the information matrix `info` of the pose, or `None` if the matched edges leave a
/// direction of the pose open, so that nothing is known about its error.
fn inverse_information(info: &Matrix6<f64>) -> Option<Matrix6<f64>> {
    let eigenvalues = info.symmetric_eigenvalues();
    (eigenvalues.min() > LEAST_INFORMATION_SHARE * eigenvalues.max())
        .then(|| info.try_inverse())
        .flatten()
}

/// Refine `prior_cam_se3_obj` against edges in the eye-in-hand image `img` (see the module
/// docs). Uses only the `assumed` eye-in-hand camera calibration.
///
/// # Errors
/// [`PerceptionError::MissingRole`](crate::PerceptionError::MissingRole) without a
/// wrist camera, and camera-model construction errors.
pub fn track_object_pose(
    img: &Image<u8>,
    assumed: &AssumedCalibration,
    model: &ObjectModel,
    prior_cam_se3_obj: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
) -> Result<ObjectTrackOutcome> {
    track_object_pose_in(img, assumed.wrist_camera()?, model, prior_cam_se3_obj, cfg)
}

/// [`track_object_pose`] for an arbitrary camera: `camera` is the *assumed* calibration of
/// whichever camera produced `img` (wrist or static); `prior_cam_se3_obj` and the result
/// are in that camera's frame.
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn track_object_pose_in(
    img: &Image<u8>,
    camera: &CameraCalibration,
    model: &ObjectModel,
    prior_cam_se3_obj: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
) -> Result<ObjectTrackOutcome> {
    let cam = Cam::new(camera)?;
    Ok(track_with_cam(
        img,
        &cam,
        model,
        prior_cam_se3_obj,
        cfg,
        cfg.passes,
    ))
}

/// [`track_object_pose_in`] with predicted occluders (G8, ADR 0018): model-edge samples whose
/// line of sight passes through an occluder of `mask` (grown by its margins) are dropped
/// before the normal search. The inlier ratio is over the unmasked samples, the covariance
/// comes from the reduced normal equations, and the outcome reports the masked count and the
/// visible fraction. Below `mask.min_visible_fraction` (or `cfg.min_samples` unmasked samples
/// after masking) the outcome is `Lost` with [`ObjectTrackOutcome::occluded`] set.
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn track_object_pose_masked_in(
    img: &Image<u8>,
    camera: &CameraCalibration,
    model: &ObjectModel,
    prior_cam_se3_obj: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
    mask: &OcclusionMask,
) -> Result<ObjectTrackOutcome> {
    let cam = Cam::new(camera)?;
    Ok(track_with_cam_masked(
        img,
        &cam,
        model,
        prior_cam_se3_obj,
        cfg,
        cfg.passes,
        Some(mask),
    ))
}

fn track_with_cam(
    img: &Image<u8>,
    cam: &Cam,
    model: &ObjectModel,
    prior: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
    passes: usize,
) -> ObjectTrackOutcome {
    track_with_cam_masked(img, cam, model, prior, cfg, passes, None)
}

#[allow(clippy::too_many_lines)]
pub(super) fn track_with_cam_masked(
    img: &Image<u8>,
    cam: &Cam,
    model: &ObjectModel,
    prior: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
    passes: usize,
    mask: Option<&OcclusionMask>,
) -> ObjectTrackOutcome {
    let mut pose = *prior;
    let mut last = None;
    // Zero passes would leave no outcome to return.
    let passes = passes.max(1);
    for pass in 0..passes {
        let radius = (cfg.search_radius_px * 0.5_f64.powi(pass as i32)).max(cfg.refine_radius_px);
        let (samples, in_image, masked_px) = visible_samples_masked(model, cam, &pose, cfg, mask);
        let n_masked = masked_px.len();
        let to_cam =
            |t: &Isometry3<f64>, p: &Vector3<f64>| t.transform_vector(p) + t.translation.vector;
        let measured: Vec<Measured> = samples
            .iter()
            .filter_map(|s| {
                let xc = to_cam(&pose, &s.x_obj);
                let tc = pose.transform_vector(&s.tangent_obj);
                let (u0, normal) = image_normal(cam, &xc, &tc)?;
                if !cam.inside(u0, 2.0) {
                    return None;
                }
                let bright_c = s.bright_obj.map(|b| pose.transform_vector(&b));
                let polarity = expected_polarity(cam, &xc, bright_c, u0, normal);
                let cands = with_polarity(
                    search_normal(img, u0, normal, radius, cfg.min_gradient),
                    polarity,
                );
                Some(Measured {
                    sample: *s,
                    u0,
                    normal,
                    cands,
                })
            })
            .collect();

        let n_model = samples.len();
        let mut weights = vec![0.0; measured.len()];
        let mut residuals = vec![0.0; measured.len()];
        let mut scale = cfg.min_scale_px;
        let mut info = Matrix6::<f64>::zeros();
        for it in 0..cfg.iterations {
            // Associate and linearise.
            let mut rows: Vec<([f64; 6], f64, usize)> = Vec::with_capacity(measured.len());
            for (i, m) in measured.iter().enumerate() {
                residuals[i] = f64::INFINITY;
                if m.cands.is_empty() {
                    continue;
                }
                let xc = to_cam(&pose, &m.sample.x_obj);
                let Some(u) = cam.project(&xc) else { continue };
                let Some(j) = pixel_jacobian(cam, &xc) else {
                    continue;
                };
                let best = m
                    .cands
                    .iter()
                    .map(|&(off, _)| {
                        let mx = m.u0[0] + off * m.normal[0];
                        let my = m.u0[1] + off * m.normal[1];
                        m.normal[0] * (mx - u[0]) + m.normal[1] * (my - u[1])
                    })
                    .min_by(|a, b| a.abs().total_cmp(&b.abs()))
                    .unwrap_or(f64::INFINITY);
                residuals[i] = best;
                let g = [
                    m.normal[0] * j[0][0] + m.normal[1] * j[1][0],
                    m.normal[0] * j[0][1] + m.normal[1] * j[1][1],
                    m.normal[0] * j[0][2] + m.normal[1] * j[1][2],
                ];
                let rot = skew_mul(&xc, &g);
                rows.push(([g[0], g[1], g[2], rot[0], rot[1], rot[2]], best, i));
            }
            let mut abs: Vec<f64> = rows.iter().map(|r| r.1.abs()).collect();
            let med = if abs.is_empty() {
                0.0
            } else {
                upper_median_in_place(&mut abs)
            };
            scale = (1.4826 * med).max(cfg.min_scale_px);
            let mut h = Matrix6::<f64>::zeros();
            let mut b = Vector6::<f64>::zeros();
            weights.fill(0.0);
            for (a, r, i) in &rows {
                let x = r.abs() / scale;
                let w = if it == 0 {
                    if x <= cfg.huber_k {
                        1.0
                    } else {
                        cfg.huber_k / x
                    }
                } else if x < cfg.tukey_c {
                    let q = 1.0 - (x / cfg.tukey_c).powi(2);
                    q * q
                } else {
                    0.0
                };
                weights[*i] = w;
                if w <= 0.0 {
                    continue;
                }
                let av = Vector6::from_row_slice(a);
                h += av * av.transpose() * w;
                b += av * (w * r);
            }
            info = h;
            let damped = h + Matrix6::identity() * (1e-9 + 1e-6 * h.trace() / 6.0);
            let Some(delta) = damped.lu().solve(&b) else {
                break;
            };
            let mut d = delta;
            let dp = Vector3::new(d[0], d[1], d[2]).norm();
            let dr = Vector3::new(d[3], d[4], d[5]).norm();
            let shrink = (0.02 / dp.max(1e-12)).min(0.17 / dr.max(1e-12)).min(1.0);
            d *= shrink;
            pose = apply_left(&pose, &d);
            if dp < 1e-6 && dr < 1e-6 {
                break;
            }
        }

        // Statistics at the final pose of this pass.
        let mut wsum = 0.0;
        let mut wr2 = 0.0;
        let mut n_in = 0;
        let mut overlay = ObjectPoseOverlay::default();
        for (i, m) in measured.iter().enumerate() {
            let xc = to_cam(&pose, &m.sample.x_obj);
            let u = cam.project(&xc).unwrap_or(m.u0);
            if weights[i] > 0.0 && residuals[i].is_finite() {
                n_in += 1;
                wsum += weights[i];
                wr2 += weights[i] * residuals[i] * residuals[i];
                if overlay.inliers.len() < 200 {
                    overlay.inliers.push([
                        (u[0] + residuals[i] * m.normal[0]) as f32,
                        (u[1] + residuals[i] * m.normal[1]) as f32,
                    ]);
                }
            } else if overlay.outliers.len() < 200 {
                overlay.outliers.push([u[0] as f32, u[1] as f32]);
            }
        }
        let dof = 6.0;
        let sigma2 = if wsum > dof {
            (wr2 / (wsum - dof)).max(cfg.min_scale_px.powi(2) * 0.25)
        } else {
            scale * scale
        };
        let tol = ModelTolerance::of(model, cam.focal_px(), &pose);
        let floor = floor_covariance(
            &pose,
            widen(cfg.floor_pos_m, tol.pos_m),
            widen(cfg.floor_rot_rad, tol.rot_rad),
        );
        let cov =
            inverse_information(&info).map(|inv| inv * (cfg.covariance_scale * sigma2) + floor);
        let inlier_ratio = if in_image > 0 {
            n_in as f64 / in_image as f64
        } else {
            0.0
        };
        let residual_px = if wsum > 0.0 {
            (wr2 / wsum).sqrt()
        } else {
            f64::INFINITY
        };
        let in_view_ratio = if n_model > 0 {
            in_image as f64 / n_model as f64
        } else {
            0.0
        };
        let visible_fraction = if n_model + n_masked > 0 {
            n_model as f64 / (n_model + n_masked) as f64
        } else {
            1.0
        };
        let occluded = mask.is_some_and(|m| {
            n_masked > 0 && (visible_fraction < m.min_visible_fraction || n_model < cfg.min_samples)
        });
        let state = if occluded
            || cov.is_none()
            || in_image < cfg.min_samples
            || inlier_ratio < cfg.lost_inlier_ratio
            || in_view_ratio < cfg.lost_in_view_ratio
        {
            ObjectTrackState::Lost
        } else if inlier_ratio < cfg.degraded_inlier_ratio
            || in_view_ratio < cfg.degraded_in_view_ratio
            || residual_px > widen(cfg.degraded_residual_px, tol.px)
        {
            ObjectTrackState::Degraded
        } else {
            ObjectTrackState::Tracked
        };
        // Only the last pass's outcome is returned.
        if pass + 1 == passes {
            overlay.model_segments = model_segments(model, cam, &pose);
            overlay.masked.extend(
                masked_px
                    .iter()
                    .take(200)
                    .map(|u| [u[0] as f32, u[1] as f32]),
            );
        }
        last = Some(ObjectTrackOutcome {
            camera_se3_object: pose,
            covariance: cov,
            inlier_ratio,
            residual_px,
            n_samples: in_image,
            n_inliers: n_in,
            in_view_ratio,
            n_masked,
            visible_fraction,
            occluded,
            state,
            overlay,
        });
    }
    last.expect("at least one pass")
}

fn model_segments(model: &ObjectModel, cam: &Cam, pose: &Isometry3<f64>) -> Vec<[[f32; 2]; 2]> {
    let to_cam = |p: &Vector3<f64>| pose.transform_vector(p) + pose.translation.vector;
    let mut raster = DepthRaster::new(cam.raster(0.5));
    raster.rasterize(pose, &model.positions_obj_m, &model.triangles, 0.02);
    let mut out = Vec::new();
    for chain in &model.edges {
        for (a, b) in chain.segments() {
            let mid = to_cam(&((a + b) * 0.5));
            if !raster.is_visible(&mid, 1.5e-3 + 0.004 * mid.z) {
                continue;
            }
            if let (Some(ua), Some(ub)) = (cam.project(&to_cam(&a)), cam.project(&to_cam(&b))) {
                out.push([[ua[0] as f32, ua[1] as f32], [ub[0] as f32, ub[1] as f32]]);
            }
            if out.len() >= 800 {
                return out;
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{
        CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
    };
    use vg_core::{EdgeChain, EdgeKind};

    use super::*;

    /// A camera with 320 x 240 pixels and a focal length of 400 pixels.
    fn camera() -> CameraCalibration {
        CameraCalibration {
            params: CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                FxFyCxCy {
                    fx: 400.0,
                    fy: 400.0,
                    cx: 160.0,
                    cy: 120.0,
                },
            ),
            resolution: [320, 240],
            parent_se3_camera: Isometry3::identity(),
        }
    }

    #[test]
    fn zero_search_passes_do_not_panic() {
        let image = Image::from_vec(320, 240, vec![90_u8; 320 * 240]).unwrap();
        let cfg = ObjectTrackerConfig {
            passes: 0,
            ..ObjectTrackerConfig::default()
        };
        let model = ObjectModel::builtin(vg_core::WorkpieceAssetId::DomeFixture);
        let prior = Isometry3::translation(0.0, 0.0, 0.45);
        // Nothing to see in a grey image.
        let out = track_object_pose_in(&image, &camera(), model, &prior, &cfg).unwrap();
        assert_eq!(out.state, ObjectTrackState::Lost);
    }

    /// The image of a part that has one straight edge, 0.2 m long, 0.45 m in front of the camera and
    /// turned by `angle_rad` in the image. Every sample fits, but the part can slide along the edge
    /// and turn about it unseen: the image fixes two of the six degrees of freedom.
    #[test]
    fn a_part_with_one_straight_edge_has_no_known_covariance() {
        for angle_rad in [0.0_f64, 0.1, 0.3, 0.7, 1.2] {
            let (s, c) = angle_rad.sin_cos();
            let end = Vector3::new(-s, c, 0.0) * 0.1;
            let model = ObjectModel {
                positions_obj_m: Vec::new(),
                triangles: Vec::new(),
                face_material: Vec::new(),
                edges: vec![EdgeChain {
                    kind: EdgeKind::Crease,
                    closed: false,
                    bright_side: None,
                    points_obj_m: vec![-end, end],
                }],
                primitives: Vec::new(),
                occluding_contours: None,
                render_mesh: None,
                ..ObjectModel::builtin(vg_core::WorkpieceAssetId::DomeFixture).clone()
            };
            let image = Image::from_fn(320, 240, |x, y| {
                let across_px = (x as f64 - 160.0) * c + (y as f64 - 120.0) * s;
                (115.0 + 75.0 * across_px.clamp(-1.0, 1.0)).round() as u8
            });
            let cfg = ObjectTrackerConfig {
                sample_spacing_px: 3.0,
                ..ObjectTrackerConfig::default()
            };
            let prior = Isometry3::translation(0.0, 0.0, 0.45);
            let out = track_object_pose_in(&image, &camera(), &model, &prior, &cfg).unwrap();
            assert!(out.inlier_ratio > 0.9 && out.residual_px < 0.5, "{out:?}");
            assert_eq!(
                out.state,
                ObjectTrackState::Lost,
                "{angle_rad} rad, covariance {:?}",
                out.covariance
            );
            assert_eq!(out.covariance, None, "{angle_rad} rad");
        }
    }
}
