//! The cold start's oriented chamfer search over `(x, y, yaw)` on the support plane: the
//! oriented distance transform of the image edges, the detection samples of the model, the
//! hidden-line test, and the masked mean cost of a hypothesis.

use nalgebra::{Isometry3, Point3, Rotation2, Translation3, UnitQuaternion, Vector2, Vector3};
use vg_core::{AssumedCalibration, CameraCalibration, DepthRaster, ObjectModel, ObjectProposal};
use vision_metrology::Image;

use super::edges::Sample;
use super::occluders::OccluderDepthMap;
use super::{
    Cam, DetectFrame, ObjectTrackerConfig, SupportPlaneHint, least_distance_of_two_parts_m,
};
use crate::error::Result;

pub(super) struct OrientedDistance {
    width: usize,
    height: usize,
    /// Truncated distance to the nearest edge pixel, per orientation bin (4 bins over 180°).
    bins: [Vec<f32>; 4],
}

const DT_CAP: f32 = 10.0;

fn orientation_bin(angle: f64) -> usize {
    let a = angle.rem_euclid(std::f64::consts::PI);
    let b = ((a / (std::f64::consts::PI / 4.0)) + 0.5).floor() as usize;
    b % 4
}

// Kept out of line: inlined (four times) into `search_hypotheses` the passes run ~2.8 ms
// slower per 640 × 480 frame (g7_hot_paths detect cases), as they did before the split.
#[inline(never)]
fn distance_transform(edges: &[bool], w: usize, h: usize) -> Vec<f32> {
    let mut d: Vec<f32> = edges
        .iter()
        .map(|&e| if e { 0.0 } else { DT_CAP })
        .collect();
    let (a, b) = (1.0_f32, std::f32::consts::SQRT_2);
    for y in 0..h {
        for x in 0..w {
            let i = y * w + x;
            let mut v = d[i];
            if x > 0 {
                v = v.min(d[i - 1] + a);
            }
            if y > 0 {
                v = v.min(d[i - w] + a);
                if x > 0 {
                    v = v.min(d[i - w - 1] + b);
                }
                if x + 1 < w {
                    v = v.min(d[i - w + 1] + b);
                }
            }
            d[i] = v;
        }
    }
    for y in (0..h).rev() {
        for x in (0..w).rev() {
            let i = y * w + x;
            let mut v = d[i];
            if x + 1 < w {
                v = v.min(d[i + 1] + a);
            }
            if y + 1 < h {
                v = v.min(d[i + w] + a);
                if x + 1 < w {
                    v = v.min(d[i + w + 1] + b);
                }
                if x > 0 {
                    v = v.min(d[i + w - 1] + b);
                }
            }
            d[i] = v.min(DT_CAP);
        }
    }
    d
}

pub(super) fn oriented_distance(img: &Image<u8>, min_grad: f64) -> OrientedDistance {
    let (w, h) = (img.width(), img.height());
    let d = img.data();
    let p = |x: usize, y: usize| f64::from(d[y * w + x]);
    let mut gx = vec![0.0; w * h];
    let mut gy = vec![0.0; w * h];
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            gx[y * w + x] = (p(x + 1, y - 1) + 2.0 * p(x + 1, y) + p(x + 1, y + 1)
                - p(x - 1, y - 1)
                - 2.0 * p(x - 1, y)
                - p(x - 1, y + 1))
                / 8.0;
            gy[y * w + x] = (p(x - 1, y + 1) + 2.0 * p(x, y + 1) + p(x + 1, y + 1)
                - p(x - 1, y - 1)
                - 2.0 * p(x, y - 1)
                - p(x + 1, y - 1))
                / 8.0;
        }
    }
    let mag = |i: usize| gx[i].hypot(gy[i]);
    let mut edge_bins: [Vec<bool>; 4] = std::array::from_fn(|_| vec![false; w * h]);
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            let i = y * w + x;
            let m = mag(i);
            if m < min_grad {
                continue;
            }
            // Non-maximum suppression along the quantised gradient direction.
            let g_angle = gy[i].atan2(gx[i]);
            let (dx, dy): (isize, isize) = match orientation_bin(g_angle) {
                0 => (1, 0),
                1 => (1, 1),
                2 => (0, 1),
                _ => (-1, 1),
            };
            let j1 = i.wrapping_add_signed(dy * w.cast_signed() + dx);
            let j2 = i.wrapping_add_signed(-(dy * w.cast_signed() + dx));
            if m < mag(j1) || m < mag(j2) {
                continue;
            }
            // Edge direction is perpendicular to the gradient.
            let bin = orientation_bin(g_angle + std::f64::consts::FRAC_PI_2);
            edge_bins[bin][i] = true;
        }
    }
    OrientedDistance {
        width: w,
        height: h,
        bins: edge_bins.map(|e| distance_transform(&e, w, h)),
    }
}

impl OrientedDistance {
    pub(super) fn cost(&self, u: [f64; 2], edge_angle: f64) -> f32 {
        if u[0] < 0.0
            || u[1] < 0.0
            || u[0] > (self.width - 1) as f64
            || u[1] > (self.height - 1) as f64
        {
            return DT_CAP;
        }
        let i = (u[1].round() as usize) * self.width + u[0].round() as usize;
        let b = orientation_bin(edge_angle);
        self.bins[b][i]
            .min(self.bins[(b + 1) % 4][i] + 2.0)
            .min(self.bins[(b + 3) % 4][i] + 2.0)
    }
}

/// Top-surface edge samples (object frame) with their tangents, for chamfer scoring.
pub(super) fn detection_samples(model: &ObjectModel, spacing_m: f64) -> Vec<Sample> {
    let mut out = Vec::new();
    for chain in &model.edges {
        for (a, b) in chain.segments() {
            if a.z < 0.5e-3 && b.z < 0.5e-3 {
                continue;
            }
            push_segment_samples(&mut out, a, b, spacing_m);
        }
    }
    out
}

/// Occluding-contour samples (object frame) of a mesh-derived model for the chamfer scoring
/// of one yaw hypothesis: contours depend on the view, so they are those seen from the camera
/// with the object at the centre of the search area, turned by `rot`. Empty for models
/// without contours.
fn detection_view_samples(
    model: &ObjectModel,
    hint: &SupportPlaneHint,
    world_se3_camera: &Isometry3<f64>,
    rot: &UnitQuaternion<f64>,
    spacing_m: f64,
) -> Vec<Sample> {
    let mut out = Vec::new();
    if let Some(contours) = &model.occluding_contours {
        let world_se3_hypothesis = Isometry3::from_parts(
            Translation3::new(
                hint.search_center_m[0],
                hint.search_center_m[1],
                hint.world_z_m,
            ),
            *rot,
        );
        let eye_obj = world_se3_hypothesis
            .inverse_transform_point(&Point3::from(world_se3_camera.translation.vector))
            .coords;
        for (a, b) in contours.segments_seen_from(&eye_obj) {
            push_segment_samples(&mut out, a, b, spacing_m);
        }
    }
    out
}

/// Depth raster of the model at the search-centre hypothesis of one yaw, and that
/// hypothesis as `camera_se3_object`, for hidden-line removal of the chamfer samples.
fn hidden_line_raster(
    model: &ObjectModel,
    cam: &Cam,
    cam_se3_world: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    rot: &UnitQuaternion<f64>,
) -> (DepthRaster, Isometry3<f64>) {
    let cam_se3_hyp = cam_se3_world
        * Isometry3::from_parts(
            Translation3::new(
                hint.search_center_m[0],
                hint.search_center_m[1],
                hint.world_z_m,
            ),
            *rot,
        );
    let mut raster = DepthRaster::new(cam.raster(0.5));
    raster.rasterize(&cam_se3_hyp, &model.positions_obj_m, &model.triangles, 0.02);
    (raster, cam_se3_hyp)
}

fn push_segment_samples(out: &mut Vec<Sample>, a: Vector3<f64>, b: Vector3<f64>, spacing_m: f64) {
    let t = b - a;
    let n = ((t.norm() / spacing_m).floor() as usize).max(1);
    for i in 0..n {
        let f = (i as f64 + 0.5) / n as f64;
        out.push(Sample {
            x_obj: a + t * f,
            tangent_obj: t,
            bright_obj: None,
        });
    }
}

/// Pose hypotheses of the oriented chamfer search on the support plane.
#[derive(Clone, Debug, PartialEq)]
pub struct ObjectSearchResult {
    /// Hypotheses kept after non-maximum suppression (`world_se3_object` on the support
    /// plane, assumed world), best chamfer score first, at most
    /// [`ObjectTrackerConfig::detect_refine_top`]. As many follow from the places where a second
    /// part can be.
    pub seeds_world_se3_object: Vec<Isometry3<f64>>,
    /// Chamfer hypotheses evaluated.
    pub hypotheses: usize,
    /// [`SupportPlaneHint::axes_yaw_rad`] of the search. The refinement steps along the same axes.
    pub axes_yaw_rad: f64,
}

/// The search half of [`detect_object_pose`](super::detect_object_pose): an oriented chamfer search over `(x, y, yaw)` on
/// the support plane of `hint`, optionally restricted to an image-space `region`.
///
/// With a region, the hint area is first clipped to the back-projection of the region's
/// outline onto the support plane, and only positions whose projected model centre lies
/// inside the region are scored. Without one, the search is exactly the one
/// [`detect_object_pose`](super::detect_object_pose) has always run.
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn search_object_hypotheses(
    img: &Image<u8>,
    assumed: &AssumedCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    region: Option<&ObjectProposal>,
    cfg: &ObjectTrackerConfig,
) -> Result<ObjectSearchResult> {
    search_object_hypotheses_in(
        img,
        &assumed.inner().eye_in_hand,
        model,
        world_se3_camera,
        hint,
        region,
        cfg,
    )
}

/// [`search_object_hypotheses`] for an arbitrary camera (see [`track_object_pose_in`](super::track_object_pose_in)).
///
/// # Errors
/// Propagates camera-model construction errors.
pub fn search_object_hypotheses_in(
    img: &Image<u8>,
    camera: &CameraCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    region: Option<&ObjectProposal>,
    cfg: &ObjectTrackerConfig,
) -> Result<ObjectSearchResult> {
    let frame = DetectFrame::new(img, camera, model, world_se3_camera, cfg, None)?;
    Ok(search_hypotheses(&frame, hint, region))
}

/// The oriented chamfer search of [`search_object_hypotheses_in`]. With predicted occluders
/// (`frame.mask`, G8) it skips, at every hypothesis, the chamfer samples they hide: those are
/// neither scored against an image edge nor counted in the hypothesis' mean cost, so the edges
/// of the arm or a held plate cannot pull a hypothesis onto them, and a hypothesis with less
/// than `mask.min_visible_fraction` of its samples unmasked gets the worst cost. Without a mask
/// this is exactly the unmasked search.
#[allow(clippy::too_many_lines)]
pub(super) fn search_hypotheses(
    frame: &DetectFrame<'_>,
    hint: &SupportPlaneHint,
    region: Option<&ObjectProposal>,
) -> ObjectSearchResult {
    let &DetectFrame {
        img,
        ref cam,
        model,
        world_se3_camera,
        cfg,
        mask,
    } = frame;
    let depth_map = mask
        .filter(|m| !m.occluders.is_empty())
        .map(|m| OccluderDepthMap::build(cam, m));
    let cam_se3_world = world_se3_camera.inverse();
    let period = std::f64::consts::TAU / f64::from(model.symmetry.order());

    let pinhole = |p: &Vector3<f64>| -> Option<[f64; 2]> {
        (p.z > 1e-3).then(|| [cam.fx * p.x / p.z + cam.cx, cam.fy * p.y / p.z + cam.cy])
    };

    // The search box on the support plane: the hint area, clipped to the region's footprint. Its
    // coordinates are along the axes of the area.
    let axes = Rotation2::new(hint.axes_yaw_rad);
    let (center, half) = match region {
        None => (area_center(hint), hint.search_half_extent_m),
        Some(r) => match region_footprint(cam, world_se3_camera, hint, r) {
            Some(b) => b,
            // The region does not meet the support plane inside the hint area.
            None => {
                return ObjectSearchResult {
                    seeds_world_se3_object: Vec::new(),
                    hypotheses: 0,
                    axes_yaw_rad: hint.axes_yaw_rad,
                };
            }
        },
    };
    let dt = oriented_distance(img, cfg.min_gradient * 1.5);
    let samples = detection_samples(model, 3e-3);
    let centre_obj = model.center_obj_m().coords;

    let nx = ((2.0 * half[0] / cfg.detect_step_m).floor() as usize) + 1;
    let ny = ((2.0 * half[1] / cfg.detect_step_m).floor() as usize) + 1;
    let mut scored: Vec<(f32, f64, f64, f64)> = Vec::with_capacity(nx * ny * cfg.detect_yaw_steps);
    for k in 0..cfg.detect_yaw_steps {
        let yaw = hint.axes_yaw_rad + period * k as f64 / cfg.detect_yaw_steps as f64;
        let rot = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw);
        let view = detection_view_samples(model, hint, world_se3_camera, &rot, 3e-3);
        let hidden = cfg
            .detect_hidden_lines
            .then(|| hidden_line_raster(model, cam, &cam_se3_world, hint, &rot));
        let rotated: Vec<(Vector3<f64>, Vector3<f64>)> = samples
            .iter()
            .chain(&view)
            .filter(|s| {
                hidden.as_ref().is_none_or(|(raster, cam_se3_hyp)| {
                    let xc = cam_se3_hyp.transform_point(&Point3::from(s.x_obj)).coords;
                    raster.is_unoccluded(&xc, 1.5e-3 + 0.004 * xc.z)
                })
            })
            .map(|s| (rot * s.x_obj, rot * s.tangent_obj))
            .collect();
        let centre_rot = rot * centre_obj;
        for iy in 0..ny {
            let along_y = center[1] - half[1] + iy as f64 * cfg.detect_step_m;
            for ix in 0..nx {
                let along_x = center[0] - half[0] + ix as f64 * cfg.detect_step_m;
                let at = axes * Vector2::new(along_x, along_y);
                let origin = Vector3::new(at.x, at.y, hint.world_z_m);
                if let Some(r) = region {
                    let pc = cam_se3_world * Point3::from(origin + centre_rot);
                    if !cam
                        .project(&pc.coords)
                        .is_some_and(|u| r.contains(u[0], u[1]))
                    {
                        continue;
                    }
                }
                let mut cost = 0.0_f32;
                let mut used = 0_usize;
                for (p, t) in &rotated {
                    let pw = origin + p;
                    let pc = cam_se3_world * Point3::from(pw);
                    let tc = cam_se3_world.rotation * t;
                    let u = pinhole(&pc.coords);
                    if let (Some(map), Some(u)) = (&depth_map, u)
                        && map.hides(u, pc.z)
                    {
                        continue;
                    }
                    let c = match (u, pinhole(&(pc.coords + tc * (1e-3 / t.norm().max(1e-12))))) {
                        (Some(u), Some(v)) => dt.cost(u, (v[1] - u[1]).atan2(v[0] - u[0])),
                        _ => DT_CAP,
                    };
                    cost += c;
                    used += 1;
                }
                let mean = hypothesis_mean_cost(
                    cost,
                    used,
                    rotated.len(),
                    mask.map(|m| m.min_visible_fraction),
                );
                scored.push((mean, at.x, at.y, yaw));
            }
        }
    }
    let hypotheses = scored.len();
    scored.sort_by(|a, b| a.0.total_cmp(&b.0));

    // The best hypotheses after non-maximum suppression in (x, y, yaw mod period), among those that
    // `allowed` lets through.
    let best = |allowed: &dyn Fn(f64, f64) -> bool| {
        let mut picked: Vec<(f64, f64, f64)> = Vec::new();
        for &(_, x, y, yaw) in scored.iter().filter(|s| allowed(s.1, s.2)) {
            if picked.len() >= cfg.detect_refine_top {
                break;
            }
            let far = picked.iter().all(|&(px, py, pyaw)| {
                let dyaw = (yaw - pyaw).rem_euclid(period);
                let dyaw = dyaw.min(period - dyaw);
                (x - px).hypot(y - py) > 0.010 || dyaw > 20f64.to_radians()
            });
            if far {
                picked.push((x, y, yaw));
            }
        }
        picked
    };
    let mut picked = best(&|_, _| true);
    // All of them can lie on one of two equal parts. The best ones far enough away from the first to
    // be a part of their own join them, so that the verdict sees both parts.
    let beside_m = least_distance_of_two_parts_m(model);
    if let Some(&(x0, y0, _)) = picked.first() {
        let beside = |x: f64, y: f64| (x - x0).hypot(y - y0) >= beside_m;
        for seed in best(&beside) {
            if !picked.contains(&seed) {
                picked.push(seed);
            }
        }
    }
    ObjectSearchResult {
        seeds_world_se3_object: picked
            .iter()
            .map(|&(x, y, yaw)| {
                Isometry3::from_parts(
                    Translation3::new(x, y, hint.world_z_m),
                    UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw),
                )
            })
            .collect(),
        hypotheses,
        axes_yaw_rad: hint.axes_yaw_rad,
    }
}

/// Centre of the hint area along the area's own axes.
fn area_center(hint: &SupportPlaneHint) -> [f64; 2] {
    let axes = Rotation2::new(hint.axes_yaw_rad);
    axes.inverse_transform_vector(&Vector2::from(hint.search_center_m))
        .into()
}

/// Axis-aligned support-plane box (centre, half extents) of `region`'s outline back-projected
/// through the assumed camera onto the plane `z = hint.world_z_m`, clipped to the hint area.
/// `None` when the outline misses the plane or the hint area.
fn region_footprint(
    cam: &Cam,
    world_se3_camera: &Isometry3<f64>,
    hint: &SupportPlaneHint,
    region: &ObjectProposal,
) -> Option<([f64; 2], [f64; 2])> {
    let axes = Rotation2::new(hint.axes_yaw_rad);
    let area = area_center(hint);
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for [u, v] in region.outline_px() {
        let ray = cam
            .model
            .backproject_pixel(&nalgebra::Point2::new(u, v))
            .direction;
        let d = world_se3_camera.rotation * ray;
        let o = world_se3_camera.translation.vector;
        if d.z.abs() < 1e-9 {
            return None;
        }
        let t = (hint.world_z_m - o.z) / d.z;
        if t <= 0.0 {
            return None;
        }
        let p = axes.inverse_transform_vector(&(o + d * t).xy());
        for i in 0..2 {
            lo[i] = lo[i].min(p[i]);
            hi[i] = hi[i].max(p[i]);
        }
    }
    let mut center = [0.0; 2];
    let mut half = [0.0; 2];
    for i in 0..2 {
        let a = lo[i].max(area[i] - hint.search_half_extent_m[i]);
        let b = hi[i].min(area[i] + hint.search_half_extent_m[i]);
        if b < a || a.is_nan() || b.is_nan() {
            return None;
        }
        center[i] = 0.5 * (a + b);
        half[i] = 0.5 * (b - a);
    }
    Some((center, half))
}

/// Mean chamfer cost of one search hypothesis: `cost` summed over the `used` (unmasked)
/// samples of `total`. With a mask (`min_visible_fraction` set) a hypothesis that shows fewer
/// than that share of its samples gets the worst cost ([`DT_CAP`]), so a pose cannot win the
/// search by hiding behind the predicted robot.
fn hypothesis_mean_cost(
    cost: f32,
    used: usize,
    total: usize,
    min_visible_fraction: Option<f64>,
) -> f32 {
    let too_hidden = min_visible_fraction.is_some_and(|f| (used as f64) < f * total as f64);
    if too_hidden {
        DT_CAP
    } else {
        cost / used.max(1) as f32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_hypothesis_showing_too_little_gets_the_worst_chamfer_cost() {
        // 39 of 100 samples unmasked with a 40 % floor: the worst cost, however good they fit.
        assert_eq!(hypothesis_mean_cost(0.0, 39, 100, Some(0.4)), DT_CAP);
        assert!((hypothesis_mean_cost(4.0, 40, 100, Some(0.4)) - 0.1).abs() < 1e-6);
        // Without a mask there is no floor; the mean is over the samples used.
        assert!((hypothesis_mean_cost(3.9, 39, 100, None) - 0.1).abs() < 1e-6);
        assert!((hypothesis_mean_cost(0.0, 0, 0, None)).abs() < 1e-9);
    }

    #[test]
    fn distance_transform_is_zero_on_edges_and_grows_away() {
        let w = 9;
        let mut e = vec![false; w * w];
        e[4 * w + 4] = true;
        let d = distance_transform(&e, w, w);
        assert!(d[4 * w + 4].abs() < 1e-6);
        assert!((d[4 * w + 6] - 2.0).abs() < 1e-6);
        assert!(d[0] > 5.0);
    }
}
