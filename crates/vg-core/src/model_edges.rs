//! Visible model-edge samples of an [`ObjectModel`] at a pose (G7 / G8, ADR 0016 and 0018).
//!
//! The edge tracker samples the model's edges every few pixels of image arc length at a pose:
//! crease and rim chains, the analytic silhouette of a spherical cap, and the occluding
//! contours of a mesh-derived model seen from the camera. Samples the model hides from the
//! camera (a depth raster of the model at the pose) are dropped.
//!
//! This is pure geometry: a model, a camera projection and a pose. Perception calls it with the
//! **assumed** camera and its pose estimate; evaluation calls it with the **true** camera and
//! the true pose to score what the robot really hid (ADR 0018 amendment). It lives here so that
//! evaluation never hands truth to `vg-perception`.

use nalgebra::{Isometry3, Vector3};

use crate::mesh_raster::DepthRaster;
use crate::object_model::{BrightSide, ObjectModel, ObjectPrimitive};
use crate::projection::CameraProjection;

/// One model-edge sample (object frame).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ModelEdgeSample {
    /// Sample point (m).
    pub x_obj: Vector3<f64>,
    /// Edge direction at the sample (the segment's direction, not normalised).
    pub tangent_obj: Vector3<f64>,
    /// Direction towards the brighter material of an albedo edge (`None`: no known polarity).
    pub bright_obj: Option<Vector3<f64>>,
}

/// Object-frame direction towards the bright side of a chain segment (seen from `+Z`).
fn bright_direction(side: Option<BrightSide>, tangent: &Vector3<f64>) -> Option<Vector3<f64>> {
    let left = Vector3::new(-tangent.y, tangent.x, 0.0).try_normalize(1e-12)?;
    side.map(|s| match s {
        BrightSide::Left => left,
        BrightSide::Right => -left,
    })
}

/// The edge samples of `model` at `cam_se3_obj` that the model does not hide from the camera,
/// spaced `spacing_px` apart in the image (more widely when the projected edges are longer
/// than `max_samples · spacing_px`, so there are at most about `max_samples`). Each chain is
/// walked at a fixed image arc length with the phase carried across its segments, so short
/// segments (small hole rims) are sampled too. Samples outside the image are kept; the caller
/// decides what to do with them.
#[must_use]
#[allow(clippy::too_many_lines)]
pub fn visible_model_edge_samples(
    model: &ObjectModel,
    cam: &CameraProjection,
    cam_se3_obj: &Isometry3<f64>,
    spacing_px: f64,
    max_samples: usize,
) -> Vec<ModelEdgeSample> {
    let mut raster = DepthRaster::new(cam.raster(1.0));
    raster.rasterize(cam_se3_obj, &model.positions_obj_m, &model.triangles, 0.02);
    let to_cam =
        |p: &Vector3<f64>| cam_se3_obj.transform_vector(p) + cam_se3_obj.translation.vector;
    let tol = |z: f64| 1.0e-3 + 0.002 * z;
    let visible = |xc: &Vector3<f64>| raster.is_unoccluded(xc, tol(xc.z));

    // Total projected length, to spread the sample budget.
    type Seg = (Vector3<f64>, Vector3<f64>, f64, usize, Option<BrightSide>);
    let mut segs: Vec<Seg> = Vec::new();
    let mut total_px = 0.0;
    for (chain_id, chain) in model.edges.iter().enumerate() {
        for (a, b) in chain.segments() {
            let (Some(ua), Some(ub)) = (cam.project(&to_cam(&a)), cam.project(&to_cam(&b))) else {
                continue;
            };
            let len = (ua[0] - ub[0]).hypot(ua[1] - ub[1]);
            total_px += len;
            segs.push((a, b, len, chain_id, chain.bright_side));
        }
    }
    // Silhouette of spherical caps: a circle on the sphere, recomputed for this pose.
    let obj_se3_cam = cam_se3_obj.inverse();
    for (prim_id, prim) in model.primitives.iter().enumerate() {
        let chain_id = model.edges.len() + prim_id;
        let ObjectPrimitive::SphereCap {
            center_obj_m,
            radius_m,
            z_min_m,
            ..
        } = prim;
        let c = to_cam(center_obj_m);
        let d = c.norm();
        if d <= *radius_m * 1.01 {
            continue;
        }
        let k = radius_m * radius_m / (d * d);
        let s = c * (1.0 - k);
        let rho = radius_m * (1.0 - k).sqrt();
        let a = c / d;
        let e1 = a
            .cross(&Vector3::x())
            .try_normalize(1e-9)
            .unwrap_or_else(|| a.cross(&Vector3::y()).normalize());
        let e2 = a.cross(&e1);
        let n = 96;
        let mut prev: Option<Vector3<f64>> = None;
        for i in 0..=n {
            let phi = std::f64::consts::TAU * f64::from(i) / f64::from(n);
            let p_cam = s + (e1 * phi.cos() + e2 * phi.sin()) * rho;
            let p_obj = obj_se3_cam.transform_vector(&p_cam) + obj_se3_cam.translation.vector;
            if p_obj.z < z_min_m + 0.5e-3 {
                prev = None;
                continue;
            }
            if let Some(q) = prev
                && let (Some(ua), Some(ub)) =
                    (cam.project(&to_cam(&q)), cam.project(&to_cam(&p_obj)))
            {
                let len = (ua[0] - ub[0]).hypot(ua[1] - ub[1]);
                total_px += len;
                segs.push((q, p_obj, len, chain_id, None));
            }
            prev = Some(p_obj);
        }
    }
    // Occluding contours of a mesh-derived model's smooth surfaces, for this pose (one chain:
    // the sampling phase carries across its edges).
    if let Some(contours) = &model.occluding_contours {
        let chain_id = model.edges.len() + model.primitives.len();
        let eye = obj_se3_cam.translation.vector;
        for (a, b) in contours.segments_seen_from(&eye) {
            if let (Some(ua), Some(ub)) = (cam.project(&to_cam(&a)), cam.project(&to_cam(&b))) {
                let len = (ua[0] - ub[0]).hypot(ua[1] - ub[1]);
                total_px += len;
                segs.push((a, b, len, chain_id, None));
            }
        }
    }
    #[allow(clippy::cast_precision_loss)]
    let spacing = spacing_px.max(total_px / max_samples.max(1) as f64);
    let mut out = Vec::new();
    let mut current_chain = usize::MAX;
    let mut next_at = 0.0;
    for (a, b, len, chain, side) in segs {
        if chain != current_chain {
            current_chain = chain;
            next_at = 0.5 * spacing;
        }
        let tangent = b - a;
        while next_at < len {
            let x = a + tangent * (next_at / len);
            next_at += spacing;
            if !visible(&to_cam(&x)) {
                continue;
            }
            out.push(ModelEdgeSample {
                x_obj: x,
                tangent_obj: tangent,
                bright_obj: bright_direction(side, &tangent),
            });
        }
        next_at -= len;
    }
    out
}
