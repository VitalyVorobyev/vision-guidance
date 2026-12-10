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

#[cfg(test)]
mod tests {
    use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};

    use super::visible_model_edge_samples;
    use crate::object_model::{ObjectModel, ObjectPrimitive, WorkpieceAssetId};
    use crate::projection::tests::pinhole;

    /// The camera `dist` m above the object frame's origin, looking down its `-Z` (the object's
    /// top faces the camera), or below it looking up (`from_below`).
    fn view(dist: f64, from_below: bool) -> Isometry3<f64> {
        let rot = if from_below {
            UnitQuaternion::identity()
        } else {
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI)
        };
        Isometry3::from_parts(Translation3::new(0.0, 0.0, dist), rot)
    }

    fn cap_of(model: &ObjectModel) -> (Vector3<f64>, f64, f64) {
        model
            .primitives
            .iter()
            .map(
                |ObjectPrimitive::SphereCap {
                     center_obj_m,
                     radius_m,
                     z_min_m,
                     ..
                 }| (*center_obj_m, *radius_m, *z_min_m),
            )
            .next()
            .expect("the dome fixture has a spherical cap")
    }

    #[test]
    fn samples_are_in_view_spaced_and_capped_by_the_budget() {
        let model = ObjectModel::builtin(WorkpieceAssetId::DomeFixture);
        let cam = pinhole();
        let pose = view(0.3, false);
        let dense = visible_model_edge_samples(model, &cam, &pose, 4.0, 4000);
        assert!(dense.len() > 100, "{}", dense.len());
        for s in &dense {
            let u = cam
                .project(&(pose.transform_vector(&s.x_obj) + pose.translation.vector))
                .unwrap();
            assert!(cam.inside(u, 0.0), "{u:?}");
            assert!(s.tangent_obj.norm() > 0.0);
        }
        // A wider spacing gives fewer samples; a small budget caps them (plus at most one
        // sample per chain from the half-spacing phase).
        let sparse = visible_model_edge_samples(model, &cam, &pose, 12.0, 4000);
        assert!(
            sparse.len() * 2 < dense.len(),
            "{} vs {}",
            sparse.len(),
            dense.len()
        );
        let capped = visible_model_edge_samples(model, &cam, &pose, 4.0, 60);
        let chains = model.edges.len() + model.primitives.len() + 1;
        assert!(
            capped.len() <= 60 + chains,
            "{} > 60 + {chains}",
            capped.len()
        );
        // Deterministic, in a stable order.
        assert_eq!(
            dense,
            visible_model_edge_samples(model, &cam, &pose, 4.0, 4000)
        );
    }

    #[test]
    fn the_cap_silhouette_lies_on_the_sphere_and_the_plate_hides_it_from_below() {
        let model = ObjectModel::builtin(WorkpieceAssetId::DomeFixture);
        let cam = pinhole();
        let (c, r, z_min) = cap_of(model);
        // The silhouette is walked along chords of a 96-gon: within the chord sag of the sphere,
        // above the cap's base rim (a crease chain of its own).
        let sag = r * (1.0 - (std::f64::consts::PI / 96.0).cos()) + 1e-9;
        let on_cap = |s: &super::ModelEdgeSample| {
            let d = (s.x_obj - c).norm();
            d <= r + 1e-9 && d >= r - sag && s.x_obj.z >= z_min + 1e-3
        };
        // From above (slightly off-axis so the silhouette is not the cap's base circle).
        let above = Isometry3::from_parts(
            Translation3::new(0.02, -0.01, 0.3),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        );
        let top = visible_model_edge_samples(model, &cam, &above, 4.0, 4000);
        let n_cap = top.iter().filter(|s| on_cap(s)).count();
        assert!(n_cap > 10, "{n_cap} cap silhouette samples from above");
        // From below, the opaque plate hides the cap and every top-face chain.
        let below = visible_model_edge_samples(model, &cam, &view(0.3, true), 4.0, 4000);
        assert_eq!(below.iter().filter(|s| on_cap(s)).count(), 0);
        let z_top = top
            .iter()
            .map(|s| s.x_obj.z)
            .fold(f64::NEG_INFINITY, f64::max);
        let z_below = below
            .iter()
            .map(|s| s.x_obj.z)
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(z_below < z_top - 1e-3, "{z_below} vs {z_top}");
    }

    #[test]
    fn occluding_contours_add_samples_on_a_mesh_derived_model() {
        let model = ObjectModel::builtin(WorkpieceAssetId::TurnedHousing);
        assert!(model.occluding_contours.is_some());
        let cam = pinhole();
        // An oblique view, so the round body has an outline that is not a crease.
        let pose = Isometry3::from_parts(
            Translation3::new(0.0, 0.0, 0.35),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), 2.3),
        );
        let with = visible_model_edge_samples(model, &cam, &pose, 6.0, 4000);
        let mut bare = model.clone();
        bare.occluding_contours = None;
        let without = visible_model_edge_samples(&bare, &cam, &pose, 6.0, 4000);
        assert!(
            with.len() > without.len() + 10,
            "{} with contours, {} without",
            with.len(),
            without.len()
        );
        // The crease samples come first, unchanged by the contours.
        assert_eq!(with[..without.len()], without[..]);
    }
}
