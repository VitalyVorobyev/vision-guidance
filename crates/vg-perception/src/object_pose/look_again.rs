//! Where a wrist camera should stand to see the whole part after a refused start ([ADR 0016]).
//!
//! Only the centre of the part is used, no turn and no height of the unconfirmed pose. The camera
//! keeps its height and tilt.
//!
//! [ADR 0016]: ../../../docs/dev/adr/0016-3d-object-model-tracking-and-following.md

use nalgebra::{Isometry3, Point2, Point3, UnitQuaternion, Vector2, Vector3};
use vg_core::{CameraCalibration, ObjectModel};

use super::covariance::{ModelTolerance, widen};
use super::edges::{image_normal, visible_samples_masked};
use super::verify::{EdgeSupport, expected_log10_odds};
use super::{Cam, ObjectTrackerConfig, near_cyclic_order};
use crate::error::Result;

/// How far the centre of a pose that was not confirmed may be off (m). The circle that must come
/// into the image is wider than the part by this, and the centres of all poses that remain must
/// agree within it.
pub const CENTRE_ERROR_M: f64 = 0.005;
/// Distance of that circle from the image border (px).
const BORDER_PX: f64 = 10.0;

/// Why a camera beside its present place would not help.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NoBetterView {
    /// The part does not fit into the image at this height and tilt.
    PartTooLarge,
    /// The whole part is in the image already.
    InViewAlready,
    /// The whole part in the image would not tell its possible turns apart either.
    TurnsLookAlike,
}

impl NoBetterView {
    /// The reason in words.
    #[must_use]
    pub const fn describe(self) -> &'static str {
        match self {
            Self::PartTooLarge => "the whole part does not fit into the image from this height",
            Self::InViewAlready => "the whole part is in the image already",
            Self::TurnsLookAlike => "the whole part in the image could not tell its turns apart",
        }
    }
}

/// The nearest camera pose at the same height and tilt that has the whole part in the image.
/// `camera_se3_object` is the pose of a refused start whose centre holds
/// ([`centre_agreed`](super::ObjectDetectOutcome::centre_agreed)).
///
/// # Errors
/// The camera model cannot be built from its calibration.
pub fn view_of_whole_part(
    camera: &CameraCalibration,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    camera_se3_object: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
) -> Result<std::result::Result<Isometry3<f64>, NoBetterView>> {
    let cam = Cam::new(camera)?;
    let Some(shift) = sideways_shift(&cam, model, world_se3_camera, camera_se3_object) else {
        return Ok(Err(NoBetterView::PartTooLarge));
    };
    if shift.norm() < 1e-3 {
        return Ok(Err(NoBetterView::InViewAlready));
    }
    let mut view = *world_se3_camera;
    view.translation.vector += shift;
    let there = view.inverse() * world_se3_camera * camera_se3_object;
    Ok(if tells_turns_apart(&cam, model, &there, cfg) {
        Ok(view)
    } else {
        Err(NoBetterView::TurnsLookAlike)
    })
}

/// The shortest horizontal shift (world, m) of the camera that brings a level circle around the
/// centre of the part into the image. `None` if no shift does.
fn sideways_shift(
    cam: &Cam,
    model: &ObjectModel,
    world_se3_camera: &Isometry3<f64>,
    camera_se3_object: &Isometry3<f64>,
) -> Option<Vector3<f64>> {
    let centre_obj = model.center_obj_m();
    let centre = camera_se3_object * centre_obj;
    let radius_m = model
        .positions_obj_m
        .iter()
        .map(|p| (p.xy() - centre_obj.coords.xy()).norm())
        .fold(0.0, f64::max)
        + CENTRE_ERROR_M;
    let to_camera = world_se3_camera.rotation.inverse();
    let circle: Vec<Vector3<f64>> = (0..72)
        .map(|k| {
            let a = std::f64::consts::TAU * f64::from(k) / 72.0;
            centre.coords + to_camera * Vector3::new(a.cos(), a.sin(), 0.0) * radius_m
        })
        .collect();
    let (x, y) = (to_camera * Vector3::x(), to_camera * Vector3::y());
    // A point stays on the inner side of an image edge if the shift keeps to one side of a line.
    let limits: Vec<(Vector2<f64>, f64)> = inner_edges(cam)?
        .iter()
        .map(|n| {
            let nearest = circle
                .iter()
                .map(|p| n.dot(p))
                .fold(f64::INFINITY, f64::min);
            (Vector2::new(n.dot(&x), n.dot(&y)), nearest)
        })
        .collect();
    let shift = shortest_within(&limits)?;
    Some(Vector3::new(shift.x, shift.y, 0.0))
}

/// Inward normals (camera frame) of planes through the camera that hold the left, right, upper and
/// lower image edge, [`BORDER_PX`] inside of them. With lens distortion the planes lie inside the
/// curved edges.
fn inner_edges(cam: &Cam) -> Option<[Vector3<f64>; 4]> {
    let (x1, y1) = (cam.width - 1.0 - BORDER_PX, cam.height - 1.0 - BORDER_PX);
    let ray = |u: f64, v: f64| {
        let p = cam.model.backproject_pixel(&Point2::new(u, v)).direction;
        (p.z > 1e-9).then(|| Vector2::new(p.x / p.z, p.y / p.z))
    };
    // The innermost of 33 points of an edge.
    let edge = |from: [f64; 2], to: [f64; 2], axis: usize, sign: f64| {
        (0..=32).try_fold(f64::NEG_INFINITY, |most, k| {
            let t = f64::from(k) / 32.0;
            let at = |i: usize| from[i] + t * (to[i] - from[i]);
            Some((sign * ray(at(0), at(1))?[axis]).max(most))
        })
    };
    let b = BORDER_PX;
    let left = edge([b, b], [b, y1], 0, 1.0)?;
    let right = edge([x1, b], [x1, y1], 0, -1.0)?;
    let upper = edge([b, b], [x1, b], 1, 1.0)?;
    let lower = edge([b, y1], [x1, y1], 1, -1.0)?;
    Some([
        Vector3::new(1.0, 0.0, -left),
        Vector3::new(-1.0, 0.0, -right),
        Vector3::new(0.0, 1.0, -upper),
        Vector3::new(0.0, -1.0, -lower),
    ])
}

/// The shortest `s` with `g · s <= limit` for every `(g, limit)`. `None` if there is none.
fn shortest_within(limits: &[(Vector2<f64>, f64)]) -> Option<Vector2<f64>> {
    let holds = |s: &Vector2<f64>| limits.iter().all(|(g, l)| g.dot(s) <= l + 1e-9);
    // It is zero, or on one line at its nearest point, or where two lines cross.
    let on_one = limits
        .iter()
        .filter(|(g, _)| g.norm_squared() > 1e-12)
        .map(|(g, l)| g * (l / g.norm_squared()));
    let crossings = limits.iter().enumerate().flat_map(|(i, (a, la))| {
        limits[i + 1..].iter().filter_map(move |(b, lb)| {
            let det = a.x * b.y - a.y * b.x;
            (det.abs() > 1e-9).then(|| Vector2::new(la * b.y - lb * a.y, a.x * lb - b.x * la) / det)
        })
    });
    std::iter::once(Vector2::zeros())
        .chain(on_one)
        .chain(crossings)
        .filter(holds)
        .min_by(|a, b| a.norm().total_cmp(&b.norm()))
}

/// Whether the edges in the image could decide between every two turns of a near-cyclic model at
/// this pose. Other models have no such turns.
fn tells_turns_apart(
    cam: &Cam,
    model: &ObjectModel,
    pose: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
) -> bool {
    let n = near_cyclic_order(model);
    let turns: Vec<Vec<EdgeSupport>> = (0..n)
        .map(|k| {
            let angle = std::f64::consts::TAU * f64::from(k) / f64::from(n);
            let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), angle);
            edges_in_image(cam, model, &(pose * turn), cfg)
        })
        .collect();
    let tol = ModelTolerance::of(model, cam.focal_px(), pose);
    let apart_px = 2.0 * widen(cfg.verify_tolerance_px, tol.px);
    turns.iter().enumerate().all(|(i, a)| {
        turns.iter().enumerate().all(|(j, b)| {
            i == j || expected_log10_odds(a, b, apart_px) >= cfg.min_choice_log10_odds
        })
    })
}

/// The visible edge samples of the model at `pose` that fall into the image.
fn edges_in_image(
    cam: &Cam,
    model: &ObjectModel,
    pose: &Isometry3<f64>,
    cfg: &ObjectTrackerConfig,
) -> Vec<EdgeSupport> {
    let dense = cfg.for_verification();
    let (samples, _, _) = visible_samples_masked(model, cam, pose, &dense, None);
    samples
        .iter()
        .filter_map(|s| {
            let xc = pose * Point3::from(s.x_obj);
            image_normal(cam, &xc.coords, &pose.transform_vector(&s.tangent_obj))
        })
        .filter(|(u, _)| cam.inside(*u, 3.0))
        .map(|(px, _)| EdgeSupport {
            px,
            supported: true,
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{
        CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
    };
    use nalgebra::Translation3;
    use vg_core::WorkpieceAssetId;

    use super::*;

    fn camera() -> CameraCalibration {
        CameraCalibration {
            params: CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                FxFyCxCy {
                    fx: 1040.0,
                    fy: 1040.0,
                    cx: 320.0,
                    cy: 240.0,
                },
            ),
            resolution: [640, 480],
            parent_se3_camera: Isometry3::identity(),
        }
    }

    /// The camera looks down with a tilt of 10 degrees, `height_m` above a snowflake that lies
    /// `beside_m` beside the image centre.
    fn view(beside_m: [f64; 2], height_m: f64) -> (Isometry3<f64>, Isometry3<f64>) {
        let tilt = UnitQuaternion::from_euler_angles(std::f64::consts::PI, 0.17, 0.4);
        let cam = Isometry3::from_parts(Translation3::new(0.2, 0.3, height_m), tilt);
        let ahead = cam * Vector3::z();
        let on_table = cam.translation.vector - ahead * (height_m / ahead.z);
        let part = Isometry3::translation(on_table.x + beside_m[0], on_table.y + beside_m[1], 0.0);
        (cam, cam.inverse() * part)
    }

    #[test]
    fn the_view_moves_level_and_no_farther_than_needed() {
        let model = ObjectModel::builtin(WorkpieceAssetId::BeadSnowflake);
        let cfg = ObjectTrackerConfig::default();
        let cam = Cam::new(&camera()).unwrap();
        for beside in [[0.06, 0.0], [-0.05, 0.03], [0.0, -0.07]] {
            let (at, part) = view(beside, 0.34);
            let to = view_of_whole_part(&camera(), model, &at, &part, &cfg)
                .unwrap()
                .expect("a view");
            let shift = to.translation.vector - at.translation.vector;
            assert!(shift.z.abs() < 1e-12 && to.rotation == at.rotation);
            // All of the part is in the image, 10 px from its border and more.
            let least = |world_se3_cam: &Isometry3<f64>| {
                let pose = world_se3_cam.inverse() * at * part;
                (model.positions_obj_m.iter())
                    .map(|p| cam.project(&(pose * Point3::from(*p)).coords).unwrap())
                    .map(|u| u[0].min(u[1]).min(639.0 - u[0]).min(479.0 - u[1]))
                    .fold(f64::INFINITY, f64::min)
            };
            assert!(least(&at) < 0.0, "{beside:?} starts outside");
            assert!(least(&to) > 10.0, "{beside:?}: {}", least(&to));
            // From half of the way the same place is the nearest one: the way is the shortest.
            let mut half = at;
            half.translation.vector += shift * 0.5;
            let there = half.inverse() * at * part;
            let again = view_of_whole_part(&camera(), model, &half, &there, &cfg).unwrap();
            let off = again.unwrap().translation.vector - to.translation.vector;
            assert!(off.norm() < 1e-9, "{beside:?}: {off:?}");
        }
    }

    #[test]
    fn zz_probe() {
        let model = ObjectModel::builtin(WorkpieceAssetId::BeadSnowflake);
        let cfg = ObjectTrackerConfig::default();
        let cam = Cam::new(&camera()).unwrap();
        for h in [0.28, 0.30, 0.34, 0.38] {
            for deg in 0..12 {
                let (_, part) = view([0.0, 0.0], h);
                let part = part * UnitQuaternion::from_axis_angle(&Vector3::z_axis(), f64::from(deg) * 0.5);
                let n = near_cyclic_order(model);
                let t: Vec<_> = (0..n).map(|k| {
                    let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), std::f64::consts::TAU * f64::from(k) / f64::from(n));
                    edges_in_image(&cam, model, &(part * turn), &cfg)
                }).collect();
                let px = 2.0 * widen(cfg.verify_tolerance_px, ModelTolerance::of(model, cam.focal_px(), &part).px);
                let mut all: Vec<f64> = vec![];
                for i in 0..t.len() { for j in 0..t.len() { if i != j { all.push(expected_log10_odds(&t[i], &t[j], px)); } } }
                all.sort_by(f64::total_cmp);
                println!("PROBE h {h} yaw {} n {n} samples {} apart {px:.2} least {:.2} median {:.2} most {:.2}", f64::from(deg)*0.5, t[0].len(), all[0], all[all.len()/2], all[all.len()-1]);
            }
        }
    }

    #[test]
    fn no_view_is_offered_that_would_not_help() {
        let model = ObjectModel::builtin(WorkpieceAssetId::BeadSnowflake);
        let cfg = ObjectTrackerConfig::default();
        let ask = |beside, height, cfg: &ObjectTrackerConfig| {
            let (at, part) = view(beside, height);
            view_of_whole_part(&camera(), model, &at, &part, cfg).unwrap()
        };
        assert_eq!(
            ask([0.0, 0.0], 0.34, &cfg),
            Err(NoBetterView::InViewAlready)
        );
        assert_eq!(
            ask([0.06, 0.0], 0.15, &cfg),
            Err(NoBetterView::PartTooLarge)
        );
        // The short end is about 24 edge samples. They cannot give odds of a million.
        let strict = ObjectTrackerConfig {
            min_choice_log10_odds: 6.0,
            ..cfg
        };
        assert_eq!(
            ask([0.06, 0.0], 0.34, &strict),
            Err(NoBetterView::TurnsLookAlike)
        );
    }
}
