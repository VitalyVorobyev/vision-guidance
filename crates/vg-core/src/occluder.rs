//! Predicted occluders of a static camera's view (G8, ADR 0018).
//!
//! A static camera that watches the robot work sees the arm and whatever the robot holds pass
//! in front of the object it measures. Perception cannot see the robot's true pose, but it
//! can predict where the robot is from the *measured* joint angles, the nominal robot model
//! and the *assumed* camera calibration. [`Occluders`] holds that prediction as simple convex
//! shapes, capsules around the links and oriented boxes for a held tool, in one frame
//! (the camera frame when handed to the tracker). The tracker drops model-edge samples whose
//! line of sight passes through an occluder grown by a margin
//! ([`Occluders::blocks_line_of_sight`]).
//!
//! This type lives in `vg-core` so that `vg-perception` needs no simulator types; the
//! simulator draws the robot with its own (true) geometry.

use nalgebra::{Isometry3, Point3, Vector3};
use serde::{Deserialize, Serialize};

/// A capsule: all points within `radius_m` of the segment `a`–`b`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct OccluderCapsule {
    /// One end of the axis.
    pub a: Point3<f64>,
    /// The other end of the axis.
    pub b: Point3<f64>,
    /// Radius (m).
    pub radius_m: f64,
}

/// An oriented box: `|x_i| <= half_extents_m[i]` in the box frame.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct OccluderBox {
    /// Pose of the box centre (`frame_se3_box`).
    pub frame_se3_box: Isometry3<f64>,
    /// Half extents along the box axes (m).
    pub half_extents_m: [f64; 3],
}

/// End clearance of a line-of-sight test from a camera to a sample on the object's surface
/// (m): the last 2 mm before the sample are not tested
/// ([`Occluders::blocks_line_of_sight`]). The tracker's mask, the detector's occluder depth map
/// and the truth-side scoring of G8 all use this one value.
pub const LINE_OF_SIGHT_END_CLEARANCE_M: f64 = 2e-3;

/// Predicted occluders in one frame.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Occluders {
    /// Link capsules.
    pub capsules: Vec<OccluderCapsule>,
    /// Held tools and plates.
    pub boxes: Vec<OccluderBox>,
}

impl Occluders {
    /// No occluder at all.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.capsules.is_empty() && self.boxes.is_empty()
    }

    /// The same occluders expressed in another frame: `new_se3_old · x`.
    #[must_use]
    pub fn transformed(&self, new_se3_old: &Isometry3<f64>) -> Self {
        Self {
            capsules: self
                .capsules
                .iter()
                .map(|c| OccluderCapsule {
                    a: new_se3_old * c.a,
                    b: new_se3_old * c.b,
                    radius_m: c.radius_m,
                })
                .collect(),
            boxes: self
                .boxes
                .iter()
                .map(|b| OccluderBox {
                    frame_se3_box: new_se3_old * b.frame_se3_box,
                    half_extents_m: b.half_extents_m,
                })
                .collect(),
        }
    }

    /// Whether the segment from `eye` to `p` (same frame as the occluders) passes through any
    /// occluder grown by `margin_m + margin_rad · d`, where `d` is the distance from `eye` to
    /// the closest point of that occluder's core along the segment. The angular part covers an
    /// image-space search radius and a camera-orientation error; the metric part covers a
    /// camera-position error and kinematic error. A point inside a grown occluder counts as
    /// blocked. The last `end_clearance_m` before `p` are not tested, so a surface point is not
    /// blocked by an occluder resting on it (none of the G8 scenes has one).
    #[must_use]
    pub fn blocks_line_of_sight(
        &self,
        eye: &Point3<f64>,
        p: &Point3<f64>,
        margin_m: f64,
        margin_rad: f64,
        end_clearance_m: f64,
    ) -> bool {
        let full = p - eye;
        let len = full.norm();
        if len <= end_clearance_m {
            return false;
        }
        let end = eye + full * ((len - end_clearance_m) / len);
        self.capsules.iter().any(|c| {
            let (s, dist) = segment_segment_distance(eye, &end, &c.a, &c.b);
            let d = (end - eye).norm() * s;
            dist <= c.radius_m + margin_m + margin_rad * d
        }) || self.boxes.iter().any(|b| {
            let d = (b.frame_se3_box.translation.vector - eye.coords).norm();
            let grow = margin_m + margin_rad * d;
            let half = Vector3::from(b.half_extents_m).add_scalar(grow);
            let inv = b.frame_se3_box.inverse();
            segment_hits_box(&(inv * eye), &(inv * end), &half)
        })
    }
}

/// Closest approach of segments `p0–p1` and `q0–q1`: `(s, distance)` with `s ∈ [0, 1]` the
/// parameter of the closest point on the first segment.
fn segment_segment_distance(
    p0: &Point3<f64>,
    p1: &Point3<f64>,
    q0: &Point3<f64>,
    q1: &Point3<f64>,
) -> (f64, f64) {
    let d1 = p1 - p0;
    let d2 = q1 - q0;
    let r = p0 - q0;
    let a = d1.dot(&d1);
    let e = d2.dot(&d2);
    let f = d2.dot(&r);
    let (s, t);
    if a <= 1e-18 && e <= 1e-18 {
        return (0.0, r.norm());
    }
    if a <= 1e-18 {
        s = 0.0;
        t = (f / e).clamp(0.0, 1.0);
    } else {
        let c = d1.dot(&r);
        if e <= 1e-18 {
            t = 0.0;
            s = (-c / a).clamp(0.0, 1.0);
        } else {
            let b = d1.dot(&d2);
            let denom = a * e - b * b;
            let mut s0 = if denom > 1e-18 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t0 = (b * s0 + f) / e;
            if t0 < 0.0 {
                t0 = 0.0;
                s0 = (-c / a).clamp(0.0, 1.0);
            } else if t0 > 1.0 {
                t0 = 1.0;
                s0 = ((b - c) / a).clamp(0.0, 1.0);
            }
            s = s0;
            t = t0;
        }
    }
    let cp = p0 + d1 * s;
    let cq = q0 + d2 * t;
    (s, (cp - cq).norm())
}

/// Slab test of segment `a–b` against the axis-aligned box `|x_i| <= half_i`.
fn segment_hits_box(a: &Point3<f64>, b: &Point3<f64>, half: &Vector3<f64>) -> bool {
    let d = b - a;
    let (mut t0, mut t1) = (0.0_f64, 1.0_f64);
    for i in 0..3 {
        if d[i].abs() < 1e-15 {
            if a[i].abs() > half[i] {
                return false;
            }
        } else {
            let inv = 1.0 / d[i];
            let (mut ta, mut tb) = ((-half[i] - a[i]) * inv, (half[i] - a[i]) * inv);
            if ta > tb {
                std::mem::swap(&mut ta, &mut tb);
            }
            t0 = t0.max(ta);
            t1 = t1.min(tb);
            if t0 > t1 {
                return false;
            }
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use nalgebra::{Translation3, UnitQuaternion};

    use super::*;

    fn eye() -> Point3<f64> {
        Point3::origin()
    }

    #[test]
    fn capsule_blocks_only_rays_that_pass_within_its_radius() {
        let occ = Occluders {
            capsules: vec![OccluderCapsule {
                a: Point3::new(-0.1, 0.0, 0.5),
                b: Point3::new(0.1, 0.0, 0.5),
                radius_m: 0.03,
            }],
            boxes: Vec::new(),
        };
        // Straight behind the axis.
        assert!(occ.blocks_line_of_sight(&eye(), &Point3::new(0.0, 0.0, 1.0), 0.0, 0.0, 0.0));
        // Ray passing 0.04 m from the axis at z = 0.5 (target y = 0.08 at z = 1).
        let p = Point3::new(0.0, 0.08, 1.0);
        assert!(!occ.blocks_line_of_sight(&eye(), &p, 0.0, 0.0, 0.0));
        // A 15 mm margin covers it.
        assert!(occ.blocks_line_of_sight(&eye(), &p, 0.015, 0.0, 0.0));
        // So does an angular margin of 0.03 rad at 0.5 m (15 mm).
        assert!(occ.blocks_line_of_sight(&eye(), &p, 0.0, 0.03, 0.0));
        // A point in front of the occluder is never blocked.
        assert!(!occ.blocks_line_of_sight(&eye(), &Point3::new(0.0, 0.0, 0.3), 0.0, 0.0, 0.0));
    }

    #[test]
    fn oriented_box_blocks_through_its_footprint() {
        let occ = Occluders {
            capsules: Vec::new(),
            boxes: vec![OccluderBox {
                frame_se3_box: Isometry3::from_parts(
                    Translation3::new(0.0, 0.0, 0.5),
                    UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 0.7),
                ),
                half_extents_m: [0.06, 0.045, 0.003],
            }],
        };
        assert!(occ.blocks_line_of_sight(&eye(), &Point3::new(0.02, 0.01, 0.9), 0.0, 0.0, 0.0));
        assert!(!occ.blocks_line_of_sight(&eye(), &Point3::new(0.2, 0.0, 0.9), 0.0, 0.0, 0.0));
        // Transforming the occluders and the points together changes nothing.
        let t = Isometry3::from_parts(
            Translation3::new(0.3, -0.2, 0.1),
            UnitQuaternion::from_euler_angles(0.2, -0.4, 1.1),
        );
        let moved = occ.transformed(&t);
        assert!(moved.blocks_line_of_sight(
            &(t * eye()),
            &(t * Point3::new(0.02, 0.01, 0.9)),
            0.0,
            0.0,
            0.0
        ));
        assert!(!moved.blocks_line_of_sight(
            &(t * eye()),
            &(t * Point3::new(0.2, 0.0, 0.9)),
            0.0,
            0.0,
            0.0
        ));
    }

    #[test]
    fn segment_distance_matches_closed_form_cases() {
        let (s, d) = segment_segment_distance(
            &Point3::new(0.0, 0.0, 0.0),
            &Point3::new(0.0, 0.0, 1.0),
            &Point3::new(-1.0, 0.2, 0.5),
            &Point3::new(1.0, 0.2, 0.5),
        );
        assert!((s - 0.5).abs() < 1e-12 && (d - 0.2).abs() < 1e-12);
        // Parallel segments.
        let (_, d) = segment_segment_distance(
            &Point3::new(0.0, 0.0, 0.0),
            &Point3::new(0.0, 0.0, 1.0),
            &Point3::new(0.1, 0.0, 0.0),
            &Point3::new(0.1, 0.0, 1.0),
        );
        assert!((d - 0.1).abs() < 1e-12);
    }
}
