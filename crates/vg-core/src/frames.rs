//! Coordinate frame helpers, SI metre <-> millimetre conversions, and planar
//! pose/error utilities following `a_se3_b` conventions.

use std::f64::consts::PI;

use nalgebra::{Isometry3, Point2, Point3, Translation3, UnitQuaternion, Vector2, Vector3};
use serde::{Deserialize, Serialize};

/// Millimetres per metre.
pub const MM_PER_M: f64 = 1000.0;

/// Metres per millimetre.
pub const M_PER_MM: f64 = 1e-3;

/// Convert metres to millimetres.
#[inline]
#[must_use]
pub fn m_to_mm(metres: f64) -> f64 {
    metres * MM_PER_M
}

/// Convert millimetres to metres.
#[inline]
#[must_use]
pub fn mm_to_m(mm: f64) -> f64 {
    mm * M_PER_MM
}

/// Wrap an angle in radians to `[-pi, pi]`.
#[inline]
#[must_use]
pub fn wrap_angle_rad(angle: f64) -> f64 {
    let mut a = (angle + PI).rem_euclid(2.0 * PI) - PI;
    if a <= -PI {
        a += 2.0 * PI;
    }
    a
}

/// Planar SE(2) pose in SI metres and radians (`z = 0`, yaw around `+Z`).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Pose2D {
    /// X position in metres.
    pub x_m: f64,
    /// Y position in metres.
    pub y_m: f64,
    /// Yaw angle around `+Z` in radians.
    pub yaw_rad: f64,
}

impl Pose2D {
    /// Identity planar pose at the origin.
    #[must_use]
    pub const fn identity() -> Self {
        Self {
            x_m: 0.0,
            y_m: 0.0,
            yaw_rad: 0.0,
        }
    }

    /// Construct a pose from millimetre coordinates and degrees.
    #[must_use]
    pub fn from_mm_deg(x_mm: f64, y_mm: f64, yaw_deg: f64) -> Self {
        Self {
            x_m: mm_to_m(x_mm),
            y_m: mm_to_m(y_mm),
            yaw_rad: yaw_deg.to_radians(),
        }
    }

    /// Convert to a 3D `Isometry3<f64>` in the `z = 0` plane (`parent_se3_self`).
    #[must_use]
    pub fn to_isometry(&self) -> Isometry3<f64> {
        Isometry3::from_parts(
            Translation3::new(self.x_m, self.y_m, 0.0),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), self.yaw_rad),
        )
    }

    /// Extract planar `[x_m, y_m, yaw_rad]` from a 3D `Isometry3<f64>` by projecting
    /// its local `+X` axis onto the `XY` plane.
    #[must_use]
    pub fn from_isometry(iso: &Isometry3<f64>) -> Self {
        let x_axis = iso.rotation * Vector3::x();
        let yaw_rad = x_axis.y.atan2(x_axis.x);
        Self {
            x_m: iso.translation.vector.x,
            y_m: iso.translation.vector.y,
            yaw_rad,
        }
    }
}

/// Compute signed cross-track error (mm) and yaw error (deg) of a query point/heading
/// against a reference point and unit tangent in the same planar frame.
///
/// Positive cross-track error lies on the `+n = (-t_y, t_x)` side of the tangent.
#[must_use]
pub fn cross_track_and_yaw_error(
    actual_xy_m: Point2<f64>,
    actual_tangent_xy: Vector2<f64>,
    ref_xy_m: Point2<f64>,
    ref_tangent_xy: Vector2<f64>,
) -> (f64, f64) {
    let t_norm = ref_tangent_xy.norm();
    let t = if t_norm > 1e-12 {
        ref_tangent_xy / t_norm
    } else {
        Vector2::x()
    };
    let n = Vector2::new(-t.y, t.x);
    let delta = actual_xy_m - ref_xy_m;
    let cross_track_mm = m_to_mm(delta.dot(&n));

    let ref_yaw = t.y.atan2(t.x);
    let act_yaw = actual_tangent_xy.y.atan2(actual_tangent_xy.x);
    let yaw_deg = wrap_angle_rad(act_yaw - ref_yaw).to_degrees();
    (cross_track_mm, yaw_deg)
}

/// Build an overhead downward-looking pose at `[x_m, y_m, z_m]` whose OpenCV `+Z`
/// axis points along `-Z_parent`, `+X` aligns with `+X_parent`, and `+Y` aligns
/// with `-Y_parent` (rotation `pi` about `+X`).
#[must_use]
pub fn downward_camera_pose(x_m: f64, y_m: f64, z_m: f64) -> Isometry3<f64> {
    Isometry3::from_parts(
        Translation3::new(x_m, y_m, z_m),
        UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI),
    )
}

/// Transform a 3D point in metres from `b` to `a` using `a_se3_b`.
#[inline]
#[must_use]
pub fn transform_point_m(a_se3_b: &Isometry3<f64>, p_b: Point3<f64>) -> Point3<f64> {
    a_se3_b * p_b
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;

    #[test]
    fn pose2d_round_trip() {
        let p = Pose2D::from_mm_deg(125.0, -45.0, 33.5);
        let iso = p.to_isometry();
        let back = Pose2D::from_isometry(&iso);
        assert_relative_eq!(back.x_m, p.x_m, epsilon = 1e-12);
        assert_relative_eq!(back.y_m, p.y_m, epsilon = 1e-12);
        assert_relative_eq!(
            wrap_angle_rad(back.yaw_rad - p.yaw_rad),
            0.0,
            epsilon = 1e-12
        );
    }

    #[test]
    fn angle_wrapping_handles_boundaries() {
        assert_relative_eq!(wrap_angle_rad(0.0), 0.0, epsilon = 1e-12);
        assert_relative_eq!(wrap_angle_rad(2.0 * PI + 0.25), 0.25, epsilon = 1e-12);
        assert_relative_eq!(wrap_angle_rad(-3.0 * PI / 2.0), PI / 2.0, epsilon = 1e-12);
    }

    #[test]
    fn cross_track_sign_matches_left_normal() {
        let (ct, yaw) = cross_track_and_yaw_error(
            Point2::new(0.5, 0.004),
            Vector2::new(1.0, 0.0),
            Point2::new(0.5, 0.0),
            Vector2::new(1.0, 0.0),
        );
        assert_relative_eq!(ct, 4.0, epsilon = 1e-12);
        assert_relative_eq!(yaw, 0.0, epsilon = 1e-12);
    }
}
