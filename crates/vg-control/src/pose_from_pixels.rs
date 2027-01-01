//! Where a part is, from the pixels of its points alone.

use nalgebra::{
    DMatrix, DVector, Isometry3, Point2, Point3, Translation3, UnitQuaternion, Vector3,
};
use vg_core::{AssumedCalibration, CalibrationBridge, PointSetObservation};

use crate::error::Result;

/// Steps of the search. Near the answer each one squares the error, so a search that needs more does not
/// converge.
const MAX_STEPS: usize = 20;
/// The search ends with a step below this, in radians and in parts of the distance: 0.35 nm at 350 mm.
const LAST_STEP: f64 = 1e-9;
/// Smallest ratio of the singular values with which the points fix the pose. Points on a line give
/// rounding errors, near 1e-16; a part that fills 1 % of the width of the image gives 1e-5.
const MIN_CONDITION: f64 = 1e-8;

/// The pose `cam_se3_part` in which the model points of `obs` fit its pixels best (least squares in the
/// normalised image), searched for from `start`. It uses neither a measured distance nor the plane of
/// the work, and nothing is damped: what the pixels hardly show has a large error, and noise makes the
/// pose wander by that much.
///
/// `None` if the points do not fix a pose, for example on one line, or if the search does not converge.
///
/// # Errors
/// [`crate::ControlError::MissingRole`] without a wrist camera, or an error for a lens that cannot be
/// used.
pub fn part_pose_from_pixels(
    obs: &PointSetObservation,
    assumed: &AssumedCalibration,
    start: &Isometry3<f64>,
) -> Result<Option<Isometry3<f64>>> {
    let lens = CalibrationBridge::to_calib_camera(&assumed.wrist_camera()?.params)?;
    let n = obs.object_points_m.len();
    if n < 3 || obs.observed_pixels.len() != n {
        return Ok(None);
    }
    let seen: Vec<[f64; 2]> = obs
        .observed_pixels
        .iter()
        .map(|&[u, v]| {
            let d = lens.backproject_pixel(&Point2::new(u, v)).direction;
            [d.x / d.z, d.y / d.z]
        })
        .collect();

    let mut pose = *start;
    for _ in 0..MAX_STEPS {
        let mut jacobian = DMatrix::<f64>::zeros(2 * n, 6);
        let mut error = DVector::<f64>::zeros(2 * n);
        // The translation counts in units of the distance, so that all six columns are of one size.
        let unit_m = pose.translation.vector.norm();
        for (i, (point, [x_seen, y_seen])) in obs.object_points_m.iter().zip(&seen).enumerate() {
            let p = pose * Point3::from(*point);
            if p.z.is_nan() || p.z <= 1e-3 {
                return Ok(None);
            }
            let (x, y, s) = (p.x / p.z, p.y / p.z, unit_m / p.z);
            let rows = [
                [s, 0.0, -x * s, -x * y, 1.0 + x * x, -y],
                [0.0, s, -y * s, -(1.0 + y * y), x * y, x],
            ];
            for (r, row) in rows.iter().enumerate() {
                for (c, value) in row.iter().enumerate() {
                    jacobian[(2 * i + r, c)] = *value;
                }
            }
            error[2 * i] = x_seen - x;
            error[2 * i + 1] = y_seen - y;
        }
        if jacobian.iter().chain(&error).any(|v| !v.is_finite()) {
            return Ok(None);
        }
        let svd = jacobian.svd(true, true);
        let (largest, smallest) = (svd.singular_values.max(), svd.singular_values.min());
        if smallest <= MIN_CONDITION * largest {
            return Ok(None);
        }
        let Ok(step) = svd.solve(&error, 0.0) else {
            return Ok(None);
        };
        let shift = Vector3::new(step[0], step[1], step[2]) * unit_m;
        let turn = UnitQuaternion::from_scaled_axis(Vector3::new(step[3], step[4], step[5]));
        pose = Isometry3::from_parts(Translation3::from(shift), turn) * pose;
        if step.norm() < LAST_STEP {
            return Ok(Some(pose));
        }
    }
    Ok(None)
}

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{
        CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
    };
    use vg_core::{CalibrationSet, CalibrationUncertainty, CameraCalibration};

    use super::*;

    fn assumed() -> AssumedCalibration {
        let k = FxFyCxCy {
            fx: 520.0,
            fy: 520.0,
            cx: 160.0,
            cy: 120.0,
        };
        let camera = CameraCalibration {
            params: CameraParams::new(
                ProjectionParams::Pinhole,
                DistortionParams::None,
                SensorParams::Identity,
                k,
            ),
            resolution: [320, 240],
            parent_se3_camera: Isometry3::identity(),
        };
        let set = CalibrationSet::new("test", CalibrationUncertainty::default());
        AssumedCalibration::new(set.with_wrist_camera(camera))
    }

    fn view(cam_se3_part: &Isometry3<f64>, points_m: &[[f64; 3]]) -> PointSetObservation {
        let pixel = |p: &[f64; 3]| {
            let p = cam_se3_part * Point3::from(*p);
            [160.0 + 520.0 * p.x / p.z, 120.0 + 520.0 * p.y / p.z]
        };
        PointSetObservation {
            object_points_m: points_m.to_vec(),
            observed_pixels: points_m.iter().map(pixel).collect(),
            goal_pixels: Vec::new(),
            feature_depths_m: None,
            surface_normal_cam: None,
        }
    }

    fn pose(shift_m: [f64; 3], turn_rad: [f64; 3]) -> Isometry3<f64> {
        let down = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI);
        let turn = UnitQuaternion::from_scaled_axis(Vector3::from(turn_rad));
        let at = Translation3::new(shift_m[0], shift_m[1], 0.35 + shift_m[2]);
        Isometry3::from_parts(at, turn * down)
    }

    /// The camera is moved by 5 mm around the part and keeps looking at it, so it is tilted by 0.8 degrees.
    /// With points 80 mm apart no pixel moves by 0.5 px, and the pose is found.
    #[test]
    fn a_shift_that_a_tilt_hides_is_found() {
        let points = [
            [-0.04, -0.03, 0.0],
            [0.04, -0.03, 0.0],
            [0.04, 0.03, 0.0],
            [-0.04, 0.03, 0.0],
        ];
        let start = pose([0.0; 3], [0.0; 3]);
        let truth = pose([0.0; 3], [0.0, 0.0143, 0.0]);
        let seen = view(&truth, &points);
        let at_start = view(&start, &points).observed_pixels;
        for (a, b) in seen.observed_pixels.iter().zip(&at_start) {
            assert!((a[0] - b[0]).hypot(a[1] - b[1]) < 0.5, "{a:?} {b:?}");
        }
        let found = part_pose_from_pixels(&seen, &assumed(), &start)
            .unwrap()
            .unwrap();
        let moved_mm =
            1e3 * (start.inverse().translation.vector - truth.inverse().translation.vector).norm();
        assert!((moved_mm - 5.0).abs() < 0.1, "{moved_mm}");
        let error = truth.inverse() * found;
        assert!(
            error.translation.vector.norm() < 1e-9 && error.rotation.angle() < 1e-9,
            "{error}"
        );
    }

    #[test]
    fn points_that_fix_no_pose_give_none() {
        let start = pose([0.0; 3], [0.0; 3]);
        let on_a_line = [
            [-0.04, 0.0, 0.0],
            [-0.01, 0.0, 0.0],
            [0.02, 0.0, 0.0],
            [0.04, 0.0, 0.0],
        ];
        let seen = view(&start, &on_a_line);
        assert!(
            part_pose_from_pixels(&seen, &assumed(), &start)
                .unwrap()
                .is_none()
        );
        let two = view(&start, &on_a_line[..2]);
        assert!(
            part_pose_from_pixels(&two, &assumed(), &start)
                .unwrap()
                .is_none()
        );
        let mut nan = view(
            &start,
            &[[-0.04, 0.0, 0.0], [0.04, 0.0, 0.0], [0.0, 0.04, 0.0]],
        );
        assert!(
            part_pose_from_pixels(&nan, &assumed(), &start)
                .unwrap()
                .is_some()
        );
        nan.observed_pixels[1][0] = f64::NAN;
        assert!(
            part_pose_from_pixels(&nan, &assumed(), &start)
                .unwrap()
                .is_none()
        );
    }
}
