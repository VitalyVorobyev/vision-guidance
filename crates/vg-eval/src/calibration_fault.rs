//! Whether a calibration fault reported by the laser watchdog or the stereo pitch check exists in
//! the simulated cell.
//!
//! Such a check claims that two sensors disagree in the image by more than its limit. The error of
//! the calibration is computed here in the image as well, without noise, from the true and the
//! assumed calibration. Joint errors do not count: they are not errors of the calibration.

use anyhow::Result;
use nalgebra::{Isometry3, Point2, Point3, Vector2, Vector3};
use vg_core::{
    CalibrationBridge, CalibrationSet, CameraCalibration, RunSummary, StereoRigCalibration,
};
use vg_sim::Surface3D;

use crate::joint_limits::add_failures;

/// Why a report at a disagreement above `limit_px` is a false alarm, or `None` if the
/// disagreement without noise is above it too.
pub(crate) fn false_alarm(noise_free_px: Option<f64>, limit_px: f64) -> Option<String> {
    match noise_free_px {
        Some(px) if px > limit_px => None,
        Some(px) => Some(format!(
            "false alarm: the calibration causes a disagreement of {px:.2} px, limit {limit_px:.2} px"
        )),
        None => Some("a reported calibration fault could not be checked".to_owned()),
    }
}

/// Fail a run with a false alarm.
pub(crate) fn fail_on(false_alarm: Option<String>, summary: &mut RunSummary) {
    add_failures(summary, false_alarm);
}

/// Median distance (px) between the laser stripe in the overhead image and where the wrist laser
/// puts it there. As in the watchdog, it is taken across the stripe.
///
/// `surface` is given in the frame it is drawn in, which `world_se3_drawn` moves to its place.
pub(crate) fn stripe_disagreement_px(
    truth: &CalibrationSet,
    assumed: &CalibrationSet,
    surface: &Surface3D,
    world_se3_drawn: &Isometry3<f64>,
    true_world_se3_cam: &Isometry3<f64>,
) -> Result<Option<f64>> {
    let (Some(true_sheet), Some(assumed_sheet)) = (&truth.laser_plane, &assumed.laser_plane) else {
        return Ok(None);
    };
    let wrist = CalibrationBridge::to_calib_camera(&assumed.wrist_camera()?.params)?;
    let sheet_normal = Vector3::from(assumed_sheet.normal_cam);
    let assumed_world_se3_cam = true_world_se3_cam
        * truth.wrist_camera()?.parent_se3_camera.inverse()
        * assumed.wrist_camera()?.parent_se3_camera;

    let drawn_se3_cam = world_se3_drawn.inverse() * true_world_se3_cam;
    let (mut seen, mut predicted) = (Vec::new(), Vec::new());
    for p in surface.intersect_laser_sheet(&drawn_se3_cam, true_sheet, 200) {
        let p = world_se3_drawn * p;
        let Some(px) = project(truth.wrist_camera()?, true_world_se3_cam, &p) else {
            continue;
        };
        seen.extend(project(
            truth.external_camera()?,
            &truth.external_camera()?.parent_se3_camera,
            &p,
        ));
        let ray = wrist.backproject_pixel(&px).direction;
        let depth = -assumed_sheet.offset_m / sheet_normal.dot(&ray);
        if depth > 0.0 {
            let p = assumed_world_se3_cam * Point3::from(ray * depth);
            predicted.extend(project(
                assumed.external_camera()?,
                &assumed.external_camera()?.parent_se3_camera,
                &p,
            ));
        }
    }
    let (Some(first), Some(last)) = (seen.first(), seen.last()) else {
        return Ok(None);
    };
    let along = (last - first).normalize();
    let across = Vector2::new(-along.y, along.x);
    let distances = predicted.iter().filter_map(|p| {
        let crossings = seen.windows(2).filter_map(|s| {
            let (a, b) = (along.dot(&(s[0] - p)), along.dot(&(s[1] - p)));
            let t = if a == b { 0.0 } else { a / (a - b) };
            (a * b <= 0.0).then(|| across.dot(&(s[0].lerp(&s[1], t) - p)).abs())
        });
        crossings.min_by(f64::total_cmp)
    });
    Ok(median(distances.collect()))
}

/// Largest shift (px) of a part point in the right eye between the true and the assumed stereo
/// rig, across the line on which the point moves with its depth. `points_left_m` are points in the
/// frame of the true left eye; those it sees count.
///
/// The shift along that line looks like another height of the part, and the pitch check does not
/// claim to see it. Infinite if only one of the two rigs can project a point, `None` without a
/// point.
pub(crate) fn right_eye_shift_across_px(
    truth: &CalibrationSet,
    assumed: &CalibrationSet,
    points_left_m: impl Iterator<Item = Point3<f64>>,
) -> Option<f64> {
    let (true_rig, assumed_rig) = (truth.wrist_stereo.as_ref()?, assumed.wrist_stereo.as_ref()?);
    let origin = Isometry3::identity();
    points_left_m
        .filter(|p| project(&true_rig.left, &origin, p).is_some())
        .filter_map(|p| {
            let right =
                |rig: &StereoRigCalibration| project_unbounded(&rig.right, &rig.left_se3_right, &p);
            let deeper =
                project_unbounded(&assumed_rig.right, &assumed_rig.left_se3_right, &(p * 1.01));
            match (right(true_rig), right(assumed_rig)) {
                (Some(a), Some(b)) => {
                    let along = (deeper? - b).normalize();
                    Some((a - b).perp(&along).abs())
                }
                (None, None) => None,
                _ => Some(f64::INFINITY),
            }
        })
        .reduce(f64::max)
}

/// Pixel of a point in `camera` at `se3_camera`, if it lies in the image.
fn project(
    camera: &CameraCalibration,
    se3_camera: &Isometry3<f64>,
    p: &Point3<f64>,
) -> Option<Point2<f64>> {
    let [w, h] = camera.resolution.map(f64::from);
    project_unbounded(camera, se3_camera, p)
        .filter(|px| (0.0..w).contains(&px.x) && (0.0..h).contains(&px.y))
}

/// Pixel of a point in front of `camera` at `se3_camera`, also outside the image.
fn project_unbounded(
    camera: &CameraCalibration,
    se3_camera: &Isometry3<f64>,
    p: &Point3<f64>,
) -> Option<Point2<f64>> {
    let p = se3_camera.inverse_transform_point(p);
    let model = CalibrationBridge::to_calib_camera(&camera.params).ok()?;
    model.project_point(&p).filter(|_| p.z > 0.0)
}

fn median(mut values: Vec<f64>) -> Option<f64> {
    values.sort_by(f64::total_cmp);
    values.get(values.len() / 2).copied()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::laser_runner::{initial_wrist_camera_pose, surface_for_scenario};
    use crate::{ScenarioConfig, ScenarioId};
    use nalgebra::UnitQuaternion;
    use vg_sim::{
        CalibrationMismatch, LaserCalibrationMismatch, StereoCalibrationMismatch, Workcell,
    };

    /// Disagreement (px) of the watchdog preset at its start, with `truth` made from the assumed
    /// calibration.
    fn stripe_px(truth: impl Fn(&CalibrationSet) -> CalibrationSet) -> f64 {
        let cfg = ScenarioConfig::preset(ScenarioId::E5CrossSensorCalibWatchdog);
        let cell = Workcell::nominal(vg_sim::Cell::built_in()).unwrap();
        let base = cell.assumed_calibration().inner();
        let surface =
            surface_for_scenario(cfg.seam().unwrap(), cell.nominal_world_se3_table()).unwrap();
        let cam = initial_wrist_camera_pose(cfg.seam().unwrap(), &surface);
        // A panel that moved together with the camera.
        let moved = Isometry3::translation(0.01, -0.02, 0.0);
        stripe_disagreement_px(&truth(base), base, &surface, &moved, &(moved * cam))
            .unwrap()
            .unwrap()
    }

    #[test]
    fn the_stripe_disagrees_only_with_a_wrong_calibration() {
        assert!(stripe_px(CalibrationSet::clone) < 1e-6);

        let preset = ScenarioConfig::preset(ScenarioId::E5CrossSensorCalibWatchdog)
            .seam()
            .unwrap()
            .laser_mismatch;
        let sheet = |scale: f64| {
            let error = LaserCalibrationMismatch {
                normal_tilt_deg: scale * preset.normal_tilt_deg,
                offset_mm: scale * preset.offset_mm,
            };
            stripe_px(|base| error.apply_to_set(base))
        };
        let (full, tenth) = (sheet(1.0), sheet(0.1));
        println!("laser sheet of the preset: {full:.3} px, a tenth of its error: {tenth:.3} px");
        assert!((4.0..7.0).contains(&full), "{full}");
        assert!((0.07..0.13).contains(&(tenth / full)), "{tenth}");

        // An error of the hand-eye calibration, and one of the overhead camera.
        for error in [
            CalibrationMismatch {
                eih_dx_mm: 2.0,
                ..Default::default()
            },
            CalibrationMismatch {
                ext_d_mm: [2.0, 2.0, 0.0],
                ..Default::default()
            },
        ] {
            let px = stripe_px(|base| error.apply_to_true(base).unwrap());
            assert!(px > 0.5, "{error:?}: {px}");
        }
    }

    /// Shift in the right eye for a rig that is off by `error`.
    fn shift_px(error: StereoCalibrationMismatch) -> f64 {
        let cell = Workcell::nominal(vg_sim::Cell::built_in()).unwrap();
        let base = cell.assumed_calibration().inner();
        let points = (-5..=5).map(|i| Point3::new(0.01 * f64::from(i), 0.01, 0.35));
        right_eye_shift_across_px(&error.apply_to_true(base), base, points).unwrap()
    }

    /// Pitch and roll move the part across the direction of depth. Vergence and baseline move it
    /// along, so a pitch fault reported for them alone is a false alarm.
    #[test]
    fn only_pitch_and_roll_shift_the_part_across_the_depth_direction() {
        const EXACT: StereoCalibrationMismatch = StereoCalibrationMismatch {
            eih_baseline_mm: 0.0,
            eih_vergence_deg: 0.0,
            eih_pitch_deg: 0.0,
            eih_roll_deg: 0.0,
            ext_baseline_mm: 0.0,
            ext_vergence_deg: 0.0,
            ext_pitch_deg: 0.0,
            ext_roll_deg: 0.0,
        };
        let limit_px = 0.345;
        let is_false = |error| {
            let px = shift_px(error);
            println!("{error:?}: {px:.3} px");
            false_alarm(Some(px), limit_px).is_some()
        };
        assert!(is_false(EXACT));
        for (pitch, roll, exists) in [
            (0.01, 0.0, false),
            (0.05, 0.0, true),
            (-0.1, 0.0, true),
            (15.0, 0.0, true),
            (0.0, 2.0, true),
        ] {
            let error = StereoCalibrationMismatch {
                eih_pitch_deg: pitch,
                eih_roll_deg: roll,
                ..EXACT
            };
            assert_eq!(is_false(error), !exists, "{error:?}");
        }
        for (vergence, baseline) in [(1.0, 0.0), (0.0, 10.0)] {
            assert!(is_false(StereoCalibrationMismatch {
                eih_vergence_deg: vergence,
                eih_baseline_mm: baseline,
                ..EXACT
            }));
        }
    }

    #[test]
    fn a_point_that_only_one_rig_can_project_is_a_fault() {
        let cell = Workcell::nominal(vg_sim::Cell::built_in()).unwrap();
        let base = cell.assumed_calibration().inner();
        let mut truth = base.clone();
        let rig = truth.wrist_stereo.as_mut().unwrap();
        rig.left_se3_right.rotation *= UnitQuaternion::from_axis_angle(&Vector3::x_axis(), 3.0);
        let point = std::iter::once(Point3::new(0.0, 0.0, 0.35));
        let px = right_eye_shift_across_px(&truth, base, point);
        assert_eq!(px, Some(f64::INFINITY));
        assert_eq!(false_alarm(px, 0.6), None);
    }

    #[test]
    fn a_disagreement_within_the_limit_is_a_false_alarm() {
        assert_eq!(false_alarm(Some(3.1), 3.0), None);
        assert!(false_alarm(Some(3.0), 3.0).is_some());
        assert!(false_alarm(Some(0.0), 0.0).is_some());
        assert!(false_alarm(None, 3.0).is_some());
    }
}
