//! Calibrated stereo metrology: distorted two-ray triangulation, 3x3 covariance
//! propagation, epipolar self-check watchdog, 6-DOF elevated/tilted part pose without
//! `z_table = 0` assumptions, and glare-aware binocular/single-eye edge tracking.

mod edge_tracker;
mod matching;
mod pair;
mod part_pose;
mod watchdog;

pub use edge_tracker::{StereoEdgeConfig, StereoEdgeTrackOutcome, StereoEdgeTracker};
pub use pair::{CalibratedStereoPair, triangulate_pixel_pair};
pub use part_pose::{
    StereoContourAcquisition, StereoOverheadSeamPrior, StereoPartPoseConfig,
    StereoPartPoseMeasurement, acquire_stereo_contour, localize_surface_from_stereo_overhead,
    measure_stereo_part_pose,
};
pub use watchdog::{StereoCalibrationWatchdog, StereoWatchdogConfig};

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{
        BrownConrady5, CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
    };
    use nalgebra::{Isometry3, Matrix3, Point3, Translation3, UnitQuaternion, Vector3};
    use vg_core::{CalibrationBridge, CameraCalibration, DeterministicRng, StereoRigCalibration};

    use super::*;

    fn test_stereo_rig(
        baseline_m: f64,
        working_dist_m: f64,
        fx: f64,
        res: [u32; 2],
    ) -> StereoRigCalibration {
        let params = CameraParams::new(
            ProjectionParams::Pinhole,
            DistortionParams::BrownConrady5 {
                params: BrownConrady5 {
                    k1: -0.06,
                    k2: 0.015,
                    k3: 0.0,
                    p1: 0.0,
                    p2: 0.0,
                    iters: 8,
                },
            },
            SensorParams::Identity,
            FxFyCxCy {
                fx,
                fy: fx,
                cx: f64::from(res[0]) * 0.5,
                cy: f64::from(res[1]) * 0.5,
            },
        );
        let half_b = 0.5 * baseline_m;
        let tilt = half_b.atan2(working_dist_m);
        let left_pose = Isometry3::from_parts(
            Translation3::new(-half_b, 0.0, 0.0),
            UnitQuaternion::from_axis_angle(&Vector3::y_axis(), tilt),
        );
        let right_pose = Isometry3::from_parts(
            Translation3::new(half_b, 0.0, 0.0),
            UnitQuaternion::from_axis_angle(&Vector3::y_axis(), -tilt),
        );
        StereoRigCalibration {
            left: CameraCalibration {
                params: params.clone(),
                resolution: res,
                parent_se3_camera: left_pose,
            },
            right: CameraCalibration {
                params,
                resolution: res,
                parent_se3_camera: right_pose,
            },
            left_se3_right: left_pose.inverse() * right_pose,
            baseline_sigma_mm: 0.05,
            vergence_sigma_deg: 0.02,
        }
    }

    #[test]
    fn distorted_triangulation_round_trip_within_10um() {
        for (baseline_m, wd_m, fx, res) in [
            (0.080, 0.35, 520.0, [320, 240]),
            (0.240, 0.72, 950.0, [640, 480]),
        ] {
            let rig = test_stereo_rig(baseline_m, wd_m, fx, res);
            let pair = CalibratedStereoPair::from_rig(&rig, 0.15).unwrap();
            let right_se3_left = rig.left_se3_right.inverse();
            for dx in [-0.04, 0.0, 0.04] {
                for dy in [-0.03, 0.0, 0.03] {
                    for dz in [-0.04, 0.0, 0.05] {
                        let p_true = Point3::new(dx, dy, wd_m + dz);
                        let p_r = right_se3_left * p_true;
                        let px_l = pair.cam_left().project_point(&p_true).unwrap();
                        let px_r = pair.cam_right().project_point(&p_r).unwrap();
                        let res = pair
                            .triangulate_pixel_pair([px_l.x, px_l.y], [px_r.x, px_r.y])
                            .unwrap();
                        let p_rec =
                            Point3::new(res.point_cam_m[0], res.point_cam_m[1], res.point_cam_m[2]);
                        let err_m = (p_rec - p_true).norm();
                        assert!(
                            err_m < 1e-5,
                            "distorted triangulation round-trip error {err_m:.3e} m >= 10 um"
                        );
                        assert!(res.epipolar_err_px < 1e-9);
                    }
                }
            }
        }
    }

    #[test]
    fn monte_carlo_3d_nees_is_calibrated() {
        let rig = test_stereo_rig(0.080, 0.35, 520.0, [320, 240]);
        let pixel_sigma = 0.15;
        let pair = CalibratedStereoPair::from_rig(&rig, pixel_sigma).unwrap();
        let p_true = Point3::new(0.015, -0.012, 0.36);
        let px_l = pair.cam_left().project_point(&p_true).unwrap();
        let px_r = pair
            .cam_right()
            .project_point(&(rig.left_se3_right.inverse() * p_true))
            .unwrap();

        let mut rng = DeterministicRng::new(20_261_206);
        let mut nees_sum = 0.0;
        let n_trials = 500;
        for _ in 0..n_trials {
            let ul = px_l.x + rng.normal(0.0, pixel_sigma);
            let vl = px_l.y + rng.normal(0.0, pixel_sigma);
            let ur = px_r.x + rng.normal(0.0, pixel_sigma);
            let vr = px_r.y + rng.normal(0.0, pixel_sigma);
            let st = pair.triangulate_pixel_pair([ul, vl], [ur, vr]).unwrap();
            let err = Vector3::from_row_slice(&st.point_cam_m) - p_true.coords;
            let cov = Matrix3::from_row_slice(&[
                st.cov_meas_m2[0][0],
                st.cov_meas_m2[0][1],
                st.cov_meas_m2[0][2],
                st.cov_meas_m2[1][0],
                st.cov_meas_m2[1][1],
                st.cov_meas_m2[1][2],
                st.cov_meas_m2[2][0],
                st.cov_meas_m2[2][1],
                st.cov_meas_m2[2][2],
            ]);
            let inv = cov.try_inverse().expect("invertible 3x3 covariance");
            let nees = (err.transpose() * inv * err)[(0, 0)];
            nees_sum += nees;
        }
        let mean_nees = nees_sum / f64::from(n_trials);
        assert!(
            (2.65..=3.35).contains(&mean_nees),
            "expected 3D NEES near 3.0, got {mean_nees:.3}"
        );
    }

    #[test]
    fn epipolar_watchdog_catches_pitch_drift_with_zero_nominal_false_alarms() {
        let assumed_rig = test_stereo_rig(0.080, 0.35, 520.0, [320, 240]);
        let mut drifted_rig = assumed_rig.clone();
        drifted_rig.left_se3_right = Isometry3::from_parts(
            assumed_rig.left_se3_right.translation,
            assumed_rig.left_se3_right.rotation
                * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), 0.25_f64.to_radians()),
        );

        let pair_assumed = CalibratedStereoPair::from_rig(&assumed_rig, 0.15).unwrap();
        let cam_r_drifted = CalibrationBridge::to_calib_camera(&drifted_rig.right.params).unwrap();
        let p_true = Point3::new(0.01, 0.01, 0.35);
        let px_l = pair_assumed.cam_left().project_point(&p_true).unwrap();
        let px_r_nom = pair_assumed
            .cam_right()
            .project_point(&(assumed_rig.left_se3_right.inverse() * p_true))
            .unwrap();
        let px_r_drift = cam_r_drifted
            .project_point(&(drifted_rig.left_se3_right.inverse() * p_true))
            .unwrap();

        let mut wd = StereoCalibrationWatchdog::new(StereoWatchdogConfig::default());
        let mut rng = DeterministicRng::new(99);
        for _ in 0..30 {
            let st = pair_assumed
                .triangulate_pixel_pair(
                    [
                        px_l.x + rng.normal(0.0, 0.15),
                        px_l.y + rng.normal(0.0, 0.15),
                    ],
                    [
                        px_r_nom.x + rng.normal(0.0, 0.15),
                        px_r_nom.y + rng.normal(0.0, 0.15),
                    ],
                )
                .unwrap();
            assert!(
                !wd.update(st.epipolar_err_px),
                "false alarm during nominal frames"
            );
        }
        for _ in 0..20 {
            let st = pair_assumed
                .triangulate_pixel_pair(
                    [
                        px_l.x + rng.normal(0.0, 0.15),
                        px_l.y + rng.normal(0.0, 0.15),
                    ],
                    [
                        px_r_drift.x + rng.normal(0.0, 0.15),
                        px_r_drift.y + rng.normal(0.0, 0.15),
                    ],
                )
                .unwrap();
            wd.update(st.epipolar_err_px);
        }
        assert!(
            wd.is_faulted(),
            "watchdog should flag 0.25 deg stereo pitch drift"
        );
    }

    /// Around the start of a closed contour the plain mean of the two eyes' positions is half
    /// the contour away from both.
    #[test]
    fn the_eyes_mean_position_stays_between_them_across_the_start_of_a_closed_contour() {
        use super::edge_tracker::mean_arc_position_mm;
        use vision_metrology::{Point2f, curve::Curve};
        let corners = [[0.0, 0.0], [40.0, 0.0], [40.0, 10.0], [0.0, 10.0]];
        let square = || corners.iter().map(|p| Point2f::new(p[0], p[1])).collect();
        let closed = Curve::closed(square()).unwrap();
        for (a, b, mean) in [
            (98.0, 4.0, 1.0),
            (4.0, 98.0, 1.0),
            (10.0, 14.0, 12.0),
            (96.0, 2.0, 99.0),
        ] {
            assert!(
                (mean_arc_position_mm(&closed, a, b) - mean).abs() < 1e-3,
                "{a} {b}"
            );
        }
        let open = Curve::open(square()).unwrap();
        assert!((mean_arc_position_mm(&open, 80.0, 2.0) - 41.0).abs() < 1e-3);
    }

    /// A bright half plane seen by one camera of the rig: the edge is the line `x = edge_x_m` of
    /// the plane 0.35 m in front of the rig.
    fn half_plane_view(
        cam: &CameraCalibration,
        world_se3_cam: &Isometry3<f64>,
        world_se3_plane: &Isometry3<f64>,
        edge_x_m: f64,
    ) -> vision_metrology::Image<u8> {
        let model = CalibrationBridge::to_calib_camera(&cam.params).unwrap();
        let plane_se3_cam = world_se3_plane.inverse() * world_se3_cam;
        let [w, h] = cam.resolution;
        let mut data = Vec::with_capacity((w * h) as usize);
        for y in 0..h {
            for x in 0..w {
                let ray =
                    model.backproject_pixel(&nalgebra::Point2::new(f64::from(x), f64::from(y)));
                let dir = plane_se3_cam.rotation * ray.direction;
                let from = plane_se3_cam.translation.vector;
                let x_m = from.x - dir.x * from.z / dir.z;
                // One pixel is about 0.67 mm; the ramp is 1.4 mm wide.
                let t = (0.5 + (x_m - edge_x_m) / 0.0014).clamp(0.0, 1.0);
                data.push((60.0 + 120.0 * t) as u8);
            }
        }
        vision_metrology::Image::from_vec(w as usize, h as usize, data).unwrap()
    }

    /// Track the edge at plane `x = 0`, which the right eye sees displaced by `right_shift_m`.
    fn track_half_plane(right_shift_m: f64, cfg: StereoEdgeConfig) -> StereoEdgeTrackOutcome {
        use vision_metrology::{Point2f, curve::Curve};
        let rig = test_stereo_rig(0.080, 0.35, 520.0, [320, 240]);
        let world_se3_left = rig.left.parent_se3_camera;
        let world_se3_right = rig.right.parent_se3_camera;
        // The plane normal points back to the cameras.
        let world_se3_plane = Isometry3::from_parts(
            Translation3::new(0.0, 0.0, 0.35),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        );
        let left = half_plane_view(&rig.left, &world_se3_left, &world_se3_plane, 0.0);
        let right = half_plane_view(
            &rig.right,
            &world_se3_right,
            &world_se3_plane,
            right_shift_m,
        );
        // The bright side is on the left of the travel direction.
        let prior = Curve::open(
            (0..=60)
                .map(|i| Point2f::new(0.0, 60.0 - 2.0 * i as f32))
                .collect(),
        )
        .unwrap();
        StereoEdgeTracker::new(cfg, None)
            .track(
                &left,
                &right,
                &rig,
                &world_se3_left,
                &world_se3_plane,
                &prior,
                60.0,
                &vg_core::CalibrationUncertainty::default(),
            )
            .unwrap()
    }

    #[test]
    fn eyes_that_see_the_edge_in_different_places_are_not_fused() {
        use vg_core::ObservationStatus;
        let agree = track_half_plane(0.0, StereoEdgeConfig::default());
        assert_eq!(agree.status, ObservationStatus::Valid);
        assert_eq!(
            agree.diagnostics.eye_mode,
            vg_core::StereoEyeMode::Binocular
        );
        let edge = agree.observation.unwrap().edge_point_world_m;
        assert!(edge[0].abs() < 2e-4, "{edge:?}");

        // 5 mm apart, about 10 sigma of either eye.
        let split = track_half_plane(0.005, StereoEdgeConfig::default());
        assert_eq!(split.status, ObservationStatus::Ambiguous);
        assert!(split.observation.is_none());
        assert!(split.quality == 0.0);
    }

    #[test]
    fn a_position_sigma_without_matches_is_unknown_and_not_zero() {
        let matched = track_half_plane(0.0, StereoEdgeConfig::default()).diagnostics;
        assert!(matched.valid_matches >= 4);
        assert!(matched.pos_sigma_mm.unwrap().iter().all(|s| *s > 0.0));
        // The edge is at 0.35 m; every match is outside the depth range.
        let cfg = StereoEdgeConfig {
            z_min_m: 0.6,
            ..StereoEdgeConfig::default()
        };
        let none = track_half_plane(0.0, cfg).diagnostics;
        assert_eq!(none.valid_matches, 0);
        assert_eq!(none.pos_sigma_mm, None);
    }
}
