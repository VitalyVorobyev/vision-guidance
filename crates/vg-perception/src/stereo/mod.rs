//! Calibrated stereo metrology: distorted two-ray triangulation, 3x3 covariance
//! propagation, pitch check of the pair, 6-DOF elevated/tilted part pose without
//! `z_table = 0` assumptions, and glare-aware binocular/single-eye edge tracking.

mod edge_tracker;
mod matching;
mod pair;
mod part_pose;
mod pitch_check;

pub use edge_tracker::{StereoEdgeConfig, StereoEdgeTrackOutcome, StereoEdgeTracker};
pub use pair::{CalibratedStereoPair, triangulate_pixel_pair};
pub use part_pose::{
    StereoContourAcquisition, StereoOverheadSeamPrior, StereoPartPoseConfig,
    StereoPartPoseMeasurement, acquire_stereo_contour, localize_surface_from_stereo_overhead,
    measure_stereo_part_pose,
};
pub use pitch_check::{StereoPitchCheckConfig, StereoPitchMonitor, StereoPitchReading};

#[cfg(test)]
mod tests {
    use etendue_core::calibration::{
        BrownConrady5, CameraParams, DistortionParams, FxFyCxCy, ProjectionParams, SensorParams,
    };
    use nalgebra::{Isometry3, Matrix3, Point3, Translation3, UnitQuaternion, Vector3};
    use vg_core::{
        CalibrationBridge, CameraCalibration, DeterministicRng, StereoPitchVerdict,
        StereoRigCalibration,
    };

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

    /// A reading of a pitch error of `pitch_deg` on an edge that shows it.
    fn reading(pitch_deg: f64) -> StereoPitchReading {
        StereoPitchReading {
            pitch_deg,
            residual_px: 9.0 * pitch_deg.abs(),
            unexplained_px: 0.1,
            sensitivity_px_per_deg: 9.0,
        }
    }

    #[test]
    fn the_pitch_check_has_three_answers() {
        use StereoPitchVerdict::{Fault, InOrder, NotChecked};
        let monitor = || StereoPitchMonitor::new(StereoPitchCheckConfig::default(), 0.15);
        let judge = |r| monitor().update(r);
        assert!((monitor().limit_px() - 0.345).abs() < 1e-12);
        assert_eq!(judge(Some(reading(0.0))), InOrder);
        assert_eq!(judge(Some(reading(0.1))), Fault);
        assert_eq!(judge(None), NotChecked);
        // The edge would hide a pitch error of 0.1 degrees.
        let hidden = StereoPitchReading {
            sensitivity_px_per_deg: 3.4,
            ..reading(0.0)
        };
        assert_eq!(judge(Some(hidden)), NotChecked);
        // Two different edges are no evidence about the rig, neither good nor bad.
        for pitch_deg in [0.0, 1.0] {
            let different = StereoPitchReading {
                unexplained_px: 1.0,
                ..reading(pitch_deg)
            };
            assert_eq!(judge(Some(different)), NotChecked);
        }
    }

    /// Three checked frames above the limit in a row latch the fault. A frame that is not checked
    /// does not hide it, a frame in order starts the count again.
    #[test]
    fn a_pitch_fault_needs_three_checked_frames_in_a_row() {
        let (bad, good) = (Some(reading(0.1)), Some(reading(0.01)));
        let faulted = |frames: &[Option<StereoPitchReading>]| {
            let mut m = StereoPitchMonitor::new(StereoPitchCheckConfig::default(), 0.15);
            for f in frames {
                m.update(*f);
            }
            m.is_faulted()
        };
        assert!(!faulted(&[bad, bad]));
        assert!(faulted(&[bad, bad, bad]));
        assert!(faulted(&[bad, None, bad, None, bad, good]));
        assert!(!faulted(&[bad, bad, good, bad, bad]));
        assert!(!faulted(&[None; 20]));
    }

    /// The pitch reading of an ideal edge through `points_m` on a plane 0.35 m in front of the
    /// rig, whose right camera is turned by `pitch_deg`. The rig is assumed to be in order and the
    /// plane to lie `height_m` lower than it does. The baseline is `x`.
    fn read_edge(points_m: &[[f64; 2]], pitch_deg: f64, height_m: f64) -> StereoPitchReading {
        use vision_metrology::{Point2f, curve::Curve};
        let rig = test_stereo_rig(0.080, 0.35, 520.0, [320, 240]);
        let pair = CalibratedStereoPair::from_rig(&rig, 0.15).unwrap();
        let rig_se3_plane = Isometry3::from_parts(
            Translation3::new(0.0, 0.0, 0.35),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        );
        let left_se3_plane = rig.left.parent_se3_camera.inverse() * rig_se3_plane;
        let turned = rig.left_se3_right
            * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), pitch_deg.to_radians());
        let (left, right): (Vec<Point2f>, Vec<Point2f>) = points_m
            .iter()
            .map(|p| {
                let in_left = left_se3_plane * Point3::new(p[0], p[1], height_m);
                let l = pair.cam_left().project_point(&in_left).unwrap();
                let r = pair
                    .cam_right()
                    .project_point(&(turned.inverse() * in_left))
                    .unwrap();
                (
                    Point2f::new(l.x as f32, l.y as f32),
                    Point2f::new(r.x as f32, r.y as f32),
                )
            })
            .unzip();
        // The ends stay free, so that every left point has a counterpart.
        let inner: Vec<Point2f> = left[40..left.len() - 40]
            .iter()
            .step_by(8)
            .copied()
            .collect();
        let right = Curve::open(right).unwrap();
        super::pitch_check::read_pitch(&pair, &inner, &right, &left_se3_plane).unwrap()
    }

    /// 401 points of a straight edge of 80 mm at `angle_deg` to the baseline.
    fn straight_edge(angle_deg: f64) -> Vec<[f64; 2]> {
        let (s, c) = angle_deg.to_radians().sin_cos();
        (-200..=200)
            .map(|i| 2e-4 * f64::from(i))
            .map(|w| [w * c, w * s])
            .collect()
    }

    /// Points of a round edge of radius 30 mm: the quarter between the directions along and across
    /// the baseline, and 9 degrees more at each end that no left point uses.
    fn quarter_circle() -> Vec<[f64; 2]> {
        (-40..=440)
            .map(|i| (0.225 * f64::from(i)).to_radians())
            .map(|a| [0.03 * a.cos(), 0.03 * a.sin()])
            .collect()
    }

    /// A pitch error moves the right image by `f · pitch`. Of that the edge shows the component
    /// across itself, `f · pitch · sin a` at the direction `a` of its normal, and the height takes
    /// the part of it that looks like `cos a`. Over a quarter circle the rest is
    /// `√(1/2 − 2/π²)` = 0.545 of the whole, along the baseline all of it.
    #[test]
    fn the_residual_is_the_pitch_error_in_pixels() {
        let quarter = (0.5 - 2.0 / std::f64::consts::PI.powi(2)).sqrt();
        for pitch_deg in [-0.3_f64, -0.05, 0.05, 0.1, 0.3] {
            for (edge, share) in [(quarter_circle(), quarter), (straight_edge(0.0), 1.0)] {
                let r = read_edge(&edge, pitch_deg, 0.0);
                let expected_px = 520.0 * pitch_deg.abs().to_radians() * share;
                assert!(
                    (r.residual_px / expected_px - 1.0).abs() < 0.04,
                    "{pitch_deg}°: {r:?}, expected {expected_px} px"
                );
                assert!((r.pitch_deg / pitch_deg - 1.0).abs() < 0.02, "{r:?}");
                assert!(r.unexplained_px < 0.02, "{r:?}");
            }
        }
    }

    /// Another height of the part is no pitch error, and it does not hide one.
    #[test]
    fn a_wrong_height_does_not_read_as_pitch() {
        for height_m in [-0.01, 0.002, 0.01] {
            let r = read_edge(&quarter_circle(), 0.0, height_m);
            assert!(r.residual_px < 0.02, "{height_m} m: {r:?}");
            assert!(r.unexplained_px < 0.02, "{height_m} m: {r:?}");
            let both = read_edge(&quarter_circle(), 0.1, height_m);
            assert!((both.pitch_deg - 0.1).abs() < 0.003, "{both:?}");
        }
    }

    /// On a straight edge that is not parallel to the baseline a pitch error looks like another
    /// height: from half a degree on the check sees nothing.
    #[test]
    fn a_straight_edge_off_the_baseline_is_not_checked() {
        let seen = |angle_deg| read_edge(&straight_edge(angle_deg), 0.0, 0.0);
        assert!(seen(0.0).sensitivity_px_per_deg > 8.5);
        assert!(seen(1.0).sensitivity_px_per_deg < 1.0);
        let judge = |angle_deg| {
            StereoPitchMonitor::new(StereoPitchCheckConfig::default(), 0.15)
                .update(Some(seen(angle_deg)))
        };
        assert_eq!(judge(0.0), StereoPitchVerdict::InOrder);
        for angle_deg in [0.5, 1.0, 10.0, 45.0, 80.0] {
            assert_eq!(
                judge(angle_deg),
                StereoPitchVerdict::NotChecked,
                "{angle_deg}°"
            );
        }
    }

    /// Where the baseline runs across the edge a pitch error slides along it: the pair says so
    /// instead of calling the rig good.
    #[test]
    fn an_edge_across_the_baseline_is_not_checked() {
        let out = track_half_plane(0.0, StereoEdgeConfig::default());
        assert_eq!(out.status, vg_core::ObservationStatus::Valid);
        assert_eq!(out.diagnostics.pitch_check, StereoPitchVerdict::NotChecked);
        assert!(!out.diagnostics.pitch_fault);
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

    /// A tracker over a rig whose baseline runs across the edge `x = 0`, and the plane it assumes
    /// 0.35 m in front of the rig.
    struct AcrossEdge {
        rig: StereoRigCalibration,
        tracker: StereoEdgeTracker,
        assumed_plane: Isometry3<f64>,
        hint_s_mm: f64,
    }

    impl AcrossEdge {
        fn new(cfg: StereoEdgeConfig) -> Self {
            Self {
                rig: test_stereo_rig(0.080, 0.35, 520.0, [320, 240]),
                tracker: StereoEdgeTracker::new(cfg, None),
                hint_s_mm: 60.0,
                // The plane normal points back to the cameras.
                assumed_plane: Isometry3::from_parts(
                    Translation3::new(0.0, 0.0, 0.35),
                    UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
                ),
            }
        }

        /// One frame of an edge that lies `height_m` above the assumed plane and that the right
        /// eye sees displaced by `right_shift_m`.
        fn track(&mut self, height_m: f64, right_shift_m: f64) -> StereoEdgeTrackOutcome {
            self.track_views(height_m, right_shift_m, None)
        }

        /// One frame in which glare blinds the right eye.
        fn track_left_only(&mut self, height_m: f64) -> StereoEdgeTrackOutcome {
            self.track_views(height_m, 0.0, Some(255))
        }

        fn track_views(
            &mut self,
            height_m: f64,
            right_shift_m: f64,
            right_level: Option<u8>,
        ) -> StereoEdgeTrackOutcome {
            use vision_metrology::{Point2f, curve::Curve};
            let true_plane = self.assumed_plane * Isometry3::translation(0.0, 0.0, height_m);
            let view = |cam: &CameraCalibration, shift| {
                half_plane_view(cam, &cam.parent_se3_camera, &true_plane, shift)
            };
            // The bright side is on the left of the travel direction.
            let prior = Curve::open(
                (0..=60)
                    .map(|i| Point2f::new(0.0, 60.0 - 2.0 * i as f32))
                    .collect(),
            )
            .unwrap();
            let right = if let Some(right_level) = right_level {
                let [w, h] = self.rig.right.resolution.map(|n| n as usize);
                vision_metrology::Image::from_vec(w, h, vec![right_level; w * h]).unwrap()
            } else {
                view(&self.rig.right, right_shift_m)
            };
            self.tracker
                .track(
                    &view(&self.rig.left, 0.0),
                    &right,
                    &self.rig,
                    &self.rig.left.parent_se3_camera,
                    &self.assumed_plane,
                    &prior,
                    self.hint_s_mm,
                    None,
                    &vg_core::CalibrationUncertainty::default(),
                )
                .unwrap()
        }

        /// Height of the tracked plane above the assumed one (m).
        fn height_m(&self) -> f64 {
            self.tracker.last_plane_world().map_or(0.0, |p| {
                (self.assumed_plane.inverse() * p).translation.vector.z
            })
        }
    }

    /// One frame on the assumed plane, by a new tracker.
    fn track_half_plane(right_shift_m: f64, cfg: StereoEdgeConfig) -> StereoEdgeTrackOutcome {
        AcrossEdge::new(cfg).track(0.0, right_shift_m)
    }

    /// Seen across the baseline, a wrong plane height pulls the two eyes' edges apart: 10 mm by
    /// 2.3 mm. The height comes from the epipolar matches, which do not depend on the plane.
    #[test]
    fn a_wrong_plane_height_is_recovered_before_the_eyes_are_judged() {
        use vg_core::ObservationStatus;
        for height_mm in [-20.0, -10.0, 10.0, 20.0] {
            let mut scene = AcrossEdge::new(StereoEdgeConfig::default());
            let mut statuses = Vec::new();
            for _ in 0..4 {
                let out = scene.track(1e-3 * height_mm, 0.0);
                statuses.push(out.status);
                if let Some(obs) = out.observation {
                    let x_m = obs.edge_point_world_m[0];
                    assert!(x_m.abs() < 3e-4, "{height_mm} mm: edge at {x_m} m");
                }
            }
            assert_eq!(statuses[0], ObservationStatus::Ambiguous, "{height_mm} mm");
            assert_eq!(statuses[3], ObservationStatus::Valid, "{height_mm} mm");
            let err_mm = 1e3 * scene.height_m() - height_mm;
            assert!(
                err_mm.abs() < 0.5,
                "{height_mm} mm: height off by {err_mm} mm"
            );
        }
    }

    /// A height that no agreement has confirmed is only a trial for the next pair of images.
    #[test]
    fn an_unconfirmed_height_is_never_used_for_a_measurement() {
        use vg_core::{ObservationStatus, StereoEyeMode};
        let one_eye_first = AcrossEdge::new(StereoEdgeConfig::default())
            .track_left_only(0.02)
            .observation
            .unwrap();
        let mut scene = AcrossEdge::new(StereoEdgeConfig::default());
        let out = scene.track(0.02, 0.0);
        assert_eq!(out.status, ObservationStatus::Ambiguous);
        assert_eq!(scene.height_m(), 0.0, "the trial height is not reported");
        // One eye cannot judge the trial height, so it measures on the initial plane.
        let out = scene.track_left_only(0.02);
        assert_eq!(out.diagnostics.eye_mode, StereoEyeMode::LeftOnly);
        let obs = out.observation.unwrap();
        assert_eq!(obs.edge_point_world_m, one_eye_first.edge_point_world_m);
        // The height still recovers with both eyes, and one eye then uses it.
        for _ in 0..3 {
            scene.track(0.02, 0.0);
        }
        assert!((scene.height_m() - 0.02).abs() < 5e-4);
        let obs = scene.track_left_only(0.02).observation.unwrap();
        assert!(obs.edge_point_world_m[0].abs() < 3e-4, "{obs:?}");
    }

    /// The agreement itself confirms the trial height, also when no match gives a new one.
    #[test]
    fn a_trial_height_on_which_the_eyes_agree_is_kept() {
        use vg_core::ObservationStatus;
        let mut scene = AcrossEdge::new(StereoEdgeConfig::default());
        assert_eq!(scene.track(0.02, 0.0).status, ObservationStatus::Ambiguous);
        // The edge is at 0.33 m; every match is outside the depth range.
        scene.tracker.cfg.z_min_m = 0.6;
        for i in 0..3 {
            let out = scene.track(0.02, 0.0);
            assert_eq!(out.diagnostics.valid_matches, 0);
            assert_eq!(out.status, ObservationStatus::Valid, "frame {i}");
            assert!((scene.height_m() - 0.02).abs() < 5e-4, "frame {i}");
        }
    }

    /// Once the eyes have agreed the height is known, and a later split is not explained by it.
    #[test]
    fn a_known_height_is_not_changed_to_make_the_eyes_agree() {
        use vg_core::ObservationStatus;
        let mut scene = AcrossEdge::new(StereoEdgeConfig::default());
        assert_eq!(scene.track(0.0, 0.0).status, ObservationStatus::Valid);
        let height_m = scene.height_m();
        for i in 0..10 {
            let out = scene.track(0.0, 0.005);
            assert_eq!(out.status, ObservationStatus::Ambiguous, "frame {i}");
            assert_eq!(scene.height_m(), height_m, "frame {i}");
        }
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

    /// One eye does not see the edge although nothing blinds it: the height is not measured, and
    /// that is no evidence about the rig.
    #[test]
    fn one_eye_without_glare_gives_no_measurement_and_no_rig_fault() {
        let mut scene = AcrossEdge::new(StereoEdgeConfig::default());
        assert!(scene.track(0.0, 0.0).status.is_usable());
        for _ in 0..30 {
            let out = scene.track_views(0.0, 0.0, Some(40));
            assert_eq!(out.status, vg_core::ObservationStatus::Ambiguous);
            assert!(out.observation.is_none());
            assert!(out.ambiguity.unwrap().contains("only one eye"));
            assert_eq!(out.diagnostics.pitch_check, StereoPitchVerdict::NotChecked);
            assert!(!out.diagnostics.pitch_fault);
        }
    }

    /// Under glare one eye goes on for 57 mm along the edge and no further, until both agree.
    #[test]
    fn one_eye_under_glare_goes_on_for_a_limited_way() {
        let mut scene = AcrossEdge::new(StereoEdgeConfig::default());
        scene.hint_s_mm = 30.0;
        assert!(scene.track(0.0, 0.0).status.is_usable());
        let usable = |scene: &mut AcrossEdge, s_mm| {
            scene.hint_s_mm = s_mm;
            scene.track_left_only(0.0).status.is_usable()
        };
        assert!(usable(&mut scene, 30.0));
        assert!(usable(&mut scene, 60.0));
        assert!(usable(&mut scene, 86.0));
        assert!(!usable(&mut scene, 88.0));
        assert!(scene.track(0.0, 0.0).status.is_usable());
        assert!(usable(&mut scene, 88.0));
    }

    /// Eyes that agree while no match gives a height do not start the 57 mm again: here they
    /// agree every 50 mm. With a measured height every time, one eye may always go on.
    #[test]
    fn an_agreement_without_a_height_does_not_extend_the_way_of_one_eye() {
        let usable_legs = |z_min_m: f64| {
            let mut scene = AcrossEdge::new(StereoEdgeConfig::default());
            scene.hint_s_mm = 30.0;
            assert!(scene.track(0.0, 0.0).status.is_usable());
            scene.tracker.cfg.z_min_m = z_min_m;
            let mut usable = 0;
            for leg in 0..20 {
                for step in 1..=5 {
                    let way_mm = 10.0 * f64::from(step);
                    scene.hint_s_mm = if leg % 2 == 0 {
                        30.0 + way_mm
                    } else {
                        80.0 - way_mm
                    };
                    if !scene.track_left_only(0.0).status.is_usable() {
                        return usable;
                    }
                }
                let out = scene.track(0.0, 0.0);
                assert!(out.status.is_usable());
                assert_eq!(out.diagnostics.valid_matches == 0, z_min_m > 0.35);
                usable += 1;
            }
            usable
        };
        // Every match of the edge at 0.35 m is outside a depth range from 0.6 m.
        assert_eq!(usable_legs(0.6), 1);
        assert_eq!(usable_legs(StereoEdgeConfig::default().z_min_m), 20);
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

    /// A rig that declares a larger error of its own is not refused for it.
    #[test]
    fn the_rigs_own_uncertainty_is_part_of_the_agreement() {
        use vg_core::ObservationStatus;
        let split = |baseline_sigma_mm, vergence_sigma_deg| {
            let mut scene = AcrossEdge::new(StereoEdgeConfig::default());
            scene.rig.baseline_sigma_mm = baseline_sigma_mm;
            scene.rig.vergence_sigma_deg = vergence_sigma_deg;
            scene.track(0.0, 0.0025).status
        };
        assert_eq!(split(0.05, 0.02), ObservationStatus::Ambiguous);
        assert_eq!(split(1.0, 0.02), ObservationStatus::Valid);
        // 0.16 degrees at 0.35 m is 1 mm.
        assert_eq!(split(0.05, 0.16), ObservationStatus::Valid);
    }
}
