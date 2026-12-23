//! Glare-aware binocular edge tracking with a single-eye fallback.

use nalgebra::{Isometry3, Point3, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::frames::m_to_mm;
use vg_core::{
    CalibrationUncertainty, LocalEdgeObservation, ObservationStatus, OverlaySnapshot2D,
    StereoDiagnostics, StereoEyeMode, StereoPitchVerdict, StereoRigCalibration, TaskCovariance2D,
};
use vision_metrology::Image;
use vision_metrology::curve::Curve;

use crate::error::Result;
use crate::eye_in_hand::{CameraEdgeTrack, LocalTrackerConfig, track_edge_on_plane};
use crate::util::median_finite;

use super::matching::collect_epipolar_curve_matches;
use super::pair::CalibratedStereoPair;
use super::pitch_check::{StereoPitchCheckConfig, StereoPitchMonitor, read_pitch};

/// Largest squared Mahalanobis distance between the two eyes' edges (lateral offset and yaw) at
/// which they are fused: the 99.9 % quantile of chi-square with 2 degrees of freedom
/// (dimensionless).
const EYE_AGREEMENT_CHI2_2_999: f64 = 13.816;

/// The two eyes disagree, and what may be behind it.
const EYES_DISAGREE: &str = "the two eyes see the edge in different places; possible causes: \
     stereo or hand-eye calibration, glare, a wrong plane height";

/// One eye without the edge, and no glare that explains it.
const ONE_EYE_WITHOUT_GLARE: &str = "only one eye sees the edge and glare does not explain it, so \
     the height is not measured";

/// One eye has gone on for too long with a height that nobody measures.
const ONE_EYE_TOO_LONG: &str = "glare blinds one eye and the height was last measured too far \
     back, so it is no longer known";

/// Fraction of saturated edge stations below which glare does not explain what an eye sees
/// (dimensionless).
const NEGLIGIBLE_SATURATION: f64 = 0.05;

/// Configuration for [`StereoEdgeTracker`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct StereoEdgeConfig {
    /// Per-eye subpixel edge tracker tuning.
    pub local: LocalTrackerConfig,
    /// Pitch check of the pair.
    pub pitch_check: StereoPitchCheckConfig,
    /// Assumed 1-sigma pixel localization noise (px).
    pub pixel_sigma_px: f64,
    /// Saturation fraction above which one eye triggers asymmetric clean-eye fallback.
    pub max_eye_sat_frac: f64,
    /// Minimum clean (unsaturated) edge stations required for an eye to count as clean.
    pub min_clean_stations: usize,
    /// Minimum stereo epipolar search depth (m).
    pub z_min_m: f64,
    /// Maximum stereo epipolar search depth (m).
    pub z_max_m: f64,
    /// Longest way along the edge, counted from where the height was last measured, on which one
    /// eye may go on with that height (mm). A surface that leaves this height at 1° is 1 mm off after 57 mm.
    pub max_one_eye_travel_mm: f64,
}

impl Default for StereoEdgeConfig {
    fn default() -> Self {
        Self {
            local: LocalTrackerConfig::default(),
            pitch_check: StereoPitchCheckConfig::default(),
            pixel_sigma_px: 0.15,
            max_eye_sat_frac: 0.45,
            min_clean_stations: 6,
            z_min_m: 0.12,
            z_max_m: 1.20,
            max_one_eye_travel_mm: 57.0,
        }
    }
}

/// Result from one [`StereoEdgeTracker::track`] update.
#[derive(Clone, Debug)]
pub struct StereoEdgeTrackOutcome {
    /// Explicit observation status (`Valid`, `Lost`, `OutOfView`, or `Ambiguous` when the two eyes
    /// see the edge in different places or one eye cannot vouch for the height).
    pub status: ObservationStatus,
    /// Scalar quality score in `[0, 1]`.
    pub quality: f64,
    /// Why the observation is `Ambiguous`, for the operator.
    pub ambiguity: Option<&'static str>,
    /// Stereo-fused or fallback single-eye local edge observation.
    pub observation: Option<LocalEdgeObservation>,
    /// Updated arc length along the prior curve (mm).
    pub updated_s_mm: f64,
    /// Stereo matching, glare fallback and pitch check.
    pub diagnostics: StereoDiagnostics,
    /// Left eye pixel overlay.
    pub overlay_left: OverlaySnapshot2D,
    /// Right eye pixel overlay.
    pub overlay_right: OverlaySnapshot2D,
}

/// Stateful eye-in-hand stereo edge tracker with glare-aware asymmetric single-eye
/// fallback and a pitch check of the pair.
#[derive(Clone, Debug)]
pub struct StereoEdgeTracker {
    pub(super) cfg: StereoEdgeConfig,
    pitch: StereoPitchMonitor,
    last_plane_world: Option<Isometry3<f64>>,
    /// A plane height on which only the next image pair is judged. It becomes the tracking plane
    /// when the eyes agree there.
    trial_plane_world: Option<Isometry3<f64>>,
    /// The eyes have agreed while their matches gave a height, so the plane height is known.
    height_confirmed: bool,
    /// Way along the edge since the height was last measured (mm). Eyes that agree without a
    /// height from their matches do not end it.
    unmeasured_travel_mm: f64,
    /// Position of the last image pair (mm).
    last_s_mm: Option<f64>,
}

impl StereoEdgeTracker {
    /// Create a new [`StereoEdgeTracker`] with optional initial verified 3D plane (`world_se3_plane`).
    #[must_use]
    pub fn new(cfg: StereoEdgeConfig, initial_plane_world: Option<Isometry3<f64>>) -> Self {
        Self {
            pitch: StereoPitchMonitor::new(cfg.pitch_check, cfg.pixel_sigma_px),
            cfg,
            last_plane_world: initial_plane_world,
            trial_plane_world: None,
            height_confirmed: false,
            unmeasured_travel_mm: 0.0,
            last_s_mm: None,
        }
    }

    /// The pitch check of the pair.
    #[must_use]
    pub const fn pitch_monitor(&self) -> &StereoPitchMonitor {
        &self.pitch
    }

    /// Borrow the 3D tracking plane in world coordinates: the last one on which the eyes agreed,
    /// or the initial one before that.
    #[must_use]
    pub const fn last_plane_world(&self) -> Option<&Isometry3<f64>> {
        self.last_plane_world.as_ref()
    }

    /// Track the local boundary in synchronized `img_left` / `img_right` wrist stereo images. Both
    /// eyes measure the edge point nearest to `near`, as in [`crate::track_local_edge`].
    ///
    /// Two eyes that see the edge in different places are never fused: the outcome is `Ambiguous`.
    /// Where the baseline runs across the edge, a wrong plane height has the same effect as two
    /// different edges, and one image pair cannot tell them apart. Until the eyes have agreed
    /// once, a disagreement without glare is taken for a wrong height: the next pair is judged on
    /// a trial plane at the triangulated height, which becomes the tracking plane when the eyes
    /// agree there. After that the height is known and a disagreement leaves it alone.
    ///
    /// One eye cannot judge a trial plane, so it always measures on the tracking plane, and only
    /// while glare explains why the other eye sees nothing and for a limited way
    /// ([`StereoEdgeConfig::max_one_eye_travel_mm`]). Otherwise the outcome is `Ambiguous`.
    #[allow(clippy::too_many_arguments)]
    pub fn track(
        &mut self,
        img_left: &Image<u8>,
        img_right: &Image<u8>,
        rig: &StereoRigCalibration,
        assumed_world_se3_left: &Isometry3<f64>,
        world_se3_table: &Isometry3<f64>,
        prior_plane_mm: &Curve,
        hint_s_mm: f64,
        near: Option<&Point3<f64>>,
        uncertainty: &CalibrationUncertainty,
    ) -> Result<StereoEdgeTrackOutcome> {
        let from_s_mm = self.last_s_mm.replace(hint_s_mm).unwrap_or(hint_s_mm);
        self.unmeasured_travel_mm += arc_difference_mm(prior_plane_mm, from_s_mm, hint_s_mm).abs();
        let tracking_plane = self.last_plane_world.unwrap_or(*world_se3_table);
        let trial_plane = self.trial_plane_world.take();
        let mut active_plane = trial_plane.unwrap_or(tracking_plane);
        let assumed_world_se3_right = assumed_world_se3_left * rig.left_se3_right;
        let track_eyes = |plane: &Isometry3<f64>| -> Result<_> {
            let eye = |img, cam, world_se3_cam| {
                track_edge_on_plane(
                    img,
                    cam,
                    world_se3_cam,
                    plane,
                    uncertainty,
                    prior_plane_mm,
                    hint_s_mm,
                    near,
                    &self.cfg.local,
                )
            };
            let l = eye(img_left, &rig.left, assumed_world_se3_left)?;
            let r = eye(img_right, &rig.right, &assumed_world_se3_right)?;
            let clean = (is_eye_clean(&l, &self.cfg), is_eye_clean(&r, &self.cfg));
            Ok((l, r, clean))
        };

        let (mut track_l, mut track_r, mut clean) = track_eyes(&active_plane)?;
        if trial_plane.is_some() && clean != (true, true) {
            active_plane = tracking_plane;
            (track_l, track_r, clean) = track_eyes(&active_plane)?;
        }

        match clean {
            (true, true) => {
                let updated_s_mm = mean_arc_position_mm(
                    prior_plane_mm,
                    track_l.outcome.updated_s_mm,
                    track_r.outcome.updated_s_mm,
                );
                self.fuse_binocular(
                    rig,
                    assumed_world_se3_left,
                    &active_plane,
                    track_l,
                    track_r,
                    updated_s_mm,
                    hint_s_mm,
                )
            }
            (true, false) => {
                Ok(self.fallback_single_eye(StereoEyeMode::LeftOnly, track_l, track_r, hint_s_mm))
            }
            (false, true) => {
                Ok(self.fallback_single_eye(StereoEyeMode::RightOnly, track_r, track_l, hint_s_mm))
            }
            (false, false) => {
                let both_oov = track_l.outcome.status == ObservationStatus::OutOfView
                    && track_r.outcome.status == ObservationStatus::OutOfView;
                Ok(StereoEdgeTrackOutcome {
                    status: if both_oov {
                        ObservationStatus::OutOfView
                    } else {
                        ObservationStatus::Lost
                    },
                    quality: 0.0,
                    ambiguity: None,
                    observation: None,
                    updated_s_mm: hint_s_mm,
                    diagnostics: StereoDiagnostics {
                        eye_mode: StereoEyeMode::Binocular,
                        pitch_fault: self.pitch.is_faulted(),
                        ..StereoDiagnostics::default()
                    },
                    overlay_left: track_l.outcome.overlay,
                    overlay_right: track_r.outcome.overlay,
                })
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn fuse_binocular(
        &mut self,
        rig: &StereoRigCalibration,
        assumed_world_se3_left: &Isometry3<f64>,
        active_plane: &Isometry3<f64>,
        track_l: CameraEdgeTrack,
        track_r: CameraEdgeTrack,
        updated_s_mm: f64,
        hint_s_mm: f64,
    ) -> Result<StereoEdgeTrackOutcome> {
        let pair = CalibratedStereoPair::from_rig(rig, self.cfg.pixel_sigma_px)?;
        let mut z_offsets_m = Vec::new();
        let mut metric_matches = 0;
        let mut var_sum = [0.0_f64; 3];
        if let (Some(curve_l), Some(curve_r)) = (&track_l.active_curve_px, &track_r.active_curve_px)
        {
            let matched = collect_epipolar_curve_matches(
                &pair,
                &track_l.clean_points_px,
                curve_l,
                curve_r,
                self.cfg.z_min_m,
                self.cfg.z_max_m,
                2.5,
            );
            metric_matches = matched.len();
            for c in &matched {
                var_sum[0] += c.stereo_pt.cov_total_m2[0][0];
                var_sum[1] += c.stereo_pt.cov_total_m2[1][1];
                var_sum[2] += c.stereo_pt.cov_total_m2[2][2];
                let p_w = assumed_world_se3_left * Point3::from_slice(&c.stereo_pt.point_cam_m);
                let p_plane = active_plane.inverse() * p_w;
                z_offsets_m.push(p_plane.z);
            }
        }

        let no_glare = track_l.saturated_station_frac < NEGLIGIBLE_SATURATION
            && track_r.saturated_station_frac < NEGLIGIBLE_SATURATION;
        // Under glare the eyes may follow two different bright lines, which looks like pitch.
        let reading = track_r
            .active_curve_px
            .as_ref()
            .filter(|_| no_glare)
            .and_then(|right| {
                let left_se3_plane = assumed_world_se3_left.inverse() * active_plane;
                read_pitch(&pair, &track_l.clean_points_px, right, &left_se3_plane)
            });
        let pitch_check = self.pitch.update(reading);
        let obs_l = track_l
            .outcome
            .observation
            .expect("clean left track has observation");
        let obs_r = track_r
            .outcome
            .observation
            .expect("clean right track has observation");
        let eyes_agree = eyes_agree(&obs_l, &obs_r, rig, assumed_world_se3_left);
        if eyes_agree {
            self.last_plane_world = Some(*active_plane);
        }
        if metric_matches >= 4 {
            // Smoothly anchor tracked plane Z height from stereo median without drifting wildly.
            // Eyes on different edges would triangulate a height that belongs to neither, so a
            // disagreement gives only a trial height, and only while the height is unconfirmed.
            let gain = match (eyes_agree, self.height_confirmed) {
                (true, _) => 0.5,
                (false, false) if no_glare => 1.0,
                (false, _) => 0.0,
            };
            if gain > 0.0
                && let Some(med_dz) = median_finite(z_offsets_m.iter().copied())
                && med_dz.abs() < 0.05
            {
                let mut updated = *active_plane;
                updated.translation.vector +=
                    active_plane.rotation * Vector3::new(0.0, 0.0, gain * med_dz);
                if eyes_agree {
                    self.last_plane_world = Some(updated);
                    self.height_confirmed = true;
                    self.unmeasured_travel_mm = 0.0;
                } else {
                    self.trial_plane_world = Some(updated);
                }
            }
        }

        let n_m = metric_matches as f64;
        let diagnostics = StereoDiagnostics {
            eye_mode: StereoEyeMode::Binocular,
            valid_matches: metric_matches,
            plane_rms_mm: None,
            pos_sigma_mm: (metric_matches > 0).then(|| var_sum.map(|v| m_to_mm((v / n_m).sqrt()))),
            pitch_check,
            pitch_residual_px: reading.map(|r| r.residual_px),
            pitch_fault: self.pitch.is_faulted(),
        };
        if !eyes_agree {
            return Ok(StereoEdgeTrackOutcome {
                status: ObservationStatus::Ambiguous,
                quality: 0.0,
                ambiguity: Some(EYES_DISAGREE),
                observation: None,
                updated_s_mm: hint_s_mm,
                diagnostics,
                overlay_left: track_l.outcome.overlay,
                overlay_right: track_r.outcome.overlay,
            });
        }

        let edge_pt = [
            0.5 * (obs_l.edge_point_world_m[0] + obs_r.edge_point_world_m[0]),
            0.5 * (obs_l.edge_point_world_m[1] + obs_r.edge_point_world_m[1]),
            0.5 * (obs_l.edge_point_world_m[2] + obs_r.edge_point_world_m[2]),
        ];
        let tx = obs_l.tangent_world[0] + obs_r.tangent_world[0];
        let ty = obs_l.tangent_world[1] + obs_r.tangent_world[1];
        let t_norm = tx.hypot(ty).max(1e-12);
        let tangent_world = [tx / t_norm, ty / t_norm];
        let normal_world = [-tangent_world[1], tangent_world[0]];
        let lateral_error_mm = 0.5 * (obs_l.lateral_error_mm + obs_r.lateral_error_mm);
        let cov_l = obs_l.covariance.unwrap_or_default();
        let cov_r = obs_r.covariance.unwrap_or_default();
        let meas_lat = std::f64::consts::FRAC_1_SQRT_2
            * 0.5
            * (cov_l.measurement_sigma_lat_mm + cov_r.measurement_sigma_lat_mm);
        let cal_lat = 0.5 * (cov_l.calibration_sigma_lat_mm + cov_r.calibration_sigma_lat_mm);
        let meas_yaw = std::f64::consts::FRAC_1_SQRT_2
            * 0.5
            * (cov_l.measurement_sigma_yaw_deg + cov_r.measurement_sigma_yaw_deg);
        let cal_yaw = 0.5 * (cov_l.calibration_sigma_yaw_deg + cov_r.calibration_sigma_yaw_deg);
        let fused_cov = TaskCovariance2D {
            var_lat_mm2: meas_lat.powi(2) + cal_lat.powi(2),
            var_yaw_deg2: meas_yaw.powi(2) + cal_yaw.powi(2),
            cov_lat_yaw: 0.5 * (cov_l.cov_lat_yaw + cov_r.cov_lat_yaw),
            measurement_sigma_lat_mm: meas_lat,
            calibration_sigma_lat_mm: cal_lat,
            measurement_sigma_yaw_deg: meas_yaw,
            calibration_sigma_yaw_deg: cal_yaw,
            saturated_station_frac: 0.5
                * (cov_l.saturated_station_frac + cov_r.saturated_station_frac),
        };

        Ok(StereoEdgeTrackOutcome {
            status: ObservationStatus::Valid,
            quality: 0.5 * (track_l.outcome.quality + track_r.outcome.quality),
            ambiguity: None,
            observation: Some(LocalEdgeObservation {
                edge_point_world_m: edge_pt,
                tangent_world,
                normal_world,
                lateral_error_mm,
                curvature_inv_mm: 0.5 * (obs_l.curvature_inv_mm + obs_r.curvature_inv_mm),
                support: 0.5 * (obs_l.support + obs_r.support),
                residual_rms_px: 0.5 * (obs_l.residual_rms_px + obs_r.residual_rms_px),
                covariance: Some(fused_cov),
                overlay: obs_l.overlay,
                stereo: Some(diagnostics),
            }),
            updated_s_mm,
            diagnostics,
            overlay_left: track_l.outcome.overlay,
            overlay_right: track_r.outcome.overlay,
        })
    }

    fn fallback_single_eye(
        &mut self,
        mode: StereoEyeMode,
        clean_track: CameraEdgeTrack,
        other_track: CameraEdgeTrack,
        hint_s_mm: f64,
    ) -> StereoEdgeTrackOutcome {
        let height_unknown = if other_track.glare_station_frac < NEGLIGIBLE_SATURATION {
            Some(ONE_EYE_WITHOUT_GLARE)
        } else if self.unmeasured_travel_mm > self.cfg.max_one_eye_travel_mm {
            Some(ONE_EYE_TOO_LONG)
        } else {
            None
        };
        let clean_is_left = mode == StereoEyeMode::LeftOnly;
        let other_overlay = other_track.outcome.overlay;
        let mut obs = clean_track
            .outcome
            .observation
            .expect("clean track has observation");
        if let Some(ref mut cov) = obs.covariance {
            cov.calibration_sigma_lat_mm *= 1.35;
            cov.var_lat_mm2 =
                cov.measurement_sigma_lat_mm.powi(2) + cov.calibration_sigma_lat_mm.powi(2);
        }
        let diagnostics = StereoDiagnostics {
            eye_mode: mode,
            valid_matches: 0,
            plane_rms_mm: None,
            pos_sigma_mm: obs.covariance.map(|c| {
                let lat = c.var_lat_mm2.sqrt();
                [lat, lat, 2.0 * c.calibration_sigma_lat_mm]
            }),
            pitch_check: StereoPitchVerdict::NotChecked,
            pitch_residual_px: None,
            pitch_fault: self.pitch.is_faulted(),
        };
        obs.stereo = Some(diagnostics);
        let (overlay_left, overlay_right) = if clean_is_left {
            (clean_track.outcome.overlay, other_overlay)
        } else {
            (other_overlay, clean_track.outcome.overlay)
        };
        if let Some(why) = height_unknown {
            return StereoEdgeTrackOutcome {
                status: ObservationStatus::Ambiguous,
                quality: 0.0,
                ambiguity: Some(why),
                observation: None,
                updated_s_mm: hint_s_mm,
                diagnostics,
                overlay_left,
                overlay_right,
            };
        }
        StereoEdgeTrackOutcome {
            status: ObservationStatus::Valid,
            quality: clean_track.outcome.quality * 0.9,
            ambiguity: None,
            observation: Some(obs),
            updated_s_mm: clean_track.outcome.updated_s_mm,
            diagnostics,
            overlay_left,
            overlay_right,
        }
    }
}

/// Whether two eyes see the same edge: the offset between their edge points across the edge (mm)
/// and the angle between their tangents (deg) against the sum of the eyes' own covariances and the
/// declared uncertainty of the rig.
///
/// Both covariances contain the calibration error the eyes share, so the test errs on the side of
/// agreement. Eyes whose covariance is unknown cannot be compared and do not agree.
fn eyes_agree(
    l: &LocalEdgeObservation,
    r: &LocalEdgeObservation,
    rig: &StereoRigCalibration,
    assumed_world_se3_left: &Isometry3<f64>,
) -> bool {
    let (Some(cl), Some(cr)) = (&l.covariance, &r.covariance) else {
        return false;
    };
    let (tl, tr) = (l.tangent_world, r.tangent_world);
    let mean = [tl[0] + tr[0], tl[1] + tr[1]];
    let norm = mean[0].hypot(mean[1]);
    let d_mm = [0, 1].map(|i| m_to_mm(l.edge_point_world_m[i] - r.edge_point_world_m[i]));
    let lat_mm = (d_mm[1] * mean[0] - d_mm[0] * mean[1]) / norm;
    let yaw_deg = (tl[1] * tr[0] - tl[0] * tr[1])
        .atan2(tl[0] * tr[0] + tl[1] * tr[1])
        .to_degrees();
    // An error of the right camera's pose in the left one displaces and turns the right eye's edge.
    let range_mm = m_to_mm(
        (Vector3::from(l.edge_point_world_m) - assumed_world_se3_left.translation.vector).norm(),
    );
    let rig_yaw_deg = rig.vergence_sigma_deg;
    let rig_lat_mm = rig
        .baseline_sigma_mm
        .hypot(range_mm * rig_yaw_deg.to_radians());
    let (a, b, c) = (
        cl.var_lat_mm2 + cr.var_lat_mm2 + rig_lat_mm.powi(2),
        cl.cov_lat_yaw + cr.cov_lat_yaw,
        cl.var_yaw_deg2 + cr.var_yaw_deg2 + rig_yaw_deg.powi(2),
    );
    // An undefined distance (opposite tangents, a singular covariance) is no agreement either.
    let d2 = (c * lat_mm * lat_mm - 2.0 * b * lat_mm * yaw_deg + a * yaw_deg * yaw_deg)
        / (a * c - b * b);
    d2 <= EYE_AGREEMENT_CHI2_2_999
}

/// Mean of two arc-length positions on `curve` (mm). On a closed curve it lies on the shorter arc
/// between them: 2 mm before and 4 mm after the start average to 1 mm, not to the far side.
pub(super) fn mean_arc_position_mm(curve: &Curve, a_mm: f64, b_mm: f64) -> f64 {
    let mean = a_mm + 0.5 * arc_difference_mm(curve, a_mm, b_mm);
    if curve.is_closed() {
        mean.rem_euclid(f64::from(curve.length()))
    } else {
        mean
    }
}

/// Way along `curve` from `a_mm` to `b_mm` (mm), signed; on a closed curve the shorter one.
fn arc_difference_mm(curve: &Curve, a_mm: f64, b_mm: f64) -> f64 {
    if !curve.is_closed() {
        return b_mm - a_mm;
    }
    let length = f64::from(curve.length());
    let half = 0.5 * length;
    (b_mm - a_mm + half).rem_euclid(length) - half
}

pub(super) fn is_eye_clean(track: &CameraEdgeTrack, cfg: &StereoEdgeConfig) -> bool {
    track.outcome.status == ObservationStatus::Valid
        && track.outcome.observation.is_some()
        && track.saturated_station_frac <= cfg.max_eye_sat_frac
        && track.clean_points_px.len() >= cfg.min_clean_stations
}
