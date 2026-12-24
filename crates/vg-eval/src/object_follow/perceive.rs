//! Perception of one captured frame: frame-to-frame tracking seeded by the follower's
//! prediction, cold-start detection until a lock, the masked static-camera variants, and the
//! image overlays logged for display.

use anyhow::Result;
use nalgebra::{Isometry3, Translation3};
use vg_control::{OtherView, RefusedSearch};
use vg_core::{
    ObjectDetectCandidate, ObjectDetectEvidence, ObjectPoseObservation, ObjectTrackState,
    ObservationStatus, OverlayPoint2D, OverlayPolyline2D, OverlaySnapshot2D, StaticViewStep,
};
use vg_perception::{
    ObjectDetectOutcome, ObjectTrackOutcome, OcclusionMask, SupportPlaneHint,
    covariance_about_object_origin, detect_object_pose, detect_object_pose_in,
    detect_object_pose_masked_in, occluder_outlines_px, track_object_pose, track_object_pose_in,
    track_object_pose_masked_in, view_of_whole_part,
};
use vision_metrology::Image;

use crate::sim_loop::{LoopKernel, Stage as TimedStage, StepCtx};

use super::ObjectFollowMode;
use super::setup::nominal_station;
use super::static_cam::static_mask;

/// Most overlay segments / points stored per frame.
const MAX_OVERLAY_SEGMENTS: usize = 400;
const MAX_OVERLAY_POINTS: usize = 200;
/// Most overlay segments stored per detection candidate outline.
const MAX_CANDIDATE_SEGMENTS: usize = 120;

impl ObjectFollowMode<'_> {
    /// Prior for frame-to-frame tracking: the follower's filter predicted to the capture time,
    /// through the assumed camera pose. `None` sends perception back to detection.
    fn tracking_prior(&self, s: &StepCtx) -> Option<Isometry3<f64>> {
        if !self.perception.locked
            || self.perception.consecutive_lost >= self.spec.redetect_after_lost
        {
            return None;
        }
        let est = self.controller.filter().predict_to(s.cap_stamp_s)?;
        Some(self.perception_cam(s).inverse() * est.world_se3_object)
    }

    /// Assumed pose of the camera perception works in: the static camera of a G8 run, else
    /// the wrist camera at the encoder angles.
    fn perception_cam(&self, s: &StepCtx) -> Isometry3<f64> {
        self.stat
            .as_ref()
            .map_or(s.assumed_cam_cap, |st| st.assumed_world_se3_cam)
    }

    /// The tracker of this run's camera, with the predicted robot of this capture (`mask`, see
    /// [`static_mask`]) masked out on a static camera.
    fn track(
        &self,
        k: &LoopKernel<'_>,
        img: &Image<u8>,
        prior: &Isometry3<f64>,
        mask: Option<&OcclusionMask>,
    ) -> Result<ObjectTrackOutcome> {
        let Some(st) = &self.stat else {
            return Ok(track_object_pose(
                img,
                k.cell.assumed_calibration(),
                &self.model,
                prior,
                &self.spec.tracker,
            )?);
        };
        let Some(mask) = mask else {
            return Ok(track_object_pose_in(
                img,
                &st.assumed_cal,
                &self.model,
                prior,
                &st.tracker,
            )?);
        };
        Ok(track_object_pose_masked_in(
            img,
            &st.assumed_cal,
            &self.model,
            prior,
            &st.tracker,
            mask,
        )?)
    }

    pub(super) fn detect(
        &mut self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        img: &Image<u8>,
        mask: Option<&OcclusionMask>,
    ) -> Result<Option<ObjectTrackOutcome>> {
        self.frames.detections += 1;
        self.detection_this_step = true;
        // Task knowledge: the nominal support height on the assumed table and where the
        // object should be (the last estimate, else the nominal station, which is not where
        // the simulator put the part unless the two were configured alike).
        let assumed = k.cell.assumed_calibration().inner();
        let nominal = nominal_station(k.cfg);
        let station = assumed.world_se3_table
            * Translation3::new(nominal.x_m, nominal.y_m, self.motion.base_height_mm * 1e-3);
        let center = self
            .controller
            .filter()
            .predict_to(s.cap_stamp_s)
            .map_or(station.translation.vector, |e| {
                e.world_se3_object.translation.vector
            });
        let half = self.spec.detect_half_extent_mm * 1e-3;
        let mut hint = SupportPlaneHint {
            world_z_m: station.translation.vector.z,
            search_center_m: [center.x, center.y],
            search_half_extent_m: [half, half],
            axes_yaw_rad: assumed.world_se3_table.rotation.euler_angles().2,
        };
        let clock = k.stages.start();
        let det = match &self.stat {
            None => detect_object_pose(
                img,
                k.cell.assumed_calibration(),
                &self.model,
                &s.assumed_cam_cap,
                &hint,
                &self.spec.tracker,
            )?,
            Some(st) => {
                // Task knowledge of a static camera: the part lies somewhere in the camera's
                // working area around the aim point (not where the simulator put it).
                let aim = assumed.world_se3_table
                    * nalgebra::Point3::new(
                        st.spec.aim_mm[0] * 1e-3,
                        st.spec.aim_mm[1] * 1e-3,
                        0.0,
                    );
                let half = st.spec.search_half_extent_mm * 1e-3;
                hint.search_center_m = [aim.x, aim.y];
                hint.search_half_extent_m = [half, half];
                // A (re-)search must not match the robot's edges either: the predicted arm and
                // plate are masked in the chamfer search, the refinement and the verification.
                match mask {
                    Some(mask) => detect_object_pose_masked_in(
                        img,
                        &st.assumed_cal,
                        &self.model,
                        &st.assumed_world_se3_cam,
                        &hint,
                        &st.tracker,
                        mask,
                    )?,
                    None => detect_object_pose_in(
                        img,
                        &st.assumed_cal,
                        &self.model,
                        &st.assumed_world_se3_cam,
                        &hint,
                        &st.tracker,
                    )?,
                }
            }
        };
        k.stages.stop(TimedStage::Detect, clock);
        self.search_blind = det.all_refinements_occluded();
        let other_view = self.other_view(k, s, &det)?;
        self.record_detection(&det, s, other_view);
        if let Some(st) = self.stat.as_mut()
            && st.first_detection.is_none()
        {
            st.first_detection = Some((
                det.ambiguous() || det.best.is_none(),
                det.best
                    .as_ref()
                    .map(|b| st.assumed_world_se3_cam * b.camera_se3_object),
            ));
        }
        if det.ambiguous() {
            self.frames.ambiguous += 1;
            return Ok(None);
        }
        let Some(best) = det.best else {
            return Ok(None);
        };
        // Refine to a tracked state and covariance.
        let clock = k.stages.start();
        let refined = self.track(k, img, &best.camera_se3_object, mask)?;
        k.stages.stop(TimedStage::Track, clock);
        Ok(Some(refined))
    }

    /// Where the camera would see the whole part, if this start is refused, its centre holds and the
    /// run may look again. Everything in it comes from the image and the assumed calibration.
    fn other_view(
        &self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        det: &ObjectDetectOutcome,
    ) -> Result<Option<std::result::Result<OtherView, String>>> {
        let Some(best) = det
            .best
            .as_ref()
            .filter(|_| self.spec.look_again && det.centre_agreed)
        else {
            return Ok(None);
        };
        let view = view_of_whole_part(
            &k.cell.assumed_calibration().inner().eye_in_hand,
            &self.model,
            &s.assumed_cam_cap,
            &best.camera_se3_object,
            &self.spec.tracker,
        )?;
        let centre = best.camera_se3_object * self.model.center_obj_m();
        Ok(Some(match view {
            Ok(world_se3_cam) => Ok(OtherView {
                centre_world_m: s.assumed_cam_cap * centre,
                world_se3_cam,
            }),
            Err(why) => Err(why.describe().to_owned()),
        }))
    }

    /// Keep what a detection weighed for the step record and the camera overlay: its ranked
    /// hypotheses (assumed world), the decision margin and their projected outlines. `other_view` is
    /// the place from which the camera could look again after a refusal.
    pub(super) fn record_detection(
        &mut self,
        det: &ObjectDetectOutcome,
        s: &StepCtx,
        other_view: Option<Result<OtherView, String>>,
    ) {
        let cam = self.perception_cam(s);
        let candidates = det
            .candidates
            .iter()
            .map(|c| ObjectDetectCandidate {
                est_world_se3_object: cam * c.outcome.camera_se3_object,
                score: c.outcome.score(),
                inlier_ratio: c.outcome.inlier_ratio,
                misses: c.misses,
            })
            .collect();
        let evidence = ObjectDetectEvidence {
            candidates,
            choice_log10_odds: det.choice_log10_odds,
            min_choice_log10_odds: self.spec.tracker.min_choice_log10_odds,
            ambiguous: det.ambiguous(),
            other_place_support: det.other_place_support,
            refusal: det.refusal,
            needs_more_in_view: det.needs_more_in_view,
            in_view_ratio: det.best.as_ref().map(|b| b.in_view_ratio),
            hypotheses: det.hypotheses,
        };
        if let Some(why) = evidence.describe_refusal() {
            self.search_refusals.push(RefusedSearch {
                capture_time_s: s.cap_stamp_s,
                why,
                other_view,
            });
        }
        self.detect_evidence = Some(evidence);
        self.candidate_outlines = det
            .candidates
            .iter()
            .enumerate()
            .flat_map(|(rank, c)| {
                let segs = &c.outcome.overlay.model_segments;
                let stride = segs.len().div_ceil(MAX_CANDIDATE_SEGMENTS).max(1);
                segs.iter()
                    .step_by(stride)
                    .map(move |seg| OverlayPolyline2D {
                        label: format!("candidate_{rank}"),
                        points: seg.to_vec(),
                        closed: false,
                    })
            })
            .collect();
    }

    pub(super) fn perceive(
        &mut self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        img: &Image<u8>,
    ) -> Result<(ObservationStatus, f64, Option<ObjectPoseObservation>)> {
        // G8: the predicted robot of this capture, built once for tracking or detection, the
        // overlay and the scoring.
        let mask = self.stat.as_ref().and_then(|st| static_mask(st, k, s));
        self.search_blind = false;
        let outcome = match self.tracking_prior(s) {
            Some(prior) => {
                let clock = k.stages.start();
                let tracked = self.track(k, img, &prior, mask.as_ref())?;
                k.stages.stop(TimedStage::Track, clock);
                Some(tracked)
            }
            None => self.detect(k, s, img, mask.as_ref())?,
        };
        let resolution = self.stat.as_ref().map_or(
            k.cell.assumed_calibration().inner().eye_in_hand.resolution,
            |st| st.assumed_cal.resolution,
        );
        let blind = capture_blind(outcome.as_ref(), self.search_blind);
        if let Some(st) = self.stat.as_mut() {
            st.view = Some(StaticViewStep {
                captured: true,
                visible_fraction: outcome.as_ref().map(|o| o.visible_fraction),
                n_masked: outcome.as_ref().map(|o| o.n_masked),
                blind,
                blind_reason: blind.then(|| "occluded by robot".to_owned()),
                ..StaticViewStep::default()
            });
        }
        self.score_static_occlusion(k, s, mask.as_ref(), outcome.as_ref());
        let candidates = std::mem::take(&mut self.candidate_outlines);
        let Some(out) = outcome else {
            if !candidates.is_empty() {
                self.overlay = Some(OverlaySnapshot2D {
                    width: resolution[0],
                    height: resolution[1],
                    polylines: candidates,
                    points: Vec::new(),
                });
            }
            self.perception.consecutive_lost += 1;
            self.frames.lost += 1;
            let status = if self.detect_evidence.as_ref().is_some_and(|d| d.ambiguous) {
                ObservationStatus::Ambiguous
            } else {
                ObservationStatus::Lost
            };
            return Ok((status, 0.0, None));
        };
        let mut overlay = overlay_of(&out, resolution);
        overlay.polylines.extend(candidates);
        if let Some(st) = &self.stat {
            // G8: the samples masked as hidden by the robot (one point set) and the predicted
            // robot outline the mask came from (measured joints, assumed calibration).
            if !out.overlay.masked.is_empty() {
                overlay.polylines.push(OverlayPolyline2D {
                    label: "masked_samples".to_owned(),
                    points: out.overlay.masked.clone(),
                    closed: false,
                });
            }
            if let Some(m) = &mask {
                for poly in occluder_outlines_px(&st.assumed_cal, &m.occluders)? {
                    overlay.polylines.push(OverlayPolyline2D {
                        label: "predicted_robot".to_owned(),
                        points: poly,
                        closed: true,
                    });
                }
            }
        }
        self.overlay = Some(overlay);
        match out.state {
            ObjectTrackState::Tracked => self.frames.tracked += 1,
            ObjectTrackState::Degraded => self.frames.degraded += 1,
            ObjectTrackState::Lost | ObjectTrackState::Detecting => self.frames.lost += 1,
        }
        let status = if out.state.is_usable() {
            self.perception.consecutive_lost = 0;
            self.perception.locked = true;
            ObservationStatus::Valid
        } else if out.occluded && self.perception.locked {
            // Hidden by the predicted robot: no measurement, but no reason to search the image
            // again either. The filter coasts on the held estimate (ADR 0018).
            ObservationStatus::Lost
        } else {
            self.perception.consecutive_lost += 1;
            if out.in_view_ratio < self.spec.tracker.lost_in_view_ratio {
                ObservationStatus::OutOfView
            } else {
                ObservationStatus::Lost
            }
        };
        if self.perception.consecutive_lost >= self.spec.redetect_after_lost {
            self.perception.locked = false;
        }
        let obs = ObjectPoseObservation {
            object_id: self.model.id.clone(),
            camera_se3_object: out.camera_se3_object,
            // G8 converts the tracker's camera-origin covariance to the observation contract
            // (object-origin position); G7 keeps it as it was (ADR 0018).
            covariance: if self.stat.is_some() {
                covariance_about_object_origin(&out.camera_se3_object, &out.covariance)
            } else {
                out.covariance
            },
            inlier_ratio: out.inlier_ratio,
            residual_px: out.residual_px,
            n_samples: out.n_samples,
            symmetry_index: 0,
            track_state: out.state,
        };
        Ok((status, out.inlier_ratio, Some(obs)))
    }
}

/// Camera-inset overlay: the fitted model edges and the matched / rejected edge samples.
pub(super) fn overlay_of(out: &ObjectTrackOutcome, resolution: [u32; 2]) -> OverlaySnapshot2D {
    let ov = &out.overlay;
    let polylines = ov
        .model_segments
        .iter()
        .take(MAX_OVERLAY_SEGMENTS)
        .map(|seg| OverlayPolyline2D {
            label: "model_fit".to_owned(),
            points: seg.to_vec(),
            closed: false,
        })
        .collect();
    let stride = |n: usize| n.div_ceil(MAX_OVERLAY_POINTS / 2).max(1);
    let points = ov
        .inliers
        .iter()
        .step_by(stride(ov.inliers.len()))
        .map(|p| OverlayPoint2D {
            u: p[0],
            v: p[1],
            valid: true,
        })
        .chain(
            ov.outliers
                .iter()
                .step_by(stride(ov.outliers.len()))
                .map(|p| OverlayPoint2D {
                    u: p[0],
                    v: p[1],
                    valid: false,
                }),
        )
        .collect();
    OverlaySnapshot2D {
        width: resolution[0],
        height: resolution[1],
        polylines,
        points,
    }
}

/// Whether a static-camera capture is blind ("occluded by robot"): the tracker found the part
/// behind the predicted robot, or a (re-)search found no pose it could see because every
/// refinement was behind it (`search_blind`; a plain miss otherwise).
fn capture_blind(outcome: Option<&ObjectTrackOutcome>, search_blind: bool) -> bool {
    outcome.is_some_and(|o| o.occluded) || (outcome.is_none() && search_blind)
}

#[cfg(test)]
mod tests {
    use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
    use vg_core::{ObjectModel, OccluderBox, Occluders, WorkpieceAssetId};
    use vg_perception::{
        OcclusionMask, SupportPlaneHint, detect_object_pose_masked_in, track_object_pose_in,
        track_object_pose_masked_in,
    };
    use vision_metrology::Image;

    use super::capture_blind;
    use crate::scenario_workcell;
    use crate::{ScenarioConfig, ScenarioId};

    /// A re-search that finds the part only behind the predicted robot is a blind capture
    /// ("occluded by robot"), not a plain miss; a search that finds nothing with nothing
    /// occluded is a plain miss. On a featureless image a mask over the whole view makes every
    /// refinement occluded.
    #[test]
    fn a_search_blind_behind_the_robot_is_a_blind_capture() {
        let cfg = ScenarioConfig::preset(ScenarioId::G8StaticMeasure);
        let cell = scenario_workcell(vg_sim::Cell::built_in(), &cfg).unwrap();
        let cal = cell.assumed_calibration().inner().external.clone();
        let world_se3_cam = cal.parent_se3_camera;
        let tracker = cfg.object_follow.as_ref().unwrap().tracker;
        let model = ObjectModel::builtin(WorkpieceAssetId::TurnedHousing);
        let img = Image::from_fn(
            cal.resolution[0] as usize,
            cal.resolution[1] as usize,
            |_, _| 90_u8,
        );
        // The part 0.85 m in front of the camera, its top towards it.
        let cam_se3_obj = Isometry3::from_parts(
            Translation3::new(0.0, 0.0, 0.85),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        );
        // A plate halfway, wide enough to cover the whole view.
        let cover = OcclusionMask {
            occluders: Occluders {
                capsules: Vec::new(),
                boxes: vec![OccluderBox {
                    frame_se3_box: Isometry3::translation(0.0, 0.0, 0.4),
                    half_extents_m: [1.0, 1.0, 0.003],
                }],
            },
            margin_m: 0.005,
            margin_px: 24.0,
            min_visible_fraction: 0.4,
        };
        let covered =
            track_object_pose_masked_in(&img, &cal, model, &cam_se3_obj, &tracker, &cover).unwrap();
        let free = track_object_pose_in(&img, &cal, model, &cam_se3_obj, &tracker).unwrap();
        assert!(covered.occluded && !free.occluded);
        assert!(capture_blind(Some(&covered), false));
        assert!(!capture_blind(Some(&free), false));
        // A tracked outcome decides for itself.
        assert!(!capture_blind(Some(&free), true));

        let aim = world_se3_cam * nalgebra::Point3::from(cam_se3_obj.translation.vector);
        let hint = SupportPlaneHint {
            world_z_m: aim.z,
            search_center_m: [aim.x, aim.y],
            search_half_extent_m: [0.03, 0.03],
            axes_yaw_rad: 0.0,
        };
        let blind = detect_object_pose_masked_in(
            &img,
            &cal,
            model,
            &world_se3_cam,
            &hint,
            &tracker,
            &cover,
        )
        .unwrap();
        assert!(blind.best.is_none());
        assert!(blind.refined > 0);
        assert_eq!(blind.occluded_refinements, blind.refined);
        assert!(blind.all_refinements_occluded());
        assert!(capture_blind(None, blind.all_refinements_occluded()));
        // With nothing predicted, nothing is occluded: a plain miss.
        let empty = OcclusionMask {
            occluders: Occluders::default(),
            ..cover
        };
        let miss = detect_object_pose_masked_in(
            &img,
            &cal,
            model,
            &world_se3_cam,
            &hint,
            &tracker,
            &empty,
        )
        .unwrap();
        assert_eq!(miss.occluded_refinements, 0);
        assert!(!miss.all_refinements_occluded());
        assert!(!capture_blind(None, miss.all_refinements_occluded()));
    }
}
