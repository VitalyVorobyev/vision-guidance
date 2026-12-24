//! The [`LoopMode`] hooks of the run (capture, deliver, control, score, finish) and the
//! per-step truth scoring they use.

use std::collections::HashSet;

use anyhow::Result;
use nalgebra::{Isometry3, Point3, Vector3, Vector6};
use vg_control::{Se3Estimate, Se3UpdateOutcome};
use vg_core::{
    CalibrationBridge, CameraCalibration, CameraId, ControllerStatus, NeesScale, ObjectModel,
    ObjectPoseStep, ObservationStatus, RobotCommand, StepRecord, TaskError,
};
use vg_sim::workcell::ResolvedCellPoses;

use crate::frame_sink::EihFrameSink;
use crate::metrics::summarize_scenario;
use crate::sim_loop::{Capture, LoopKernel, LoopMode, StepCtx, StepExtras};

use super::gates::gate_failures;
use super::static_cam::{joint_error_effect, static_report};
use super::{
    FollowFrameCounts, ObjectFollowMode, ObjectFollowOutcome, ObjectFollowReport, PoseErrorStats,
    ScoredEstimate, Stage,
};
use crate::static_camera::{ToolWithoutJointError, without_joint_error};

impl LoopMode for ObjectFollowMode<'_> {
    type Outcome = ObjectFollowOutcome;

    fn true_world_se3_object(
        &self,
        k: &LoopKernel<'_>,
        _poses: &ResolvedCellPoses,
        t_sim: f64,
    ) -> Isometry3<f64> {
        self.true_object(k.cell, k.cfg, t_sim)
    }

    fn splits_capture_stages(&self) -> bool {
        true
    }

    fn capture(
        &mut self,
        k: &mut LoopKernel<'_>,
        s: &StepCtx,
        sink: Option<&mut dyn EihFrameSink>,
    ) -> Result<()> {
        match self.scene.as_ref().map(|sc| sc.stage) {
            // The understand stage is busy, or there is nothing left to try: the frame is not
            // processed and the robot holds.
            Some(Stage::Understanding(..) | Stage::GaveUp) => return Ok(()),
            Some(Stage::Survey(attempt)) => return self.survey(k, s, sink, attempt),
            Some(Stage::Following) | None => {}
        }
        // The camera is on its way to another place, and images from there are of no use.
        if !self.controller.takes_image(s.cap_stamp_s) {
            return Ok(());
        }
        self.frames.total += 1;
        if self.lock_time_s.is_some() {
            self.frames.after_lock += 1;
        }
        let img = self.render(k, s);
        // The frame sink holds wrist-camera frames; a G8 static-camera frame (1920 × 1200) is
        // re-rendered on demand instead of kept for every capture.
        if let Some(sink) = sink
            && self.stat.is_none()
        {
            sink.on_eih_frame(s.step_idx, s.t_sim, &img);
        }
        let (status, quality, payload) = self.perceive(k, s, &img)?;
        let capture = match &self.stat {
            None => Capture::eih(s, status, quality, payload),
            Some(st) => Capture {
                camera: CameraId::External,
                capture_time_s: s.t_sim,
                stamp_s: s.cap_stamp_s,
                assumed_world_se3_camera: st.assumed_world_se3_cam,
                status,
                quality,
                payload,
            },
        };
        k.push(&mut self.channel, capture);
        Ok(())
    }

    fn deliver(&mut self, _k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<()> {
        self.channel.poll(s.t_sim);
        // The reason of the delivered image, not that of a newer one which is still on its way.
        let latest = self.channel.latest();
        let stamp_s = latest.map_or(f64::NEG_INFINITY, |env| env.capture_time_s);
        self.search_refusals.retain(|r| r.capture_time_s >= stamp_s);
        let refused = self.search_refusals.first().filter(|r| {
            r.capture_time_s <= stamp_s
                && latest.is_some_and(|e| e.status == ObservationStatus::Ambiguous)
        });
        self.controller.explain_search(refused.cloned());
        // The understand result arrives like any observation; its arrival ends the stage.
        if let Some(sc) = self.scene.as_mut()
            && let Stage::Understanding(attempt, t_cap) = sc.stage
            && let Some(env) = self.channel.latest()
            && (env.capture_time_s - t_cap).abs() < 1e-9
        {
            sc.result_arrival_s = Some(s.t_sim);
            if env.payload.is_some() && env.status.is_usable() {
                sc.stage = Stage::Following;
                self.perception.locked = true;
                self.perception.consecutive_lost = 0;
            } else if attempt + 1 < sc.spec.survey_attempts {
                sc.stage = Stage::Survey(attempt + 1);
            } else {
                sc.stage = Stage::GaveUp;
            }
        }
        Ok(())
    }

    fn control(&mut self, k: &mut LoopKernel<'_>, s: &StepCtx) -> Result<RobotCommand> {
        let cmd = self.controller.step(
            s.t_sim,
            k.cell.robot(),
            &k.q,
            k.cell.assumed_calibration(),
            self.channel.latest(),
        );
        if self.stat.as_ref().is_some_and(|st| !st.spec.guide) {
            // Measurement only: the filter fused the frame above; the robot stays parked.
            return Ok(vg_control::DlsVelocityResolver::zero_command(
                k.cell.robot().dof(),
                ControllerStatus::Hold,
                "measuring (robot parked)",
            ));
        }
        Ok(cmd)
    }

    fn score(
        &mut self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        command: &RobotCommand,
    ) -> Result<StepExtras> {
        let info = *self.controller.last_info();
        let latest = self.channel.latest();
        let observation = self.channel.summary(s.t_sim, self.max_stale_s);

        // Follow error: the achieved true camera against the nearest symmetric true goal.
        // Follow error, measured at the workpiece: where the true camera sees the object
        // centre against where the nearest symmetric true goal would see it (goal camera
        // axes), plus the relative rotation. The camera-side position error is kept too.
        let true_cam = s.poses.world_se3_cam_eih;
        let centre_w = s.true_world_se3_object * self.model.center_obj_m();
        let (mut rot_deg, mut d_goal, mut cam_mm) = (f64::INFINITY, Vector3::zeros(), 0.0);
        let mut tool_left = None;
        if let Some(st) = &self.stat {
            // G8: the controlled tool frame (true joints, nominal mount) against the true goal,
            // in the goal frame's axes.
            let true_tool = s.poses.world_se3_tcp * st.tool0_se3_tool;
            let to_goal = |tool: &Isometry3<f64>| {
                let mut nearest = (f64::INFINITY, Vector3::zeros());
                for sym in &self.symmetry {
                    let goal = s.true_world_se3_object * sym * st.object_se3_tool;
                    let e = goal.inverse() * tool;
                    let d = e.rotation.angle().to_degrees();
                    if d < nearest.0 {
                        nearest = (d, e.translation.vector);
                    }
                }
                nearest
            };
            (rot_deg, d_goal) = to_goal(&true_tool);
            cam_mm = d_goal.norm() * 1e3;
            tool_left = joint_error_effect(k, &st.tool0_se3_tool).map(|(reported, with_error)| {
                let (rot_deg, d) =
                    to_goal(&without_joint_error(&true_tool, &reported, &with_error));
                let effect = reported.inverse() * with_error;
                ToolWithoutJointError {
                    pos_mm: d.norm() * 1e3,
                    rot_deg,
                    effect_mm: effect.translation.vector.norm() * 1e3,
                    effect_deg: effect.rotation.angle().to_degrees(),
                }
            });
        } else {
            for sym in &self.symmetry {
                let goal = s.true_world_se3_object * sym * self.object_se3_cam_goal;
                let e = goal.inverse() * true_cam;
                let d = e.rotation.angle().to_degrees();
                if d < rot_deg {
                    rot_deg = d;
                    d_goal = (goal.inverse() * centre_w) - (true_cam.inverse() * centre_w);
                    cam_mm = e.translation.vector.norm() * 1e3;
                }
            }
        }
        self.follow_cam_mm.push(cam_mm);
        let pos_mm = d_goal.norm() * 1e3;
        let error = TaskError {
            cross_track_mm: Some(d_goal.y * 1e3),
            along_track_mm: d_goal.x * 1e3,
            standoff_mm: Some(d_goal.z * 1e3),
            yaw_deg: None,
            pose_pos_mm: Some(pos_mm),
            pose_rot_deg: Some(rot_deg),
            tilt_along_deg: None,
            tilt_across_deg: None,
            progress_frac: None,
        };

        if self.lock_time_s.is_none()
            && matches!(
                info.update,
                Some(Se3UpdateOutcome::Initialized | Se3UpdateOutcome::Reinitialized { .. })
            )
        {
            self.lock_time_s = Some(s.t_sim);
        }
        let locked = self.lock_time_s.is_some();
        if locked {
            self.max_coast_s = self.max_coast_s.max(info.coast_s);
        }
        if command.status == ControllerStatus::Stopped {
            self.stopped = true;
        }

        // Re-acquisition after the occluder leaves: first fused update after its end.
        if let Some(o) = self.spec.occluder
            && self.reacquire_s.is_none()
            && s.t_sim > o.end_s
            && matches!(
                info.update,
                Some(
                    Se3UpdateOutcome::Accepted { .. }
                        | Se3UpdateOutcome::Initialized
                        | Se3UpdateOutcome::Reinitialized { .. }
                )
            )
        {
            self.reacquire_s = Some(s.t_sim - o.end_s);
        }

        // Is the object in the true view? (Model FOV points through the true camera.)
        let in_view = match &self.stat {
            None => object_in_view(
                &self.true_eih,
                &(true_cam.inverse() * s.true_world_se3_object),
                &self.model,
            ),
            Some(st) => object_in_view(
                &st.true_cal,
                &(st.true_world_se3_cam.inverse() * s.true_world_se3_object),
                &self.model,
            ),
        };
        if !in_view && command.status.is_following() {
            self.fov_exit_steps += 1;
        }

        let mut rec = ObjectPoseStep {
            track_state: latest
                .and_then(|e| e.payload.as_ref())
                .map(|o| o.track_state),
            detection: std::mem::take(&mut self.detection_this_step),
            detect: self.detect_evidence.take(),
            goal_world_se3_cam: info.goal_world_se3_cam,
            coast_s: info.coast_s,
            inlier_ratio: latest
                .and_then(|e| e.payload.as_ref())
                .map(|o| o.inlier_ratio),
            residual_px: latest
                .and_then(|e| e.payload.as_ref())
                .map(|o| o.residual_px),
            object_in_view: in_view,
            scene: self.scene.as_mut().and_then(|sc| sc.record.take()),
            static_view: self.static_step(k, s, &info, (pos_mm, rot_deg), tool_left, locked),
            ..ObjectPoseStep::default()
        };
        if let Some(u) = info.update {
            rec.update = Some(u.kind());
            rec.nis = u.nis();
        }
        let mut scored = None;
        if let Some(est) = info.estimate {
            let truth = self.true_object(k.cell, k.cfg, est.t_s);
            let (sym_idx, ep, er, err6) = self.error_to_truth(&est.world_se3_object, &truth);
            rec.est_world_se3_object = Some(est.world_se3_object);
            rec.est_sigma_mm_deg = Some(sigma_mm_deg(&est));
            rec.est_pos_err_mm = Some(ep);
            rec.est_rot_err_deg = Some(er);
            if locked {
                if self.est_symmetry.is_some_and(|k0| k0 != sym_idx) {
                    self.symmetry_flips += 1;
                }
                self.est_symmetry = Some(sym_idx);
            }
            scored = Some(ScoredEstimate {
                error: Vector6::from(err6),
                filter_covariance: est.pose_covariance(),
                constant_covariance: None,
                camera_error: None,
            });
        }
        self.estimates.push(scored);
        Ok(StepExtras {
            nees: scored.as_ref().and_then(nees_of),
            nees_scale: NeesScale::Chi2Dof6,
            overlay: self.overlay.take(),
            object_pose: Some(rec),
            ..StepExtras::new(observation, error)
        })
    }

    fn finish(mut self, k: LoopKernel<'_>, steps: Vec<StepRecord>) -> Result<ObjectFollowOutcome> {
        let cfg = k.cfg;
        let spec = self.spec;
        let steady_from = self.lock_time_s.map(|t| t + spec.steady_after_lock_s);
        let occluded = |t: f64| {
            spec.occluder
                .is_some_and(|o| t >= o.start_s && t <= o.end_s + 0.5)
        };
        let in_window = |t: f64| steady_from.is_some_and(|t0| t >= t0) && !occluded(t);
        let (mut fp, mut fr, mut ep, mut er, mut cp) = (vec![], vec![], vec![], vec![], vec![]);
        for (st, cam_mm) in steps.iter().zip(&self.follow_cam_mm) {
            if !in_window(st.sim_time_s) {
                continue;
            }
            cp.push(*cam_mm);
            fp.extend(st.error.pose_pos_mm);
            fr.extend(st.error.pose_rot_deg);
            if let Some(op) = &st.object_pose
                && let (Some(a), Some(b)) = (op.est_pos_err_mm, op.est_rot_err_deg)
            {
                ep.push(a);
                er.push(b);
            }
        }
        let mut next_capture_s = 0.0;
        let window_frames = (0..k.n_steps)
            .map(|i| i as f64 * cfg.dt_s)
            .filter(|t| {
                let due = t + 1e-12 >= next_capture_s;
                if due {
                    next_capture_s += k.cam_period_s;
                }
                due && in_window(*t)
            })
            .count();
        // Once per camera frame: between frames the filter only predicts, so more steps of the
        // same frame are not more evidence.
        let mut seen = HashSet::new();
        let (steady_nees, estimates): (Vec<f64>, Vec<ScoredEstimate>) = steps
            .iter()
            .zip(std::mem::take(&mut self.estimates))
            .filter(|(s, _)| in_window(s.sim_time_s) && s.observation.status.is_usable())
            .filter(|(s, _)| s.observation.seq.is_some_and(|seq| seen.insert(seq)))
            .filter_map(|(s, mut e)| {
                if let Some(e) = &mut e
                    && self.stat.is_none()
                {
                    e.camera_error = camera_error(&steps, s);
                }
                s.nees.zip(e)
            })
            .unzip();
        let (nees_mean, coverage_95_pct) = if steady_nees.is_empty() {
            (None, None)
        } else {
            let n = steady_nees.len() as f64;
            let inside = steady_nees
                .iter()
                .filter(|&&x| NeesScale::Chi2Dof6.is_inside_95(x))
                .count();
            (
                Some(steady_nees.iter().sum::<f64>() / n),
                Some(100.0 * inside as f64 / n),
            )
        };
        let frames = FollowFrameCounts {
            lost_after_lock: self.lost_after_lock(&steps),
            ..self.frames
        };
        let mut report = ObjectFollowReport {
            scenario: cfg.id.slug().to_owned(),
            seed: cfg.seed,
            asset: spec.asset.clone(),
            feedforward: spec.follow.feedforward,
            object_se3_cam_goal: self.object_se3_cam_goal,
            platform: spec.platform,
            lock_time_s: self.lock_time_s,
            steady_from_s: steady_from,
            follow: PoseErrorStats::of(&fp, &fr),
            follow_camera: PoseErrorStats::of(&cp, &fr),
            estimate: PoseErrorStats::of(&ep, &er),
            nees_mean,
            coverage_95_pct,
            frames,
            symmetry_flips: self.symmetry_flips,
            reacquire_s: self.reacquire_s,
            max_coast_s: self.max_coast_s,
            fov_exit_steps: self.fov_exit_steps,
            stopped: self.stopped,
            failure_reasons: Vec::new(),
            time_s: steps.iter().map(|s| s.sim_time_s).collect(),
            follow_pos_mm: steps.iter().filter_map(|s| s.error.pose_pos_mm).collect(),
            follow_rot_deg: steps.iter().filter_map(|s| s.error.pose_rot_deg).collect(),
            est_pos_mm: steps
                .iter()
                .map(|s| {
                    s.object_pose
                        .as_ref()
                        .and_then(|o| o.est_pos_err_mm)
                        .unwrap_or(f64::NAN)
                })
                .collect(),
            est_rot_deg: steps
                .iter()
                .map(|s| {
                    s.object_pose
                        .as_ref()
                        .and_then(|o| o.est_rot_err_deg)
                        .unwrap_or(f64::NAN)
                })
                .collect(),
            scene: None,
            static_guide: None,
        };
        report.scene = self.scene_report(k.cell, cfg);
        report.failure_reasons = gate_failures(&report, &spec.gates);
        if let Some(st) = &self.stat {
            let sg = static_report(st);
            report
                .failure_reasons
                .extend(sg.failure_reasons.iter().cloned());
            report.static_guide = Some(sg);
        }

        let mut summary = summarize_scenario(&steps, k.total_wall_ms(), cfg);
        for r in &report.failure_reasons {
            if !summary.failure_reasons.contains(r) {
                summary.failure_reasons.push(r.clone());
            }
        }
        summary.success = summary.failure_reasons.is_empty();
        summary.laser.lock_time_s = report.lock_time_s;
        // The summary covers the steady window, as the report does.
        summary.nees_mean = report.nees_mean;
        summary.joint_coverage_95_pct = report.coverage_95_pct;
        summary.uncertainty_frame_count = steady_nees.len();
        let log = k.experiment_log(steps, summary, Vec::new())?;
        Ok(ObjectFollowOutcome {
            log,
            report,
            estimates,
            window_frames,
        })
    }
}

impl ObjectFollowMode<'_> {
    /// Index of the symmetric copy of the truth nearest `est`, and the error to it
    /// `(mm, deg, 6-vector [δp; δθ] in the world frame)`.
    fn error_to_truth(
        &self,
        est: &Isometry3<f64>,
        truth: &Isometry3<f64>,
    ) -> (usize, f64, f64, [f64; 6]) {
        let mut best = (0, f64::INFINITY, f64::INFINITY, [0.0; 6]);
        for (i, sym) in self.symmetry.iter().enumerate() {
            let t = truth * sym;
            let dp = t.translation.vector - est.translation.vector;
            let dth = (t.rotation * est.rotation.inverse()).scaled_axis();
            let deg = dth.norm().to_degrees();
            if deg < best.2 {
                best = (
                    i,
                    dp.norm() * 1e3,
                    deg,
                    [dp.x, dp.y, dp.z, dth.x, dth.y, dth.z],
                );
            }
        }
        best
    }

    fn lost_after_lock(&self, steps: &[StepRecord]) -> usize {
        let Some(t0) = self.lock_time_s else {
            return 0;
        };
        let mut seen = None;
        let mut lost = 0;
        for st in steps.iter().filter(|s| s.sim_time_s >= t0) {
            let o = &st.observation;
            if o.seq.is_some() && o.seq != seen {
                seen = o.seq;
                if !matches!(
                    o.status,
                    ObservationStatus::Valid
                        | ObservationStatus::Delayed
                        | ObservationStatus::Stale
                ) {
                    lost += 1;
                }
            }
        }
        lost
    }
}

fn sigma_mm_deg(est: &Se3Estimate) -> [f64; 6] {
    let c = est.pose_covariance();
    std::array::from_fn(|i| {
        let s = c[(i, i)].max(0.0).sqrt();
        if i < 3 { s * 1e3 } else { s.to_degrees() }
    })
}

/// `[δp; δθ]` in the world between the part and where a perfect measurement of the frame used at
/// step `s` puts it through the assumed camera pose.
fn camera_error(steps: &[StepRecord], s: &StepRecord) -> Option<Vector6<f64>> {
    let captured_s = s.sim_time_s - s.observation.age_ms * 1e-3;
    let c = steps
        .iter()
        .rev()
        .find(|c| (c.sim_time_s - captured_s).abs() < 1e-6)?;
    let truth = c.true_world_se3_object;
    let seen = c.assumed_world_se3_cam? * c.true_world_se3_cam.inverse() * truth;
    let dp = truth.translation.vector - seen.translation.vector;
    let dr = (truth.rotation * seen.rotation.inverse()).scaled_axis();
    Some(Vector6::new(dp.x, dp.y, dp.z, dr.x, dr.y, dr.z))
}

fn nees_of(s: &ScoredEstimate) -> Option<f64> {
    let inv = s.filter_covariance.try_inverse()?;
    Some((s.error.transpose() * inv * s.error)[(0, 0)])
}

fn object_in_view(
    cal: &CameraCalibration,
    cam_se3_obj: &Isometry3<f64>,
    model: &ObjectModel,
) -> bool {
    let Ok(cam) = CalibrationBridge::to_calib_camera(&cal.params) else {
        return false;
    };
    let c = cam_se3_obj * model.center_obj_m();
    if c.z <= 1e-3 {
        return false;
    }
    let [w, h] = cal.resolution.map(f64::from);
    cam.project_point(&Point3::from(c.coords))
        .is_some_and(|p| p.x >= 0.0 && p.y >= 0.0 && p.x < w && p.y < h)
}
