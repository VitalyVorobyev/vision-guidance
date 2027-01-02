//! The G8 static camera: the shape of the robot for the prediction, the per-step static-view
//! record, truth-scored occlusion and the truth-side report.

use nalgebra::Isometry3;
use vg_control::Se3UpdateOutcome;
use vg_core::StaticViewStep;
use vg_perception::OcclusionMask;
use vg_runtime::{ArmMask, HeldBox, LinkCapsule};
use vg_sim::Workcell;

use crate::sim_loop::{LoopKernel, StepCtx, apply_joint_bias};
use crate::static_camera::{
    MaskAtEstimate, StaticCameraSpec, StaticColdStart, StaticGuideReport, ToolWithoutJointError,
    object_frame_error, score_occlusion, true_edge_samples, true_occluders,
};

use super::{ObjectFollowMode, StaticState};

/// The shape of the robot by which the guide predicts what it hides from the static camera (G8): the
/// capsules of the cell file and the held plate. `None` when the scenario turns the prediction off (the
/// ablation), and for a robot without a shape.
pub(super) fn arm_mask(cell: &Workcell, spec: &StaticCameraSpec) -> Option<ArmMask> {
    let capsules = cell.cell().spec().arm_capsules.iter();
    let capsules: Vec<_> = capsules
        .map(|c| LinkCapsule {
            from_link: c.from_link.clone(),
            to_link: c.to_link.clone(),
            radius_m: c.radius_m,
        })
        .collect();
    let held = spec.plate().map(|plate| HeldBox {
        half_extents_m: plate.half_extents_m,
        flange_se3_box: plate.tool0_se3_plate,
    });
    let has_shape = !capsules.is_empty() || held.is_some();
    (spec.mask.predict && has_shape).then_some(ArmMask {
        capsules,
        held,
        margin_m: spec.mask.margin_mm * 1e-3,
        margin_px: spec.mask.margin_px,
        min_visible_fraction: spec.mask.min_visible_fraction,
    })
}

/// Where the tool is by the reported joint angles, and where it would be with the joint error that
/// the scenario declares. The true joints of the simulator are not used, so an error that it
/// applies and the scenario does not state stays in the score. `None` without a declared error.
pub(super) fn joint_error_effect(
    k: &LoopKernel<'_>,
    tool0_se3_tool: &Isometry3<f64>,
) -> Option<(Isometry3<f64>, Isometry3<f64>)> {
    let limits = &k.cfg.actuator;
    let declared = limits.joint_bias_rad.iter().any(|b| *b != 0.0);
    declared.then(|| {
        let tool = |q: &[f64]| k.cell.resolve_true_poses(q).world_se3_tcp * tool0_se3_tool;
        (tool(&k.q), tool(&apply_joint_bias(&k.q, limits)))
    })
}

impl ObjectFollowMode<'_> {
    /// The static-view record of this step and the run's static bookkeeping (G8). Truth is
    /// used here for scoring only.
    pub(super) fn static_step(
        &mut self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        info: &vg_control::ObjectFollowStepInfo,
        final_tool: (f64, f64),
        tool_left: Option<ToolWithoutJointError>,
        locked: bool,
    ) -> Option<StaticViewStep> {
        let symmetry = self.symmetry.clone();
        let truth_at = |t: f64| self.true_object(k.cell, k.cfg, t);
        let est_truth = info.estimate.map(|e| (e, truth_at(e.t_s)));
        let st = self.stat.as_mut()?;
        let mut view = st.view.take().unwrap_or_default();
        view.goal_world_se3_tool = info.goal_world_se3_cam;
        view.tool_err_mm = Some(final_tool.0);
        view.tool_err_deg = Some(final_tool.1);
        view.tool_err_without_joint_error_mm = tool_left.map(|t| t.pos_mm);
        view.tool_err_without_joint_error_deg = tool_left.map(|t| t.rot_deg);
        st.final_tool = final_tool;
        st.tool_left = tool_left;
        if let Some((ambiguous, est)) = st.first_detection
            && st.cold_start.is_none()
        {
            let err = est.map(|e| {
                object_frame_error(s.t_sim, &e, None, None, &s.true_world_se3_object, &symmetry)
            });
            st.cold_start = Some(StaticColdStart {
                ambiguous,
                pos_mm: err.map(|e| e.pos_mm),
                rot_deg: err.map(|e| e.rot_deg),
            });
        }
        let truly_blind = view
            .true_hidden_fraction
            .is_some_and(|h| 1.0 - h < st.spec.mask.min_visible_fraction);
        if view.captured && locked {
            st.captures_after_lock += 1;
            if view.blind {
                st.blind_after_lock += 1;
            }
            if truly_blind {
                st.true_blind_after_lock += 1;
            }
            if let Some(sc) = st.capture_score {
                st.mask_score = st.mask_score + sc;
            }
        }
        st.capture_score = None;
        if view.captured {
            st.last_capture_blind = view.blind;
            st.last_capture_true_blind = truly_blind;
            st.last_hidden = (
                view.visible_fraction.map(|v| 1.0 - v),
                view.true_hidden_fraction,
            );
        }
        let fused = matches!(
            info.update,
            Some(
                Se3UpdateOutcome::Accepted { .. }
                    | Se3UpdateOutcome::Initialized
                    | Se3UpdateOutcome::Reinitialized { .. }
            )
        );
        if fused && let Some((est, truth)) = est_truth {
            let of_the_camera = st.error.map(|error| {
                error.covariance(
                    &st.assumed_world_se3_cam,
                    &est.world_se3_object.translation.vector,
                )
            });
            let cov = of_the_camera.map(|c| est.pose_covariance() + c);
            st.measured = Some(object_frame_error(
                est.t_s,
                &est.world_se3_object,
                cov.as_ref(),
                Some(&est.pose_covariance()),
                &truth,
                &symmetry,
            ));
            st.last_visible_s = Some(s.t_sim);
        }
        Some(view)
    }

    /// Truth-scored occlusion of this capture (G8 evaluation only; nothing here reaches
    /// perception or control): the true object's samples in the true camera against the robot
    /// at its true joints with no margin, and the predicted `mask` of this capture, as the
    /// tracker applied it, at the pose `seen` that the tracker gave.
    pub(super) fn score_static_occlusion(
        &mut self,
        k: &LoopKernel<'_>,
        s: &StepCtx,
        mask: Option<&OcclusionMask>,
        seen: Option<&Isometry3<f64>>,
    ) {
        let Some(st) = self.stat.as_mut() else {
            return;
        };
        let true_cam_se3_obj = st.true_world_se3_cam.inverse() * s.true_world_se3_object;
        let samples = true_edge_samples(&st.true_proj, &self.model, &true_cam_se3_obj, &st.tracker);
        let truth = true_occluders(k.cell, &k.true_q, st.plate.as_ref(), &st.true_world_se3_cam);
        let at_est = mask.zip(seen).map(|(m, seen)| MaskAtEstimate {
            occluders: &m.occluders,
            margin_m: m.margin_m,
            margin_rad: st.mask_margin_rad,
            est_cam_se3_obj: *seen,
        });
        let score = score_occlusion(&samples, &true_cam_se3_obj, &truth, at_est.as_ref());
        if let Some(v) = st.view.as_mut() {
            v.true_hidden_fraction = score.true_hidden_fraction();
        }
        // Only a tracked capture has a mask placement to score.
        st.capture_score = seen.is_some().then_some(score);
    }
}

/// Truth-side report of the static camera (G8).
pub(super) fn static_report(st: &StaticState) -> StaticGuideReport {
    let share_of_captures = |blind: usize| {
        (st.captures_after_lock > 0).then_some(blind as f64 / st.captures_after_lock as f64)
    };
    let mut r = StaticGuideReport {
        resolution: st.seen.resolution,
        focal_px: st.seen.focal_px,
        px_per_mm: st.seen.px_per_mm,
        range_m: st.seen.range_m,
        elevation_deg: st.seen.elevation_deg,
        azimuth_deg: st.seen.azimuth_deg,
        assumed_world_se3_camera: st.assumed_world_se3_cam,
        true_world_se3_camera: st.true_world_se3_cam,
        tool0_se3_tool: st.tool0_se3_tool,
        object_se3_tool: st.object_se3_tool,
        plate_half_extents_mm: st.spec.held_tool.map(|h| h.half_extents_mm),
        tool0_se3_plate: st.plate.map(|p| p.tool0_se3_plate),
        guide: st.spec.guide,
        cold_start: st.cold_start,
        measured: st.measured,
        last_visible_s: st.last_visible_s,
        captures_after_lock: st.captures_after_lock,
        blind_after_lock: st.blind_after_lock,
        blind_fraction: share_of_captures(st.blind_after_lock),
        hidden_at_end: st.last_capture_blind,
        true_blind_after_lock: st.true_blind_after_lock,
        true_blind_fraction: share_of_captures(st.true_blind_after_lock),
        true_hidden_at_end: st.last_capture_true_blind,
        predicted_hidden_fraction_end: st.last_hidden.0,
        true_hidden_fraction_end: st.last_hidden.1,
        mask_score: st.mask_score,
        mask_recall: st.mask_score.recall(),
        mask_false_fraction: st.mask_score.false_mask_fraction(),
        final_tool_mm: st.final_tool.0,
        final_tool_deg: st.final_tool.1,
        tool_without_joint_error: st.tool_left,
        failure_reasons: Vec::new(),
    };
    r.failure_reasons = r.gate_failures(&st.spec.gates);
    r
}

#[cfg(test)]
mod tests {
    use nalgebra::Isometry3;
    use vg_core::DeterministicRng;

    use super::joint_error_effect;
    use crate::run_files::RunFiles;
    use crate::sim_loop::LoopKernel;
    use crate::static_camera::without_joint_error;
    use crate::wall_clock::WallClock;
    use crate::{ScenarioConfig, ScenarioId};

    /// Only the joint error that the scenario declares is taken out. One that the simulator applies
    /// beyond it stays in the score and fails the run.
    #[test]
    fn a_joint_error_that_is_not_declared_stays_in_the_score() {
        let cfg = ScenarioConfig::preset(ScenarioId::G8StaticGuideJointError);
        let follow = cfg.object_follow().unwrap();
        let limit_mm = follow.static_camera.as_ref().unwrap().gates;
        let limit_mm = limit_mm.max_tool_without_joint_error_mm.unwrap();
        let file = cfg.own_cell().unwrap();
        let cell = crate::scenario_workcell(file, &cfg).unwrap();
        let mut k = LoopKernel::new(
            &cfg,
            &cell,
            RunFiles::default(),
            DeterministicRng::new(1),
            file.home_q().to_vec(),
            WallClock::start(),
        );
        let tool0_se3_tool = Isometry3::translation(0.0, 0.0, 0.1);
        let mut left_mm = |applied: f64| {
            let bias = &cfg.actuator.joint_bias_rad;
            k.true_q = k.q.iter().zip(bias).map(|(q, b)| q + applied * b).collect();
            let true_tool = cell.resolve_true_poses(&k.true_q).world_se3_tcp * tool0_se3_tool;
            let (reported, with_error) = joint_error_effect(&k, &tool0_se3_tool).unwrap();
            let rest = without_joint_error(&true_tool, &reported, &with_error);
            (reported.inverse() * rest).translation.vector.norm() * 1e3
        };
        assert!(left_mm(1.0) < 1e-9);
        assert!(left_mm(2.0) > limit_mm, "{}", left_mm(2.0));
    }
}
